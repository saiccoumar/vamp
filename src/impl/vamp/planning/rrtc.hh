#pragma once

#include <memory>
#include <optional>

#include <vamp/collision/environment.hh>
#include <vamp/planning/nn.hh>
#include <vamp/planning/plan.hh>
#include <vamp/planning/validate.hh>
#include <vamp/planning/rrtc_seed.hh>
#include <vamp/planning/rrtc_settings.hh>
#include <vamp/random/rng.hh>
#include <vamp/utils.hh>
#include <vamp/vector.hh>

namespace vamp::planning
{
    template <typename Robot, std::size_t rake, std::size_t resolution>
    struct RRTC
    {
        using Configuration = typename Robot::Configuration;
        static constexpr auto dimension = Robot::dimension;
        using RNG = typename vamp::rng::RNG<Robot>;

        inline static auto solve(
            const Configuration &start,
            const Configuration &goal,
            const collision::Environment<FloatVector<rake>> &environment,
            const RRTCSettings &settings,
            typename RNG::Ptr rng) noexcept -> PlanningResult<Robot>
        {
            return solve(start, std::vector<Configuration>{goal}, environment, settings, rng);
        }

        inline static auto solve(
            const Configuration &start,
            const std::vector<Configuration> &goals,
            const collision::Environment<FloatVector<rake>> &environment,
            const RRTCSettings &settings,
            typename RNG::Ptr rng) noexcept -> PlanningResult<Robot>
        {
            return solve_seeded(start, goals, environment, settings, rng,
                                std::nullopt, std::nullopt);
        }

        // Warm-start overload. `start_seed` / `goal_seed` are optional snapshots
        // of a previously-grown tree (e.g. pulled from pRRTC). When provided,
        // their nodes are inserted into the corresponding NN index before the
        // main loop starts and `free_index` is advanced past them.
        inline static auto solve_seeded(
            const Configuration &start,
            const std::vector<Configuration> &goals,
            const collision::Environment<FloatVector<rake>> &environment,
            const RRTCSettings &settings,
            typename RNG::Ptr rng,
            std::optional<RRTCSeed> start_seed,
            std::optional<RRTCSeed> goal_seed) noexcept -> PlanningResult<Robot>
        {
            PlanningResult<Robot> result;

            NN<dimension> start_tree;
            NN<dimension> goal_tree;

            constexpr const std::size_t start_index = 0;

            // Budget enough room for the pre-existing trees plus fresh growth.
            const std::size_t seed_total = (start_seed ? start_seed->count : 0)
                                         + (goal_seed ? goal_seed->count : 0);
            const std::size_t capacity = settings.max_samples + seed_total;

            auto buffer = std::unique_ptr<float, decltype(&free)>(
                vamp::utils::vector_alloc<float, FloatVectorAlignment, FloatVectorWidth>(
                    capacity * Configuration::num_scalars_rounded),
                &free);

            const auto buffer_index = [&buffer](std::size_t index) -> float *
            { return buffer.get() + index * Configuration::num_scalars_rounded; };

            std::vector<std::size_t> parents(capacity);
            std::vector<float> radii(capacity);

            auto start_time = std::chrono::steady_clock::now();

            for (const auto &goal : goals)
            {
                if (validate_motion<Robot, rake, resolution>(start, goal, environment))
                {
                    result.path.emplace_back(start);
                    result.path.emplace_back(goal);
                    result.nanoseconds = vamp::utils::get_elapsed_nanoseconds(start_time);
                    result.iterations = 0;
                    result.size.emplace_back(1);
                    result.size.emplace_back(1);

                    return result;
                }
            }

            // trees
            bool tree_a_is_start = not settings.start_tree_first;
            auto *tree_a = (settings.start_tree_first) ? &goal_tree : &start_tree;
            auto *tree_b = (settings.start_tree_first) ? &start_tree : &goal_tree;

            std::size_t iter = 0;
            std::size_t free_index = start_index + 1;

            // add start to tree
            start.to_array(buffer_index(start_index));
            start_tree.insert(NNNode<dimension>{start_index, {buffer_index(start_index)}});
            parents[start_index] = start_index;
            radii[start_index] = std::numeric_limits<float>::max();

            for (const auto &goal : goals)
            {
                goal.to_array(buffer_index(free_index));
                goal_tree.insert(NNNode<dimension>{free_index, {buffer_index(free_index)}});
                parents[free_index] = free_index;
                radii[free_index] = std::numeric_limits<float>::max();
                free_index++;
            }

            // Pack a seeded tree into our local buffer layout. Input nodes may
            // live at a different stride (pRRTC uses tight `dim` stride while
            // VAMP uses `num_scalars_rounded` for SIMD alignment); we re-pack
            // into VAMP's stride here. Parents are rewritten to reference the
            // new absolute indices. The seed's own root (parent[i] == i) is
            // respected — for the start tree we discard the seed root because
            // we already inserted `start`; the rest of its descendants are
            // re-parented to start_index.
            auto ingest_seed = [&](const RRTCSeed &seed, NN<dimension> &tree,
                                   std::size_t root_index, bool is_start_side)
            {
                if (seed.count == 0 || seed.buffer == nullptr) return;

                // Map seed-local indices to the new buffer indices.
                std::vector<std::size_t> remap(seed.count);
                const std::size_t stride = seed.stride_scalars > 0
                                               ? seed.stride_scalars
                                               : static_cast<std::size_t>(dimension);

                for (std::size_t i = 0; i < seed.count; ++i)
                {
                    const float *src = seed.buffer + i * stride;
                    const bool is_root = (seed.parents && seed.parents[i] == i);

                    // On the start side, the seed's root coincides with the
                    // planner's `start`; on the goal side, the seed may have
                    // multiple roots (one per goal) which we keep distinct.
                    if (is_start_side && is_root)
                    {
                        remap[i] = root_index;
                        continue;
                    }

                    if (free_index >= capacity) return;
                    const std::size_t dst = free_index++;

                    // Pack src (`dim` floats) into the padded stride.
                    float *dst_ptr = buffer_index(dst);
                    for (std::size_t j = 0; j < dimension; ++j) dst_ptr[j] = src[j];
                    for (std::size_t j = dimension;
                         j < Configuration::num_scalars_rounded; ++j)
                        dst_ptr[j] = 0.0f;

                    tree.insert(NNNode<dimension>{dst, {dst_ptr}});
                    remap[i] = dst;
                    radii[dst] = seed.radii ? seed.radii[i]
                                            : std::numeric_limits<float>::max();
                }

                // Wire parents.
                for (std::size_t i = 0; i < seed.count; ++i)
                {
                    if (seed.parents == nullptr) { parents[remap[i]] = remap[i]; continue; }
                    const std::size_t p = seed.parents[i];
                    if (p < seed.count) parents[remap[i]] = remap[p];
                    else parents[remap[i]] = remap[i];
                }
            };

            if (start_seed) ingest_seed(*start_seed, start_tree, start_index, true);
            if (goal_seed) ingest_seed(*goal_seed, goal_tree, start_index, false);

            while (iter++ < settings.max_iterations and free_index < capacity)
            {
                float asize = tree_a->size();
                float bsize = tree_b->size();
                float ratio = std::abs(asize - bsize) / asize;

                if ((not settings.balance) or ratio < settings.tree_ratio)
                {
                    std::swap(tree_a, tree_b);
                    tree_a_is_start = not tree_a_is_start;
                }

                auto temp = rng->next();
                typename Robot::ConfigurationBuffer temp_array;
                temp.to_array(temp_array.data());

                const auto nearest = tree_a->nearest(NNFloatArray<dimension>{temp_array.data()});
                if (not nearest)
                {
                    continue;
                }

                const auto &[nearest_node, nearest_distance] = *nearest;
                const auto nearest_radius = radii[nearest_node.index];

                if (settings.dynamic_domain and nearest_radius < nearest_distance)
                {
                    continue;
                }

                const auto nearest_configuration = nearest_node.as_vector();

                auto nearest_vector = temp - nearest_configuration;

                bool reach = nearest_distance < settings.range;
                auto extension_vector =
                    (reach) ? nearest_vector : nearest_vector * (settings.range / nearest_distance);

                if (validate_vector<Robot, rake, resolution>(
                        nearest_configuration,
                        extension_vector,
                        (reach) ? nearest_distance : settings.range,
                        environment))
                {
                    float *new_configuration_index = buffer_index(free_index);
                    auto new_configuration = nearest_configuration + extension_vector;
                    new_configuration.to_array(new_configuration_index);
                    tree_a->insert(NNNode<dimension>{free_index, {new_configuration_index}});

                    parents[free_index] = nearest_node.index;
                    radii[free_index] = std::numeric_limits<float>::max();

                    free_index++;

                    if (settings.dynamic_domain and nearest_radius != std::numeric_limits<float>::max())
                    {
                        radii[nearest_node.index] *= (1 + settings.alpha);
                    }

                    // Extend to goal tree
                    const auto other_nearest =
                        tree_b->nearest(NNFloatArray<dimension>{new_configuration_index});
                    if (not other_nearest)
                    {
                        continue;
                    }

                    const auto &[other_nearest_node, other_nearest_distance] = *other_nearest;
                    const auto other_nearest_configuration = other_nearest_node.as_vector();
                    auto other_nearest_vector = other_nearest_configuration - new_configuration;

                    const std::size_t n_extensions = std::ceil(other_nearest_distance / settings.range);
                    const float increment_length = other_nearest_distance / static_cast<float>(n_extensions);
                    auto increment = other_nearest_vector * (1.0F / static_cast<float>(n_extensions));

                    std::size_t i_extension = 0;
                    auto prior = new_configuration;
                    for (; i_extension < n_extensions and
                           validate_vector<Robot, rake, resolution>(
                               prior, increment, increment_length, environment) and
                           free_index < capacity;
                         ++i_extension)
                    {
                        auto next = prior + increment;
                        float *next_index = buffer_index(free_index);
                        next.to_array(next_index);
                        tree_a->insert(NNNode<dimension>{free_index, {next_index}});
                        parents[free_index] = free_index - 1;
                        radii[free_index] = std::numeric_limits<float>::max();

                        free_index++;

                        prior = next;
                    }

                    if (i_extension == n_extensions)  // connected
                    {
                        auto current = free_index - 1;
                        result.path.emplace_back(buffer_index(current));
                        while (parents[current] != current)
                        {
                            auto parent = parents[current];
                            result.path.emplace_back(buffer_index(parent));
                            result.cost += result.path[result.path.size() - 1].distance(
                                result.path[result.path.size() - 2]);
                            current = parent;
                        }

                        std::reverse(result.path.begin(), result.path.end());
                        current = other_nearest_node.index;

                        while (parents[current] != current)
                        {
                            auto parent = parents[current];
                            result.path.emplace_back(buffer_index(parent));
                            result.cost += result.path[result.path.size() - 1].distance(
                                result.path[result.path.size() - 2]);
                            current = parent;
                        }

                        if (not tree_a_is_start)
                        {
                            std::reverse(result.path.begin(), result.path.end());
                        }

                        break;
                    }
                }
                else if (settings.dynamic_domain)
                {
                    if (nearest_radius == std::numeric_limits<float>::max())
                    {
                        radii[nearest_node.index] = settings.radius;
                    }
                    else
                    {
                        radii[nearest_node.index] =
                            std::max(radii[nearest_node.index] * (1.F - settings.alpha), settings.min_radius);
                    }
                }
            }

            result.nanoseconds = vamp::utils::get_elapsed_nanoseconds(start_time);
            result.iterations = iter;
            result.size.emplace_back(start_tree.size());
            result.size.emplace_back(goal_tree.size());
            return result;
        }
    };
}  // namespace vamp::planning
