#pragma once

// Seed payload for warm-starting VAMP's RRTC with an externally-grown tree
// (typically from pRRTC). The seeded solve overload in rrtc.hh inserts these
// nodes into its NN index and resumes growth instead of starting from scratch.
//
// Layout requirement: `buffer` is a packed float array of `count` configs,
// each at stride `stride_scalars` (== VAMP's Configuration::num_scalars_rounded).
// Parents are absolute indices into this same buffer; the root points to
// itself. Radii feed directly into the dynamic-domain logic.

#include <cstddef>

namespace vamp::planning
{
    struct RRTCSeed
    {
        const float *buffer = nullptr;
        const std::size_t *parents = nullptr;
        const float *radii = nullptr;
        std::size_t count = 0;
        std::size_t stride_scalars = 0; // number of floats per config in buffer
        bool is_start_tree = true;      // which side this tree represents
    };
}  // namespace vamp::planning
