cmake_minimum_required(VERSION 3.16...3.22)

option(VAMP_LTO "Use LTO." ON)
option(VAMP_FORCE_COLORED_OUTPUT "Always produce ANSI-colored output." ON)
option(VAMP_FORCE_CLANG "Force the use of Clang." OFF)

option(VAMP_BUILD_PYTHON_BINDINGS "Build VAMP Python bindings" ON)
option(VAMP_INSTALL_CPP_LIBRARY "Install VAMP C++ library (disable for Python wheel builds)" ON)

option(VAMP_BUILD_CPP_DEMO "Build VAMP C++ Demo Scripts" ON)
option(VAMP_BUILD_OMPL_DEMO "Build VAMP C++ OMPL Integration Demo Scripts" ON)
option(VAMP_OMPL_PATH "Search Path for OMPL Installation - Only Needed for Demo Script" "")
add_compile_options(-w)

if(VAMP_FORCE_CLANG)
    find_program(CLANG "clang")
    find_program(CLANGPP "clang++")

    set(CMAKE_C_COMPILER ${CLANG} CACHE STRING "C compiler" FORCE)
    set(CMAKE_CXX_COMPILER ${CLANGPP} CACHE STRING "C++ compiler" FORCE)
endif()

if(VAMP_FORCE_COLORED_OUTPUT)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        add_compile_options(-fdiagnostics-color=always)
    elseif(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
        add_compile_options(-fcolor-diagnostics)
    endif()
endif()

project(
    vamp
    VERSION 0.2
    LANGUAGES C CXX
)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_BUILD_WITH_INSTALL_RPATH ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(macros)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(CompilerSettings)
include(FetchInitCPM)
include(Dependencies)

# Create VAMP C++ library
add_library(vamp_cpp INTERFACE)

# Set required C++ standard for the library
target_compile_features(vamp_cpp INTERFACE cxx_std_17)

target_include_directories(vamp_cpp
    INTERFACE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/impl>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/vamp>
)

target_link_libraries_system(vamp_cpp
    INTERFACE
    Eigen3::Eigen
    nigh
    pdqsort
)

# Link SIMDxorshift if available
if(TARGET simdxorshift)
    target_link_libraries(vamp_cpp INTERFACE simdxorshift)
endif()

# Set library properties
set_target_properties(vamp_cpp PROPERTIES
    VERSION ${PROJECT_VERSION}
    SOVERSION ${PROJECT_VERSION_MAJOR}
)

# Create alias target for modern CMake usage
add_library(vamp::vamp ALIAS vamp_cpp)

# Build Python bindings
include(Python)

# Install C++ library components (conditional for Python wheel builds)
if(VAMP_INSTALL_CPP_LIBRARY)
    # Install C++ library headers and SIMD library (if available)
    set(VAMP_INSTALL_TARGETS vamp_cpp)
    if(TARGET simdxorshift)
        list(APPEND VAMP_INSTALL_TARGETS simdxorshift)
    endif()

    install(TARGETS ${VAMP_INSTALL_TARGETS}
      EXPORT vamp_cppTargets
      LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
      ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
      RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  )

    # Install headers
    install(DIRECTORY src/impl/vamp/
      DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/vamp
      FILES_MATCHING PATTERN "*.hh"
  )

    # Generate package configuration files
    configure_package_config_file(
      "${CMAKE_CURRENT_SOURCE_DIR}/cmake/vampConfig.cmake.in"
      "${CMAKE_CURRENT_BINARY_DIR}/vampConfig.cmake"
      INSTALL_DESTINATION ${CMAKE_INSTALL_DATAROOTDIR}/cmake/vamp
  )

    write_basic_package_version_file(
      "${CMAKE_CURRENT_BINARY_DIR}/vampConfigVersion.cmake"
      VERSION ${PROJECT_VERSION}
      COMPATIBILITY SameMajorVersion
  )

    # Install package configuration files
    install(FILES
      "${CMAKE_CURRENT_BINARY_DIR}/vampConfig.cmake"
      "${CMAKE_CURRENT_BINARY_DIR}/vampConfigVersion.cmake"
      DESTINATION ${CMAKE_INSTALL_DATAROOTDIR}/cmake/vamp
  )

    # Export targets
    install(EXPORT vamp_cppTargets
      FILE vamp_cppTargets.cmake
      NAMESPACE vamp::
      DESTINATION ${CMAKE_INSTALL_DATAROOTDIR}/cmake/vamp
  )
endif()

# C++ demos
if(VAMP_BUILD_CPP_DEMO)
  # add_executable(vamp_rrtc_example scripts/cpp/rrtc_example.cc)
  # target_link_libraries(vamp_rrtc_example PRIVATE vamp_cpp)

  add_executable(task_space_constraints_examples scripts/cpp/task_space_constraints_examples.cc)
  target_link_libraries(task_space_constraints_examples PRIVATE vamp_cpp nlohmann_json::nlohmann_json)
find_package(nlohmann_json REQUIRED)

  add_executable(vamp_crrtc_example scripts/cpp/vamp_crrtc_example.cc)
  target_link_libraries(vamp_crrtc_example PRIVATE vamp_cpp nlohmann_json::nlohmann_json)

  add_executable(vamp_crrtc_spheres scripts/cpp/vamp_crrtc_spheres.cc)
  target_link_libraries(vamp_crrtc_spheres PRIVATE vamp_cpp)

add_executable(debug_simplify scripts/cpp/debug_simplify.cc)
target_link_libraries(debug_simplify PRIVATE vamp_cpp)


  add_executable(problem_generator scripts/cpp/problem_generator.cc)
  target_link_libraries(problem_generator PRIVATE vamp_cpp)

  add_executable(problem_generator_parallel scripts/cpp/problem_generator_parallel.cc)
  target_link_libraries(problem_generator_parallel PRIVATE vamp_cpp)

  add_executable(problem_generator_maze scripts/cpp/problem_generator_maze.cc)
  target_link_libraries(problem_generator_maze PRIVATE vamp_cpp)

  add_executable(benchmark_maze_vamp scripts/cpp/benchmarks/benchmark_maze_vamp.cc)
  target_link_libraries(benchmark_maze_vamp PRIVATE vamp_cpp)

  add_executable(benchmark_line_plane_problems scripts/cpp/benchmarks/benchmark_line_plane_problems.cc)
  target_link_libraries(benchmark_line_plane_problems PRIVATE vamp_cpp)


  add_executable(benchmark_maze_marker_vamp scripts/cpp/benchmarks/benchmark_maze_marker_vamp.cc)
  target_link_libraries(benchmark_maze_marker_vamp PRIVATE vamp_cpp nlohmann_json::nlohmann_json)



  # add_executable(vamp_crrtc_transport_mug scripts/cpp/vamp_crrtc_transport_mug.cc)
# target_link_libraries(vamp_crrtc_transport_mug PRIVATE vamp_cpp)

  # add_executable(vamp_bimanual_constraint scripts/cpp/bimanual_constraint.cc)
  # target_link_libraries(vamp_bimanual_constraint PRIVATE vamp_cpp)

  add_executable(com_constraint scripts/cpp/com_constraint.cc)
  target_link_libraries(com_constraint PRIVATE vamp_cpp)

  add_executable(vamp_bimanual_planner_example scripts/cpp/vamp_bimanual_example.cc)
  target_link_libraries(vamp_bimanual_planner_example PRIVATE vamp_cpp)

add_executable(vamp_bimanual_example_iiwa scripts/cpp/vamp_bimanual_example_iiwa.cc)
target_link_libraries(vamp_bimanual_example_iiwa PRIVATE vamp_cpp)

  add_executable(vamp_com_constraint_example scripts/cpp/vamp_com_constraint_example.cc)
  target_link_libraries(vamp_com_constraint_example PRIVATE vamp_cpp)

  # Disable strict warnings for demos to maintain compatibility
  if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    # target_compile_options(vamp_rrtc_example PRIVATE -Wno-c++11-narrowing -Wno-sign-compare)
    target_compile_options(task_space_constraints_examples PRIVATE -Wno-c++11-narrowing -Wno-sign-compare)
    # target_compile_options(vamp_crrtc_example PRIVATE -Wno-c++11-narrowing -Wno-sign-compare)
    # target_compile_options(vamp_crrtc_spheres PRIVATE -Wno-c++11-narrowing -Wno-sign-compare)
    target_compile_options(com_constraint PRIVATE -Wno-c++11-narrowing -Wno-sign-compare -fno-finite-math-only)
    # target_compile_options(vamp_bimanual_constraint PRIVATE -Wno-c++11-narrowing -Wno-sign-compare)
    target_compile_options(vamp_bimanual_planner_example PRIVATE -Wno-c++11-narrowing -Wno-sign-compare)
  target_compile_options(vamp_bimanual_example_iiwa PRIVATE -Wno-c++11-narrowing -Wno-sign-compare)
    target_compile_options(vamp_com_constraint_example PRIVATE -Wno-c++11-narrowing -Wno-sign-compare -fno-finite-math-only)
    target_compile_options(vamp_crrtc_transport_mug PRIVATE -Wno-c++11-narrowing -Wno-sign-compare)
  endif()
endif()

# OMPL integration demo
if(VAMP_BUILD_OMPL_DEMO)
  find_package(ompl QUIET PATHS ${VAMP_OMPL_PATH})

  if(ompl_FOUND)
    add_executable(vamp_ompl_integration scripts/cpp/ompl_integration.cc)
    target_link_libraries(vamp_ompl_integration PRIVATE ompl::ompl vamp_cpp)

  add_executable(vamp_constrained_ompl_integration scripts/cpp/constrained_ompl_integration.cc)
  target_link_libraries(vamp_constrained_ompl_integration PRIVATE ompl::ompl vamp_cpp)
  add_executable(constrained_ompl_statespace_integration scripts/cpp/constrained_ompl_statespace_integration.cc)
  target_link_libraries(constrained_ompl_statespace_integration PRIVATE ompl::ompl vamp_cpp)
  add_executable(ompl_regular_integration scripts/cpp/ompl_regular_integration.cc)
  target_link_libraries(ompl_regular_integration PRIVATE ompl::ompl vamp_cpp)

  add_executable(benchmark_maze_ompl scripts/cpp/benchmarks/benchmark_maze_ompl.cc)
  target_link_libraries(benchmark_maze_ompl PRIVATE ompl::ompl vamp_cpp)

  find_package(pinocchio REQUIRED)
  find_package(Eigen3 REQUIRED)
  add_executable(ompl_integration_pinocchio scripts/cpp/ompl_integration_pinocchio.cc)
  target_link_libraries(ompl_integration_pinocchio PRIVATE ompl::ompl vamp_cpp pinocchio::pinocchio Eigen3::Eigen)

  add_executable(ompl_integration_pinocchio_bimanual scripts/cpp/ompl_integration_pinocchio_bimanual.cc)
  target_link_libraries(ompl_integration_pinocchio_bimanual PRIVATE ompl::ompl vamp_cpp pinocchio::pinocchio Eigen3::Eigen)



  add_executable(benchmark_line_plane_problems_ompl_pinocchio scripts/cpp/benchmarks/benchmark_line_plane_problems_ompl_pinocchio.cc)
  target_link_libraries(benchmark_line_plane_problems_ompl_pinocchio PRIVATE ompl::ompl vamp_cpp pinocchio::pinocchio Eigen3::Eigen)

  add_executable(benchmark_maze_ompl_pinocchio scripts/cpp/benchmarks/benchmark_maze_ompl_pinocchio.cc)
  target_link_libraries(benchmark_maze_ompl_pinocchio PRIVATE ompl::ompl vamp_cpp pinocchio::pinocchio Eigen3::Eigen)

  add_executable(benchmark_maze_marker_ompl_pinocchio scripts/cpp/benchmarks/benchmark_maze_marker_ompl_pinocchio.cc)
  target_link_libraries(benchmark_maze_marker_ompl_pinocchio PRIVATE vamp_cpp nlohmann_json::nlohmann_json ompl::ompl pinocchio::pinocchio Eigen3::Eigen)

  add_executable(benchmark_maze_marker_ompl_pinocchio_prm scripts/cpp/benchmarks/benchmark_maze_marker_ompl_pinocchio_prm.cc)
  target_link_libraries(benchmark_maze_marker_ompl_pinocchio_prm PRIVATE vamp_cpp nlohmann_json::nlohmann_json ompl::ompl pinocchio::pinocchio Eigen3::Eigen)

  # Disable strict warnings for demos to maintain compatibility
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
      target_compile_options(vamp_ompl_integration PRIVATE -Wno-c++11-narrowing -Wno-sign-compare)
    endif()
  else()
    message(WARNING "OMPL not found! Cannot build OMPL demo.")
  endif()
endif()

# Print build configuration
message(STATUS "VAMP build configuration:")
message(STATUS "  - C++ library: ON")
message(STATUS "  - Install C++ library: ${VAMP_INSTALL_CPP_LIBRARY}")
message(STATUS "  - Python bindings: ${VAMP_BUILD_PYTHON_BINDINGS}")
message(STATUS "  - C++ demos: ${VAMP_BUILD_CPP_DEMO}")
message(STATUS "  - OMPL demos: ${VAMP_BUILD_OMPL_DEMO}")
