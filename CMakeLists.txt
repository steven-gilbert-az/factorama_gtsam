cmake_minimum_required(VERSION 3.16)
project(factorama_gtsam VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Emit a compile database so clangd resolves includes.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(FACTORAMA_USE_GTSAM_MINIMAL
    "Link against gtsam_minimal (the trimmed subset) instead of system GTSAM" ON)

set(FACTORAMA_CLASSIC_SOURCE_DIR "" CACHE PATH
    "Optional classic Factorama checkout for the three-way benchmark")

if(FACTORAMA_USE_GTSAM_MINIMAL)
    add_subdirectory(gtsam_minimal)
    # Alias so the bridge links with one name regardless of backend
    add_library(gtsam_backend ALIAS gtsam_minimal)
else()
    find_package(GTSAM REQUIRED)
    # Wrap the imported target in a local alias
    add_library(gtsam_backend INTERFACE)
    target_link_libraries(gtsam_backend INTERFACE gtsam)
endif()

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(Catch2 3 REQUIRED)

# === Minimal Factorama subset (variable/factor definitions only) ===
add_library(factorama_core
    src/factorama/pose_variable.cpp
    src/factorama/bearing_observation_factor.cpp
    src/factorama/generic_between_factor.cpp
    src/factorama/pose_between_factors.cpp
    src/factorama/random_utils.cpp
)
target_include_directories(factorama_core PUBLIC src)
target_link_libraries(factorama_core PUBLIC Eigen3::Eigen)

# === The Option-A bridge (the only new library code) ===
add_library(factorama_gtsam_bridge
    src/factorama_gtsam/gtsam_optimizer.cpp
)
target_include_directories(factorama_gtsam_bridge PUBLIC src)
target_link_libraries(factorama_gtsam_bridge PUBLIC factorama_core gtsam_backend)

# === Tests ===
enable_testing()
include(CTest)

# Golden-value tests: bridge-only, no native GTSAM types. Works with either backend.
add_executable(bridge_golden_test tests/bridge_golden_test.cpp)
target_include_directories(bridge_golden_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(bridge_golden_test PRIVATE factorama_gtsam_bridge Catch2::Catch2WithMain)
include(Catch)
catch_discover_tests(bridge_golden_test DISCOVERY_MODE PRE_TEST)

add_executable(slam_problem_test tests/slam_problem_test.cpp)
target_include_directories(slam_problem_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(slam_problem_test PRIVATE factorama_gtsam_bridge Catch2::Catch2WithMain)
catch_discover_tests(slam_problem_test DISCOVERY_MODE PRE_TEST)

if(NOT FACTORAMA_USE_GTSAM_MINIMAL)
    # Comparison tests: bridge vs hand-built native GTSAM. Needs full GTSAM.
    add_executable(bridge_test tests/bridge_test.cpp)
    target_include_directories(bridge_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(bridge_test PRIVATE factorama_gtsam_bridge gtsam Catch2::Catch2WithMain)
    catch_discover_tests(bridge_test DISCOVERY_MODE PRE_TEST)

    add_executable(slam_native_problem_test tests/slam_native_problem_test.cpp)
    target_include_directories(slam_native_problem_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(slam_native_problem_test PRIVATE gtsam Catch2::Catch2WithMain)
    catch_discover_tests(slam_native_problem_test DISCOVERY_MODE PRE_TEST)

    # === Benchmark ===
    if(FACTORAMA_CLASSIC_SOURCE_DIR)
        set(BUILD_TESTS OFF)
        set(BUILD_EXAMPLES OFF)
        set(BUILD_PYTHON_BINDINGS OFF)
        set(BUILD_DOCS OFF)
        add_subdirectory(${FACTORAMA_CLASSIC_SOURCE_DIR} ${CMAKE_CURRENT_BINARY_DIR}/factorama_vanilla EXCLUDE_FROM_ALL)

        add_executable(vanilla_benchmark benchmark/vanilla_benchmark.cpp)
        target_include_directories(vanilla_benchmark PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
        target_link_libraries(vanilla_benchmark PRIVATE factorama)

        add_executable(benchmark benchmark/benchmark_main.cpp)
        target_include_directories(benchmark PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
        target_link_libraries(benchmark PRIVATE factorama_gtsam_bridge gtsam)
        target_compile_definitions(benchmark PRIVATE VANILLA_BENCHMARK_PATH="$<TARGET_FILE:vanilla_benchmark>")
        add_dependencies(benchmark vanilla_benchmark)
    endif()

    add_executable(profile_bridge benchmark/profile_bridge.cpp)
    target_include_directories(profile_bridge PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(profile_bridge PRIVATE factorama_gtsam_bridge gtsam)
endif()
