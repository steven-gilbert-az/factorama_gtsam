cmake_minimum_required(VERSION 3.16)
project(gtsam_minimal VERSION 0.1.0 LANGUAGES C CXX)

# A trimmed subset of GTSAM 4.3 containing only what the Factorama bridge needs:
# the GaussNewton / LevenbergMarquardt / Dogleg nonlinear optimizers, the factor
# graph and Values containers they operate on, and the sparse elimination
# machinery underneath. No Boost, no TBB, no METIS.
#
# The file set is derived by tools/collect_headers.py and tools/prune_includes.py
# rather than maintained by hand, so the sources are globbed. Re-run those tools
# after changing what the bridge uses.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Eigen is deliberately NOT bundled: Factorama already requires 3.4, and two
# copies of Eigen in one program is a well-known source of hard-to-debug crashes.
find_package(Eigen3 3.4 REQUIRED NO_MODULE)

file(GLOB_RECURSE GTSAM_MINIMAL_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/gtsam/*.cpp"
)

# COLAMD picks the variable elimination order. It is not optional: the default
# ordering for GaussianFactorGraph is Ordering::Colamd, which is the path
# LevenbergMarquardtOptimizer takes. Plain C, no dependencies of its own.
file(GLOB CCOLAMD_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/gtsam/3rdparty/CCOLAMD/Source/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/gtsam/3rdparty/SuiteSparse_config/*.c"
)

add_library(gtsam_minimal STATIC ${GTSAM_MINIMAL_SOURCES} ${CCOLAMD_SOURCES})

# CCOLAMD's public symbols are renamed to gtsam_ccolamd* by CCOLAMDSymbols.h so
# they cannot clash with a system SuiteSparse. Ordering.cpp calls the renamed
# symbols, so the C sources must be compiled with the same header force-included
# or they define the unprefixed names and the link fails.
set_source_files_properties(${CCOLAMD_SOURCES} PROPERTIES
    COMPILE_OPTIONS
    "-include;${CMAKE_CURRENT_SOURCE_DIR}/gtsam/inference/internal/CCOLAMDSymbols.h"
)

target_include_directories(gtsam_minimal PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)
target_include_directories(gtsam_minimal PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/gtsam/3rdparty/CCOLAMD/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/gtsam/3rdparty/SuiteSparse_config
)

target_link_libraries(gtsam_minimal PUBLIC Eigen3::Eigen)

# Upstream GTSAM compiles with these warnings off; the subset is vendored code,
# so keep them quiet rather than editing files we want to stay comparable.
target_compile_options(gtsam_minimal PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-Wno-deprecated-declarations>
)
