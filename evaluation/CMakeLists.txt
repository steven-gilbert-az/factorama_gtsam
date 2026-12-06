cmake_minimum_required(VERSION 3.16)
project(factorama_evaluation LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(GTSAM REQUIRED)
find_package(Catch2 3 REQUIRED)
get_filename_component(evaluation_root .. ABSOLUTE BASE_DIR ${CMAKE_CURRENT_SOURCE_DIR})

set(FACTORAMA_CLASSIC_SOURCE_DIR "" CACHE PATH "External classic Factorama checkout")
set(FACTORAMA_CLASSIC_BUILD_DIR "${FACTORAMA_CLASSIC_SOURCE_DIR}/build" CACHE PATH
    "Classic Factorama build containing libfactorama.a")
set(FACTORAMA_BUNDLED_BUILD_DIR "${evaluation_root}/build" CACHE PATH
    "Bridge build using the bundled GTSAM subset")
set(FACTORAMA_FULL_BUILD_DIR "${evaluation_root}/build-full" CACHE PATH
    "Bridge build using externally installed full GTSAM")

if(NOT EXISTS "${FACTORAMA_CLASSIC_SOURCE_DIR}/src/factorama/sparse_optimizer.hpp")
    message(FATAL_ERROR "Set FACTORAMA_CLASSIC_SOURCE_DIR to an external classic Factorama checkout")
endif()

foreach(backend classic full minimal native)
    add_executable(${backend}_audit audit_benchmark.cpp)
    target_compile_definitions(${backend}_audit PRIVATE AUDIT_${backend})
    target_include_directories(${backend}_audit PRIVATE ${evaluation_root})
    target_link_libraries(${backend}_audit PRIVATE Eigen3::Eigen)
    if(backend STREQUAL classic)
        target_include_directories(${backend}_audit PRIVATE ${FACTORAMA_CLASSIC_SOURCE_DIR}/src)
        target_link_libraries(${backend}_audit PRIVATE ${FACTORAMA_CLASSIC_BUILD_DIR}/libfactorama.a)
    else()
        target_include_directories(${backend}_audit PRIVATE ${evaluation_root}/src)
        if(backend STREQUAL minimal)
            target_include_directories(${backend}_audit PRIVATE ${evaluation_root}/gtsam_minimal)
            target_link_libraries(${backend}_audit PRIVATE
                ${FACTORAMA_BUNDLED_BUILD_DIR}/libfactorama_gtsam_bridge.a
                ${FACTORAMA_BUNDLED_BUILD_DIR}/libfactorama_core.a
                ${FACTORAMA_BUNDLED_BUILD_DIR}/gtsam_minimal/libgtsam_minimal.a)
        else()
            target_link_libraries(${backend}_audit PRIVATE
                ${FACTORAMA_FULL_BUILD_DIR}/libfactorama_gtsam_bridge.a
                ${FACTORAMA_FULL_BUILD_DIR}/libfactorama_core.a gtsam)
        endif()
    endif()
endforeach()

add_executable(audit_checks tests/audit_checks.cpp)
target_include_directories(audit_checks PRIVATE ${evaluation_root}/src)
target_link_libraries(audit_checks PRIVATE
    ${FACTORAMA_FULL_BUILD_DIR}/libfactorama_gtsam_bridge.a
    ${FACTORAMA_FULL_BUILD_DIR}/libfactorama_core.a gtsam Catch2::Catch2WithMain)
