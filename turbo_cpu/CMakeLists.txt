# @file turbo_cpu/CMakeLists.txt
# @brief ROS- and CUDA-free build of FAR-LIO's CPU map/registration modules, the turbo variants,
#        their unit tests and the bench_far_lio_turbo recorded-data benchmark.
cmake_minimum_required(VERSION 3.22)
project(far_lio_turbo_cpu LANGUAGES C CXX)

set(FAR_LIO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(ODOMETRY_CPP ${FAR_LIO_ROOT}/lib_cpp/odometry_cpp)
set(TAM_COMMON ${FAR_LIO_ROOT}/submodules/TAM__common/submodules)

include(${FAR_LIO_ROOT}/third_party/tum_turbo/tum_turbo_base/cmake/TumTurboDefaults.cmake)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
option(BUILD_TESTING "Build unit tests" ON)
if(BUILD_TESTING)
  enable_testing()
endif()

# ---- header-only third-party dependencies (fetched, no install step) ----
include(FetchContent)
set(TURBO_DEPS_INCLUDE ${CMAKE_BINARY_DIR}/_deps/include)
FetchContent_Declare(eigen
  URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
  SOURCE_DIR ${TURBO_DEPS_INCLUDE}/eigen3)
FetchContent_Declare(sophus
  URL https://github.com/strasdat/Sophus/archive/refs/tags/1.24.6.tar.gz
  SOURCE_DIR ${CMAKE_BINARY_DIR}/_deps/sophus)
FetchContent_Declare(robin_map
  URL https://github.com/Tessil/robin-map/archive/refs/tags/v1.4.0.tar.gz
  SOURCE_DIR ${CMAKE_BINARY_DIR}/_deps/robin_map)
foreach(dependency eigen sophus robin_map)
  FetchContent_GetProperties(${dependency})
  if(NOT ${dependency}_POPULATED)
    FetchContent_Populate(${dependency})
  endif()
endforeach()

find_package(TBB REQUIRED)
find_package(Threads REQUIRED)
find_package(GTest REQUIRED)

# Third-party headers are SYSTEM so their warnings never reach the Release zero-warning gate.
add_library(turbo_third_party INTERFACE)
target_include_directories(turbo_third_party SYSTEM INTERFACE
  ${TURBO_DEPS_INCLUDE}
  ${TURBO_DEPS_INCLUDE}/eigen3
  ${CMAKE_BINARY_DIR}/_deps/sophus
  ${CMAKE_BINARY_DIR}/_deps/robin_map/include)
target_compile_definitions(turbo_third_party INTERFACE SOPHUS_USE_BASIC_LOGGING=1)
target_link_libraries(turbo_third_party INTERFACE TBB::tbb Threads::Threads)

# ---- TAM common: parameter management (static) and time-series logger (header-only) ----
add_library(param_management_cpp STATIC
  ${TAM_COMMON}/parameter_management/param_management_cpp/src/init_backend.cpp
  ${TAM_COMMON}/parameter_management/param_management_cpp/src/initialization.cpp
  ${TAM_COMMON}/parameter_management/param_management_cpp/src/param_value_manager.cpp
  ${TAM_COMMON}/parameter_management/param_management_cpp/src/param_reference_manager.cpp
  ${TAM_COMMON}/parameter_management/param_management_cpp/src/param_manager_composer.cpp)
target_include_directories(param_management_cpp SYSTEM PUBLIC
  ${TAM_COMMON}/parameter_management/param_management_cpp/include
  ${TAM_COMMON}/time_series_logging/tsl_logger_cpp/include)
set_target_properties(param_management_cpp PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ---- FAR-LIO odometry_cpp header modules (unmodified CPU baseline + turbo variants) ----
add_library(odometry_cpp_headers INTERFACE)
target_include_directories(odometry_cpp_headers SYSTEM INTERFACE
  ${ODOMETRY_CPP}/base/odometry_types/include
  ${ODOMETRY_CPP}/base/odometry_base/include
  ${ODOMETRY_CPP}/base/odometry_utils/include
  ${ODOMETRY_CPP}/modules/robust_kernel/include
  ${ODOMETRY_CPP}/modules/voxel_tools/include)
target_include_directories(odometry_cpp_headers INTERFACE
  ${ODOMETRY_CPP}/modules/map_handler/include
  ${ODOMETRY_CPP}/modules/registration_handler/include)
target_link_libraries(odometry_cpp_headers INTERFACE turbo_third_party param_management_cpp)
target_compile_definitions(odometry_cpp_headers INTERFACE FAR_LIO_TURBO=1)

# ---- tum_turbo_base: ISA + Release flags reach only targets linking tum_turbo_base::simd ----
add_subdirectory(${FAR_LIO_ROOT}/third_party/tum_turbo/tum_turbo_base
  ${CMAKE_BINARY_DIR}/tum_turbo_base)

set(TURBO_WARNINGS -Wall -Wextra -Wpedantic -Wshadow)

function(far_lio_turbo_target target)
  target_link_libraries(${target} PRIVATE odometry_cpp_headers tum_turbo_base::simd)
  target_compile_options(${target} PRIVATE ${TURBO_WARNINGS})
endfunction()

# ---- benchmark ----
add_executable(bench_far_lio_turbo bench/bench_far_lio_turbo.cpp)
far_lio_turbo_target(bench_far_lio_turbo)
target_compile_definitions(bench_far_lio_turbo PRIVATE FAR_LIO_TURBO_DATA_DIR="${FAR_LIO_ROOT}/data/clouds")
tum_turbo_enable_release_lto(bench_far_lio_turbo)
target_link_options(bench_far_lio_turbo PRIVATE $<$<CONFIG:Release>:-flto=auto>)

# ---- unit tests (assertions enabled) ----
if(BUILD_TESTING)
  include(GoogleTest)
  foreach(test_name test_turbo_voxel_hash_map test_turbo_gicp)
    add_executable(${test_name} test/${test_name}.cpp)
    far_lio_turbo_target(${test_name})
    target_link_libraries(${test_name} PRIVATE GTest::gtest_main)
    target_compile_options(${test_name} PRIVATE -UNDEBUG)
    target_compile_definitions(${test_name} PRIVATE
      FAR_LIO_TURBO_DATA_DIR="${FAR_LIO_ROOT}/data/clouds")
    gtest_discover_tests(${test_name} DISCOVERY_TIMEOUT 60)
  endforeach()
  target_link_options(test_turbo_gicp PRIVATE
    -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=posix_memalign -Wl,--wrap=aligned_alloc -Wl,--wrap=free)
  add_library(turbo_pipeline_build_check OBJECT test/turbo_pipeline_build_check.cpp)
  far_lio_turbo_target(turbo_pipeline_build_check)
  target_include_directories(turbo_pipeline_build_check SYSTEM PRIVATE
    ${ODOMETRY_CPP}/odometry_pipeline/include
    ${ODOMETRY_CPP}/modules/covariance_handler/include
    ${ODOMETRY_CPP}/modules/diagnostic_handler/include
    ${ODOMETRY_CPP}/modules/distortion_handler/include
    ${ODOMETRY_CPP}/modules/model_handler/include
    ${ODOMETRY_CPP}/modules/preprocessing_handler/include
    ${ODOMETRY_CPP}/modules/threshold_handler/include
    ${ODOMETRY_CPP}/modules/velocity_handler/include)
endif()
