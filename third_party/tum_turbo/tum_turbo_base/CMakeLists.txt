cmake_minimum_required(VERSION 3.16)
project(tum_turbo_base LANGUAGES CXX)

include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/TumTurboDefaults.cmake)
find_package(ament_cmake QUIET)

add_library(tum_turbo_base INTERFACE)
add_library(tum_turbo_base::tum_turbo_base ALIAS tum_turbo_base)
target_compile_features(tum_turbo_base INTERFACE cxx_std_20)
target_include_directories(tum_turbo_base INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(tum_turbo_base INTERFACE -Wall -Wextra -Wpedantic)

# simd.hpp kernels: ISA and Release flags reach only targets linking tum_turbo_base::simd (PRIVATE), never ROS/PCL/Eigen.
add_library(tum_turbo_base_simd INTERFACE)
add_library(tum_turbo_base::simd ALIAS tum_turbo_base_simd)
set_target_properties(tum_turbo_base_simd PROPERTIES EXPORT_NAME simd)
target_link_libraries(tum_turbo_base_simd INTERFACE tum_turbo_base)
tum_turbo_configure_simd_interface(tum_turbo_base_simd)

install(DIRECTORY include/ DESTINATION include)
install(FILES cmake/TumTurboDefaults.cmake DESTINATION share/${PROJECT_NAME}/cmake)
install(TARGETS tum_turbo_base tum_turbo_base_simd EXPORT export_tum_turbo_base
  INCLUDES DESTINATION include)

# ---- tests ----
if(BUILD_TESTING)
  find_package(Threads REQUIRED)
  if(ament_cmake_FOUND)
    find_package(ament_cmake_gtest REQUIRED)
  else()
    find_package(GTest QUIET)
  endif()
  if(ament_cmake_FOUND OR GTest_FOUND)
    function(tum_turbo_base_add_test test_name source)
      if(ament_cmake_FOUND)
        ament_add_gtest(${test_name} ${source})
        target_link_libraries(${test_name} tum_turbo_base Threads::Threads)
      else()
        add_executable(${test_name} ${source})
        target_link_libraries(${test_name} PRIVATE tum_turbo_base Threads::Threads GTest::gtest_main)
        add_test(NAME ${test_name} COMMAND ${test_name})
      endif()
      target_compile_options(${test_name} PRIVATE -UNDEBUG -ffp-contract=off)
    endfunction()
    foreach(single_test worker_pool alloc)
      tum_turbo_base_add_test(test_${single_test} test/test_${single_test}.cpp)
    endforeach()
    tum_turbo_base_add_test(test_simd_math_avx2 test/test_simd_math.cpp)
    target_compile_options(test_simd_math_avx2 PRIVATE ${TUM_TURBO_ISA_OPTIONS})
    tum_turbo_base_add_test(test_simd_math_scalar test/test_simd_math.cpp)
    target_compile_definitions(test_simd_math_scalar PRIVATE TUM_TURBO_SIMD_SCALAR=1)
  endif()
endif()

if(ament_cmake_FOUND)
  ament_export_targets(export_tum_turbo_base HAS_LIBRARY_TARGET)
  ament_export_include_directories(include)
  ament_package(CONFIG_EXTRAS cmake/tum_turbo_base-extras.cmake)
else()
  include(CMakePackageConfigHelpers)
  install(EXPORT export_tum_turbo_base NAMESPACE tum_turbo_base:: FILE tum_turbo_baseTargets.cmake
    DESTINATION share/${PROJECT_NAME}/cmake)
  configure_package_config_file(cmake/tum_turbo_baseConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/tum_turbo_baseConfig.cmake
    INSTALL_DESTINATION share/${PROJECT_NAME}/cmake)
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/tum_turbo_baseConfig.cmake DESTINATION share/${PROJECT_NAME}/cmake)
endif()
