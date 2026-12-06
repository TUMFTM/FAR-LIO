# @file TumTurboDefaults.cmake
# @brief Shared build defaults of the tum_turbo packages: build type, ISA level, Release flags, LTO, ROS components.

include_guard(GLOBAL)

# ---- build type ----
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# ---- cache options ----
set(TUM_TURBO_SIMD "AVX2" CACHE STRING "SIMD backend: AVX2 | SCALAR")
set_property(CACHE TUM_TURBO_SIMD PROPERTY STRINGS AVX2 SCALAR)
set(TUM_TURBO_MARCH "x86-64-v3" CACHE STRING "ISA level of the AVX2 backend: x86-64-v3 | native | x86-64-v4")
set_property(CACHE TUM_TURBO_MARCH PROPERTY STRINGS x86-64-v3 native x86-64-v4)
option(TUM_TURBO_RELEASE_LTO "Enable Release and RelWithDebInfo link-time optimization when supported" ON)

if(NOT TUM_TURBO_SIMD MATCHES "^(AVX2|SCALAR)$")
  message(FATAL_ERROR "Unknown TUM_TURBO_SIMD=${TUM_TURBO_SIMD}")
endif()
if(NOT TUM_TURBO_MARCH MATCHES "^(x86-64-v3|native|x86-64-v4)$")
  message(FATAL_ERROR "Unknown TUM_TURBO_MARCH=${TUM_TURBO_MARCH}")
endif()

# ---- flag sets ----
set(TUM_TURBO_ISA_OPTIONS -march=${TUM_TURBO_MARCH})
set(TUM_TURBO_OPTIMIZED_CONFIG "$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>")
# Targets with the TUM_TURBO_STRICT_FP property keep their own -ffp-contract=off.
set(TUM_TURBO_CONTRACT_CONDITION
  "$<AND:${TUM_TURBO_OPTIMIZED_CONFIG},$<NOT:$<BOOL:$<TARGET_PROPERTY:TUM_TURBO_STRICT_FP>>>>")
set(TUM_TURBO_RELEASE_OPTIONS
  $<${TUM_TURBO_OPTIMIZED_CONFIG}:-O3>
  $<${TUM_TURBO_OPTIMIZED_CONFIG}:-fno-math-errno>
  $<${TUM_TURBO_OPTIMIZED_CONFIG}:-fno-trapping-math>
  $<${TUM_TURBO_CONTRACT_CONDITION}:-ffp-contract=fast>
  $<$<CONFIG:RelWithDebInfo>:-fno-omit-frame-pointer>)

# ---- helpers ----
# Interface options of the tum_turbo_base::simd target: ISA level of the backend and the Release flags.
function(tum_turbo_configure_simd_interface target)
  if(TUM_TURBO_SIMD STREQUAL "AVX2")
    target_compile_options(${target} INTERFACE ${TUM_TURBO_ISA_OPTIONS})
  else()
    target_compile_definitions(${target} INTERFACE TUM_TURBO_SIMD_SCALAR=1)
  endif()
  target_compile_options(${target} INTERFACE ${TUM_TURBO_RELEASE_OPTIONS})
endfunction()

# Strict rounding for a target linking tum_turbo_base::simd (bitwise tests against scalar references).
function(tum_turbo_strict_fp target)
  set_property(TARGET ${target} PROPERTY TUM_TURBO_STRICT_FP ON)
  target_compile_options(${target} PRIVATE -ffp-contract=off)
endfunction()

function(tum_turbo_enable_release_lto target)
  if(NOT TUM_TURBO_RELEASE_LTO)
    return()
  endif()
  if(NOT DEFINED TUM_TURBO_IPO_SUPPORTED)
    include(CheckIPOSupported)
    check_ipo_supported(RESULT ipo_supported OUTPUT ipo_error LANGUAGES CXX)
    set(TUM_TURBO_IPO_SUPPORTED ${ipo_supported} CACHE INTERNAL "IPO support of the C++ compiler")
    if(NOT ipo_supported)
      message(STATUS "Release LTO unavailable: ${ipo_error}")
    endif()
  endif()
  if(TUM_TURBO_IPO_SUPPORTED)
    set_target_properties(${target} PROPERTIES
      INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE
      INTERPROCEDURAL_OPTIMIZATION_RELWITHDEBINFO TRUE)
  endif()
endfunction()

# Hidden visibility and LTO for an rclcpp_components library; class_loader registers via a static initializer.
function(tum_turbo_configure_ros_component target)
  set_target_properties(${target} PROPERTIES
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON)
  tum_turbo_enable_release_lto(${target})
endfunction()
