# CMake toolchain file for the micro-ROS static library (Cortex-M7, hard float).
# Derived from upstream micro_ros_stm32cubemx_utils (jazzy a5b2127)
# microros_static_library/library_generation/toolchain.cmake, changed to:
#   - take every flag from microros/flags.mk through the environment, set by
#     the job script (UROS_ABI_FLAGS, UROS_LIB_OPT, UROS_LIB_DEFS, UROS_PREFIX_MAP)
#   - set the Release flags explicitly (see below), because the CMake default for Release
#     (-O3 -DNDEBUG) comes AFTER the CMAKE_C_FLAGS and would override the optimisation level
#   - keep upstream's two library-only defines (see below)
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_CROSSCOMPILING 1)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_C_COMPILER $ENV{TOOLCHAIN_PREFIX}gcc)
set(CMAKE_CXX_COMPILER $ENV{TOOLCHAIN_PREFIX}g++)
set(CMAKE_AR $ENV{TOOLCHAIN_PREFIX}ar)
set(CMAKE_RANLIB $ENV{TOOLCHAIN_PREFIX}ranlib)

set(CMAKE_C_COMPILER_WORKS 1 CACHE INTERNAL "")
set(CMAKE_CXX_COMPILER_WORKS 1 CACHE INTERNAL "")

if("$ENV{UROS_ABI_FLAGS}" STREQUAL "")
  message(FATAL_ERROR "UROS_ABI_FLAGS is empty: the job must export the values of microros/flags.mk")
endif()

# Keep GNU attributes intact and use the selected FreeRTOS/ROS-local clocks.
set(UROS_COMMON "$ENV{UROS_ABI_FLAGS} $ENV{UROS_PREFIX_MAP} $ENV{UROS_EXTRA_INCLUDE}")
set(CMAKE_C_FLAGS_INIT "-std=c11 ${UROS_COMMON}" CACHE STRING "" FORCE)
set(CMAKE_CXX_FLAGS_INIT "-std=c++14 -fno-rtti -fno-exceptions ${UROS_COMMON}" CACHE STRING "" FORCE)

# Explicit Release flags: the optimisation level of the library lives here.
# CMake's GNU module appends " -O3 -DNDEBUG" to CMAKE_<LANG>_FLAGS_RELEASE_INIT, so setting only
# the _INIT variable leaves -O3 as the LAST (effective) level (observed in the first Jazzy build).
# The cache variable itself is set instead; CMake does not overwrite an existing cache entry.
set(CMAKE_C_FLAGS_RELEASE "$ENV{UROS_LIB_OPT} $ENV{UROS_LIB_DEFS}" CACHE STRING "" FORCE)
set(CMAKE_CXX_FLAGS_RELEASE "$ENV{UROS_LIB_OPT} $ENV{UROS_LIB_DEFS}" CACHE STRING "" FORCE)

set(__BIG_ENDIAN__ 0)
