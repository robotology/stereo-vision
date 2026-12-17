# Copyright: (C) 2013 iCub Facility - Istituto Italiano di Tecnologia
# Authors: Sean Fanello
# CopyPolicy: Released under the terms of the GNU GPL v2.0.

cmake_minimum_required(VERSION 3.5)

if(COMMAND cmake_policy)
    cmake_policy(SET CMP0003 NEW)
endif(COMMAND cmake_policy)

project(stereo-vision)

find_package(ICUBcontrib REQUIRED)
find_package(YARP 3.12.3 COMPONENTS os sig dev math cv idl_tools REQUIRED)
find_package(ICUB 2.12.0 REQUIRED)

list(APPEND CMAKE_MODULE_PATH ${ICUB_MODULE_PATH}
                              ${ICUBCONTRIB_MODULE_PATH}
                              ${CMAKE_CURRENT_SOURCE_DIR}/cmake)

#set(USE_SIFT_GPU FALSE CACHE BOOL "Select false to run without GPU, or true for GPU acceleration")
#if(USE_SIFT_GPU)
#    find_package(SIFTGPU REQUIRED)
#endif()

include(ICUBcontribHelpers)
include(ICUBcontribOptions)
icubcontrib_set_default_prefix()

## locate OpenCV libraries
find_package(OpenCV REQUIRED)

# Public ELAS headers expose SIMD types even when using a prebuilt library.
string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" stereo_vision_processor)
if(stereo_vision_processor MATCHES "^(aarch64|arm64)$")
    find_path(SSE2NEON_INCLUDE_DIR NAMES sse2neon.h PATH_SUFFIXES sse2neon)
    if(NOT SSE2NEON_INCLUDE_DIR)
        message(FATAL_ERROR
            "ARM64 builds require sse2neon.h. Install sse2neon or configure "
            "with -DSSE2NEON_INCLUDE_DIR=/path/to/sse2neon.")
    endif()
    include_directories(${SSE2NEON_INCLUDE_DIR})
endif()

set(COMPILE_LIB FALSE CACHE BOOL "Select false not to compile library")

## add libraries
if(COMPILE_LIB)
    add_subdirectory(lib)
endif()

## then modules
add_subdirectory(modules)

## then apps
add_subdirectory(app)

#icubcontrib_finalize_export(stereoVision)
icubcontrib_add_uninstall_target()
