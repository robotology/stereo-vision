SET(execName sgmb_cuda)
CMAKE_MINIMUM_REQUIRED(VERSION 2.4)
PROJECT(${execName})

if(COMMAND cmake_policy)
        cmake_policy(SET CMP0003 OLD)
        cmake_policy(SET CMP0015 OLD)
endif(COMMAND cmake_policy)


find_package(OpenCV REQUIRED)
find_package(CUDA REQUIRED)

message(STATUS "CUDA:" ${CUDA_INCLUDE_DIRS})
message(STATUS "OpenCVInclude:" ${OpenCV_INCLUDE_DIRS})
message(STATUS "OpenCVInclude:" ${OPENCV_INCLUDE_DIRS})
message(STATUS "OpenCVLibraries:" ${OpenCV_LIBS})
message(STATUS "OpenCVLibs:" ${OpenCV_LIBS})
#message(STATUS "OpenCVLibDIR:" ${OpenCV_LIBRARY_DIRS})


IF(NOT WIN32)
    add_definitions(-Wno-format-extra-args)
    SET(SPECIAL_OS_LIBS "pthread" "X11")
ENDIF()

include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${CUDA_INCLUDE_DIRS})
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

#link_directories(${OpenCV_LIBRARY_DIRS})
link_directories(${CUDA_LIBRARY_DIRS})

FILE(GLOB SRC_FILES *.cpp)
FILE(GLOB CUDA_FILES *.cu)
FILE(GLOB HDR_FILES *.h*)

include("${CMAKE_CURRENT_LIST_DIR}/../../../cmake/StereoVisionCUDA.cmake")
stereo_vision_configure_cuda()

add_definitions(-std=c++11 -g)

cuda_add_library(SGBM_CUDA STATIC ${CUDA_FILES} ${HDR_FILES} ${SRC_FILES})
