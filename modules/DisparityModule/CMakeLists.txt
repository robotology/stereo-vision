# Copyright: 2019 IIT
# Author: Malafronte Damiano
# CopyPolicy: Released under the terms of the GNU GPL v2.0.

project(DisparityModule)

set(USE_DISPARITYMODULE_GUI ON CACHE BOOL "Select ON to compile with the GUI code")

set(source DispModule.cpp StereoMatcher.cpp)
set(header DispModule.h StereoMatcher.h)

if(USE_DISPARITYMODULE_GUI)
    list(APPEND source cvgui.cpp)
    list(APPEND header cvgui.h)
endif()

add_executable(${PROJECT_NAME} ${source} ${header})
target_include_directories(${PROJECT_NAME} PRIVATE ../../lib/include)

if(NOT TARGET opencv_ximgproc)
    message(FATAL_ERROR "DisparityModule requires the OpenCV ximgproc module from opencv_contrib")
endif()

if(USE_DISPARITYMODULE_CUDA)
    if(NOT TARGET opencv_cudastereo)
        message(FATAL_ERROR "The CUDA backends require OpenCV cudastereo")
    endif()
    enable_language(CUDA)
    add_subdirectory(sgbm_cuda)
    target_compile_definitions(${PROJECT_NAME} PRIVATE USE_DISPARITY_CUDA)
    target_link_libraries(${PROJECT_NAME} SGBM_CUDA opencv_cudastereo)
endif()

if(USE_SIFT_GPU)
    include_directories(${SIFTGPU_INCLUDE_DIRS})
    target_compile_definitions(${PROJECT_NAME} PRIVATE USING_GPU)
endif()

if(USE_DISPARITYMODULE_GUI)
    target_compile_definitions(${PROJECT_NAME} PRIVATE USE_GUI)
endif()

target_link_libraries(${PROJECT_NAME} stereoVision iKin opencv_ximgproc ${OpenCV_LIBS} ${YARP_LIBRARIES} ${CMAKE_DL_LIBS})

if(USE_SIFT_GPU)
    target_link_libraries(${PROJECT_NAME} ${SIFTGPU_LIBRARIES})
endif()

install(TARGETS ${PROJECT_NAME} DESTINATION bin)
