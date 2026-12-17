# Copyright: (C) 2011 RobotCub Consortium
# Author: Sean Ryan Fanello, Giulia Pasquale
# CopyPolicy: Released under the terms of the GNU GPL v2.0.

project(stereoVision)

############## LIBELAS ##############

string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" target_processor)
set(stereoVision_external_includes ${ICUB_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
if(target_processor MATCHES "^(aarch64|arm64)$")
    find_path(SSE2NEON_INCLUDE_DIR NAMES sse2neon.h PATH_SUFFIXES sse2neon)
    if(NOT SSE2NEON_INCLUDE_DIR)
        message(FATAL_ERROR "LibELAS on AArch64 requires SSE2NEON. Set SSE2NEON_INCLUDE_DIR to the directory containing sse2neon.h.")
    endif()
    list(APPEND stereoVision_external_includes ${SSE2NEON_INCLUDE_DIR})
endif()

if(UNIX)
    find_package(OpenMP)
endif()

if(OPENMP_FOUND)
  message(STATUS "OpenMP FOUND")

  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")

  set(folder_source_elas src/elas/elas_omp.cpp
                         src/elas/descriptor.cpp
                         src/elas/filter.cpp
                         src/elas/matrix.cpp
                         src/elas/triangle.cpp)
else()
  message(STATUS "OpenMP NOT FOUND")
  set(folder_source_elas src/elas/elas.cpp
                         src/elas/descriptor.cpp
                         src/elas/filter.cpp
                         src/elas/matrix.cpp
                         src/elas/triangle.cpp)
endif()

####################################

set(folder_source src/camera.cpp
                  src/stereoCamera.cpp
                  src/disparityThread.cpp
                  src/elasWrapper.cpp)

set(folder_header include/iCub/stereoVision/camera.h
                  include/iCub/stereoVision/stereoCamera.h
                  include/iCub/stereoVision/disparityThread.h
                  include/iCub/stereoVision/elasWrapper.h
                  include/iCub/stereoVision/elas/elas.h
                  include/iCub/stereoVision/elas/descriptor.h
                  include/iCub/stereoVision/elas/image.h
                  include/iCub/stereoVision/elas/filter.h
                  include/iCub/stereoVision/elas/timer.h
                  include/iCub/stereoVision/elas/matrix.h
                  include/iCub/stereoVision/elas/triangle.h)

if(USE_SIFT_GPU)
    list(APPEND folder_source src/utils.cpp)
    list(APPEND folder_header include/iCub/stereoVision/utils.h)
endif()

include_directories(${PROJECT_SOURCE_DIR}/include)
include_directories(${PROJECT_SOURCE_DIR}/include/iCub/stereoVision/elas)

source_group("Source Files" FILES ${folder_source})
source_group("ELAS Source Files" FILES ${folder_source_elas})
source_group("Header Files" FILES ${folder_header})

if(USE_SIFT_GPU)
    include_directories(${SIFTGPU_INCLUDE_DIRS})
endif()

add_library(${PROJECT_NAME} ${folder_source} ${folder_source_elas} ${folder_header})

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

if(target_processor MATCHES "^(x86_64|amd64|x86|i[3-6]86)$" AND NOT MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE -msse3)
elseif(target_processor MATCHES "^(aarch64|arm64)$")
    target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${SSE2NEON_INCLUDE_DIR})
endif()

if(USE_SIFT_GPU)
    target_compile_definitions(${PROJECT_NAME} PRIVATE USING_GPU)
endif()

target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBS} iKin ${YARP_LIBRARIES})

if(USE_SIFT_GPU)
    target_link_libraries(${PROJECT_NAME} ${SIFTGPU_LIBRARIES})
endif()

if(OPENMP_FOUND)
   target_link_libraries(${PROJECT_NAME} ${OpenMP_C_FLAGS} ${OpenMP_CXX_FLAGS})
endif()

if(USE_SIFT_GPU)
   icubcontrib_export_library(${PROJECT_NAME} INTERNAL_INCLUDE_DIRS ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/include/iCub/stereoVision/elas
                                              EXTERNAL_INCLUDE_DIRS ${stereoVision_external_includes} ${SIFTGPU_INCLUDE_DIRS}
                                              DESTINATION include/iCub/${PROJECT_NAME}
                                              FILES_WITH_PATH ${folder_header}
                                              PATH_TO_EXCLUDE include/iCub/stereoVision)
else()
   icubcontrib_export_library(${PROJECT_NAME} INTERNAL_INCLUDE_DIRS ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/include/iCub/stereoVision/elas
                                              EXTERNAL_INCLUDE_DIRS ${stereoVision_external_includes}
                                              DESTINATION include/iCub/${PROJECT_NAME}
                                              FILES_WITH_PATH ${folder_header}
                                              PATH_TO_EXCLUDE include/iCub/stereoVision)
endif()
