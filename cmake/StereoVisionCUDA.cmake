# Configure the existing FindCUDA build without requiring newer CMake/CUDA APIs.
function(stereo_vision_configure_cuda)
    string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" stereo_cuda_processor)
    set(default_cuda_arch "61")
    if(stereo_cuda_processor MATCHES "^(aarch64|arm64)$")
        set(default_cuda_arch "87")
    endif()
    set(STEREO_CUDA_ARCH "${default_cuda_arch}" CACHE STRING
        "CUDA compute capability without the dot (61 for Pascal, 87 for Orin)")
    if(NOT STEREO_CUDA_ARCH MATCHES "^[0-9]+$")
        message(FATAL_ERROR "STEREO_CUDA_ARCH must be a number such as 61 or 87")
    endif()

    # Preserve the old GCC 7 choice for legacy x86 CUDA toolkits. New toolkits
    # and ARM64 use FindCUDA's CUDA_HOST_COMPILER unless explicitly overridden.
    set(default_cuda_host_compiler "")
    if(UNIX AND stereo_cuda_processor MATCHES "^(x86_64|amd64|i[3-6]86|x86)$"
            AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU"
            AND CUDA_VERSION VERSION_LESS "11.0")
        set(default_cuda_host_compiler "gcc-7")
    endif()
    set(STEREO_CUDA_HOST_COMPILER "${default_cuda_host_compiler}" CACHE STRING
        "Optional nvcc host compiler override; empty uses CUDA_HOST_COMPILER")

    # Append, rather than replace, flags supplied by the caller/toolchain.
    if(STEREO_CUDA_HOST_COMPILER)
        list(APPEND CUDA_NVCC_FLAGS -ccbin "${STEREO_CUDA_HOST_COMPILER}")
    endif()
    list(APPEND CUDA_NVCC_FLAGS -O3
        "-gencode=arch=compute_${STEREO_CUDA_ARCH},code=sm_${STEREO_CUDA_ARCH}")
    set(CUDA_NVCC_FLAGS "${CUDA_NVCC_FLAGS}" PARENT_SCOPE)
endfunction()
