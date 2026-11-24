#ifndef ICUB_STEREOVISION_ELAS_SIMD_H
#define ICUB_STEREOVISION_ELAS_SIMD_H

// Keep the original SSE implementation on x86; translate it to NEON on ARM64.
#if defined(__aarch64__) || defined(_M_ARM64)
#include "sse2neon.h"
#else
#include <emmintrin.h>
#include <pmmintrin.h>
#endif

#endif
