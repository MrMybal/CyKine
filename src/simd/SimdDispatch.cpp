// CyKine — Kernel table lookup for the active SIMD level.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "simd/SimdKernels.h"

namespace cykine::simd {

const SimdKernels* kernelsFor(SimdLevel level) {
    switch (level) {
        case SimdLevel::Scalar: return &scalarKernels();
#if CYKINE_HAS_SSE2
        case SimdLevel::Sse2: return &sse2Kernels();
#endif
#if CYKINE_HAS_AVX2
        case SimdLevel::Avx2: return &avx2Kernels();
#endif
#if CYKINE_HAS_AVX512
        case SimdLevel::Avx512: return &avx512Kernels();
#endif
#if CYKINE_HAS_NEON
        case SimdLevel::Neon: return &neonKernels();
#endif
#if CYKINE_HAS_SVE
        case SimdLevel::Sve: return &sveKernels();
#endif
        default: break;
    }
    return nullptr;
}

const SimdKernels& activeKernels() {
    const SimdKernels* k = kernelsFor(activeSimdLevel());
    return k != nullptr ? *k : scalarKernels();
}

}  // namespace cykine::simd
