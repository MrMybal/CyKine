// CyKine — AVX-512F kernels (16 lanes). Compiled with per-file /arch:AVX512 or -mavx512f -mno-fma.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <immintrin.h>

#include "simd/KernelAbi.h"

namespace cykine::simd {
namespace {

struct Ops {
    using R = __m512;
    static constexpr uint32_t kLanes = 16;
    struct Mask {
        __mmask16 k;
    };
    static R load(const float* p) { return _mm512_loadu_ps(p); }
    static void store(float* p, R v) { _mm512_storeu_ps(p, v); }
    static R set1(float v) { return _mm512_set1_ps(v); }
    static R add(R a, R b) { return _mm512_add_ps(a, b); }
    static R sub(R a, R b) { return _mm512_sub_ps(a, b); }
    static R mul(R a, R b) { return _mm512_mul_ps(a, b); }
    static R div(R a, R b) { return _mm512_div_ps(a, b); }
    static R sqrt(R a) { return _mm512_sqrt_ps(a); }
    static Mask lessThan(R a, R b) { return {_mm512_cmp_ps_mask(a, b, _CMP_LT_OQ)}; }
    static Mask notZero(R a) { return {_mm512_cmp_ps_mask(a, _mm512_setzero_ps(), _CMP_NEQ_UQ)}; }
    static R select(Mask m, R a, R b) { return _mm512_mask_blend_ps(m.k, b, a); }
    static R floor(R a) { return _mm512_roundscale_ps(a, _MM_FROUND_TO_NEG_INF | _MM_FROUND_NO_EXC); }
    static R minv(R a, R b) { return _mm512_min_ps(a, b); }
    static R maxv(R a, R b) { return _mm512_max_ps(a, b); }
};

#include "simd/KernelBody.inl"

void multiplyAvx512(const float* a, const float* b, float* out, uint32_t count) {
    const __m128 e3 = _mm_set_ps(1.0f, 0.0f, 0.0f, 0.0f);
    for (uint32_t i = 0; i < count; ++i) {
        const __m128 b0 = _mm_load_ps(b + i * kMatrixFloats + 0);
        const __m128 b1 = _mm_load_ps(b + i * kMatrixFloats + 4);
        const __m128 b2 = _mm_load_ps(b + i * kMatrixFloats + 8);
        for (int r = 0; r < 3; ++r) {
            const float* ar = a + i * kMatrixFloats + r * 4;
            __m128 v = _mm_mul_ps(_mm_set1_ps(ar[0]), b0);
            v = _mm_add_ps(v, _mm_mul_ps(_mm_set1_ps(ar[1]), b1));
            v = _mm_add_ps(v, _mm_mul_ps(_mm_set1_ps(ar[2]), b2));
            v = _mm_add_ps(v, _mm_mul_ps(_mm_set1_ps(ar[3]), e3));
            _mm_store_ps(out + i * kMatrixFloats + r * 4, v);
        }
    }
}

const SimdKernels kAvx512 = makeKernels<Ops>(KernelLevel::Avx512, &multiplyAvx512);

}  // namespace

const SimdKernels& avx512Kernels() { return kAvx512; }

}  // namespace cykine::simd
