// CyKine — SSE2 kernels (4 lanes).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <emmintrin.h>

#include "simd/KernelAbi.h"

namespace cykine::simd {
namespace {

struct Ops {
    using R = __m128;
    static constexpr uint32_t kLanes = 4;
    static R load(const float* p) { return _mm_loadu_ps(p); }
    static void store(float* p, R v) { _mm_storeu_ps(p, v); }
    static R set1(float v) { return _mm_set1_ps(v); }
    static R add(R a, R b) { return _mm_add_ps(a, b); }
    static R sub(R a, R b) { return _mm_sub_ps(a, b); }
    static R mul(R a, R b) { return _mm_mul_ps(a, b); }
    static R div(R a, R b) { return _mm_div_ps(a, b); }
    static R sqrt(R a) { return _mm_sqrt_ps(a); }
    static R lessThan(R a, R b) { return _mm_cmplt_ps(a, b); }
    static R notZero(R a) { return _mm_cmpneq_ps(a, _mm_setzero_ps()); }
    static R select(R m, R a, R b) { return _mm_or_ps(_mm_and_ps(m, a), _mm_andnot_ps(m, b)); }
    static R floor(R a) {
        const R t = _mm_cvtepi32_ps(_mm_cvttps_epi32(a));
        return _mm_sub_ps(t, _mm_and_ps(_mm_cmpgt_ps(t, a), _mm_set1_ps(1.0f)));
    }
    static R minv(R a, R b) { return _mm_min_ps(a, b); }
    static R maxv(R a, R b) { return _mm_max_ps(a, b); }
};

#include "simd/KernelBody.inl"

void multiplySse2(const float* a, const float* b, float* out, uint32_t count) {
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

const SimdKernels kSse2 = makeKernels<Ops>(KernelLevel::Sse2, &multiplySse2);

}  // namespace

const SimdKernels& sse2Kernels() { return kSse2; }

}  // namespace cykine::simd
