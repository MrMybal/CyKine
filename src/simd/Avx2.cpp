// CyKine — AVX2 kernels (8 lanes). Compiled with per-file /arch:AVX2 or -mavx2 -mno-fma.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <immintrin.h>

#include "simd/KernelAbi.h"

namespace cykine::simd {
namespace {

struct Ops {
    using R = __m256;
    static constexpr uint32_t kLanes = 8;
    static R load(const float* p) { return _mm256_loadu_ps(p); }
    static void store(float* p, R v) { _mm256_storeu_ps(p, v); }
    static R set1(float v) { return _mm256_set1_ps(v); }
    static R add(R a, R b) { return _mm256_add_ps(a, b); }
    static R sub(R a, R b) { return _mm256_sub_ps(a, b); }
    static R mul(R a, R b) { return _mm256_mul_ps(a, b); }
    static R div(R a, R b) { return _mm256_div_ps(a, b); }
    static R sqrt(R a) { return _mm256_sqrt_ps(a); }
    static R lessThan(R a, R b) { return _mm256_cmp_ps(a, b, _CMP_LT_OQ); }
    static R notZero(R a) { return _mm256_cmp_ps(a, _mm256_setzero_ps(), _CMP_NEQ_UQ); }
    static R select(R m, R a, R b) { return _mm256_blendv_ps(b, a, m); }
    static R floor(R a) { return _mm256_floor_ps(a); }
    static R minv(R a, R b) { return _mm256_min_ps(a, b); }
    static R maxv(R a, R b) { return _mm256_max_ps(a, b); }
};

#include "simd/KernelBody.inl"

void multiplyAvx2(const float* a, const float* b, float* out, uint32_t count) {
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

const SimdKernels kAvx2 = makeKernels<Ops>(KernelLevel::Avx2, &multiplyAvx2);

}  // namespace

const SimdKernels& avx2Kernels() { return kAvx2; }

}  // namespace cykine::simd
