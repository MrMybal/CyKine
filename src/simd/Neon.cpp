// CyKine — AArch64 NEON kernels (4 lanes).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <arm_neon.h>

#include "simd/KernelAbi.h"

namespace cykine::simd {
namespace {

struct Ops {
    using R = float32x4_t;
    static constexpr uint32_t kLanes = 4;
    static R load(const float* p) { return vld1q_f32(p); }
    static void store(float* p, R v) { vst1q_f32(p, v); }
    static R set1(float v) { return vdupq_n_f32(v); }
    static R add(R a, R b) { return vaddq_f32(a, b); }
    static R sub(R a, R b) { return vsubq_f32(a, b); }
    static R mul(R a, R b) { return vmulq_f32(a, b); }
    static R div(R a, R b) { return vdivq_f32(a, b); }
    static R sqrt(R a) { return vsqrtq_f32(a); }
    static uint32x4_t lessThan(R a, R b) { return vcltq_f32(a, b); }
    static uint32x4_t notZero(R a) { return vmvnq_u32(vceqq_f32(a, vdupq_n_f32(0.0f))); }
    static R select(uint32x4_t m, R a, R b) { return vbslq_f32(m, a, b); }
    static R floor(R a) { return vrndmq_f32(a); }
    static R minv(R a, R b) { return vminq_f32(a, b); }
    static R maxv(R a, R b) { return vmaxq_f32(a, b); }
};

#include "simd/KernelBody.inl"

void multiplyNeon(const float* a, const float* b, float* out, uint32_t count) {
    const float e3v[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    const float32x4_t e3 = vld1q_f32(e3v);
    for (uint32_t i = 0; i < count; ++i) {
        const float32x4_t b0 = vld1q_f32(b + i * kMatrixFloats + 0);
        const float32x4_t b1 = vld1q_f32(b + i * kMatrixFloats + 4);
        const float32x4_t b2 = vld1q_f32(b + i * kMatrixFloats + 8);
        for (int r = 0; r < 3; ++r) {
            const float* ar = a + i * kMatrixFloats + r * 4;
            float32x4_t v = vmulq_f32(vdupq_n_f32(ar[0]), b0);
            v = vaddq_f32(v, vmulq_f32(vdupq_n_f32(ar[1]), b1));
            v = vaddq_f32(v, vmulq_f32(vdupq_n_f32(ar[2]), b2));
            v = vaddq_f32(v, vmulq_f32(vdupq_n_f32(ar[3]), e3));
            vst1q_f32(out + i * kMatrixFloats + r * 4, v);
        }
    }
}

const SimdKernels kNeon = makeKernels<Ops>(KernelLevel::Neon, &multiplyNeon);

}  // namespace

const SimdKernels& neonKernels() { return kNeon; }

}  // namespace cykine::simd
