// CyKine — ARM SVE kernels (vector-length agnostic). Built only when the
// compiler accepts per-file `-march=armv8.2-a+sve`; runtime-selected via HWCAP.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Hot streaming kernels (pose blend, motion-matching distances, timer advance)
// use SVE predicated loops; the remaining kernels reuse the NEON table. Same
// canonical IEEE operation order as the scalar reference.
#include <arm_sve.h>
#include <cmath>

#include "simd/SimdKernels.h"

namespace cykine::simd {
namespace {

inline svfloat32_t signOf(svbool_t pg, svfloat32_t d) {
    const svbool_t neg = svcmplt_n_f32(pg, d, 0.0f);
    return svsel_f32(neg, svdup_n_f32(-1.0f), svdup_n_f32(1.0f));
}

void blendLanes(const float* a, const float* b, float* out, uint32_t stride, uint32_t i, svbool_t pg, svfloat32_t w) {
    const svfloat32_t ax = svld1_f32(pg, a + i), ay = svld1_f32(pg, a + stride + i);
    const svfloat32_t az = svld1_f32(pg, a + 2 * stride + i), aw = svld1_f32(pg, a + 3 * stride + i);
    const svfloat32_t bx = svld1_f32(pg, b + i), by = svld1_f32(pg, b + stride + i);
    const svfloat32_t bz = svld1_f32(pg, b + 2 * stride + i), bw = svld1_f32(pg, b + 3 * stride + i);
    svfloat32_t d = svmul_f32_x(pg, ax, bx);
    d = svadd_f32_x(pg, d, svmul_f32_x(pg, ay, by));
    d = svadd_f32_x(pg, d, svmul_f32_x(pg, az, bz));
    d = svadd_f32_x(pg, d, svmul_f32_x(pg, aw, bw));
    const svfloat32_t s = signOf(pg, d);
    svfloat32_t rx = svadd_f32_x(pg, ax, svmul_f32_x(pg, svsub_f32_x(pg, svmul_f32_x(pg, bx, s), ax), w));
    svfloat32_t ry = svadd_f32_x(pg, ay, svmul_f32_x(pg, svsub_f32_x(pg, svmul_f32_x(pg, by, s), ay), w));
    svfloat32_t rz = svadd_f32_x(pg, az, svmul_f32_x(pg, svsub_f32_x(pg, svmul_f32_x(pg, bz, s), az), w));
    svfloat32_t rw = svadd_f32_x(pg, aw, svmul_f32_x(pg, svsub_f32_x(pg, svmul_f32_x(pg, bw, s), aw), w));
    svfloat32_t len = svmul_f32_x(pg, rx, rx);
    len = svadd_f32_x(pg, len, svmul_f32_x(pg, ry, ry));
    len = svadd_f32_x(pg, len, svmul_f32_x(pg, rz, rz));
    len = svadd_f32_x(pg, len, svmul_f32_x(pg, rw, rw));
    len = svsqrt_f32_x(pg, len);
    svst1_f32(pg, out + i, svdiv_f32_x(pg, rx, len));
    svst1_f32(pg, out + stride + i, svdiv_f32_x(pg, ry, len));
    svst1_f32(pg, out + 2 * stride + i, svdiv_f32_x(pg, rz, len));
    svst1_f32(pg, out + 3 * stride + i, svdiv_f32_x(pg, rw, len));
    for (uint32_t k = 4; k < kSoaStreamCount; ++k) {
        const svfloat32_t va = svld1_f32(pg, a + k * stride + i);
        const svfloat32_t vb = svld1_f32(pg, b + k * stride + i);
        svst1_f32(pg, out + k * stride + i, svadd_f32_x(pg, va, svmul_f32_x(pg, svsub_f32_x(pg, vb, va), w)));
    }
}

void blendPoseSve(const float* a, const float* b, float* out, uint32_t stride, float weight) {
    const svfloat32_t w = svdup_n_f32(weight);
    for (uint32_t i = 0; i < stride; i += static_cast<uint32_t>(svcntw())) {
        blendLanes(a, b, out, stride, i, svwhilelt_b32_u32(i, stride), w);
    }
}

void blendPoseMaskedSve(const float* a, const float* b, float* out, uint32_t stride, const float* weights) {
    for (uint32_t i = 0; i < stride; i += static_cast<uint32_t>(svcntw())) {
        const svbool_t pg = svwhilelt_b32_u32(i, stride);
        blendLanes(a, b, out, stride, i, pg, svld1_f32(pg, weights + i));
    }
}

void weightedSquaredDistancesSve(const float* f, uint32_t rowStride, uint32_t dims, const float* q, const float* w,
                                 uint32_t rowBegin, uint32_t rowCount, float* out) {
    const uint32_t end = rowBegin + rowCount;
    for (uint32_t r = rowBegin; r < end; r += static_cast<uint32_t>(svcntw())) {
        const svbool_t pg = svwhilelt_b32_u32(r, end);
        svfloat32_t acc = svdup_n_f32(0.0f);
        for (uint32_t d = 0; d < dims; ++d) {
            const svfloat32_t diff = svsub_f32_x(pg, svld1_f32(pg, f + d * rowStride + r), svdup_n_f32(q[d]));
            acc = svadd_f32_x(pg, acc, svmul_f32_x(pg, svdup_n_f32(w[d]), svmul_f32_x(pg, diff, diff)));
        }
        svst1_f32(pg, out + (r - rowBegin), acc);
    }
}

void advanceNormalizedTimesSve(float* times, const float* rates, const float* loopMask, uint32_t count, float dt) {
    const svfloat32_t vdt = svdup_n_f32(dt);
    for (uint32_t i = 0; i < count; i += static_cast<uint32_t>(svcntw())) {
        const svbool_t pg = svwhilelt_b32_u32(i, count);
        const svfloat32_t v = svadd_f32_x(pg, svld1_f32(pg, times + i), svmul_f32_x(pg, svld1_f32(pg, rates + i), vdt));
        const svfloat32_t wrapped = svsub_f32_x(pg, v, svrintm_f32_x(pg, v));
        const svfloat32_t clamped = svmin_n_f32_x(pg, svmax_n_f32_x(pg, v, 0.0f), 1.0f);
        const svbool_t loop = svcmpne_n_f32(pg, svld1_f32(pg, loopMask + i), 0.0f);
        svst1_f32(pg, times + i, svsel_f32(loop, wrapped, clamped));
    }
}

SimdKernels makeSve() {
    SimdKernels k = neonKernels();
    k.level = SimdLevel::Sve;
    k.blendPose = &blendPoseSve;
    k.blendPoseMasked = &blendPoseMaskedSve;
    k.weightedSquaredDistances = &weightedSquaredDistancesSve;
    k.advanceNormalizedTimes = &advanceNormalizedTimesSve;
    return k;
}

}  // namespace

const SimdKernels& sveKernels() {
    static const SimdKernels kSve = makeSve();
    return kSve;
}

}  // namespace cykine::simd
