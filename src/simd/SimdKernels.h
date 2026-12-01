// CyKine — Internal SIMD kernel table (one instance per ISA, selected at runtime).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>

#include "cykine/core/Cpu.h"
#include "cykine/core/Types.h"

namespace cykine::simd {

/// Kernel table. Pose buffers use the LocalPose SoA layout: 10 streams
/// (rx, ry, rz, rw, tx, ty, tz, sx, sy, sz) of `stride` floats each, stride a
/// multiple of 16 and padded lanes holding identity transforms.
/// Every ISA executes the exact same IEEE operation sequence as the scalar
/// reference, so results are bit-identical (verified by the regression tests).
struct SimdKernels {
    SimdLevel level;

    /// out = nlerp/lerp(a, b, weight) (shortest-path rotations, normalized).
    void (*blendPose)(const float* a, const float* b, float* out, uint32_t stride, float weight);
    /// Same as blendPose with one weight per bone (`boneWeights` has `stride` entries).
    void (*blendPoseMasked)(const float* a, const float* b, float* out, uint32_t stride, const float* boneWeights);
    /// out = base * nlerp(identity, additive, weight); t = base + add * w; s = base * (1 + (add - 1) * w).
    void (*addPose)(const float* base, const float* additive, float* out, uint32_t stride, float weight);
    /// acc += src * weight with src rotations aligned on `reference`'s hemisphere.
    void (*accumulatePose)(const float* src, const float* reference, float* acc, uint32_t stride, float weight);
    /// Normalizes rotation streams in place.
    void (*normalizeRotations)(float* pose, uint32_t stride);
    /// SoA local transforms -> AoS Mat3x4 (first `count` bones).
    void (*poseToMatrices)(const float* pose, uint32_t stride, uint32_t count, Mat3x4* out);
    /// out[i] = a[i] * b[i].
    void (*multiplyMatrices)(const Mat3x4* a, const Mat3x4* b, Mat3x4* out, uint32_t count);
    /// out[r - rowBegin] = sum_d weights[d] * (features[d * rowStride + r] - query[d])^2.
    void (*weightedSquaredDistances)(const float* featuresDimMajor, uint32_t rowStride, uint32_t dims,
                                     const float* query, const float* weights, uint32_t rowBegin,
                                     uint32_t rowCount, float* out);
    /// t += rate * dt; looped lanes wrap to [0,1), others clamp to [0,1].
    void (*advanceNormalizedTimes)(float* times, const float* rates, const float* loopMask, uint32_t count,
                                   float dt);
};

const SimdKernels& scalarKernels();
#if CYKINE_HAS_SSE2
const SimdKernels& sse2Kernels();
#endif
#if CYKINE_HAS_AVX2
const SimdKernels& avx2Kernels();
#endif
#if CYKINE_HAS_AVX512
const SimdKernels& avx512Kernels();
#endif
#if CYKINE_HAS_NEON
const SimdKernels& neonKernels();
#endif
#if CYKINE_HAS_SVE
const SimdKernels& sveKernels();
#endif

/// Kernels for a compiled level (nullptr when not compiled).
const SimdKernels* kernelsFor(SimdLevel level);
/// Kernels of the active dispatch level.
const SimdKernels& activeKernels();

}  // namespace cykine::simd
