// CyKine — ABI of the SIMD kernels: the only CyKine header the kernel translation units include.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// The kernel units (src/simd/*.cpp) are compiled with wide SIMD flags (AVX2, AVX-512, SVE). An
// inline function with external linkage that they see (a public header, a standard template,
// <cmath>) may be emitted there with those instructions, and the linker may keep that copy for
// the whole program, which then fails on a CPU without them. This header has none: plain
// types, the table of function pointers and helpers with internal linkage. The units include it
// and their intrinsics header, nothing else.
#pragma once

#include <cstdint>

namespace cykine::simd {

/// Streams of a pose (rx, ry, rz, rw, tx, ty, tz, sx, sy, sz), each `stride` floats.
inline constexpr uint32_t kPoseStreamCount = 10;
/// Floats of one affine matrix: three rows of four (a Mat3x4, 16-byte aligned).
inline constexpr uint32_t kMatrixFloats = 12;

/// Values of cykine::SimdLevel (checked in SimdKernels.h).
enum class KernelLevel : uint8_t { Scalar = 1, Sse2 = 2, Avx2 = 3, Avx512 = 4, Neon = 5, Sve = 6 };

/// Kernel table. Pose buffers use the LocalPose SoA layout: kPoseStreamCount streams of `stride`
/// floats each, stride a multiple of 16 and padded lanes holding identity transforms. Matrices
/// are arrays of kMatrixFloats floats. Every ISA executes the exact same IEEE operation sequence
/// as the scalar reference, so results are bit-identical (verified by the regression tests).
struct SimdKernels {
    KernelLevel level;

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
    /// SoA local transforms -> matrices (first `count` bones).
    void (*poseToMatrices)(const float* pose, uint32_t stride, uint32_t count, float* matrices);
    /// out[i] = a[i] * b[i] (matrices).
    void (*multiplyMatrices)(const float* a, const float* b, float* out, uint32_t count);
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

/// floor(x) for every float, the bits of std::floor, without <cmath>. Values of magnitude
/// 2^23 or more, infinities and NaN are returned as they are, and so are zeros (whose sign
/// floor keeps); the others fit an int32_t, whose conversion truncates toward zero.
static inline float floorExact(float x) {
    if (!(x > -8388608.0f && x < 8388608.0f) || x == 0.0f) {
        return x;
    }
    const float t = static_cast<float>(static_cast<int32_t>(x));
    return t > x ? t - 1.0f : t;
}

}  // namespace cykine::simd
