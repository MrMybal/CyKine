// CyKine — Internal SIMD kernel table (one instance per ISA, selected at runtime), as seen by
// the rest of the library. The kernel units themselves include only simd/KernelAbi.h.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include "cykine/core/Cpu.h"
#include "cykine/core/Types.h"
#include "simd/KernelAbi.h"

namespace cykine::simd {

static_assert(kPoseStreamCount == kSoaStreamCount, "the kernels and LocalPose must agree on the pose streams");
static_assert(sizeof(cyskalyr::Mat3x4) == kMatrixFloats * sizeof(float) && alignof(cyskalyr::Mat3x4) >= 16,
              "the kernels read a Mat3x4 as kMatrixFloats floats, 16-byte aligned");
static_assert(static_cast<int>(KernelLevel::Scalar) == static_cast<int>(SimdLevel::Scalar) &&
                  static_cast<int>(KernelLevel::Sse2) == static_cast<int>(SimdLevel::Sse2) &&
                  static_cast<int>(KernelLevel::Avx2) == static_cast<int>(SimdLevel::Avx2) &&
                  static_cast<int>(KernelLevel::Avx512) == static_cast<int>(SimdLevel::Avx512) &&
                  static_cast<int>(KernelLevel::Neon) == static_cast<int>(SimdLevel::Neon) &&
                  static_cast<int>(KernelLevel::Sve) == static_cast<int>(SimdLevel::Sve),
              "KernelLevel mirrors SimdLevel");

inline float* matrixFloats(cyskalyr::Mat3x4* m) { return &m->r0.x; }
inline const float* matrixFloats(const cyskalyr::Mat3x4* m) { return &m->r0.x; }
inline SimdLevel levelOf(const SimdKernels& k) { return static_cast<SimdLevel>(k.level); }

/// Kernels for a compiled level (nullptr when not compiled).
const SimdKernels* kernelsFor(SimdLevel level);
/// Kernels of the active dispatch level.
const SimdKernels& activeKernels();

}  // namespace cykine::simd
