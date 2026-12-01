// CyKine — Scalar reference kernels (canonical operation order).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cmath>

#include "simd/SimdKernels.h"

namespace cykine::simd {
namespace {

struct Ops {
    using R = float;
    static constexpr uint32_t kLanes = 1;
    static R load(const float* p) { return *p; }
    static void store(float* p, R v) { *p = v; }
    static R set1(float v) { return v; }
    static R add(R a, R b) { return a + b; }
    static R sub(R a, R b) { return a - b; }
    static R mul(R a, R b) { return a * b; }
    static R div(R a, R b) { return a / b; }
    static R sqrt(R a) { return std::sqrt(a); }
    static bool lessThan(R a, R b) { return a < b; }
    static bool notZero(R a) { return a != 0.0f; }
    static R select(bool m, R a, R b) { return m ? a : b; }
    static R floor(R a) { return std::floor(a); }
    static R minv(R a, R b) { return a < b ? a : b; }
    static R maxv(R a, R b) { return a > b ? a : b; }
};

#include "simd/KernelBody.inl"

void multiplyScalar(const Mat3x4* a, const Mat3x4* b, Mat3x4* out, uint32_t count) {
    for (uint32_t i = 0; i < count; ++i) {
        out[i] = mul(a[i], b[i]);
    }
}

const SimdKernels kScalar = makeKernels<Ops>(SimdLevel::Scalar, &multiplyScalar);

}  // namespace

const SimdKernels& scalarKernels() { return kScalar; }

}  // namespace cykine::simd
