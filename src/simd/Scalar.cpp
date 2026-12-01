// CyKine — Scalar reference kernels (canonical operation order).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Built with the baseline flags of the target (no wide SIMD flag): <cmath> is safe here. Like the
// other kernel units it sees CyKine only through simd/KernelAbi.h, so that the canonical order
// below does not depend on the library's maths types.
#include <cmath>

#include "simd/KernelAbi.h"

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
    static R floor(R a) { return floorExact(a); }
    static R minv(R a, R b) { return a < b ? a : b; }
    static R maxv(R a, R b) { return a > b ? a : b; }
};

#include "simd/KernelBody.inl"

/// out = a * b, row by row: (((a0*b0j + a1*b1j) + a2*b2j) [+ a3 in the last column]), the
/// order every ISA kernel follows.
void multiplyScalar(const float* a, const float* b, float* out, uint32_t count) {
    for (uint32_t i = 0; i < count; ++i) {
        const float* ai = a + i * kMatrixFloats;
        const float* bi = b + i * kMatrixFloats;
        float* oi = out + i * kMatrixFloats;
        for (uint32_t row = 0; row < 3; ++row) {
            for (uint32_t col = 0; col < 4; ++col) {
                float v = ai[row * 4 + 0] * bi[0 * 4 + col];
                v = v + ai[row * 4 + 1] * bi[1 * 4 + col];
                v = v + ai[row * 4 + 2] * bi[2 * 4 + col];
                if (col == 3) {
                    v = v + ai[row * 4 + 3];
                }
                oi[row * 4 + col] = v;
            }
        }
    }
}

const SimdKernels kScalar = makeKernels<Ops>(KernelLevel::Scalar, &multiplyScalar);

}  // namespace

const SimdKernels& scalarKernels() { return kScalar; }

}  // namespace cykine::simd
