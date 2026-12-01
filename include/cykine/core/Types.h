// CyKine — Maths on the Cyngine base. The vector, quaternion and transform types are CySkalyr's
// (cyskalyr::Vec2, Vec3, Vec4, Quat, Transform), written out in full; this header adds the
// few helpers CyKine keeps (alignHemisphere, affineInverseOrZero, fromDualQuat).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// All functions are header-only, allocation-free and IEEE-754 strict friendly
// (no fast-math assumptions, no fused multiply-add reliance).
#pragma once

#include <cyskalyr/core/Math.h>
#include <cyskalyr/linear/Decomposition.h>
#include <cyskalyr/linear/DualQuat.h>
#include <cyskalyr/linear/Mat3x4.h>
#include <cyskalyr/linear/Quat.h>
#include <cyskalyr/linear/Transform.h>
#include <cyskalyr/linear/Vec2.h>
#include <cyskalyr/linear/Vec3.h>
#include <cyskalyr/linear/Vec4.h>
#include <cysokl/types/Primitives.h>

namespace cykine {

inline constexpr float kPi = 3.14159265358979323846f;
inline constexpr float kTwoPi = 6.28318530717958647692f;
inline constexpr float kHalfPi = 1.57079632679489661923f;
/// Tolerances, one per quantity (they change differently with the unit of length):
/// a length below which a vector has no direction (also used for speeds),
inline constexpr float kLengthEpsilon = 1.0e-4f;  // cm (1e-6 m)
/// a duration below which a time step is treated as zero (seconds),
inline constexpr float kDurationEpsilon = 1.0e-6f;
/// and a dimensionless one: norms of unit vectors and quaternions, sums of weights.
inline constexpr float kUnitEpsilon = 1.0e-6f;

/// Fallback direction of a vector too short to normalize: up (+Z).
inline constexpr cyskalyr::Vec3 kNormalizeFallback{0.0f, 0.0f, 1.0f};

// ---------------------------------------------------------------------------
// Quaternion helpers CySkalyr has no counterpart for.
// ---------------------------------------------------------------------------

/// Returns the quaternion in the same hemisphere as `reference`.
constexpr cyskalyr::Quat alignHemisphere(const cyskalyr::Quat& q, const cyskalyr::Quat& reference) {
    return dot(q, reference) < 0.0f ? -q : q;
}

// ---------------------------------------------------------------------------
// Affine matrices are cyskalyr::Mat3x4 (three rows of four floats, 48 bytes: the layout of
// GpuMat3x4). One helper keeps CyKine's behaviour on a singular matrix.
// ---------------------------------------------------------------------------

/// Inverse of an affine matrix; a matrix whose linear part is singular (zero or non-finite
/// determinant: a bone scaled to zero) gives the zero matrix instead of infinities.
inline cyskalyr::Mat3x4 affineInverseOrZero(const cyskalyr::Mat3x4& m) {
    const cysokl::Result<cyskalyr::Mat3x4> inverse = cyskalyr::tryInverse(m);
    if (inverse.ok()) {
        return inverse.value();
    }
    return cyskalyr::Mat3x4{cyskalyr::Vec4{0.0f, 0.0f, 0.0f, 0.0f}, cyskalyr::Vec4{0.0f, 0.0f, 0.0f, 0.0f},
                            cyskalyr::Vec4{0.0f, 0.0f, 0.0f, 0.0f}};
}

// ---------------------------------------------------------------------------
// Dual quaternions are cyskalyr::DualQuat.
// ---------------------------------------------------------------------------

/// Normalizes a blended dual quaternion (cyskalyr::normalize: unit real part, dual part made
/// orthogonal to it) and extracts rotation + translation.
inline void fromDualQuat(const cyskalyr::DualQuat& dq, cyskalyr::Quat& rotation, cyskalyr::Vec3& translation) {
    const cyskalyr::DualQuat unit = cyskalyr::normalize(dq);
    rotation = unit.rotation();
    translation = unit.translation();
}

// ---------------------------------------------------------------------------
// SoA transform packets (4 / 8 lanes). The LocalPose storage uses the same
// stream order: rx, ry, rz, rw, tx, ty, tz, sx, sy, sz.
// ---------------------------------------------------------------------------
inline constexpr cysokl::u32 kSoaStreamCount = 10;

template <cysokl::u32 Lanes>
struct alignas(Lanes * 4 >= 16 ? Lanes * 4 : 16) SoaTransform {
    float rx[Lanes];
    float ry[Lanes];
    float rz[Lanes];
    float rw[Lanes];
    float tx[Lanes];
    float ty[Lanes];
    float tz[Lanes];
    float sx[Lanes];
    float sy[Lanes];
    float sz[Lanes];
};
using SoaTransform4 = SoaTransform<4>;
using SoaTransform8 = SoaTransform<8>;
static_assert(sizeof(SoaTransform4) == kSoaStreamCount * 4 * sizeof(float), "SoaTransform4 layout");
static_assert(sizeof(SoaTransform8) == kSoaStreamCount * 8 * sizeof(float), "SoaTransform8 layout");

}  // namespace cykine
