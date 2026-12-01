// CyKine — Core math types (Vec3, Quat, Transform, Mat3x4, SoA transforms).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// All functions are header-only, allocation-free and IEEE-754 strict friendly
// (no fast-math assumptions, no fused multiply-add reliance).
#pragma once

#include <cmath>
#include <cstddef>
#include <cysokl/types/Primitives.h>

namespace cykine {

inline constexpr float kPi = 3.14159265358979323846f;
inline constexpr float kTwoPi = 6.28318530717958647692f;
inline constexpr float kHalfPi = 1.57079632679489661923f;
inline constexpr float kEpsilon = 1.0e-6f;

// ---------------------------------------------------------------------------
// Vec2 / Vec3 / Vec4
// ---------------------------------------------------------------------------
struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;
};

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct alignas(16) Vec4 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 0.0f;
};

constexpr Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
constexpr Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
constexpr Vec2 operator*(Vec2 a, float s) { return {a.x * s, a.y * s}; }
constexpr float dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
constexpr float cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
inline float length(Vec2 a) { return std::sqrt(dot(a, a)); }

constexpr Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
constexpr Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
constexpr Vec3 operator-(Vec3 a) { return {-a.x, -a.y, -a.z}; }
constexpr Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
constexpr Vec3 operator*(float s, Vec3 a) { return {a.x * s, a.y * s, a.z * s}; }
constexpr Vec3 operator*(Vec3 a, Vec3 b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
constexpr Vec3 operator/(Vec3 a, float s) { return {a.x / s, a.y / s, a.z / s}; }
constexpr Vec3& operator+=(Vec3& a, Vec3 b) { a = a + b; return a; }
constexpr Vec3& operator-=(Vec3& a, Vec3 b) { a = a - b; return a; }
constexpr Vec3& operator*=(Vec3& a, float s) { a = a * s; return a; }

constexpr float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
constexpr Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
constexpr float lengthSq(Vec3 a) { return dot(a, a); }
inline float length(Vec3 a) { return std::sqrt(dot(a, a)); }
inline float distance(Vec3 a, Vec3 b) { return length(a - b); }
inline Vec3 normalize(Vec3 a, Vec3 fallback = {0.0f, 1.0f, 0.0f}) {
    const float len = length(a);
    return len > kEpsilon ? a / len : fallback;
}
constexpr Vec3 lerp(Vec3 a, Vec3 b, float t) { return a + (b - a) * t; }
constexpr float lerp(float a, float b, float t) { return a + (b - a) * t; }
constexpr float clamp(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
constexpr float saturate(float v) { return clamp(v, 0.0f, 1.0f); }
constexpr Vec3 vmin(Vec3 a, Vec3 b) {
    return {a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z};
}
constexpr Vec3 vmax(Vec3 a, Vec3 b) {
    return {a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z};
}
/// Removes the component of `v` along unit vector `n`.
constexpr Vec3 projectOnPlane(Vec3 v, Vec3 n) { return v - n * dot(v, n); }
/// Any unit vector orthogonal to unit vector `n`.
inline Vec3 anyOrthogonal(Vec3 n) {
    const Vec3 axis = std::fabs(n.x) < 0.9f ? Vec3{1.0f, 0.0f, 0.0f} : Vec3{0.0f, 1.0f, 0.0f};
    return normalize(cross(n, axis));
}

// ---------------------------------------------------------------------------
// Quaternion (x, y, z, w) — Hamilton convention, unit length expected.
// ---------------------------------------------------------------------------
struct Quat {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;
};

constexpr Quat quatIdentity() { return {0.0f, 0.0f, 0.0f, 1.0f}; }
constexpr float dot(Quat a, Quat b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }
constexpr Quat operator*(Quat a, Quat b) {
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
constexpr Quat conjugate(Quat q) { return {-q.x, -q.y, -q.z, q.w}; }
constexpr Quat negate(Quat q) { return {-q.x, -q.y, -q.z, -q.w}; }
inline Quat normalize(Quat q) {
    const float len = std::sqrt(dot(q, q));
    if (len <= kEpsilon) {
        return quatIdentity();
    }
    return {q.x / len, q.y / len, q.z / len, q.w / len};
}
/// Inverse of a unit quaternion.
constexpr Quat inverse(Quat q) { return conjugate(q); }

constexpr Vec3 rotate(Quat q, Vec3 v) {
    // v' = v + 2w(u x v) + 2u x (u x v)
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 t = cross(u, v) * 2.0f;
    return v + t * q.w + cross(u, t);
}

inline Quat quatFromAxisAngle(Vec3 axis, float angle) {
    const Vec3 n = normalize(axis);
    const float s = std::sin(angle * 0.5f);
    return {n.x * s, n.y * s, n.z * s, std::cos(angle * 0.5f)};
}

/// Shortest-arc rotation taking unit vector `from` onto unit vector `to`.
inline Quat quatFromTo(Vec3 from, Vec3 to) {
    const float d = dot(from, to);
    if (d >= 1.0f - 1.0e-7f) {
        return quatIdentity();
    }
    if (d <= -1.0f + 1.0e-7f) {
        return quatFromAxisAngle(anyOrthogonal(from), kPi);
    }
    const Vec3 c = cross(from, to);
    return normalize(Quat{c.x, c.y, c.z, 1.0f + d});
}

/// Returns the quaternion in the same hemisphere as `reference`.
constexpr Quat alignHemisphere(Quat q, Quat reference) { return dot(q, reference) < 0.0f ? negate(q) : q; }

inline Quat nlerp(Quat a, Quat b, float t) {
    const Quat bb = alignHemisphere(b, a);
    return normalize(Quat{a.x + (bb.x - a.x) * t, a.y + (bb.y - a.y) * t, a.z + (bb.z - a.z) * t,
                          a.w + (bb.w - a.w) * t});
}

inline Quat slerp(Quat a, Quat b, float t) {
    Quat bb = alignHemisphere(b, a);
    const float d = clamp(dot(a, bb), -1.0f, 1.0f);
    if (d > 0.9995f) {
        return nlerp(a, bb, t);
    }
    const float theta = std::acos(d);
    const float s = std::sin(theta);
    const float wa = std::sin((1.0f - t) * theta) / s;
    const float wb = std::sin(t * theta) / s;
    return {a.x * wa + bb.x * wb, a.y * wa + bb.y * wb, a.z * wa + bb.z * wb, a.w * wa + bb.w * wb};
}

/// Rotation angle of a unit quaternion in [0, pi] (atan2 form: accurate near 0).
inline float quatAngle(Quat q) {
    const float s = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    return 2.0f * std::atan2(s, std::fabs(q.w));
}

/// Angle between two unit quaternions (radians, [0, pi]).
inline float quatAngleBetween(Quat a, Quat b) { return quatAngle(a * conjugate(b)); }

/// Quaternion logarithm as scaled axis (axis * angle), shortest path.
inline Vec3 quatToScaledAxis(Quat q) {
    if (q.w < 0.0f) {
        q = negate(q);
    }
    const Vec3 v{q.x, q.y, q.z};
    const float s = length(v);
    if (s < 1.0e-8f) {
        return v * 2.0f;
    }
    const float angle = 2.0f * std::atan2(s, q.w);
    return v * (angle / s);
}

inline Quat quatFromScaledAxis(Vec3 v) {
    const float angle = length(v);
    if (angle < 1.0e-8f) {
        return normalize(Quat{v.x * 0.5f, v.y * 0.5f, v.z * 0.5f, 1.0f});
    }
    const float s = std::sin(angle * 0.5f) / angle;
    return {v.x * s, v.y * s, v.z * s, std::cos(angle * 0.5f)};
}

/// Swing-twist decomposition around unit `axis`: q = swing * twist.
inline void quatSwingTwist(Quat q, Vec3 axis, Quat& swing, Quat& twist) {
    const Vec3 r{q.x, q.y, q.z};
    const Vec3 p = axis * dot(r, axis);
    twist = Quat{p.x, p.y, p.z, q.w};
    const float len = std::sqrt(dot(twist, twist));
    if (len < 1.0e-8f) {
        twist = quatIdentity();
    } else {
        twist = Quat{twist.x / len, twist.y / len, twist.z / len, twist.w / len};
    }
    swing = q * conjugate(twist);
}

// ---------------------------------------------------------------------------
// Transform (TRS) — rotation, translation, scale.
// ---------------------------------------------------------------------------
struct Transform {
    Quat rotation{};
    Vec3 translation{};
    Vec3 scale{1.0f, 1.0f, 1.0f};
};

constexpr Transform transformIdentity() { return {}; }

/// parent * child (child expressed in parent space).
constexpr Transform compose(const Transform& parent, const Transform& child) {
    Transform r;
    r.rotation = parent.rotation * child.rotation;
    r.translation = parent.translation + rotate(parent.rotation, parent.scale * child.translation);
    r.scale = parent.scale * child.scale;
    return r;
}

inline Transform inverse(const Transform& t) {
    Transform r;
    r.rotation = conjugate(t.rotation);
    r.scale = Vec3{1.0f / t.scale.x, 1.0f / t.scale.y, 1.0f / t.scale.z};
    r.translation = rotate(r.rotation, -t.translation) * r.scale;
    return r;
}

constexpr Vec3 transformPoint(const Transform& t, Vec3 p) {
    return t.translation + rotate(t.rotation, t.scale * p);
}
constexpr Vec3 transformVector(const Transform& t, Vec3 v) { return rotate(t.rotation, t.scale * v); }

inline Transform lerpTransform(const Transform& a, const Transform& b, float w) {
    return {nlerp(a.rotation, b.rotation, w), lerp(a.translation, b.translation, w), lerp(a.scale, b.scale, w)};
}

// ---------------------------------------------------------------------------
// Mat3x4 — affine matrix, 3 rows x 4 columns (row-major). Column 3 holds the
// translation. Matches GpuMat3x4 (three float4 rows) used by Cyveyl skinning.
// ---------------------------------------------------------------------------
struct alignas(16) Mat3x4 {
    float m[3][4] = {{1.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f, 0.0f}};
};
static_assert(sizeof(Mat3x4) == 48, "Mat3x4 must be 48 bytes");

constexpr Mat3x4 mat3x4Identity() { return {}; }

inline Mat3x4 toMat3x4(const Transform& t) {
    const Quat q = t.rotation;
    const float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const float xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const float wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    Mat3x4 r;
    r.m[0][0] = (1.0f - 2.0f * (yy + zz)) * t.scale.x;
    r.m[0][1] = (2.0f * (xy - wz)) * t.scale.y;
    r.m[0][2] = (2.0f * (xz + wy)) * t.scale.z;
    r.m[0][3] = t.translation.x;
    r.m[1][0] = (2.0f * (xy + wz)) * t.scale.x;
    r.m[1][1] = (1.0f - 2.0f * (xx + zz)) * t.scale.y;
    r.m[1][2] = (2.0f * (yz - wx)) * t.scale.z;
    r.m[1][3] = t.translation.y;
    r.m[2][0] = (2.0f * (xz - wy)) * t.scale.x;
    r.m[2][1] = (2.0f * (yz + wx)) * t.scale.y;
    r.m[2][2] = (1.0f - 2.0f * (xx + yy)) * t.scale.z;
    r.m[2][3] = t.translation.z;
    return r;
}

/// a * b with the canonical CyKine summation order (shared by every SIMD kernel).
inline Mat3x4 mul(const Mat3x4& a, const Mat3x4& b) {
    Mat3x4 r;
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 4; ++col) {
            float v = a.m[row][0] * b.m[0][col];
            v = v + a.m[row][1] * b.m[1][col];
            v = v + a.m[row][2] * b.m[2][col];
            if (col == 3) {
                v = v + a.m[row][3];
            }
            r.m[row][col] = v;
        }
    }
    return r;
}

constexpr Vec3 transformPoint(const Mat3x4& a, Vec3 p) {
    return {a.m[0][0] * p.x + a.m[0][1] * p.y + a.m[0][2] * p.z + a.m[0][3],
            a.m[1][0] * p.x + a.m[1][1] * p.y + a.m[1][2] * p.z + a.m[1][3],
            a.m[2][0] * p.x + a.m[2][1] * p.y + a.m[2][2] * p.z + a.m[2][3]};
}
constexpr Vec3 transformVector(const Mat3x4& a, Vec3 v) {
    return {a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
            a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
            a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};
}
constexpr Vec3 translationOf(const Mat3x4& a) { return {a.m[0][3], a.m[1][3], a.m[2][3]}; }

/// General affine inverse (3x3 block inverse + translation).
inline Mat3x4 inverseAffine(const Mat3x4& a) {
    const float a00 = a.m[0][0], a01 = a.m[0][1], a02 = a.m[0][2];
    const float a10 = a.m[1][0], a11 = a.m[1][1], a12 = a.m[1][2];
    const float a20 = a.m[2][0], a21 = a.m[2][1], a22 = a.m[2][2];
    const float c00 = a11 * a22 - a12 * a21;
    const float c01 = a02 * a21 - a01 * a22;
    const float c02 = a01 * a12 - a02 * a11;
    const float c10 = a12 * a20 - a10 * a22;
    const float c11 = a00 * a22 - a02 * a20;
    const float c12 = a02 * a10 - a00 * a12;
    const float c20 = a10 * a21 - a11 * a20;
    const float c21 = a01 * a20 - a00 * a21;
    const float c22 = a00 * a11 - a01 * a10;
    const float det = a00 * c00 + a01 * c10 + a02 * c20;
    const float inv = std::fabs(det) > 1.0e-20f ? 1.0f / det : 0.0f;
    Mat3x4 r;
    r.m[0][0] = c00 * inv; r.m[0][1] = c01 * inv; r.m[0][2] = c02 * inv;
    r.m[1][0] = c10 * inv; r.m[1][1] = c11 * inv; r.m[1][2] = c12 * inv;
    r.m[2][0] = c20 * inv; r.m[2][1] = c21 * inv; r.m[2][2] = c22 * inv;
    const Vec3 t = translationOf(a);
    for (int row = 0; row < 3; ++row) {
        r.m[row][3] = -(r.m[row][0] * t.x + r.m[row][1] * t.y + r.m[row][2] * t.z);
    }
    return r;
}

/// Rotation from an orthonormal (possibly scaled) 3x3 block.
inline Quat quatFromMat3x4(const Mat3x4& a) {
    Vec3 c0{a.m[0][0], a.m[1][0], a.m[2][0]};
    Vec3 c1{a.m[0][1], a.m[1][1], a.m[2][1]};
    Vec3 c2{a.m[0][2], a.m[1][2], a.m[2][2]};
    c0 = normalize(c0, {1, 0, 0});
    c1 = normalize(c1, {0, 1, 0});
    c2 = normalize(c2, {0, 0, 1});
    const float m00 = c0.x, m11 = c1.y, m22 = c2.z;
    const float trace = m00 + m11 + m22;
    Quat q;
    if (trace > 0.0f) {
        const float s = std::sqrt(trace + 1.0f) * 2.0f;
        q = {(c1.z - c2.y) / s, (c2.x - c0.z) / s, (c0.y - c1.x) / s, 0.25f * s};
    } else if (m00 > m11 && m00 > m22) {
        const float s = std::sqrt(1.0f + m00 - m11 - m22) * 2.0f;
        q = {0.25f * s, (c1.x + c0.y) / s, (c2.x + c0.z) / s, (c1.z - c2.y) / s};
    } else if (m11 > m22) {
        const float s = std::sqrt(1.0f + m11 - m00 - m22) * 2.0f;
        q = {(c1.x + c0.y) / s, 0.25f * s, (c2.y + c1.z) / s, (c2.x - c0.z) / s};
    } else {
        const float s = std::sqrt(1.0f + m22 - m00 - m11) * 2.0f;
        q = {(c2.x + c0.z) / s, (c2.y + c1.z) / s, 0.25f * s, (c0.y - c1.x) / s};
    }
    return normalize(q);
}

/// Decomposes an affine matrix without shear into TRS.
inline Transform toTransform(const Mat3x4& a) {
    Transform t;
    t.translation = translationOf(a);
    t.scale = Vec3{length(Vec3{a.m[0][0], a.m[1][0], a.m[2][0]}), length(Vec3{a.m[0][1], a.m[1][1], a.m[2][1]}),
                   length(Vec3{a.m[0][2], a.m[1][2], a.m[2][2]})};
    t.rotation = quatFromMat3x4(a);
    return t;
}

// ---------------------------------------------------------------------------
// Dual quaternion (unit) — used by GPU BAT atlases and DQ skinning.
// ---------------------------------------------------------------------------
struct DualQuat {
    Quat real{};
    Quat dual{0.0f, 0.0f, 0.0f, 0.0f};
};

inline DualQuat toDualQuat(Quat rotation, Vec3 translation) {
    DualQuat dq;
    dq.real = rotation;
    const Quat t{translation.x, translation.y, translation.z, 0.0f};
    const Quat d = t * rotation;
    dq.dual = {d.x * 0.5f, d.y * 0.5f, d.z * 0.5f, d.w * 0.5f};
    return dq;
}

/// Normalizes a blended dual quaternion and extracts rotation + translation.
inline void fromDualQuat(const DualQuat& dqIn, Quat& rotation, Vec3& translation) {
    const float len = std::sqrt(dot(dqIn.real, dqIn.real));
    const float inv = len > kEpsilon ? 1.0f / len : 0.0f;
    const Quat r{dqIn.real.x * inv, dqIn.real.y * inv, dqIn.real.z * inv, dqIn.real.w * inv};
    const Quat d{dqIn.dual.x * inv, dqIn.dual.y * inv, dqIn.dual.z * inv, dqIn.dual.w * inv};
    const Quat t = d * conjugate(r);
    rotation = r;
    translation = Vec3{t.x * 2.0f, t.y * 2.0f, t.z * 2.0f};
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
