// CyKine — Inertialization.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/graph/Inertializer.h"
#include "core/Trace.h"

#include <algorithm>
#include <cmath>

namespace cykine {
namespace {

constexpr cysokl::u32 kCoeffs = 7;  // x0, v0, a0/2, C, B, A, T
constexpr float kMinDuration = 1.0e-3f;

inline float evalChannel(const float* c, float t) {
    if (t >= c[6]) {
        return 0.0f;
    }
    return ((((c[5] * t + c[4]) * t + c[3]) * t + c[2]) * t + c[1]) * t + c[0];
}

}  // namespace

Status Inertializer::create(cysokl::u32 boneCount) {
    boneCount_ = boneCount;
    if (!coeffs_.resize(static_cast<cysokl::usize>(boneCount) * kChannels * kCoeffs)) {
        return Status::OutOfMemory;
    }
    coeffs_.fill(0.0f);
    active_ = false;
    return Status::Ok;
}

void Inertializer::computeOffsets(const LocalPose& from, const LocalPose& to, cysokl::u32 bone, float out[6]) const {
    const cyskalyr::Vec3 dt = from.translation(bone) - to.translation(bone);
    const cyskalyr::Quat qf = from.rotation(bone);
    const cyskalyr::Quat qt = to.rotation(bone);
    const cyskalyr::Vec3 dr = cyskalyr::rotationVector(cyskalyr::normalizeOr(qf * conjugate(qt), cyskalyr::Quat::identity(), kUnitEpsilon));
    out[0] = dt.x;
    out[1] = dt.y;
    out[2] = dt.z;
    out[3] = dr.x;
    out[4] = dr.y;
    out[5] = dr.z;
}

void Inertializer::setupChannels(InertialCurve curve, float blendTime) {
    const float tMax = std::max(blendTime, kMinDuration);
    for (cysokl::u32 i = 0; i < boneCount_ * kChannels; ++i) {
        float* c = coeffs_.data() + static_cast<cysokl::usize>(i) * kCoeffs;
        const float x0 = c[0];
        const float v0 = c[1];
        float t = tMax;
        if (x0 * v0 < 0.0f) {
            t = std::max(kMinDuration, std::min(t, -5.0f * x0 / v0));  // avoid overshoot
        }
        c[6] = t;
        if (curve == InertialCurve::Cubic) {
            c[2] = (-3.0f * x0 - 2.0f * v0 * t) / (t * t);
            c[3] = (2.0f * x0 + v0 * t) / (t * t * t);
            c[4] = 0.0f;
            c[5] = 0.0f;
        } else {
            const float a0 = (-8.0f * v0 * t - 20.0f * x0) / (t * t);
            const float t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;
            c[2] = 0.5f * a0;
            c[3] = -(3.0f * a0 * t2 + 12.0f * v0 * t + 20.0f * x0) / (2.0f * t3);
            c[4] = (3.0f * a0 * t2 + 16.0f * v0 * t + 30.0f * x0) / (2.0f * t4);
            c[5] = -(a0 * t2 + 6.0f * v0 * t + 12.0f * x0) / (2.0f * t5);
        }
    }
    duration_ = tMax;
    active_ = true;
}

void Inertializer::start(const LocalPose& prevOutput, const LocalPose& prevPrevOutput, const LocalPose& target,
                         const LocalPose* targetPrev, float dt, float blendTime, InertialCurve curve) {
    // The offset origin is the current frame n: offset = extrapolated source(n) - target(n), so the
    // first output equals the source continued at its own velocity (C0 + C1 by construction).
    const float invDt = dt > kDurationEpsilon ? 1.0f / dt : 0.0f;
    for (cysokl::u32 b = 0; b < boneCount_; ++b) {
        const cyskalyr::Vec3 tPrev = prevOutput.translation(b);
        const cyskalyr::Vec3 tPrevPrev = prevPrevOutput.translation(b);
        const cyskalyr::Quat qPrev = prevOutput.rotation(b);
        const cyskalyr::Quat qPrevPrev = alignHemisphere(prevPrevOutput.rotation(b), qPrev);
        const cyskalyr::Vec3 tTarget = target.translation(b);
        const cyskalyr::Quat qTarget = alignHemisphere(target.rotation(b), qPrev);
        // Source extrapolation (one frame at constant velocity).
        const cyskalyr::Vec3 tExtrap = tPrev + (tPrev - tPrevPrev);
        const cyskalyr::Quat qExtrap = cyskalyr::normalizeOr((qPrev * conjugate(qPrevPrev)) * qPrev, cyskalyr::Quat::identity(), kUnitEpsilon);
        // Offsets at n and n-1 (target at n-1 when available, else target at n).
        const cyskalyr::Vec3 tTargetPrev = targetPrev != nullptr ? targetPrev->translation(b) : tTarget;
        const cyskalyr::Quat qTargetPrev = targetPrev != nullptr ? alignHemisphere(targetPrev->rotation(b), qTarget) : qTarget;
        const cyskalyr::Vec3 x0t = tExtrap - tTarget;
        const cyskalyr::Vec3 xPrevT = tPrev - tTargetPrev;
        const cyskalyr::Quat offNow = cyskalyr::normalizeOr(qExtrap * conjugate(qTarget), cyskalyr::Quat::identity(), kUnitEpsilon);
        const cyskalyr::Quat offPrev = cyskalyr::normalizeOr(qPrev * conjugate(qTargetPrev), cyskalyr::Quat::identity(), kUnitEpsilon);
        const cyskalyr::Vec3 x0r = cyskalyr::rotationVector(offNow);
        const cyskalyr::Vec3 v0r = cyskalyr::rotationVector(cyskalyr::normalizeOr(offNow * conjugate(offPrev), cyskalyr::Quat::identity(), kUnitEpsilon)) * invDt;
        const cyskalyr::Vec3 v0t = (x0t - xPrevT) * invDt;
        const float x0[6] = {x0t.x, x0t.y, x0t.z, x0r.x, x0r.y, x0r.z};
        const float v0[6] = {v0t.x, v0t.y, v0t.z, v0r.x, v0r.y, v0r.z};
        for (cysokl::u32 c = 0; c < kChannels; ++c) {
            float* k = coeffs_.data() + (static_cast<cysokl::usize>(b) * kChannels + c) * kCoeffs;
            k[0] = x0[c];
            k[1] = v0[c];
        }
    }
    setupChannels(curve, blendTime);
    elapsed_ = 0.0f;
}

void Inertializer::startFromPose(const LocalPose& displayed, const LocalPose& target, float blendTime,
                                 InertialCurve curve) {
    for (cysokl::u32 b = 0; b < boneCount_; ++b) {
        float x0[6];
        computeOffsets(displayed, target, b, x0);
        for (cysokl::u32 c = 0; c < kChannels; ++c) {
            float* k = coeffs_.data() + (static_cast<cysokl::usize>(b) * kChannels + c) * kCoeffs;
            k[0] = x0[c];
            k[1] = 0.0f;
        }
    }
    setupChannels(curve, blendTime);
    elapsed_ = 0.0f;
}

void Inertializer::apply(const LocalPose& target, float dt, LocalPose& out) {
    CYKINE_TRACE_SCOPE("CyKine.Inertializer::apply");
    if (!active_) {
        if (&out != &target) {
            out.copyFrom(target);
        }
        return;
    }
    const float t = elapsed_;
    for (cysokl::u32 b = 0; b < boneCount_; ++b) {
        const float* k = coeffs_.data() + static_cast<cysokl::usize>(b) * kChannels * kCoeffs;
        const cyskalyr::Vec3 xt{evalChannel(k, t), evalChannel(k + kCoeffs, t), evalChannel(k + 2 * kCoeffs, t)};
        const cyskalyr::Vec3 xr{evalChannel(k + 3 * kCoeffs, t), evalChannel(k + 4 * kCoeffs, t), evalChannel(k + 5 * kCoeffs, t)};
        cyskalyr::Transform x = target.get(b);
        x.translation = x.translation + xt;
        x.rotation = cyskalyr::normalizeOr(cyskalyr::fromRotationVector(xr) * x.rotation, cyskalyr::Quat::identity(), kUnitEpsilon);
        out.set(b, x);
    }
    elapsed_ += dt;
    if (t >= duration_) {
        active_ = false;
    }
}

}  // namespace cykine
