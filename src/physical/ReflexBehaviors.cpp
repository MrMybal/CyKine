// CyKine — Reflex behaviors.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/physical/ReflexBehaviors.h"
#include "core/Trace.h"

#include <algorithm>
#include <cyskalyr/core/Math.h>

namespace cykine {

Status ReflexBehaviors::create(const Skeleton& skeleton, const ReflexBones& bones, const ReflexSettings& settings) {
    const cysokl::u32 n = skeleton.boneCount();
    for (const cysokl::u32 b : {bones.leftShoulder, bones.rightShoulder, bones.leftHand, bones.rightHand, bones.neck, bones.head}) {
        if (b >= n) {
            return Status::InvalidArgument;
        }
    }
    skeleton_ = &skeleton;
    bones_ = bones;
    settings_ = settings;
    scale_.assign(n, 1.0f);
    visit_.assign(n, 0);
    neighbors_.assign(n, {});
    for (cysokl::u32 i = 0; i < n; ++i) {
        const cysokl::i16 p = skeleton.parent(i);
        if (p >= 0) {
            neighbors_[i].push_back(static_cast<cysokl::u16>(p));
            neighbors_[static_cast<cysokl::u32>(p)].push_back(static_cast<cysokl::u16>(i));
        }
    }
    for (Hit& h : hits_) {
        h = Hit{};
    }
    nextHit_ = 0;
    output_ = ReflexOutput{};
    output_.stiffnessScale = scale_.data();
    return Status::Ok;
}

void ReflexBehaviors::onHit(cysokl::u32 bone, cyskalyr::Vec3 impulse) {
    if (skeleton_ == nullptr || bone >= scale_.size()) {
        return;
    }
    Hit& h = hits_[nextHit_];
    nextHit_ = (nextHit_ + 1) % kMaxActiveHits;
    h.age = 0.0f;
    h.strength = cyskalyr::clamp(0.5f + 0.001f * length(impulse), 0.5f, 1.0f);  // impulse in kg.cm/s
    h.count = 0;
    // Breadth-first walk in a fixed buffer (no allocation).
    for (cysokl::u8& v : visit_) {
        v = 0;
    }
    h.bones[h.count] = static_cast<cysokl::u16>(bone);
    h.hops[h.count] = 0;
    ++h.count;
    visit_[bone] = 1;
    for (cysokl::u32 head = 0; head < h.count; ++head) {
        const cysokl::u32 b = h.bones[head];
        const cysokl::u8 hop = h.hops[head];
        if (hop >= settings_.hitHops) {
            continue;
        }
        for (const cysokl::u16 nb : neighbors_[b]) {
            if (visit_[nb] != 0 || h.count >= kMaxHitBones) {
                continue;
            }
            visit_[nb] = 1;
            h.bones[h.count] = nb;
            h.hops[h.count] = static_cast<cysokl::u8>(hop + 1);
            ++h.count;
        }
    }
}

const ReflexOutput& ReflexBehaviors::update(float dt, const BalanceStatus& balance, cyskalyr::Vec3 up, cyskalyr::Vec3 leftShoulder,
                                            cyskalyr::Vec3 rightShoulder, cyskalyr::Vec3 forward) {
    CYKINE_TRACE_SCOPE("CyKine.ReflexBehaviors::update");
    for (float& s : scale_) {
        s = 1.0f;
    }
    // Localized hit reactions.
    for (Hit& h : hits_) {
        if (h.count == 0) {
            continue;
        }
        h.age += dt;
        const float r = h.age / settings_.hitRecoveryTime;
        if (r >= 1.0f) {
            h.count = 0;
            continue;
        }
        const float decay = (1.0f - r) * (1.0f - r);
        for (cysokl::u32 i = 0; i < h.count; ++i) {
            const float drop = settings_.hitStiffnessDrop * h.strength * decay * cyskalyr::pow(settings_.hopFalloff, static_cast<float>(h.hops[i]));
            scale_[h.bones[i]] = std::min(scale_[h.bones[i]], 1.0f - drop);
        }
    }
    // Catch-fall + head protection while falling.
    output_.catchFall = balance.state == BalanceState::Falling;
    output_.headProtect = output_.catchFall;
    output_.headOffset = cyskalyr::Quat::identity();
    if (output_.catchFall) {
        const cyskalyr::Vec3 dir = cyskalyr::lengthSquared(balance.fallDirection) > 0.0f ? balance.fallDirection : cyskalyr::normalizeOr(projectOnPlane(forward, up), kNormalizeFallback, kUnitEpsilon);
        const float groundH = dot(balance.polygon.origin, up);
        auto target = [&](cyskalyr::Vec3 shoulder) {
            cyskalyr::Vec3 t = shoulder + dir * settings_.catchReach;
            return projectOnPlane(t, up) + up * (groundH + settings_.catchHeight + 0.5f * (dot(shoulder, up) - groundH));
        };
        output_.leftHandTarget = target(leftShoulder);
        output_.rightHandTarget = target(rightShoulder);
        for (const cysokl::u32 b : {bones_.leftShoulder, bones_.rightShoulder}) {
            for (cysokl::u32 i = b; i < scale_.size(); ++i) {
                if (skeleton_->isAncestorOrSelf(b, i)) {
                    scale_[i] = std::max(scale_[i], 1.0f) * settings_.catchFallArmStiffness;
                }
            }
        }
        scale_[bones_.neck] *= settings_.headProtectStiffness;
        scale_[bones_.head] *= settings_.headProtectStiffness;
        // Backward fall -> chin tuck (pitch toward the chest); forward fall -> turn the head aside.
        const bool backward = dot(dir, cyskalyr::normalizeOr(projectOnPlane(forward, up), kNormalizeFallback, kUnitEpsilon)) < 0.0f;
        output_.headOffset = backward ? cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{0, 1, 0}, settings_.tuckAngle)
                                      : cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{0, 0, -1}, settings_.tuckAngle);
    }
    output_.stiffnessScale = scale_.data();
    return output_;
}

}  // namespace cykine
