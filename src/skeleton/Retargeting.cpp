// CyKine — Retargeting.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/skeleton/Retargeting.h"

#include <cmath>

#include "cykine/rigging/IkSolvers.h"

namespace cykine {

Status Retargeter::create(const Skeleton& source, const Skeleton& target, std::span<const RetargetBonePair> pairs,
                          const RetargetSettings& settings) {
    if (settings.sourceHips >= source.boneCount() || settings.targetHips >= target.boneCount()) {
        return Status::InvalidArgument;
    }
    source_ = &source;
    target_ = &target;
    settings_ = settings;
    const cysokl::u32 n = target.boneCount();
    sourceOf_.assign(n, -1);
    if (pairs.empty()) {
        for (cysokl::u32 t = 0; t < n; ++t) {
            sourceOf_[t] = source.findBone(target.boneId(t));
        }
    } else {
        for (const RetargetBonePair& p : pairs) {
            if (p.source >= source.boneCount() || p.target >= n) {
                return Status::InvalidArgument;
            }
            sourceOf_[p.target] = static_cast<cysokl::i32>(p.source);
        }
    }
    sourceOf_[settings.targetHips] = static_cast<cysokl::i32>(settings.sourceHips);
    mapped_ = 0;
    bindOffset_.assign(n, quatIdentity());
    for (cysokl::u32 t = 0; t < n; ++t) {
        if (sourceOf_[t] < 0) {
            continue;
        }
        ++mapped_;
        const cysokl::u32 sb = static_cast<cysokl::u32>(sourceOf_[t]);
        const Quat srcBind = quatFromMat3x4(source.bindModel(sb));
        const Quat tgtBind = quatFromMat3x4(target.bindModel(t));
        Quat align = quatIdentity();
        if (settings.alignBindDirections) {
            // First mapped child of t whose source is a child of sb.
            for (cysokl::u32 c = t + 1; c < n; ++c) {
                if (target.parent(c) != static_cast<cysokl::i16>(t) || sourceOf_[c] < 0) {
                    continue;
                }
                const cysokl::u32 sc = static_cast<cysokl::u32>(sourceOf_[c]);
                if (source.parent(sc) != static_cast<cysokl::i16>(sb)) {
                    continue;
                }
                const Vec3 dt = translationOf(target.bindModel(c)) - translationOf(target.bindModel(t));
                const Vec3 ds = translationOf(source.bindModel(sc)) - translationOf(source.bindModel(sb));
                if (lengthSq(dt) > 1.0e-10f && lengthSq(ds) > 1.0e-10f) {
                    align = quatFromTo(normalize(dt), normalize(ds));
                }
                break;
            }
        }
        bindOffset_[t] = normalize(conjugate(srcBind) * align * tgtBind);
    }
    const float srcH = translationOf(source.bindModel(settings.sourceHips)).y;
    const float tgtH = translationOf(target.bindModel(settings.targetHips)).y;
    scale_ = settings.translationScale > 0.0f ? settings.translationScale
                                              : (std::fabs(srcH) > 1.0e-5f ? tgtH / srcH : 1.0f);
    targetModelRot_.assign(n, quatIdentity());
    limbSourceEnd_.clear();
    for (const RetargetLimb& l : settings.ikLimbs) {
        if (l.root >= n || l.mid >= n || l.end >= n) {
            return Status::InvalidArgument;
        }
        limbSourceEnd_.push_back(sourceOf_[l.end]);
    }
    Status s = sourceModel_.create(source);
    if (failed(s)) {
        return s;
    }
    return targetModel_.create(target);
}

void Retargeter::retarget(const LocalPose& srcLocal, LocalPose& dst) {
    const Skeleton& src = *source_;
    const Skeleton& tgt = *target_;
    localToModel(src, srcLocal, sourceModel_);
    const cysokl::u32 n = tgt.boneCount();
    for (cysokl::u32 t = 0; t < n; ++t) {
        const cysokl::i16 p = tgt.parent(t);
        const Quat parentRot = p < 0 ? quatIdentity() : targetModelRot_[static_cast<cysokl::u32>(p)];
        Transform local = tgt.bindLocal(t);
        if (sourceOf_[t] >= 0) {
            const Quat srcRot = quatFromMat3x4(sourceModel_[static_cast<cysokl::u32>(sourceOf_[t])]);
            targetModelRot_[t] = normalize(srcRot * bindOffset_[t]);
            local.rotation = normalize(conjugate(parentRot) * targetModelRot_[t]);
            if (p < 0) {
                local.translation = srcLocal.translation(static_cast<cysokl::u32>(sourceOf_[t])) * scale_;  // root motion
            }
        } else {
            targetModelRot_[t] = normalize(parentRot * local.rotation);
        }
        dst.set(t, local);
    }
    // Hips translation: source hips model position scaled, expressed in the target parent space.
    localToModel(tgt, dst, targetModel_);
    const Vec3 hips = sourceModel_.position(settings_.sourceHips) * scale_;
    setModelPosition(tgt, dst, targetModel_, settings_.targetHips, hips);
    // Limb end effectors follow the scaled source effectors.
    for (cysokl::usize i = 0; i < settings_.ikLimbs.size(); ++i) {
        if (limbSourceEnd_[i] < 0) {
            continue;
        }
        const RetargetLimb& l = settings_.ikLimbs[i];
        TwoBoneIkSettings ik;
        ik.target = sourceModel_.position(static_cast<cysokl::u32>(limbSourceEnd_[i])) * scale_;
        const Quat endRot = modelRotation(targetModel_, l.end);
        ik.alignEnd = true;
        ik.endRotation = endRot;
        const Vec3 root = targetModel_.position(l.root);
        const Vec3 mid = targetModel_.position(l.mid);
        const Vec3 axis = normalize(targetModel_.position(l.end) - root);
        const Vec3 bend = projectOnPlane(mid - root, axis);
        if (lengthSq(bend) > 1.0e-8f) {
            ik.usePole = true;
            ik.pole = mid + normalize(bend);
        }
        (void)solveTwoBoneIk(tgt, dst, targetModel_, l.root, l.mid, l.end, ik);
    }
}

}  // namespace cykine
