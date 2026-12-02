// CyKine — Retargeting.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/skeleton/Retargeting.h"
#include "core/Trace.h"

#include <cyskalyr/core/Math.h>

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
    bindOffset_.assign(n, cyskalyr::Quat::identity());
    for (cysokl::u32 t = 0; t < n; ++t) {
        if (sourceOf_[t] < 0) {
            continue;
        }
        ++mapped_;
        const cysokl::u32 sb = static_cast<cysokl::u32>(sourceOf_[t]);
        const cyskalyr::Quat srcBind = cyskalyr::decompose(source.bindModel(sb)).transform.rotation;
        const cyskalyr::Quat tgtBind = cyskalyr::decompose(target.bindModel(t)).transform.rotation;
        cyskalyr::Quat align = cyskalyr::Quat::identity();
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
                const cyskalyr::Vec3 dt = target.bindModel(c).translation() - target.bindModel(t).translation();
                const cyskalyr::Vec3 ds = source.bindModel(sc).translation() - source.bindModel(sb).translation();
                if (cyskalyr::lengthSquared(dt) > 1.0e-6f && cyskalyr::lengthSquared(ds) > 1.0e-6f) {
                    align = cyskalyr::Quat::fromTo(cyskalyr::normalizeOr(dt, kNormalizeFallback, kLengthEpsilon), cyskalyr::normalizeOr(ds, kNormalizeFallback, kLengthEpsilon));
                }
                break;
            }
        }
        bindOffset_[t] = cyskalyr::normalizeOr(conjugate(srcBind) * align * tgtBind, cyskalyr::Quat::identity(), kUnitEpsilon);
    }
    const float srcH = source.bindModel(settings.sourceHips).translation().z;  // hip height (+Z up)
    const float tgtH = target.bindModel(settings.targetHips).translation().z;
    scale_ = settings.translationScale > 0.0f ? settings.translationScale
                                              : (cyskalyr::abs(srcH) > 1.0e-3f ? tgtH / srcH : 1.0f);
    targetModelRot_.assign(n, cyskalyr::Quat::identity());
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
    CYKINE_TRACE_SCOPE("CyKine.Retargeter::retarget");
    const Skeleton& src = *source_;
    const Skeleton& tgt = *target_;
    localToModel(src, srcLocal, sourceModel_);
    const cysokl::u32 n = tgt.boneCount();
    for (cysokl::u32 t = 0; t < n; ++t) {
        const cysokl::i16 p = tgt.parent(t);
        const cyskalyr::Quat parentRot = p < 0 ? cyskalyr::Quat::identity() : targetModelRot_[static_cast<cysokl::u32>(p)];
        cyskalyr::Transform local = tgt.bindLocal(t);
        if (sourceOf_[t] >= 0) {
            const cyskalyr::Quat srcRot = cyskalyr::decompose(sourceModel_[static_cast<cysokl::u32>(sourceOf_[t])]).transform.rotation;
            targetModelRot_[t] = cyskalyr::normalizeOr(srcRot * bindOffset_[t], cyskalyr::Quat::identity(), kUnitEpsilon);
            local.rotation = cyskalyr::normalizeOr(conjugate(parentRot) * targetModelRot_[t], cyskalyr::Quat::identity(), kUnitEpsilon);
            if (p < 0) {
                local.translation = srcLocal.translation(static_cast<cysokl::u32>(sourceOf_[t])) * scale_;  // root motion
            }
        } else {
            targetModelRot_[t] = cyskalyr::normalizeOr(parentRot * local.rotation, cyskalyr::Quat::identity(), kUnitEpsilon);
        }
        dst.set(t, local);
    }
    // Hips translation: source hips model position scaled, expressed in the target parent space.
    localToModel(tgt, dst, targetModel_);
    const cyskalyr::Vec3 hips = sourceModel_.position(settings_.sourceHips) * scale_;
    setModelPosition(tgt, dst, targetModel_, settings_.targetHips, hips);
    // Limb end effectors follow the scaled source effectors.
    for (cysokl::usize i = 0; i < settings_.ikLimbs.size(); ++i) {
        if (limbSourceEnd_[i] < 0) {
            continue;
        }
        const RetargetLimb& l = settings_.ikLimbs[i];
        TwoBoneIkSettings ik;
        ik.target = sourceModel_.position(static_cast<cysokl::u32>(limbSourceEnd_[i])) * scale_;
        const cyskalyr::Quat endRot = modelRotation(targetModel_, l.end);
        ik.alignEnd = true;
        ik.endRotation = endRot;
        const cyskalyr::Vec3 root = targetModel_.position(l.root);
        const cyskalyr::Vec3 mid = targetModel_.position(l.mid);
        const cyskalyr::Vec3 axis = cyskalyr::normalizeOr(targetModel_.position(l.end) - root, kNormalizeFallback, kLengthEpsilon);
        const cyskalyr::Vec3 bend = projectOnPlane(mid - root, axis);
        if (cyskalyr::lengthSquared(bend) > 1.0e-4f) {
            ik.usePole = true;
            ik.pole = mid + cyskalyr::normalizeOr(bend, kNormalizeFallback, kLengthEpsilon) * 100.0f;  // 1 m
        }
        (void)solveTwoBoneIk(tgt, dst, targetModel_, l.root, l.mid, l.end, ik);
    }
}

}  // namespace cykine
