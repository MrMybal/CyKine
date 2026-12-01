// CyKine — Retargeting between skeletons of different proportions / bind poses:
// model-space rotation transfer with bind-pose compensation, hips translation
// scaled by the leg-height ratio, optional IK correction of limb end effectors.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

struct RetargetBonePair {
    cysokl::u32 source = 0;
    cysokl::u32 target = 0;
};

/// Optional limb correction: the target end effector follows the scaled source end effector.
struct RetargetLimb {
    cysokl::u32 root = 0;  // target skeleton indices
    cysokl::u32 mid = 0;
    cysokl::u32 end = 0;
};

struct RetargetSettings {
    cysokl::u32 sourceHips = 0;
    cysokl::u32 targetHips = 0;
    float translationScale = 0.0f;  // 0 = auto (target hips bind height / source hips bind height)
    /// Compensates different bind poses (T-pose vs A-pose): bone directions
    /// toward the first mapped child are matched instead of bind-relative deltas.
    bool alignBindDirections = true;
    std::vector<RetargetLimb> ikLimbs;  // end effectors corrected to source positions * scale
};

class Retargeter {
public:
    /// `pairs` empty: automatic mapping by bone name.
    Status create(const Skeleton& source, const Skeleton& target, std::span<const RetargetBonePair> pairs,
                  const RetargetSettings& settings);
    /// Zero allocation.
    void retarget(const LocalPose& sourceLocal, LocalPose& targetLocal);

    float translationScale() const { return scale_; }
    cysokl::u32 mappedCount() const { return mapped_; }
    cysokl::i32 sourceOf(cysokl::u32 targetBone) const { return sourceOf_[targetBone]; }
    const ModelPose& sourceModel() const { return sourceModel_; }
    const ModelPose& targetModel() const { return targetModel_; }

private:
    const Skeleton* source_ = nullptr;
    const Skeleton* target_ = nullptr;
    RetargetSettings settings_;
    std::vector<cysokl::i32> sourceOf_;    // per target bone: source bone or -1
    std::vector<cyskalyr::Quat> bindOffset_;     // conjugate(srcBindModelRot) * tgtBindModelRot
    std::vector<cyskalyr::Quat> targetModelRot_;
    std::vector<cysokl::i32> limbSourceEnd_;
    ModelPose sourceModel_;
    ModelPose targetModel_;
    float scale_ = 1.0f;
    cysokl::u32 mapped_ = 0;
};

}  // namespace cykine
