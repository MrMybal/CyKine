// CyKine — Retargeting between skeletons of different proportions / bind poses:
// model-space rotation transfer with bind-pose compensation, hips translation
// scaled by the leg-height ratio, optional IK correction of limb end effectors.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

struct RetargetBonePair {
    uint32_t source = 0;
    uint32_t target = 0;
};

/// Optional limb correction: the target end effector follows the scaled source end effector.
struct RetargetLimb {
    uint32_t root = 0;  // target skeleton indices
    uint32_t mid = 0;
    uint32_t end = 0;
};

struct RetargetSettings {
    uint32_t sourceHips = 0;
    uint32_t targetHips = 0;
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
    uint32_t mappedCount() const { return mapped_; }
    int32_t sourceOf(uint32_t targetBone) const { return sourceOf_[targetBone]; }
    const ModelPose& sourceModel() const { return sourceModel_; }
    const ModelPose& targetModel() const { return targetModel_; }

private:
    const Skeleton* source_ = nullptr;
    const Skeleton* target_ = nullptr;
    RetargetSettings settings_;
    std::vector<int32_t> sourceOf_;    // per target bone: source bone or -1
    std::vector<Quat> bindOffset_;     // inverse(srcBindModelRot) * tgtBindModelRot
    std::vector<Quat> targetModelRot_;
    std::vector<int32_t> limbSourceEnd_;
    ModelPose sourceModel_;
    ModelPose targetModel_;
    float scale_ = 1.0f;
    uint32_t mapped_ = 0;
};

}  // namespace cykine
