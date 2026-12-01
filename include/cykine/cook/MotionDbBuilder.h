// CyKine — Motion matching database precomputation (CyKine::Cook).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
#include <span>

#include "cykine/clip/AnimClip.h"
#include "cykine/locomotion/MotionDatabase.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

struct MotionDbSettings {
    uint32_t leftFoot = 0;
    uint32_t rightFoot = 0;
    uint32_t hip = 0;
    float trajectoryTimes[kMotionTrajectoryPoints] = {0.2f, 0.5f, 1.0f};
    float velocityDt = 1.0f / 60.0f;  // central difference half-step
    uint32_t frameStep = 1;           // index every N-th key frame
    MotionFeatureWeights weights{};
};

/// Computes raw features of a clip at a time (character space). Exposed for
/// query construction and tests.
void computeMotionFeatures(const Skeleton& skeleton, const AnimClip& clip, float time, const MotionDbSettings& settings,
                           float out[kMotionFeatureDims]);

Status buildMotionDatabase(const Skeleton& skeleton, std::span<const AnimClip* const> clips,
                           const MotionDbSettings& settings, MotionDatabase& out);

}  // namespace cykine
