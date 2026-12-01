// CyKine — SIMD motion matching search + controller with automatic
// inertialization on database jumps, and a critically damped trajectory predictor.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <vector>

#include "cykine/clip/AnimClip.h"
#include "cykine/clip/ClipSampler.h"
#include "cykine/graph/Inertializer.h"
#include "cykine/locomotion/MotionDatabase.h"
#include "cykine/skeleton/Pose.h"

namespace cykine {

struct MotionMatchSettings {
    float searchInterval = 0.1f;     // seconds between forced searches
    float continuationBias = 0.05f;  // cost bonus kept by the playing sequence
    cysokl::u32 minJumpFrames = 8;      // ignore candidates this close in the same clip
    float blendTime = 0.25f;         // inertialization time on jumps
    float trajectoryHalflife = 0.1f; // desired-velocity spring halflife (responsiveness)
    MotionFeatureWeights weights{};
    bool useDatabaseWeights = true;
};

struct MotionMatchResult {
    cysokl::u32 entry = 0;
    float cost = 0.0f;
    bool found = false;
};

class MotionMatcher {
public:
    Status create(const MotionDatabase& database, const MotionMatchSettings& settings);
    /// Best entry for a *normalized* query; `exclude` (>= 0) rejects candidates
    /// within minJumpFrames of that entry in the same clip. Zero allocation.
    MotionMatchResult search(const float* normalizedQuery, cysokl::i32 exclude = -1) const;
    /// Weighted squared distance of one entry to a normalized query.
    float cost(cysokl::u32 entry, const float* normalizedQuery) const;
    const MotionDatabase& database() const { return *database_; }
    const float* dimWeights() const { return weights_; }

private:
    const MotionDatabase* database_ = nullptr;
    MotionMatchSettings settings_{};
    float weights_[kMotionFeatureDims] = {};
};

/// Critically damped spring trajectory prediction (character space, xz).
struct TrajectoryPrediction {
    cyskalyr::Vec2 positions[kMotionTrajectoryPoints]{};
    cyskalyr::Vec2 directions[kMotionTrajectoryPoints]{};
};
TrajectoryPrediction predictTrajectory(cyskalyr::Vec2 currentVelocity, cyskalyr::Vec2 desiredVelocity, cyskalyr::Vec2 currentFacing,
                                       cyskalyr::Vec2 desiredFacing, float halflife, const float times[kMotionTrajectoryPoints]);

/// Self-contained motion matching locomotion controller.
class MotionMatchingController {
public:
    Status create(const Skeleton& skeleton, const MotionDatabase& database, std::span<const AnimClip* const> clips,
                  const MotionMatchSettings& settings, cysokl::u32 startEntry = 0);

    /// desiredVelocity / desiredFacing are in character space (xz, +Z forward).
    void update(float dt, cyskalyr::Vec2 desiredVelocity, cyskalyr::Vec2 desiredFacing);
    /// Evaluates the current pose (inertialized after jumps). Zero allocation.
    void evaluate(LocalPose& out);

    cysokl::u32 currentClip() const { return clip_; }
    float currentTime() const { return time_; }
    cysokl::u32 currentEntry() const { return entry_; }
    cysokl::u32 jumpCount() const { return jumps_; }
    bool jumpedThisFrame() const { return jumped_; }
    const cyskalyr::Transform& rootMotionDelta() const { return rootDelta_; }
    float lastCost() const { return lastCost_; }
    /// Builds the normalized query (pose part from the playing entry + trajectory).
    void buildQuery(cyskalyr::Vec2 desiredVelocity, cyskalyr::Vec2 desiredFacing, float* normalizedOut) const;

private:
    const Skeleton* skeleton_ = nullptr;
    const MotionDatabase* database_ = nullptr;
    std::vector<const AnimClip*> clips_;
    MotionMatchSettings settings_{};
    MotionMatcher matcher_;
    ClipSampler sampler_;
    Inertializer inertializer_;
    LocalPose history_[2];
    bool historyValid_ = false;
    bool pendingJump_ = false;
    bool jumped_ = false;
    cysokl::u32 clip_ = 0;
    float time_ = 0.0f;
    cysokl::u32 entry_ = 0;
    cysokl::u32 jumps_ = 0;
    float sinceSearch_ = 0.0f;
    float lastDt_ = 1.0f / 60.0f;
    float lastCost_ = 0.0f;
    cyskalyr::Vec2 velocity_{};
    cyskalyr::Transform rootDelta_{};
};

}  // namespace cykine
