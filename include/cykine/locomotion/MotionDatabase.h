// CyKine — Motion matching feature database (dimension-major, normalized,
// SIMD friendly) built by CyKine::Cook (MotionDbBuilder).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Feature vector (27 dims, character / root-reference space, Y up, +Z forward):
//   [0..5]   left / right foot positions
//   [6..11]  left / right foot velocities
//   [12..14] hip (pelvis) velocity
//   [15..20] future root trajectory positions (xz) at t + {0.2, 0.5, 1.0} s
//   [21..26] future root facing directions (xz) at the same times
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "cykine/core/Memory.h"
#include "cykine/core/Status.h"

namespace cykine {

inline constexpr uint32_t kMotionFeatureDims = 27;
inline constexpr uint32_t kMotionTrajectoryPoints = 3;

enum class MotionFeatureGroup : uint32_t {
    FootPositions = 0,
    FootVelocities,
    HipVelocity,
    TrajectoryPositions,
    TrajectoryDirections,
    Count
};
inline constexpr uint32_t kMotionFeatureGroupCount = static_cast<uint32_t>(MotionFeatureGroup::Count);

struct MotionFeatureGroupRange {
    uint32_t begin;
    uint32_t count;
};
inline constexpr MotionFeatureGroupRange kMotionFeatureGroups[kMotionFeatureGroupCount] = {
    {0, 6}, {6, 6}, {12, 3}, {15, 6}, {21, 6}};

struct MotionFeatureWeights {
    float group[kMotionFeatureGroupCount] = {0.75f, 1.0f, 1.0f, 1.0f, 1.5f};
};

struct MotionDatabaseEntry {
    uint32_t clip = 0;
    uint32_t frame = 0;
    float time = 0.0f;
    uint32_t valid = 1;  // 0: excluded (non-looping clip end without future trajectory)
};

class MotionDatabase {
public:
    uint32_t entryCount() const { return static_cast<uint32_t>(entries_.size()); }
    uint32_t dims() const { return kMotionFeatureDims; }
    /// Padded row count (multiple of 16) = stride between feature dimensions.
    uint32_t rowStride() const { return rowStride_; }
    float sampleRate() const { return sampleRate_; }
    const float* trajectoryTimes() const { return trajectoryTimes_; }
    const float* featuresDimMajor() const { return features_.data(); }
    float feature(uint32_t entry, uint32_t dim) const { return features_[static_cast<size_t>(dim) * rowStride_ + entry]; }
    const MotionDatabaseEntry& entry(uint32_t i) const { return entries_[i]; }
    std::span<const MotionDatabaseEntry> entries() const { return entries_; }
    uint32_t clipCount() const { return static_cast<uint32_t>(clipFirst_.size()); }
    uint32_t clipFirstEntry(uint32_t clip) const { return clipFirst_[clip]; }
    uint32_t clipEntryCount(uint32_t clip) const { return clipCount_[clip]; }
    const float* mean() const { return mean_; }
    const float* scale() const { return scale_; }
    const MotionFeatureWeights& defaultWeights() const { return weights_; }

    /// Raw feature vector -> normalized (same space as featuresDimMajor()).
    void normalize(const float* raw, float* out) const;
    /// Normalized feature row of an entry.
    void row(uint32_t entry, float* outNormalized) const;
    /// Entry closest in time to (clip, time).
    uint32_t findEntry(uint32_t clip, float time) const;

    // Construction (used by MotionDbBuilder / codec).
    Status assign(float sampleRate, const float trajectoryTimes[3], std::vector<MotionDatabaseEntry> entries,
                  std::vector<uint32_t> clipFirst, std::vector<uint32_t> clipCount, const float* rawFeaturesRowMajor,
                  const MotionFeatureWeights& weights);
    Status assignNormalized(float sampleRate, const float trajectoryTimes[3], std::vector<MotionDatabaseEntry> entries,
                            std::vector<uint32_t> clipFirst, std::vector<uint32_t> clipCount,
                            const float* normalizedDimMajor, uint32_t rowStride, const float* mean,
                            const float* scale, const MotionFeatureWeights& weights);

    Status encode(std::vector<uint8_t>& out) const;
    Status decode(std::span<const uint8_t> bytes);

private:
    std::vector<MotionDatabaseEntry> entries_;
    std::vector<uint32_t> clipFirst_;
    std::vector<uint32_t> clipCount_;
    AlignedArray<float> features_;
    uint32_t rowStride_ = 0;
    float sampleRate_ = 30.0f;
    float trajectoryTimes_[kMotionTrajectoryPoints] = {0.2f, 0.5f, 1.0f};
    float mean_[kMotionFeatureDims] = {};
    float scale_[kMotionFeatureDims] = {};
    MotionFeatureWeights weights_{};
};

}  // namespace cykine
