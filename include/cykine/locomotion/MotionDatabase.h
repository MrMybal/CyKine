// CyKine — Motion matching feature database (dimension-major, normalized,
// SIMD friendly) built by CyKine::Cook (MotionDbBuilder).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Feature vector (27 dims, character / root-reference space, +Z up, +X forward, cm):
//   [0..5]   left / right foot positions
//   [6..11]  left / right foot velocities
//   [12..14] hip (pelvis) velocity
//   [15..20] future root trajectory positions (xy) at t + {0.2, 0.5, 1.0} s
//   [21..26] future root facing directions (xy) at the same times
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <vector>

#include "cykine/core/Memory.h"
#include "cykine/core/Status.h"

namespace cykine {

inline constexpr cysokl::u32 kMotionFeatureDims = 27;
inline constexpr cysokl::u32 kMotionTrajectoryPoints = 3;

enum class MotionFeatureGroup : cysokl::u32 {
    FootPositions = 0,
    FootVelocities,
    HipVelocity,
    TrajectoryPositions,
    TrajectoryDirections,
    Count
};
inline constexpr cysokl::u32 kMotionFeatureGroupCount = static_cast<cysokl::u32>(MotionFeatureGroup::Count);

struct MotionFeatureGroupRange {
    cysokl::u32 begin;
    cysokl::u32 count;
};
inline constexpr MotionFeatureGroupRange kMotionFeatureGroups[kMotionFeatureGroupCount] = {
    {0, 6}, {6, 6}, {12, 3}, {15, 6}, {21, 6}};

struct MotionFeatureWeights {
    float group[kMotionFeatureGroupCount] = {0.75f, 1.0f, 1.0f, 1.0f, 1.5f};
};

struct MotionDatabaseEntry {
    cysokl::u32 clip = 0;
    cysokl::u32 frame = 0;
    float time = 0.0f;
    cysokl::u32 valid = 1;  // 0: excluded (non-looping clip end without future trajectory)
};

class MotionDatabase {
public:
    cysokl::u32 entryCount() const { return static_cast<cysokl::u32>(entries_.size()); }
    cysokl::u32 dims() const { return kMotionFeatureDims; }
    /// Padded row count (multiple of 16) = stride between feature dimensions.
    cysokl::u32 rowStride() const { return rowStride_; }
    float sampleRate() const { return sampleRate_; }
    const float* trajectoryTimes() const { return trajectoryTimes_; }
    const float* featuresDimMajor() const { return features_.data(); }
    float feature(cysokl::u32 entry, cysokl::u32 dim) const { return features_[static_cast<cysokl::usize>(dim) * rowStride_ + entry]; }
    const MotionDatabaseEntry& entry(cysokl::u32 i) const { return entries_[i]; }
    std::span<const MotionDatabaseEntry> entries() const { return entries_; }
    cysokl::u32 clipCount() const { return static_cast<cysokl::u32>(clipFirst_.size()); }
    cysokl::u32 clipFirstEntry(cysokl::u32 clip) const { return clipFirst_[clip]; }
    cysokl::u32 clipEntryCount(cysokl::u32 clip) const { return clipCount_[clip]; }
    const float* mean() const { return mean_; }
    const float* scale() const { return scale_; }
    const MotionFeatureWeights& defaultWeights() const { return weights_; }

    /// Raw feature vector -> normalized (same space as featuresDimMajor()).
    void normalize(const float* raw, float* out) const;
    /// Normalized feature row of an entry.
    void row(cysokl::u32 entry, float* outNormalized) const;
    /// Entry closest in time to (clip, time).
    cysokl::u32 findEntry(cysokl::u32 clip, float time) const;

    // Construction (used by MotionDbBuilder / codec).
    Status assign(float sampleRate, const float trajectoryTimes[3], std::vector<MotionDatabaseEntry> entries,
                  std::vector<cysokl::u32> clipFirst, std::vector<cysokl::u32> clipCount, const float* rawFeaturesRowMajor,
                  const MotionFeatureWeights& weights);
    Status assignNormalized(float sampleRate, const float trajectoryTimes[3], std::vector<MotionDatabaseEntry> entries,
                            std::vector<cysokl::u32> clipFirst, std::vector<cysokl::u32> clipCount,
                            const float* normalizedDimMajor, cysokl::u32 rowStride, const float* mean,
                            const float* scale, const MotionFeatureWeights& weights);

    Status encode(std::vector<cysokl::u8>& out) const;
    Status decode(std::span<const cysokl::u8> bytes);

private:
    std::vector<MotionDatabaseEntry> entries_;
    std::vector<cysokl::u32> clipFirst_;
    std::vector<cysokl::u32> clipCount_;
    AlignedArray<float> features_;
    cysokl::u32 rowStride_ = 0;
    float sampleRate_ = 30.0f;
    float trajectoryTimes_[kMotionTrajectoryPoints] = {0.2f, 0.5f, 1.0f};
    float mean_[kMotionFeatureDims] = {};
    float scale_[kMotionFeatureDims] = {};
    MotionFeatureWeights weights_{};
};

}  // namespace cykine
