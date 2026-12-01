// CyKine — Morph targets + FACS / ARKit (52 channels) facial rig: clip curve
// binding, procedural overrides (blink, visemes from CyPhonyr), channel ->
// target mapping, combination correctives and jaw/eye bone drivers.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cykine/clip/AnimClip.h"
#include "cykine/core/Hash.h"
#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/skeleton/Pose.h"

namespace cykine {

inline constexpr uint32_t kArkitBlendshapeCount = 52;
/// ARKit blendshape names (FACS-like), index 0..51.
const char* arkitBlendshapeName(uint32_t index);

/// Sparse morph target (position + normal deltas on a subset of vertices).
struct MorphTarget {
    std::string name;
    CurveId id{};
    std::vector<uint32_t> vertices;
    std::vector<Vec3> positionDeltas;
    std::vector<Vec3> normalDeltas;  // optional (empty or same size)
};

class MorphTargetSet {
public:
    Status add(MorphTarget target, uint32_t vertexCount);
    uint32_t count() const { return static_cast<uint32_t>(targets_.size()); }
    uint32_t vertexCount() const { return vertexCount_; }
    const MorphTarget& target(uint32_t i) const { return targets_[i]; }
    int32_t find(CurveId id) const;
    /// out = base + sum_i weights[i] * delta_i (CPU reference of the GPU morph pass). Zero allocation.
    void apply(std::span<const Vec3> basePositions, const float* weights, std::span<Vec3> outPositions,
               float minWeight = 1.0e-4f) const;

    Status encode(std::vector<uint8_t>& out) const;
    Status decode(std::span<const uint8_t> bytes);

private:
    std::vector<MorphTarget> targets_;
    uint32_t vertexCount_ = 0;
};

struct FacsMapping {
    uint32_t channel = 0;  // FACS channel index
    uint32_t target = 0;   // morph target index
    float weight = 1.0f;
};

/// target += product(channelA, channelB) * weight (e.g. jawOpen x mouthClose).
struct FacsCorrective {
    uint32_t channelA = 0;
    uint32_t channelB = 0;
    uint32_t target = 0;
    float weight = 1.0f;
};

/// Rotates `bone` around `axis` (local) by channel * angleAtOne (jaw, eyes...).
struct FacialBoneDriver {
    uint32_t channel = 0;
    uint32_t bone = 0;
    Vec3 axis{1, 0, 0};
    float angleAtOne = 0.35f;
};

struct FacialRigDesc {
    std::vector<std::string> channels;  // FACS channel names (default: ARKit 52)
    std::vector<FacsMapping> mappings;  // empty: map channels to same-named targets
    std::vector<FacsCorrective> correctives;
    std::vector<FacialBoneDriver> boneDrivers;
};

class FacialRig {
public:
    Status create(const FacialRigDesc& desc, const MorphTargetSet& targets);

    uint32_t channelCount() const { return static_cast<uint32_t>(channelIds_.size()); }
    int32_t findChannel(CurveId id) const;
    /// Builds the curve -> channel binding of a clip (call once per clip, not per frame).
    Status bindClip(const AnimClip& clip, std::vector<int32_t>& outBinding) const;

    /// Procedural override (lerp between animated value and `value` by `weight`).
    void setOverride(uint32_t channel, float value, float weight);
    void clearOverrides();

    /// curveValues: clip curve values (ClipSampler::sampleCurves), binding from bindClip().
    /// Produces channel values and morph target weights. Zero allocation.
    void evaluate(std::span<const float> curveValues, std::span<const int32_t> binding, MorphWeights& targetWeights);
    /// Applies bone drivers (jaw / eyes) to a local pose.
    void applyBoneDrivers(LocalPose& local) const;

    float channelValue(uint32_t c) const { return channels_[c]; }

private:
    std::vector<CurveId> channelIds_;
    std::vector<float> channels_;
    std::vector<float> overrideValue_;
    std::vector<float> overrideWeight_;
    std::vector<FacsMapping> mappings_;
    std::vector<FacsCorrective> correctives_;
    std::vector<FacialBoneDriver> drivers_;
    uint32_t targetCount_ = 0;
};

}  // namespace cykine
