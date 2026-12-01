// CyKine — Morph targets + FACS / ARKit (52 channels) facial rig: clip curve
// binding, procedural overrides (blink, visemes from CyPhonyr), channel ->
// target mapping, combination correctives and jaw/eye bone drivers.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <string>
#include <vector>

#include "cykine/clip/AnimClip.h"
#include "cykine/core/Hash.h"
#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/skeleton/Pose.h"

namespace cykine {

inline constexpr cysokl::u32 kArkitBlendshapeCount = 52;
/// ARKit blendshape names (FACS-like), index 0..51.
const char* arkitBlendshapeName(cysokl::u32 index);

/// Sparse morph target (position + normal deltas on a subset of vertices).
struct MorphTarget {
    std::string name;
    CurveId id{};
    std::vector<cysokl::u32> vertices;
    std::vector<cyskalyr::Vec3> positionDeltas;
    std::vector<cyskalyr::Vec3> normalDeltas;  // optional (empty or same size)
};

class MorphTargetSet {
public:
    Status add(MorphTarget target, cysokl::u32 vertexCount);
    cysokl::u32 count() const { return static_cast<cysokl::u32>(targets_.size()); }
    cysokl::u32 vertexCount() const { return vertexCount_; }
    const MorphTarget& target(cysokl::u32 i) const { return targets_[i]; }
    cysokl::i32 find(CurveId id) const;
    /// out = base + sum_i weights[i] * delta_i (CPU reference of the GPU morph pass). Zero allocation.
    void apply(std::span<const cyskalyr::Vec3> basePositions, const float* weights, std::span<cyskalyr::Vec3> outPositions,
               float minWeight = 1.0e-4f) const;

    Status encode(std::vector<cysokl::u8>& out) const;
    Status decode(std::span<const cysokl::u8> bytes);

private:
    std::vector<MorphTarget> targets_;
    cysokl::u32 vertexCount_ = 0;
};

struct FacsMapping {
    cysokl::u32 channel = 0;  // FACS channel index
    cysokl::u32 target = 0;   // morph target index
    float weight = 1.0f;
};

/// target += product(channelA, channelB) * weight (e.g. jawOpen x mouthClose).
struct FacsCorrective {
    cysokl::u32 channelA = 0;
    cysokl::u32 channelB = 0;
    cysokl::u32 target = 0;
    float weight = 1.0f;
};

/// Rotates `bone` around `axis` (local) by channel * angleAtOne (jaw, eyes...).
struct FacialBoneDriver {
    cysokl::u32 channel = 0;
    cysokl::u32 bone = 0;
    cyskalyr::Vec3 axis{1, 0, 0};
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

    cysokl::u32 channelCount() const { return static_cast<cysokl::u32>(channelIds_.size()); }
    cysokl::i32 findChannel(CurveId id) const;
    /// Builds the curve -> channel binding of a clip (call once per clip, not per frame).
    Status bindClip(const AnimClip& clip, std::vector<cysokl::i32>& outBinding) const;

    /// Procedural override (lerp between animated value and `value` by `weight`).
    void setOverride(cysokl::u32 channel, float value, float weight);
    void clearOverrides();

    /// curveValues: clip curve values (ClipSampler::sampleCurves), binding from bindClip().
    /// Produces channel values and morph target weights. Zero allocation.
    void evaluate(std::span<const float> curveValues, std::span<const cysokl::i32> binding, MorphWeights& targetWeights);
    /// Applies bone drivers (jaw / eyes) to a local pose.
    void applyBoneDrivers(LocalPose& local) const;

    float channelValue(cysokl::u32 c) const { return channels_[c]; }

private:
    std::vector<CurveId> channelIds_;
    std::vector<float> channels_;
    std::vector<float> overrideValue_;
    std::vector<float> overrideWeight_;
    std::vector<FacsMapping> mappings_;
    std::vector<FacsCorrective> correctives_;
    std::vector<FacialBoneDriver> drivers_;
    cysokl::u32 targetCount_ = 0;
};

}  // namespace cykine
