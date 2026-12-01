// CyKine — Topologically sorted skeleton (parents before children), bind pose,
// inverse bind matrices and hierarchical LOD masks.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cykine/core/Hash.h"
#include "cykine/core/Memory.h"
#include "cykine/core/Status.h"
#include "cykine/core/Types.h"

namespace cykine {

inline constexpr uint32_t kMaxBones = 4096;
inline constexpr int16_t kNoParent = -1;
/// SoA stream padding (lanes): multiple of the widest ISA (AVX-512 = 16 floats).
inline constexpr uint32_t kSoaPadding = 16;
inline constexpr uint32_t kMaxLodLevels = 8;

struct BoneDesc {
    std::string name;
    int32_t parent = -1;         // index in the *input* array, -1 for roots
    Transform bindLocal{};       // bind pose relative to the parent
    uint8_t maxLod = kMaxLodLevels - 1;  // bone evaluated for lod <= maxLod
};

class Skeleton {
public:
    /// Builds a skeleton; input order is arbitrary, output is topologically
    /// sorted (stable). `remap` (optional) receives input index -> sorted index.
    static Status build(std::span<const BoneDesc> bones, Skeleton& out, std::vector<uint16_t>* remap = nullptr);

    uint32_t boneCount() const { return static_cast<uint32_t>(parents_.size()); }
    /// Padded SoA lane count (multiple of kSoaPadding).
    uint32_t soaStride() const { return soaStride_; }

    int16_t parent(uint32_t bone) const { return parents_[bone]; }
    std::span<const int16_t> parents() const { return parents_; }
    const std::string& boneName(uint32_t bone) const { return names_[bone]; }
    BoneId boneId(uint32_t bone) const { return ids_[bone]; }
    /// Returns -1 when not found.
    int32_t findBone(BoneId id) const;
    int32_t findBone(std::string_view name) const { return findBone(BoneId(name)); }

    const Transform& bindLocal(uint32_t bone) const { return bindLocal_[bone]; }
    std::span<const Transform> bindLocals() const { return bindLocal_; }
    const Mat3x4& bindModel(uint32_t bone) const { return bindModel_[bone]; }
    std::span<const Mat3x4> bindModels() const { return bindModel_.span(); }
    const Mat3x4& inverseBindModel(uint32_t bone) const { return inverseBind_[bone]; }
    std::span<const Mat3x4> inverseBindModels() const { return inverseBind_.span(); }

    /// Highest LOD at which the bone is still evaluated (children <= parent).
    uint8_t boneMaxLod(uint32_t bone) const { return maxLod_[bone]; }
    /// Number of bones evaluated at `lod`.
    uint32_t lodBoneCount(uint32_t lod) const;

    /// Depth in the hierarchy (roots = 0).
    uint32_t depth(uint32_t bone) const { return depth_[bone]; }
    /// Max bind-space distance from the bone origin to any descendant origin.
    float descendantExtent(uint32_t bone) const { return extent_[bone]; }
    /// True when `ancestor` is `bone` or one of its ancestors.
    bool isAncestorOrSelf(uint32_t ancestor, uint32_t bone) const;

    /// Overrides the per-bone inverse bind matrices (e.g. from a glTF skin).
    Status setInverseBindModels(std::span<const Mat3x4> inverseBind);

private:
    void computeDerived();

    std::vector<int16_t> parents_;
    std::vector<std::string> names_;
    std::vector<BoneId> ids_;
    std::vector<Transform> bindLocal_;
    std::vector<uint8_t> maxLod_;
    std::vector<uint32_t> depth_;
    std::vector<float> extent_;
    AlignedArray<Mat3x4> bindModel_;
    AlignedArray<Mat3x4> inverseBind_;
    uint32_t soaStride_ = 0;
};

}  // namespace cykine
