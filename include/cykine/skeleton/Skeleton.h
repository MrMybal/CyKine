// CyKine — Topologically sorted skeleton (parents before children), bind pose,
// inverse bind matrices and hierarchical LOD masks.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cykine/core/Hash.h"
#include "cykine/core/Memory.h"
#include "cykine/core/Status.h"
#include "cykine/core/Types.h"

namespace cykine {

inline constexpr cysokl::u32 kMaxBones = 4096;
inline constexpr cysokl::i16 kNoParent = -1;
/// SoA stream padding (lanes): multiple of the widest ISA (AVX-512 = 16 floats).
inline constexpr cysokl::u32 kSoaPadding = 16;
inline constexpr cysokl::u32 kMaxLodLevels = 8;

struct BoneDesc {
    std::string name;
    cysokl::i32 parent = -1;         // index in the *input* array, -1 for roots
    cyskalyr::Transform bindLocal{};       // bind pose relative to the parent
    cysokl::u8 maxLod = kMaxLodLevels - 1;  // bone evaluated for lod <= maxLod
};

class Skeleton {
public:
    /// Builds a skeleton; input order is arbitrary, output is topologically
    /// sorted (stable). `remap` (optional) receives input index -> sorted index.
    static Status build(std::span<const BoneDesc> bones, Skeleton& out, std::vector<cysokl::u16>* remap = nullptr);

    cysokl::u32 boneCount() const { return static_cast<cysokl::u32>(parents_.size()); }
    /// Padded SoA lane count (multiple of kSoaPadding).
    cysokl::u32 soaStride() const { return soaStride_; }

    cysokl::i16 parent(cysokl::u32 bone) const { return parents_[bone]; }
    std::span<const cysokl::i16> parents() const { return parents_; }
    const std::string& boneName(cysokl::u32 bone) const { return names_[bone]; }
    BoneId boneId(cysokl::u32 bone) const { return ids_[bone]; }
    /// Returns -1 when not found.
    cysokl::i32 findBone(BoneId id) const;
    cysokl::i32 findBone(std::string_view name) const { return findBone(BoneId(name)); }

    const cyskalyr::Transform& bindLocal(cysokl::u32 bone) const { return bindLocal_[bone]; }
    std::span<const cyskalyr::Transform> bindLocals() const { return bindLocal_; }
    const cyskalyr::Mat3x4& bindModel(cysokl::u32 bone) const { return bindModel_[bone]; }
    std::span<const cyskalyr::Mat3x4> bindModels() const { return bindModel_.span(); }
    const cyskalyr::Mat3x4& inverseBindModel(cysokl::u32 bone) const { return inverseBind_[bone]; }
    std::span<const cyskalyr::Mat3x4> inverseBindModels() const { return inverseBind_.span(); }

    /// Highest LOD at which the bone is still evaluated (children <= parent).
    cysokl::u8 boneMaxLod(cysokl::u32 bone) const { return maxLod_[bone]; }
    /// Number of bones evaluated at `lod`.
    cysokl::u32 lodBoneCount(cysokl::u32 lod) const;

    /// Depth in the hierarchy (roots = 0).
    cysokl::u32 depth(cysokl::u32 bone) const { return depth_[bone]; }
    /// Max bind-space distance from the bone origin to any descendant origin.
    float descendantExtent(cysokl::u32 bone) const { return extent_[bone]; }
    /// True when `ancestor` is `bone` or one of its ancestors.
    bool isAncestorOrSelf(cysokl::u32 ancestor, cysokl::u32 bone) const;

    /// Overrides the per-bone inverse bind matrices (e.g. from a glTF skin).
    Status setInverseBindModels(std::span<const cyskalyr::Mat3x4> inverseBind);

private:
    void computeDerived();

    std::vector<cysokl::i16> parents_;
    std::vector<std::string> names_;
    std::vector<BoneId> ids_;
    std::vector<cyskalyr::Transform> bindLocal_;
    std::vector<cysokl::u8> maxLod_;
    std::vector<cysokl::u32> depth_;
    std::vector<float> extent_;
    AlignedArray<cyskalyr::Mat3x4> bindModel_;
    AlignedArray<cyskalyr::Mat3x4> inverseBind_;
    cysokl::u32 soaStride_ = 0;
};

}  // namespace cykine
