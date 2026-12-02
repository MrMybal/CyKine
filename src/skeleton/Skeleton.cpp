// CyKine — Skeleton construction (topological sort, bind pose, LOD validation).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/skeleton/Skeleton.h"
#include "core/Trace.h"

#include <algorithm>

namespace cykine {

Status Skeleton::build(std::span<const BoneDesc> bones, Skeleton& out, std::vector<cysokl::u16>* remap) {
    CYKINE_TRACE_SCOPE("CyKine.Skeleton::build");
    const cysokl::usize n = bones.size();
    if (n == 0 || n > kMaxBones) {
        return Status::InvalidArgument;
    }
    for (cysokl::usize i = 0; i < n; ++i) {
        if (bones[i].parent >= static_cast<cysokl::i32>(n) || bones[i].parent == static_cast<cysokl::i32>(i)) {
            return Status::InvalidArgument;
        }
    }
    // Stable topological order: repeatedly emit bones whose parent is emitted.
    std::vector<cysokl::i32> sortedOf(n, -1);
    std::vector<cysokl::u32> order;
    order.reserve(n);
    std::vector<cysokl::u8> emitted(n, 0);
    while (order.size() < n) {
        bool progress = false;
        for (cysokl::usize i = 0; i < n; ++i) {
            if (emitted[i] != 0) {
                continue;
            }
            const cysokl::i32 p = bones[i].parent;
            if (p < 0 || emitted[static_cast<cysokl::usize>(p)] != 0) {
                sortedOf[i] = static_cast<cysokl::i32>(order.size());
                order.push_back(static_cast<cysokl::u32>(i));
                emitted[i] = 1;
                progress = true;
            }
        }
        if (!progress) {
            return Status::InvalidArgument;  // cycle
        }
    }

    Skeleton s;
    s.parents_.resize(n);
    s.names_.resize(n);
    s.ids_.resize(n);
    s.bindLocal_.resize(n);
    s.maxLod_.resize(n);
    for (cysokl::usize k = 0; k < n; ++k) {
        const BoneDesc& b = bones[order[k]];
        s.parents_[k] = b.parent < 0 ? kNoParent : static_cast<cysokl::i16>(sortedOf[static_cast<cysokl::usize>(b.parent)]);
        s.names_[k] = b.name;
        s.ids_[k] = BoneId(std::string_view(b.name));
        cyskalyr::Transform t = b.bindLocal;
        t.rotation = cyskalyr::normalizeOr(t.rotation, cyskalyr::Quat::identity(), kUnitEpsilon);
        s.bindLocal_[k] = t;
        cysokl::u8 lod = b.maxLod < kMaxLodLevels ? b.maxLod : static_cast<cysokl::u8>(kMaxLodLevels - 1);
        if (s.parents_[k] >= 0) {
            lod = std::min(lod, s.maxLod_[static_cast<cysokl::usize>(s.parents_[k])]);  // children never outlive parents
        }
        s.maxLod_[k] = lod;
    }
    // Duplicate names are rejected (ids must be unique).
    for (cysokl::usize a = 0; a < n; ++a) {
        for (cysokl::usize b = a + 1; b < n; ++b) {
            if (s.ids_[a] == s.ids_[b]) {
                return Status::InvalidArgument;
            }
        }
    }
    s.soaStride_ = roundUp(static_cast<cysokl::u32>(n), kSoaPadding);
    s.computeDerived();
    if (remap != nullptr) {
        remap->resize(n);
        for (cysokl::usize i = 0; i < n; ++i) {
            (*remap)[i] = static_cast<cysokl::u16>(sortedOf[i]);
        }
    }
    out = std::move(s);
    return Status::Ok;
}

void Skeleton::computeDerived() {
    const cysokl::u32 n = boneCount();
    (void)bindModel_.resize(n);
    (void)inverseBind_.resize(n);
    depth_.assign(n, 0);
    extent_.assign(n, 0.0f);
    for (cysokl::u32 i = 0; i < n; ++i) {
        const cyskalyr::Mat3x4 local = bindLocal_[i].toMat3x4();
        const cysokl::i16 p = parents_[i];
        bindModel_[i] = p < 0 ? local : ((bindModel_[static_cast<cysokl::u32>(p)]) * local);
        inverseBind_[i] = affineInverseOrZero(bindModel_[i]);
        depth_[i] = p < 0 ? 0 : depth_[static_cast<cysokl::u32>(p)] + 1;
    }
    // Descendant extent: walk every bone up to the root (O(n * depth)).
    for (cysokl::u32 i = 0; i < n; ++i) {
        const cyskalyr::Vec3 pos = bindModel_[i].translation();
        cysokl::i32 a = parents_[i];
        while (a >= 0) {
            const float d = distance(pos, (bindModel_[static_cast<cysokl::u32>(a)]).translation());
            extent_[static_cast<cysokl::u32>(a)] = std::max(extent_[static_cast<cysokl::u32>(a)], d);
            a = parents_[static_cast<cysokl::u32>(a)];
        }
    }
}

cysokl::i32 Skeleton::findBone(BoneId id) const {
    for (cysokl::u32 i = 0; i < boneCount(); ++i) {
        if (ids_[i] == id) {
            return static_cast<cysokl::i32>(i);
        }
    }
    return -1;
}

cysokl::u32 Skeleton::lodBoneCount(cysokl::u32 lod) const {
    cysokl::u32 c = 0;
    for (const cysokl::u8 l : maxLod_) {
        c += (lod <= l) ? 1u : 0u;
    }
    return c;
}

bool Skeleton::isAncestorOrSelf(cysokl::u32 ancestor, cysokl::u32 bone) const {
    cysokl::i32 b = static_cast<cysokl::i32>(bone);
    while (b >= 0) {
        if (static_cast<cysokl::u32>(b) == ancestor) {
            return true;
        }
        b = parents_[static_cast<cysokl::u32>(b)];
    }
    return false;
}

Status Skeleton::setInverseBindModels(std::span<const cyskalyr::Mat3x4> inverseBind) {
    if (inverseBind.size() != boneCount()) {
        return Status::InvalidArgument;
    }
    for (cysokl::u32 i = 0; i < boneCount(); ++i) {
        inverseBind_[i] = inverseBind[i];
    }
    return Status::Ok;
}

}  // namespace cykine
