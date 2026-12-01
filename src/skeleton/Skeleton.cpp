// CyKine — Skeleton construction (topological sort, bind pose, LOD validation).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/skeleton/Skeleton.h"

#include <algorithm>

namespace cykine {

Status Skeleton::build(std::span<const BoneDesc> bones, Skeleton& out, std::vector<uint16_t>* remap) {
    const size_t n = bones.size();
    if (n == 0 || n > kMaxBones) {
        return Status::InvalidArgument;
    }
    for (size_t i = 0; i < n; ++i) {
        if (bones[i].parent >= static_cast<int32_t>(n) || bones[i].parent == static_cast<int32_t>(i)) {
            return Status::InvalidArgument;
        }
    }
    // Stable topological order: repeatedly emit bones whose parent is emitted.
    std::vector<int32_t> sortedOf(n, -1);
    std::vector<uint32_t> order;
    order.reserve(n);
    std::vector<uint8_t> emitted(n, 0);
    while (order.size() < n) {
        bool progress = false;
        for (size_t i = 0; i < n; ++i) {
            if (emitted[i] != 0) {
                continue;
            }
            const int32_t p = bones[i].parent;
            if (p < 0 || emitted[static_cast<size_t>(p)] != 0) {
                sortedOf[i] = static_cast<int32_t>(order.size());
                order.push_back(static_cast<uint32_t>(i));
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
    for (size_t k = 0; k < n; ++k) {
        const BoneDesc& b = bones[order[k]];
        s.parents_[k] = b.parent < 0 ? kNoParent : static_cast<int16_t>(sortedOf[static_cast<size_t>(b.parent)]);
        s.names_[k] = b.name;
        s.ids_[k] = BoneId(std::string_view(b.name));
        Transform t = b.bindLocal;
        t.rotation = normalize(t.rotation);
        s.bindLocal_[k] = t;
        uint8_t lod = b.maxLod < kMaxLodLevels ? b.maxLod : static_cast<uint8_t>(kMaxLodLevels - 1);
        if (s.parents_[k] >= 0) {
            lod = std::min(lod, s.maxLod_[static_cast<size_t>(s.parents_[k])]);  // children never outlive parents
        }
        s.maxLod_[k] = lod;
    }
    // Duplicate names are rejected (ids must be unique).
    for (size_t a = 0; a < n; ++a) {
        for (size_t b = a + 1; b < n; ++b) {
            if (s.ids_[a] == s.ids_[b]) {
                return Status::InvalidArgument;
            }
        }
    }
    s.soaStride_ = roundUp(static_cast<uint32_t>(n), kSoaPadding);
    s.computeDerived();
    if (remap != nullptr) {
        remap->resize(n);
        for (size_t i = 0; i < n; ++i) {
            (*remap)[i] = static_cast<uint16_t>(sortedOf[i]);
        }
    }
    out = std::move(s);
    return Status::Ok;
}

void Skeleton::computeDerived() {
    const uint32_t n = boneCount();
    (void)bindModel_.resize(n);
    (void)inverseBind_.resize(n);
    depth_.assign(n, 0);
    extent_.assign(n, 0.0f);
    for (uint32_t i = 0; i < n; ++i) {
        const Mat3x4 local = toMat3x4(bindLocal_[i]);
        const int16_t p = parents_[i];
        bindModel_[i] = p < 0 ? local : mul(bindModel_[static_cast<uint32_t>(p)], local);
        inverseBind_[i] = inverseAffine(bindModel_[i]);
        depth_[i] = p < 0 ? 0 : depth_[static_cast<uint32_t>(p)] + 1;
    }
    // Descendant extent: walk every bone up to the root (O(n * depth)).
    for (uint32_t i = 0; i < n; ++i) {
        const Vec3 pos = translationOf(bindModel_[i]);
        int32_t a = parents_[i];
        while (a >= 0) {
            const float d = distance(pos, translationOf(bindModel_[static_cast<uint32_t>(a)]));
            extent_[static_cast<uint32_t>(a)] = std::max(extent_[static_cast<uint32_t>(a)], d);
            a = parents_[static_cast<uint32_t>(a)];
        }
    }
}

int32_t Skeleton::findBone(BoneId id) const {
    for (uint32_t i = 0; i < boneCount(); ++i) {
        if (ids_[i] == id) {
            return static_cast<int32_t>(i);
        }
    }
    return -1;
}

uint32_t Skeleton::lodBoneCount(uint32_t lod) const {
    uint32_t c = 0;
    for (const uint8_t l : maxLod_) {
        c += (lod <= l) ? 1u : 0u;
    }
    return c;
}

bool Skeleton::isAncestorOrSelf(uint32_t ancestor, uint32_t bone) const {
    int32_t b = static_cast<int32_t>(bone);
    while (b >= 0) {
        if (static_cast<uint32_t>(b) == ancestor) {
            return true;
        }
        b = parents_[static_cast<uint32_t>(b)];
    }
    return false;
}

Status Skeleton::setInverseBindModels(std::span<const Mat3x4> inverseBind) {
    if (inverseBind.size() != boneCount()) {
        return Status::InvalidArgument;
    }
    for (uint32_t i = 0; i < boneCount(); ++i) {
        inverseBind_[i] = inverseBind[i];
    }
    return Status::Ok;
}

}  // namespace cykine
