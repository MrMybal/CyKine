// CyKine — Pose buffers and SIMD-dispatched pose operations.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/skeleton/Pose.h"
#include "core/Trace.h"

#include <cstring>

#include "simd/SimdKernels.h"

namespace cykine {

// --- LocalPose ---------------------------------------------------------------
Status LocalPose::create(cysokl::u32 boneCount) {
    if (boneCount == 0 || boneCount > kMaxBones) {
        return Status::InvalidArgument;
    }
    boneCount_ = boneCount;
    stride_ = roundUp(boneCount, kSoaPadding);
    if (!storage_.resize(static_cast<cysokl::usize>(stride_) * kSoaStreamCount)) {
        return Status::OutOfMemory;
    }
    setIdentity();
    return Status::Ok;
}

void LocalPose::setIdentity() {
    storage_.fill(0.0f);
    float* rw = stream(SoaStream::Rw);
    float* sx = stream(SoaStream::Sx);
    float* sy = stream(SoaStream::Sy);
    float* sz = stream(SoaStream::Sz);
    for (cysokl::u32 i = 0; i < stride_; ++i) {
        rw[i] = 1.0f;
        sx[i] = 1.0f;
        sy[i] = 1.0f;
        sz[i] = 1.0f;
    }
}

cyskalyr::Transform LocalPose::get(cysokl::u32 bone) const {
    const float* d = storage_.data();
    const cysokl::u32 s = stride_;
    cyskalyr::Transform t;
    t.rotation = {d[bone], d[s + bone], d[2 * s + bone], d[3 * s + bone]};
    t.translation = {d[4 * s + bone], d[5 * s + bone], d[6 * s + bone]};
    t.scale = {d[7 * s + bone], d[8 * s + bone], d[9 * s + bone]};
    return t;
}

void LocalPose::set(cysokl::u32 bone, const cyskalyr::Transform& t) {
    float* d = storage_.data();
    const cysokl::u32 s = stride_;
    d[bone] = t.rotation.x;
    d[s + bone] = t.rotation.y;
    d[2 * s + bone] = t.rotation.z;
    d[3 * s + bone] = t.rotation.w;
    d[4 * s + bone] = t.translation.x;
    d[5 * s + bone] = t.translation.y;
    d[6 * s + bone] = t.translation.z;
    d[7 * s + bone] = t.scale.x;
    d[8 * s + bone] = t.scale.y;
    d[9 * s + bone] = t.scale.z;
}

cyskalyr::Quat LocalPose::rotation(cysokl::u32 bone) const {
    const float* d = storage_.data();
    const cysokl::u32 s = stride_;
    return {d[bone], d[s + bone], d[2 * s + bone], d[3 * s + bone]};
}

void LocalPose::setRotation(cysokl::u32 bone, cyskalyr::Quat q) {
    float* d = storage_.data();
    const cysokl::u32 s = stride_;
    d[bone] = q.x;
    d[s + bone] = q.y;
    d[2 * s + bone] = q.z;
    d[3 * s + bone] = q.w;
}

cyskalyr::Vec3 LocalPose::translation(cysokl::u32 bone) const {
    const float* d = storage_.data();
    const cysokl::u32 s = stride_;
    return {d[4 * s + bone], d[5 * s + bone], d[6 * s + bone]};
}

void LocalPose::setTranslation(cysokl::u32 bone, cyskalyr::Vec3 t) {
    float* d = storage_.data();
    const cysokl::u32 s = stride_;
    d[4 * s + bone] = t.x;
    d[5 * s + bone] = t.y;
    d[6 * s + bone] = t.z;
}

void LocalPose::setBind(const Skeleton& skeleton) {
    const cysokl::u32 n = boneCount_ < skeleton.boneCount() ? boneCount_ : skeleton.boneCount();
    for (cysokl::u32 i = 0; i < n; ++i) {
        set(i, skeleton.bindLocal(i));
    }
}

void LocalPose::copyFrom(const LocalPose& other) {
    if (other.stride_ == stride_ && valid()) {
        std::memcpy(storage_.data(), other.storage_.data(), sizeof(float) * stride_ * kSoaStreamCount);
        return;
    }
    const cysokl::u32 n = boneCount_ < other.boneCount_ ? boneCount_ : other.boneCount_;
    for (cysokl::u32 i = 0; i < n; ++i) {
        set(i, other.get(i));
    }
}

// --- BoneMask ----------------------------------------------------------------
Status BoneMask::create(const Skeleton& skeleton, float defaultWeight) {
    if (!weights_.resize(skeleton.soaStride())) {
        return Status::OutOfMemory;
    }
    weights_.fill(0.0f);
    for (cysokl::u32 i = 0; i < skeleton.boneCount(); ++i) {
        weights_[i] = defaultWeight;
    }
    return Status::Ok;
}

void BoneMask::setWeight(const Skeleton& skeleton, cysokl::u32 bone, float weight, bool recursive) {
    weights_[bone] = weight;
    if (!recursive) {
        return;
    }
    for (cysokl::u32 i = bone + 1; i < skeleton.boneCount(); ++i) {
        if (skeleton.isAncestorOrSelf(bone, i)) {
            weights_[i] = weight;
        }
    }
}

// --- Operations --------------------------------------------------------------
void blendPoses(const LocalPose& a, const LocalPose& b, float weight, LocalPose& out) {
    CYKINE_TRACE_SCOPE("CyKine.blendPoses");
    simd::activeKernels().blendPose(a.data(), b.data(), out.data(), out.stride(), weight);
}

void blendPosesMasked(const LocalPose& a, const LocalPose& b, const BoneMask& mask, float weight, LocalPose& out,
                      float* scratchWeights) {
    CYKINE_TRACE_SCOPE("CyKine.blendPosesMasked");
    const float* weights = mask.data();
    if (weight != 1.0f && scratchWeights != nullptr) {
        for (cysokl::u32 i = 0; i < out.stride(); ++i) {
            scratchWeights[i] = mask.data()[i] * weight;
        }
        weights = scratchWeights;
    }
    simd::activeKernels().blendPoseMasked(a.data(), b.data(), out.data(), out.stride(), weights);
}

void addPose(const LocalPose& base, const LocalPose& additive, float weight, LocalPose& out) {
    simd::activeKernels().addPose(base.data(), additive.data(), out.data(), out.stride(), weight);
}

void blendPosesWeighted(std::span<const LocalPose* const> poses, std::span<const float> weights, LocalPose& out) {
    CYKINE_TRACE_SCOPE("CyKine.blendPosesWeighted");
    if (poses.empty()) {
        return;
    }
    const simd::SimdKernels& k = simd::activeKernels();
    std::memset(out.data(), 0, sizeof(float) * out.stride() * kSoaStreamCount);
    float total = 0.0f;
    for (cysokl::usize i = 0; i < poses.size(); ++i) {
        total += weights[i];
    }
    const float inv = total > kUnitEpsilon ? 1.0f / total : 0.0f;
    for (cysokl::usize i = 0; i < poses.size(); ++i) {
        k.accumulatePose(poses[i]->data(), poses[0]->data(), out.data(), out.stride(), weights[i] * inv);
    }
    // Padded lanes of every source are identity, the accumulation keeps them
    // identity (sum of weights == 1) so normalization is always well defined.
    k.normalizeRotations(out.data(), out.stride());
}

void makeAdditive(const LocalPose& pose, const LocalPose& reference, LocalPose& out) {
    for (cysokl::u32 i = 0; i < out.boneCount(); ++i) {
        const cyskalyr::Transform p = pose.get(i);
        const cyskalyr::Transform r = reference.get(i);
        cyskalyr::Transform d;
        d.rotation = cyskalyr::normalizeOr(conjugate(r.rotation) * p.rotation, cyskalyr::Quat::identity(), kUnitEpsilon);
        d.translation = p.translation - r.translation;
        d.scale = cyskalyr::Vec3{p.scale.x / r.scale.x, p.scale.y / r.scale.y, p.scale.z / r.scale.z};
        out.set(i, d);
    }
}

void localToModel(const Skeleton& skeleton, const LocalPose& local, ModelPose& model, cysokl::u32 lod) {
    CYKINE_TRACE_SCOPE("CyKine.localToModel");
    const cysokl::u32 n = skeleton.boneCount();
    cyskalyr::Mat3x4* m = model.data();
    simd::activeKernels().poseToMatrices(local.data(), local.stride(), n, simd::matrixFloats(m));
    const auto parents = skeleton.parents();
    for (cysokl::u32 i = 0; i < n; ++i) {
        if (lod > 0 && skeleton.boneMaxLod(i) < lod) {
            m[i] = skeleton.bindLocal(i).toMat3x4();
        }
        const cysokl::i16 p = parents[i];
        if (p >= 0) {
            m[i] = ((m[static_cast<cysokl::u32>(p)]) * m[i]);
        }
    }
}

void buildSkinPalette(const Skeleton& skeleton, const ModelPose& model, SkinPalette& palette) {
    CYKINE_TRACE_SCOPE("CyKine.buildSkinPalette");
    simd::activeKernels().multiplyMatrices(simd::matrixFloats(model.data()),
                                           simd::matrixFloats(skeleton.inverseBindModels().data()),
                                           simd::matrixFloats(palette.data()),
                                           skeleton.boneCount());
}

void modelToLocal(const Skeleton& skeleton, const ModelPose& model, LocalPose& local) {
    CYKINE_TRACE_SCOPE("CyKine.modelToLocal");
    for (cysokl::u32 i = 0; i < skeleton.boneCount(); ++i) {
        const cysokl::i16 p = skeleton.parent(i);
        const cyskalyr::Mat3x4 rel = p < 0 ? model[i] : ((affineInverseOrZero(model[static_cast<cysokl::u32>(p)])) * model[i]);
        local.set(i, cyskalyr::decompose(rel).transform);
    }
}

// --- EvalContext -------------------------------------------------------------
Status EvalContext::create(const Skeleton& skeleton, cysokl::u32 tempPoseCount, cysokl::usize frameBytes) {
    temps_.resize(tempPoseCount);
    for (auto& p : temps_) {
        const Status s = p.create(skeleton);
        if (failed(s)) {
            return s;
        }
        p.setBind(skeleton);
    }
    Status s = tempModel_.create(skeleton);
    if (failed(s)) {
        return s;
    }
    if (!scratchWeights_.resize(skeleton.soaStride())) {
        return Status::OutOfMemory;
    }
    return frame_.create(frameBytes);
}

}  // namespace cykine
