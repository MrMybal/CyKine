// CyKine — Zero-allocation pose buffers: LocalPose (SoA), ModelPose, SkinPalette,
// MorphWeights and the per-thread EvalContext.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <utility>
#include <vector>

#include "cykine/core/FrameAllocator.h"
#include "cykine/core/Memory.h"
#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/shared/GpuSkinPalette.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

enum class SoaStream : cysokl::u32 { Rx = 0, Ry, Rz, Rw, Tx, Ty, Tz, Sx, Sy, Sz };

/// Local-space pose stored as 10 SoA float streams of `stride` lanes each.
/// Padded lanes always hold identity transforms (keeps SIMD kernels branch-free).
class LocalPose {
public:
    LocalPose() = default;
    Status create(cysokl::u32 boneCount);
    Status create(const Skeleton& skeleton) { return create(skeleton.boneCount()); }

    cysokl::u32 boneCount() const { return boneCount_; }
    cysokl::u32 stride() const { return stride_; }
    bool valid() const { return !storage_.empty(); }

    float* data() { return storage_.data(); }
    const float* data() const { return storage_.data(); }
    float* stream(SoaStream s) { return storage_.data() + static_cast<cysokl::u32>(s) * stride_; }
    const float* stream(SoaStream s) const { return storage_.data() + static_cast<cysokl::u32>(s) * stride_; }

    cyskalyr::Transform get(cysokl::u32 bone) const;
    void set(cysokl::u32 bone, const cyskalyr::Transform& t);
    cyskalyr::Quat rotation(cysokl::u32 bone) const;
    void setRotation(cysokl::u32 bone, cyskalyr::Quat q);
    cyskalyr::Vec3 translation(cysokl::u32 bone) const;
    void setTranslation(cysokl::u32 bone, cyskalyr::Vec3 t);

    void setIdentity();
    void setBind(const Skeleton& skeleton);
    void copyFrom(const LocalPose& other);
    /// O(1) buffer exchange between two poses of the same skeleton.
    void swapStorage(LocalPose& other) noexcept {
        storage_.swap(other.storage_);
        std::swap(boneCount_, other.boneCount_);
        std::swap(stride_, other.stride_);
    }

private:
    AlignedArray<float> storage_;
    cysokl::u32 boneCount_ = 0;
    cysokl::u32 stride_ = 0;
};

/// Model-space (character-space) bone matrices.
class ModelPose {
public:
    Status create(cysokl::u32 boneCount) { return matrices_.resize(boneCount) ? Status::Ok : Status::OutOfMemory; }
    Status create(const Skeleton& s) { return create(s.boneCount()); }
    cysokl::u32 boneCount() const { return static_cast<cysokl::u32>(matrices_.size()); }
    cyskalyr::Mat3x4& operator[](cysokl::u32 i) { return matrices_[i]; }
    const cyskalyr::Mat3x4& operator[](cysokl::u32 i) const { return matrices_[i]; }
    cyskalyr::Mat3x4* data() { return matrices_.data(); }
    const cyskalyr::Mat3x4* data() const { return matrices_.data(); }
    std::span<const cyskalyr::Mat3x4> span() const { return matrices_.span(); }
    cyskalyr::Vec3 position(cysokl::u32 i) const { return matrices_[i].translation(); }

private:
    AlignedArray<cyskalyr::Mat3x4> matrices_;
};

/// Skinning matrices (model * inverseBind) ready for upload as GpuMat3x4[].
class SkinPalette {
public:
    Status create(cysokl::u32 boneCount) { return matrices_.resize(boneCount) ? Status::Ok : Status::OutOfMemory; }
    Status create(const Skeleton& s) { return create(s.boneCount()); }
    cysokl::u32 boneCount() const { return static_cast<cysokl::u32>(matrices_.size()); }
    cyskalyr::Mat3x4& operator[](cysokl::u32 i) { return matrices_[i]; }
    const cyskalyr::Mat3x4& operator[](cysokl::u32 i) const { return matrices_[i]; }
    cyskalyr::Mat3x4* data() { return matrices_.data(); }
    const cyskalyr::Mat3x4* data() const { return matrices_.data(); }
    /// Byte-compatible view for GPU upload.
    const gpu::GpuMat3x4* gpuData() const { return reinterpret_cast<const gpu::GpuMat3x4*>(matrices_.data()); }

private:
    AlignedArray<cyskalyr::Mat3x4> matrices_;
};

/// Morph target / FACS weights.
class MorphWeights {
public:
    Status create(cysokl::u32 count) {
        if (!weights_.resize(roundUp(count, kSoaPadding))) {
            return Status::OutOfMemory;
        }
        count_ = count;
        return Status::Ok;
    }
    cysokl::u32 count() const { return count_; }
    float* data() { return weights_.data(); }
    const float* data() const { return weights_.data(); }
    float& operator[](cysokl::u32 i) { return weights_[i]; }
    float operator[](cysokl::u32 i) const { return weights_[i]; }
    void clear() { weights_.fill(0.0f); }

private:
    AlignedArray<float> weights_;
    cysokl::u32 count_ = 0;
};

/// Per-bone blend weights (padded to the SoA stride) used by layered blends.
class BoneMask {
public:
    Status create(const Skeleton& skeleton, float defaultWeight = 0.0f);
    /// Sets the weight of `bone` and (optionally) all its descendants.
    void setWeight(const Skeleton& skeleton, cysokl::u32 bone, float weight, bool recursive = true);
    const float* data() const { return weights_.data(); }
    float weight(cysokl::u32 bone) const { return weights_[bone]; }
    cysokl::u32 stride() const { return static_cast<cysokl::u32>(weights_.size()); }

private:
    AlignedArray<float> weights_;
};

// --- Pose operations (SIMD dispatched, zero allocation) ---------------------
void blendPoses(const LocalPose& a, const LocalPose& b, float weight, LocalPose& out);
void blendPosesMasked(const LocalPose& a, const LocalPose& b, const BoneMask& mask, float weight, LocalPose& out,
                      float* scratchWeights);
void addPose(const LocalPose& base, const LocalPose& additive, float weight, LocalPose& out);
/// N-way weighted blend: out = normalize(sum w_i * pose_i).
void blendPosesWeighted(std::span<const LocalPose* const> poses, std::span<const float> weights, LocalPose& out);
/// Additive delta: out = inverse(reference) * pose (per bone).
void makeAdditive(const LocalPose& pose, const LocalPose& reference, LocalPose& out);

/// Local -> model space (FK). Bones above `lod` reuse parent * bindLocal.
void localToModel(const Skeleton& skeleton, const LocalPose& local, ModelPose& model, cysokl::u32 lod = 0);
/// model * inverseBind.
void buildSkinPalette(const Skeleton& skeleton, const ModelPose& model, SkinPalette& palette);
/// Model -> local (inverse FK), used by IK / physics / BAT promotion.
void modelToLocal(const Skeleton& skeleton, const ModelPose& model, LocalPose& local);

/// Per-thread evaluation scratch: temporary poses + frame allocator.
class EvalContext {
public:
    Status create(const Skeleton& skeleton, cysokl::u32 tempPoseCount = 8, cysokl::usize frameBytes = 64 * 1024);
    cysokl::u32 tempPoseCount() const { return static_cast<cysokl::u32>(temps_.size()); }
    LocalPose& tempPose(cysokl::u32 i) { return temps_[i]; }
    ModelPose& tempModel() { return tempModel_; }
    FrameAllocator& frame() { return frame_; }
    float* scratchWeights() { return scratchWeights_.data(); }

private:
    std::vector<LocalPose> temps_;
    ModelPose tempModel_;
    FrameAllocator frame_;
    AlignedArray<float> scratchWeights_;
};

}  // namespace cykine
