// CyKine — Zero-allocation pose buffers: LocalPose (SoA), ModelPose, SkinPalette,
// MorphWeights and the per-thread EvalContext.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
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

enum class SoaStream : uint32_t { Rx = 0, Ry, Rz, Rw, Tx, Ty, Tz, Sx, Sy, Sz };

/// Local-space pose stored as 10 SoA float streams of `stride` lanes each.
/// Padded lanes always hold identity transforms (keeps SIMD kernels branch-free).
class LocalPose {
public:
    LocalPose() = default;
    Status create(uint32_t boneCount);
    Status create(const Skeleton& skeleton) { return create(skeleton.boneCount()); }

    uint32_t boneCount() const { return boneCount_; }
    uint32_t stride() const { return stride_; }
    bool valid() const { return !storage_.empty(); }

    float* data() { return storage_.data(); }
    const float* data() const { return storage_.data(); }
    float* stream(SoaStream s) { return storage_.data() + static_cast<uint32_t>(s) * stride_; }
    const float* stream(SoaStream s) const { return storage_.data() + static_cast<uint32_t>(s) * stride_; }

    Transform get(uint32_t bone) const;
    void set(uint32_t bone, const Transform& t);
    Quat rotation(uint32_t bone) const;
    void setRotation(uint32_t bone, Quat q);
    Vec3 translation(uint32_t bone) const;
    void setTranslation(uint32_t bone, Vec3 t);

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
    uint32_t boneCount_ = 0;
    uint32_t stride_ = 0;
};

/// Model-space (character-space) bone matrices.
class ModelPose {
public:
    Status create(uint32_t boneCount) { return matrices_.resize(boneCount) ? Status::Ok : Status::OutOfMemory; }
    Status create(const Skeleton& s) { return create(s.boneCount()); }
    uint32_t boneCount() const { return static_cast<uint32_t>(matrices_.size()); }
    Mat3x4& operator[](uint32_t i) { return matrices_[i]; }
    const Mat3x4& operator[](uint32_t i) const { return matrices_[i]; }
    Mat3x4* data() { return matrices_.data(); }
    const Mat3x4* data() const { return matrices_.data(); }
    std::span<const Mat3x4> span() const { return matrices_.span(); }
    Vec3 position(uint32_t i) const { return translationOf(matrices_[i]); }

private:
    AlignedArray<Mat3x4> matrices_;
};

/// Skinning matrices (model * inverseBind) ready for upload as GpuMat3x4[].
class SkinPalette {
public:
    Status create(uint32_t boneCount) { return matrices_.resize(boneCount) ? Status::Ok : Status::OutOfMemory; }
    Status create(const Skeleton& s) { return create(s.boneCount()); }
    uint32_t boneCount() const { return static_cast<uint32_t>(matrices_.size()); }
    Mat3x4& operator[](uint32_t i) { return matrices_[i]; }
    const Mat3x4& operator[](uint32_t i) const { return matrices_[i]; }
    Mat3x4* data() { return matrices_.data(); }
    const Mat3x4* data() const { return matrices_.data(); }
    /// Byte-compatible view for GPU upload.
    const gpu::GpuMat3x4* gpuData() const { return reinterpret_cast<const gpu::GpuMat3x4*>(matrices_.data()); }

private:
    AlignedArray<Mat3x4> matrices_;
};

/// Morph target / FACS weights.
class MorphWeights {
public:
    Status create(uint32_t count) {
        if (!weights_.resize(roundUp(count, kSoaPadding))) {
            return Status::OutOfMemory;
        }
        count_ = count;
        return Status::Ok;
    }
    uint32_t count() const { return count_; }
    float* data() { return weights_.data(); }
    const float* data() const { return weights_.data(); }
    float& operator[](uint32_t i) { return weights_[i]; }
    float operator[](uint32_t i) const { return weights_[i]; }
    void clear() { weights_.fill(0.0f); }

private:
    AlignedArray<float> weights_;
    uint32_t count_ = 0;
};

/// Per-bone blend weights (padded to the SoA stride) used by layered blends.
class BoneMask {
public:
    Status create(const Skeleton& skeleton, float defaultWeight = 0.0f);
    /// Sets the weight of `bone` and (optionally) all its descendants.
    void setWeight(const Skeleton& skeleton, uint32_t bone, float weight, bool recursive = true);
    const float* data() const { return weights_.data(); }
    float weight(uint32_t bone) const { return weights_[bone]; }
    uint32_t stride() const { return static_cast<uint32_t>(weights_.size()); }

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
void localToModel(const Skeleton& skeleton, const LocalPose& local, ModelPose& model, uint32_t lod = 0);
/// model * inverseBind.
void buildSkinPalette(const Skeleton& skeleton, const ModelPose& model, SkinPalette& palette);
/// Model -> local (inverse FK), used by IK / physics / BAT promotion.
void modelToLocal(const Skeleton& skeleton, const ModelPose& model, LocalPose& local);

/// Per-thread evaluation scratch: temporary poses + frame allocator.
class EvalContext {
public:
    Status create(const Skeleton& skeleton, uint32_t tempPoseCount = 8, size_t frameBytes = 64 * 1024);
    uint32_t tempPoseCount() const { return static_cast<uint32_t>(temps_.size()); }
    LocalPose& tempPose(uint32_t i) { return temps_[i]; }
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
