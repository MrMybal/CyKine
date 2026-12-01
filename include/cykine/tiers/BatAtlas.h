// CyKine — Bone Animation Texture/Buffer atlas (CPU side) + reference decoder.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// GPU buffer layout (bytes, uploaded as-is, read by CyKineBatEval.slang):
//   [clipTableByteOffset]  GpuAtlasClip[clipCount]
//   [poseDataByteOffset]   records: ((clip.frameOffset + frame) * boneCount + bone) * 16 bytes
// Record = unit dual quaternion of the skinning transform (model * inverseBind),
// 8 x snorm16 (real xyzw, dual xyzw / dualScale).
// The reference decoder below uses exactly the same math as the Slang shader.
#pragma once

#include <cyskalyr/core/Math.h>
#include <cyskalyr/extra/Packing.h>
#include <cysokl/types/Primitives.h>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/shared/GpuAnimDriver.h"

namespace cykine {

// GPU record words are packed with cyskalyr/extra/Packing.h (SNORM16 pairs, SNORM8, octahedral
// normals): the same formulas as CyKineBatEval.slang / CyKineVatEval.slang.

/// Dual quaternion stored as 8 floats (real xyzw, dual xyzw) for blending.
struct DualQuat8 {
    float r[4];
    float d[4];
};

class BatAtlas {
public:
    /// Adopts a fully baked atlas (clips + raw 16-byte records).
    Status assign(cysokl::u32 boneCount, float dualScale, std::vector<gpu::GpuAtlasClip> clips, std::vector<cysokl::u32> records);

    const gpu::GpuBatAtlasDesc& desc() const { return desc_; }
    cysokl::u32 boneCount() const { return desc_.boneCount; }
    cysokl::u32 clipCount() const { return desc_.clipCount; }
    const gpu::GpuAtlasClip& clip(cysokl::u32 i) const { return clips_[i]; }
    /// Byte buffer to upload (clip table followed by records).
    std::span<const cysokl::u8> gpuBuffer() const {
        return {reinterpret_cast<const cysokl::u8*>(buffer_.data()), buffer_.size() * sizeof(cysokl::u32)};
    }
    cysokl::usize recordBytes() const { return static_cast<cysokl::usize>(desc_.totalFrames) * desc_.boneCount * 16u; }

    /// Raw record decode (dequantized, not normalized).
    DualQuat8 record(cysokl::u32 globalFrame, cysokl::u32 bone) const;
    /// Skinning dual quaternion of `bone` for a driver (CyKineBatEval.slang math).
    DualQuat8 evaluateBone(const gpu::GpuAnimDriver& driver, cysokl::u32 bone) const;
    /// Full palette for a driver. Zero allocation.
    void evaluatePalette(const gpu::GpuAnimDriver& driver, std::span<cyskalyr::DualQuat> out) const;
    void evaluatePaletteMatrices(const gpu::GpuAnimDriver& driver, std::span<cyskalyr::Mat3x4> out) const;

    Status encode(std::vector<cysokl::u8>& out) const;
    Status decode(std::span<const cysokl::u8> bytes);

private:
    DualQuat8 sampleClip(cysokl::u32 clipIndex, float normalizedTime, cysokl::u32 bone) const;

    gpu::GpuBatAtlasDesc desc_{};
    std::vector<gpu::GpuAtlasClip> clips_;
    std::vector<cysokl::u32> buffer_;  // clip table words + records
};

/// Unit dual quaternion normalization: divide by |real|, then remove the dual
/// component parallel to the real part (d -= r * dot(r, d)). Same as cykDqNormalize.
void normalizeDualQuat(DualQuat8& q);

/// Dual quaternion -> unit cyskalyr::DualQuat (normalized) helpers shared by BAT/VAT/skinning.
cyskalyr::DualQuat toDualQuat(const DualQuat8& dq);
DualQuat8 toDualQuat8(const cyskalyr::DualQuat& dq);

}  // namespace cykine
