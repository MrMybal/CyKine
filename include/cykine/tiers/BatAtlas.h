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

#include <cmath>
#include <cstdint>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/shared/GpuAnimDriver.h"

namespace cykine {

namespace gpupack {

inline uint32_t packSnorm16x2(float a, float b) {
    auto q = [](float v) {
        v = clamp(v, -1.0f, 1.0f);
        const float s = v * 32767.0f;
        const int32_t i = static_cast<int32_t>(s >= 0.0f ? s + 0.5f : s - 0.5f);
        return static_cast<uint32_t>(static_cast<uint16_t>(static_cast<int16_t>(i)));
    };
    return q(a) | (q(b) << 16);
}

inline float unpackSnorm16(uint32_t bits16) {
    const auto s = static_cast<int16_t>(static_cast<uint16_t>(bits16 & 0xFFFFu));
    const float v = static_cast<float>(s) / 32767.0f;
    return v < -1.0f ? -1.0f : v;
}

inline Vec2 unpackSnorm16x2(uint32_t w) { return {unpackSnorm16(w), unpackSnorm16(w >> 16)}; }

inline uint32_t packSnorm8(float v) {
    v = clamp(v, -1.0f, 1.0f);
    const float s = v * 127.0f;
    const int32_t i = static_cast<int32_t>(s >= 0.0f ? s + 0.5f : s - 0.5f);
    return static_cast<uint32_t>(static_cast<uint8_t>(static_cast<int8_t>(i)));
}

inline float unpackSnorm8(uint32_t bits8) {
    const auto s = static_cast<int8_t>(static_cast<uint8_t>(bits8 & 0xFFu));
    const float v = static_cast<float>(s) / 127.0f;
    return v < -1.0f ? -1.0f : v;
}

/// Octahedral normal encoding (unit vector -> [-1,1]^2).
inline Vec2 octEncode(Vec3 n) {
    const float l1 = std::fabs(n.x) + std::fabs(n.y) + std::fabs(n.z);
    Vec2 p{n.x / l1, n.y / l1};
    if (n.z < 0.0f) {
        p = {(1.0f - std::fabs(p.y)) * (p.x >= 0.0f ? 1.0f : -1.0f), (1.0f - std::fabs(p.x)) * (p.y >= 0.0f ? 1.0f : -1.0f)};
    }
    return p;
}

inline Vec3 octDecode(Vec2 e) {
    Vec3 n{e.x, e.y, 1.0f - std::fabs(e.x) - std::fabs(e.y)};
    const float t = clamp(-n.z, 0.0f, 1.0f);
    n.x += n.x >= 0.0f ? -t : t;
    n.y += n.y >= 0.0f ? -t : t;
    return normalize(n, {0, 0, 1});
}

}  // namespace gpupack

/// Dual quaternion stored as 8 floats (real xyzw, dual xyzw) for blending.
struct DualQuat8 {
    float r[4];
    float d[4];
};

class BatAtlas {
public:
    /// Adopts a fully baked atlas (clips + raw 16-byte records).
    Status assign(uint32_t boneCount, float dualScale, std::vector<gpu::GpuAtlasClip> clips, std::vector<uint32_t> records);

    const gpu::GpuBatAtlasDesc& desc() const { return desc_; }
    uint32_t boneCount() const { return desc_.boneCount; }
    uint32_t clipCount() const { return desc_.clipCount; }
    const gpu::GpuAtlasClip& clip(uint32_t i) const { return clips_[i]; }
    /// Byte buffer to upload (clip table followed by records).
    std::span<const uint8_t> gpuBuffer() const {
        return {reinterpret_cast<const uint8_t*>(buffer_.data()), buffer_.size() * sizeof(uint32_t)};
    }
    size_t recordBytes() const { return static_cast<size_t>(desc_.totalFrames) * desc_.boneCount * 16u; }

    /// Raw record decode (dequantized, not normalized).
    DualQuat8 record(uint32_t globalFrame, uint32_t bone) const;
    /// Skinning dual quaternion of `bone` for a driver (CyKineBatEval.slang math).
    DualQuat8 evaluateBone(const gpu::GpuAnimDriver& driver, uint32_t bone) const;
    /// Full palette for a driver. Zero allocation.
    void evaluatePalette(const gpu::GpuAnimDriver& driver, std::span<DualQuat> out) const;
    void evaluatePaletteMatrices(const gpu::GpuAnimDriver& driver, std::span<Mat3x4> out) const;

    Status encode(std::vector<uint8_t>& out) const;
    Status decode(std::span<const uint8_t> bytes);

private:
    DualQuat8 sampleClip(uint32_t clipIndex, float normalizedTime, uint32_t bone) const;

    gpu::GpuBatAtlasDesc desc_{};
    std::vector<gpu::GpuAtlasClip> clips_;
    std::vector<uint32_t> buffer_;  // clip table words + records
};

/// Unit dual quaternion normalization: divide by |real|, then remove the dual
/// component parallel to the real part (d -= r * dot(r, d)). Same as cykDqNormalize.
void normalizeDualQuat(DualQuat8& q);

/// Dual quaternion -> unit DualQuat (normalized) helpers shared by BAT/VAT/skinning.
DualQuat toDualQuat(const DualQuat8& dq);
DualQuat8 toDualQuat8(const DualQuat& dq);

}  // namespace cykine
