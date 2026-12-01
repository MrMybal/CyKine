// CyKine — BAT atlas storage and reference decoder.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/tiers/BatAtlas.h"

#include <cmath>
#include <cstring>

#include "cykine/cook/BinaryCodec.h"

namespace cykine {

void normalizeDualQuat(DualQuat8& q) {
    const float len = std::sqrt(q.r[0] * q.r[0] + q.r[1] * q.r[1] + q.r[2] * q.r[2] + q.r[3] * q.r[3]);
    const float inv = len > 0.0f ? 1.0f / len : 0.0f;
    for (int k = 0; k < 4; ++k) {
        q.r[k] *= inv;
        q.d[k] *= inv;
    }
    const float rd = q.r[0] * q.d[0] + q.r[1] * q.d[1] + q.r[2] * q.d[2] + q.r[3] * q.d[3];
    for (int k = 0; k < 4; ++k) {
        q.d[k] = q.d[k] - q.r[k] * rd;
    }
}

DualQuat toDualQuat(const DualQuat8& q) {
    DualQuat r;
    r.real = {q.r[0], q.r[1], q.r[2], q.r[3]};
    r.dual = {q.d[0], q.d[1], q.d[2], q.d[3]};
    return r;
}

DualQuat8 toDualQuat8(const DualQuat& q) {
    return DualQuat8{{q.real.x, q.real.y, q.real.z, q.real.w}, {q.dual.x, q.dual.y, q.dual.z, q.dual.w}};
}

Status BatAtlas::assign(uint32_t boneCount, float dualScale, std::vector<gpu::GpuAtlasClip> clips,
                        std::vector<uint32_t> records) {
    if (boneCount == 0 || clips.empty() || dualScale <= 0.0f) {
        return Status::InvalidArgument;
    }
    uint32_t total = 0;
    for (const gpu::GpuAtlasClip& c : clips) {
        if (c.frameCount < 2 || c.frameOffset != total) {
            return Status::InvalidArgument;
        }
        total += c.frameCount;
    }
    if (records.size() != static_cast<size_t>(total) * boneCount * 4u) {
        return Status::InvalidArgument;
    }
    desc_ = {};
    desc_.boneCount = boneCount;
    desc_.clipCount = static_cast<uint32_t>(clips.size());
    desc_.clipTableByteOffset = 0;
    desc_.poseDataByteOffset = desc_.clipCount * 16u;
    desc_.dualScale = dualScale;
    desc_.encoding = gpu::kBatEncodingDualQuatSnorm16;
    desc_.totalFrames = total;
    clips_ = std::move(clips);
    buffer_.resize(clips_.size() * 4 + records.size());
    std::memcpy(buffer_.data(), clips_.data(), clips_.size() * sizeof(gpu::GpuAtlasClip));
    std::memcpy(buffer_.data() + clips_.size() * 4, records.data(), records.size() * sizeof(uint32_t));
    return Status::Ok;
}

DualQuat8 BatAtlas::record(uint32_t globalFrame, uint32_t bone) const {
    const size_t base = desc_.poseDataByteOffset / 4u + (static_cast<size_t>(globalFrame) * desc_.boneCount + bone) * 4u;
    const uint32_t* w = buffer_.data() + base;
    const Vec2 rxy = gpupack::unpackSnorm16x2(w[0]);
    const Vec2 rzw = gpupack::unpackSnorm16x2(w[1]);
    const Vec2 dxy = gpupack::unpackSnorm16x2(w[2]);
    const Vec2 dzw = gpupack::unpackSnorm16x2(w[3]);
    const float s = desc_.dualScale;
    return DualQuat8{{rxy.x, rxy.y, rzw.x, rzw.y}, {dxy.x * s, dxy.y * s, dzw.x * s, dzw.y * s}};
}

DualQuat8 BatAtlas::sampleClip(uint32_t clipIndex, float t, uint32_t bone) const {
    const gpu::GpuAtlasClip& c = clips_[clipIndex < desc_.clipCount ? clipIndex : 0];
    t = clamp(t, 0.0f, 1.0f);
    const float pos = t * static_cast<float>(c.frameCount - 1);
    uint32_t f0 = static_cast<uint32_t>(pos);
    f0 = f0 > c.frameCount - 2 ? c.frameCount - 2 : f0;
    const float a = pos - static_cast<float>(f0);
    const DualQuat8 q0 = record(c.frameOffset + f0, bone);
    DualQuat8 q1 = record(c.frameOffset + f0 + 1, bone);
    const float d = q0.r[0] * q1.r[0] + q0.r[1] * q1.r[1] + q0.r[2] * q1.r[2] + q0.r[3] * q1.r[3];
    const float sgn = d < 0.0f ? -1.0f : 1.0f;
    DualQuat8 out;
    for (int k = 0; k < 4; ++k) {
        out.r[k] = q0.r[k] + (q1.r[k] * sgn - q0.r[k]) * a;
        out.d[k] = q0.d[k] + (q1.d[k] * sgn - q0.d[k]) * a;
    }
    return out;
}

DualQuat8 BatAtlas::evaluateBone(const gpu::GpuAnimDriver& driver, uint32_t bone) const {
    DualQuat8 q = sampleClip(driver.clipA, driver.timeA, bone);
    if (driver.blendAlpha > 0.0f) {
        const DualQuat8 b = sampleClip(driver.clipB, driver.timeB, bone);
        const float d = q.r[0] * b.r[0] + q.r[1] * b.r[1] + q.r[2] * b.r[2] + q.r[3] * b.r[3];
        const float sgn = d < 0.0f ? -1.0f : 1.0f;
        const float al = driver.blendAlpha;
        for (int k = 0; k < 4; ++k) {
            q.r[k] = q.r[k] + (b.r[k] * sgn - q.r[k]) * al;
            q.d[k] = q.d[k] + (b.d[k] * sgn - q.d[k]) * al;
        }
    }
    normalizeDualQuat(q);
    return q;
}

void BatAtlas::evaluatePalette(const gpu::GpuAnimDriver& driver, std::span<DualQuat> out) const {
    const uint32_t n = out.size() < desc_.boneCount ? static_cast<uint32_t>(out.size()) : desc_.boneCount;
    for (uint32_t b = 0; b < n; ++b) {
        out[b] = toDualQuat(evaluateBone(driver, b));
    }
}

void BatAtlas::evaluatePaletteMatrices(const gpu::GpuAnimDriver& driver, std::span<Mat3x4> out) const {
    const uint32_t n = out.size() < desc_.boneCount ? static_cast<uint32_t>(out.size()) : desc_.boneCount;
    for (uint32_t b = 0; b < n; ++b) {
        Quat r;
        Vec3 t;
        fromDualQuat(toDualQuat(evaluateBone(driver, b)), r, t);
        out[b] = toMat3x4(Transform{r, t, {1, 1, 1}});
    }
}

Status BatAtlas::encode(std::vector<uint8_t>& out) const {
    BinaryWriter w;
    w.pod(desc_);
    w.podArray(clips_);
    w.podArray(buffer_);
    out = std::move(w.bytes());
    return Status::Ok;
}

Status BatAtlas::decode(std::span<const uint8_t> bytes) {
    BinaryReader r(bytes);
    const gpu::GpuBatAtlasDesc desc = r.pod<gpu::GpuBatAtlasDesc>();
    std::vector<gpu::GpuAtlasClip> clips;
    std::vector<uint32_t> buffer;
    r.podArray(clips);
    r.podArray(buffer);
    if (!r.ok() || desc.encoding != gpu::kBatEncodingDualQuatSnorm16 || clips.size() != desc.clipCount ||
        buffer.size() < clips.size() * 4) {
        return Status::CorruptData;
    }
    std::vector<uint32_t> records(buffer.begin() + static_cast<std::ptrdiff_t>(clips.size() * 4), buffer.end());
    return assign(desc.boneCount, desc.dualScale, std::move(clips), std::move(records)) == Status::Ok ? Status::Ok
                                                                                                     : Status::CorruptData;
}

}  // namespace cykine
