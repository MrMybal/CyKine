// CyKine — VAT atlas storage and reference decoder.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/tiers/VatAtlas.h"
#include "core/Trace.h"

#include <algorithm>
#include <cstring>

#include "cykine/cook/BinaryCodec.h"
#include "cykine/tiers/BatAtlas.h"

namespace cykine {

Status VatAtlas::assign(cysokl::u32 vertexCount, float positionScale, std::vector<gpu::GpuAtlasClip> clips,
                        std::vector<cysokl::u32> records) {
    if (vertexCount == 0 || clips.empty() || positionScale <= 0.0f) {
        return Status::InvalidArgument;
    }
    cysokl::u32 total = 0;
    for (const gpu::GpuAtlasClip& c : clips) {
        if (c.frameCount < 2 || c.frameOffset != total) {
            return Status::InvalidArgument;
        }
        total += c.frameCount;
    }
    if (records.size() != static_cast<cysokl::usize>(total) * vertexCount * 2u) {
        return Status::InvalidArgument;
    }
    desc_ = {};
    desc_.vertexCount = vertexCount;
    desc_.clipCount = static_cast<cysokl::u32>(clips.size());
    desc_.clipTableByteOffset = 0;
    desc_.frameDataByteOffset = desc_.clipCount * 16u;
    desc_.positionScale = positionScale;
    desc_.encoding = gpu::kVatEncodingDeltaSnorm16OctNormal8;
    desc_.totalFrames = total;
    clips_ = std::move(clips);
    buffer_.resize(clips_.size() * 4 + records.size());
    std::memcpy(buffer_.data(), clips_.data(), clips_.size() * sizeof(gpu::GpuAtlasClip));
    std::memcpy(buffer_.data() + clips_.size() * 4, records.data(), records.size() * sizeof(cysokl::u32));
    return Status::Ok;
}

void VatAtlas::record(cysokl::u32 globalFrame, cysokl::u32 vertex, cyskalyr::Vec3& delta, cyskalyr::Vec3& normal) const {
    const cysokl::usize base = desc_.frameDataByteOffset / 4u + (static_cast<cysokl::usize>(globalFrame) * desc_.vertexCount + vertex) * 2u;
    const cysokl::u32 w0 = buffer_[base];
    const cysokl::u32 w1 = buffer_[base + 1];
    const cyskalyr::Vec2 xy = cyskalyr::unpackSnorm16x2(w0);
    const float z = cyskalyr::unpackSnorm16(static_cast<cysokl::i16>(static_cast<cysokl::u16>(w1)));
    const float s = desc_.positionScale;
    delta = cyskalyr::Vec3{xy.x * s, xy.y * s, z * s};
    normal = cyskalyr::octDecode({cyskalyr::unpackSnorm8(static_cast<cysokl::i8>(static_cast<cysokl::u8>(w1 >> 16))), cyskalyr::unpackSnorm8(static_cast<cysokl::i8>(static_cast<cysokl::u8>(w1 >> 24)))});
}

void VatAtlas::sampleClip(cysokl::u32 clipIndex, float t, cysokl::u32 vertex, cyskalyr::Vec3& delta, cyskalyr::Vec3& normal) const {
    const gpu::GpuAtlasClip& c = clips_[clipIndex < desc_.clipCount ? clipIndex : 0];
    t = cyskalyr::clamp(t, 0.0f, 1.0f);
    const float pos = t * static_cast<float>(c.frameCount - 1);
    cysokl::u32 f0 = static_cast<cysokl::u32>(pos);
    f0 = f0 > c.frameCount - 2 ? c.frameCount - 2 : f0;
    const float a = pos - static_cast<float>(f0);
    cyskalyr::Vec3 d0, n0, d1, n1;
    record(c.frameOffset + f0, vertex, d0, n0);
    record(c.frameOffset + f0 + 1, vertex, d1, n1);
    delta = d0 + (d1 - d0) * a;
    normal = n0 + (n1 - n0) * a;
}

void VatAtlas::evaluateVertex(const gpu::GpuAnimDriver& driver, cysokl::u32 vertex, cyskalyr::Vec3& delta, cyskalyr::Vec3& normal) const {
    sampleClip(driver.clipA, driver.timeA, vertex, delta, normal);
    if (driver.blendAlpha > 0.0f) {
        cyskalyr::Vec3 db, nb;
        sampleClip(driver.clipB, driver.timeB, vertex, db, nb);
        delta = delta + (db - delta) * driver.blendAlpha;
        normal = normal + (nb - normal) * driver.blendAlpha;
    }
    normal = cyskalyr::normalizeOr(normal, cyskalyr::Vec3::up(), kUnitEpsilon);
}

void VatAtlas::evaluateVertices(const gpu::GpuAnimDriver& driver, std::span<const cyskalyr::Vec3> rest,
                                std::span<cyskalyr::Vec3> outPositions, std::span<cyskalyr::Vec3> outNormals) const {
    CYKINE_TRACE_SCOPE("CyKine.VatAtlas::evaluateVertices");
    const cysokl::usize n = std::min<cysokl::usize>(std::min<cysokl::usize>(rest.size(), outPositions.size()), desc_.vertexCount);
    for (cysokl::usize v = 0; v < n; ++v) {
        cyskalyr::Vec3 d, nrm;
        evaluateVertex(driver, static_cast<cysokl::u32>(v), d, nrm);
        outPositions[v] = rest[v] + d;
        if (v < outNormals.size()) {
            outNormals[v] = nrm;
        }
    }
}

Status VatAtlas::encode(std::vector<cysokl::u8>& out) const {
    BinaryWriter w;
    w.u32(desc_.vertexCount);
    w.u32(desc_.clipCount);
    w.u32(desc_.clipTableByteOffset);
    w.u32(desc_.frameDataByteOffset);
    w.f32(desc_.positionScale);
    w.u32(desc_.encoding);
    w.u32(desc_.totalFrames);
    w.u32(desc_.reserved);
    w.count(clips_.size());
    for (const gpu::GpuAtlasClip& c : clips_) {
        w.u32(c.frameOffset);
        w.u32(c.frameCount);
        w.f32(c.sampleRate);
        w.f32(c.duration);
    }
    w.u32Array(buffer_);
    out = std::move(w.bytes());
    return Status::Ok;
}

Status VatAtlas::decode(std::span<const cysokl::u8> bytes) {
    BinaryReader r(bytes);
    gpu::GpuVatAtlasDesc desc{};
    desc.vertexCount = r.u32();
    desc.clipCount = r.u32();
    desc.clipTableByteOffset = r.u32();
    desc.frameDataByteOffset = r.u32();
    desc.positionScale = r.f32();
    desc.encoding = r.u32();
    desc.totalFrames = r.u32();
    desc.reserved = r.u32();
    std::vector<gpu::GpuAtlasClip> clips(r.count(16));
    for (gpu::GpuAtlasClip& c : clips) {
        c.frameOffset = r.u32();
        c.frameCount = r.u32();
        c.sampleRate = r.f32();
        c.duration = r.f32();
    }
    std::vector<cysokl::u32> buffer;
    r.u32Array(buffer);
    if (!r.ok() || desc.encoding != gpu::kVatEncodingDeltaSnorm16OctNormal8 || clips.size() != desc.clipCount ||
        buffer.size() < clips.size() * 4) {
        return Status::CorruptData;
    }
    std::vector<cysokl::u32> records(buffer.begin() + static_cast<cysokl::isize>(clips.size() * 4), buffer.end());
    return assign(desc.vertexCount, desc.positionScale, std::move(clips), std::move(records)) == Status::Ok
               ? Status::Ok
               : Status::CorruptData;
}

}  // namespace cykine
