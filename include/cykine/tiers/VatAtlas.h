// CyKine — Vertex Animation Texture/Buffer atlas (CPU side) + reference decoder.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// GPU buffer layout (bytes, read by CyKineVatEval.slang):
//   [clipTableByteOffset]  GpuAtlasClip[clipCount]
//   [frameDataByteOffset]  records: ((clip.frameOffset + frame) * vertexCount + vertex) * 8 bytes
// Record: word0 = snorm16(dx) | snorm16(dy) << 16, word1 = snorm16(dz) | snorm8(octX) << 16 | snorm8(octY) << 24
// with delta = (skinned position - rest position) / positionScale.
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/shared/GpuAnimDriver.h"

namespace cykine {

class VatAtlas {
public:
    Status assign(uint32_t vertexCount, float positionScale, std::vector<gpu::GpuAtlasClip> clips,
                  std::vector<uint32_t> records);

    const gpu::GpuVatAtlasDesc& desc() const { return desc_; }
    uint32_t vertexCount() const { return desc_.vertexCount; }
    uint32_t clipCount() const { return desc_.clipCount; }
    const gpu::GpuAtlasClip& clip(uint32_t i) const { return clips_[i]; }
    std::span<const uint8_t> gpuBuffer() const {
        return {reinterpret_cast<const uint8_t*>(buffer_.data()), buffer_.size() * sizeof(uint32_t)};
    }
    size_t recordBytes() const { return static_cast<size_t>(desc_.totalFrames) * desc_.vertexCount * 8u; }

    /// Vertex position delta + normal of a driver (CyKineVatEval.slang math).
    void evaluateVertex(const gpu::GpuAnimDriver& driver, uint32_t vertex, Vec3& delta, Vec3& normal) const;
    /// out = rest + delta for every vertex. Zero allocation.
    void evaluateVertices(const gpu::GpuAnimDriver& driver, std::span<const Vec3> rest, std::span<Vec3> outPositions,
                          std::span<Vec3> outNormals) const;

    Status encode(std::vector<uint8_t>& out) const;
    Status decode(std::span<const uint8_t> bytes);

private:
    void sampleClip(uint32_t clipIndex, float t, uint32_t vertex, Vec3& delta, Vec3& normal) const;
    void record(uint32_t globalFrame, uint32_t vertex, Vec3& delta, Vec3& normal) const;

    gpu::GpuVatAtlasDesc desc_{};
    std::vector<gpu::GpuAtlasClip> clips_;
    std::vector<uint32_t> buffer_;
};

}  // namespace cykine
