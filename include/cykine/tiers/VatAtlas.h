// CyKine — Vertex Animation Texture/Buffer atlas (CPU side) + reference decoder.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// GPU buffer layout (bytes, read by CyKineVatEval.slang):
//   [clipTableByteOffset]  GpuAtlasClip[clipCount]
//   [frameDataByteOffset]  records: ((clip.frameOffset + frame) * vertexCount + vertex) * 8 bytes
// Record: word0 = snorm16(dx) | snorm16(dy) << 16, word1 = snorm16(dz) | snorm8(octX) << 16 | snorm8(octY) << 24
// with delta = (skinned position - rest position) / positionScale.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/shared/GpuAnimDriver.h"

namespace cykine {

class VatAtlas {
public:
    Status assign(cysokl::u32 vertexCount, float positionScale, std::vector<gpu::GpuAtlasClip> clips,
                  std::vector<cysokl::u32> records);

    const gpu::GpuVatAtlasDesc& desc() const { return desc_; }
    cysokl::u32 vertexCount() const { return desc_.vertexCount; }
    cysokl::u32 clipCount() const { return desc_.clipCount; }
    const gpu::GpuAtlasClip& clip(cysokl::u32 i) const { return clips_[i]; }
    std::span<const cysokl::u8> gpuBuffer() const {
        return {reinterpret_cast<const cysokl::u8*>(buffer_.data()), buffer_.size() * sizeof(cysokl::u32)};
    }
    cysokl::usize recordBytes() const { return static_cast<cysokl::usize>(desc_.totalFrames) * desc_.vertexCount * 8u; }

    /// Vertex position delta + normal of a driver (CyKineVatEval.slang math).
    void evaluateVertex(const gpu::GpuAnimDriver& driver, cysokl::u32 vertex, cyskalyr::Vec3& delta, cyskalyr::Vec3& normal) const;
    /// out = rest + delta for every vertex. Zero allocation.
    void evaluateVertices(const gpu::GpuAnimDriver& driver, std::span<const cyskalyr::Vec3> rest, std::span<cyskalyr::Vec3> outPositions,
                          std::span<cyskalyr::Vec3> outNormals) const;

    Status encode(std::vector<cysokl::u8>& out) const;
    Status decode(std::span<const cysokl::u8> bytes);

private:
    void sampleClip(cysokl::u32 clipIndex, float t, cysokl::u32 vertex, cyskalyr::Vec3& delta, cyskalyr::Vec3& normal) const;
    void record(cysokl::u32 globalFrame, cysokl::u32 vertex, cyskalyr::Vec3& delta, cyskalyr::Vec3& normal) const;

    gpu::GpuVatAtlasDesc desc_{};
    std::vector<gpu::GpuAtlasClip> clips_;
    std::vector<cysokl::u32> buffer_;
};

}  // namespace cykine
