// CyKine — GpuAnimDriver (exactly 32 bytes) + BAT/VAT atlas descriptors.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// One driver per agent drives every tier (FullPhysicalRig / CpuSkeletonLod /
// GpuBat / GpuVat). Uploaded as-is in an SSBO consumed by CyKineBatEval.slang
// and CyKineVatEval.slang. Shared byte-for-byte between C++20 and Slang.
#pragma once

#include "GpuCommon.h"

CYK_NAMESPACE_BEGIN

// --- GpuAnimDriver.flags --------------------------------------------------
CYK_CONSTANT(uint32_t, kDriverTierMask, 0x3u)
CYK_CONSTANT(uint32_t, kDriverTierFullPhysicalRig, 0u)
CYK_CONSTANT(uint32_t, kDriverTierCpuSkeletonLod, 1u)
CYK_CONSTANT(uint32_t, kDriverTierGpuBat, 2u)
CYK_CONSTANT(uint32_t, kDriverTierGpuVat, 3u)
CYK_CONSTANT(uint32_t, kDriverFlagLoopA, 0x4u)
CYK_CONSTANT(uint32_t, kDriverFlagLoopB, 0x8u)
CYK_CONSTANT(uint32_t, kDriverFlagMirror, 0x10u)
CYK_CONSTANT(uint32_t, kDriverFlagActive, 0x20u)
CYK_CONSTANT(uint32_t, kDriverFlagPromoting, 0x40u)
/// Logical GpuVat agent rendered through the BAT path while it crossfades
/// (VAT atlases only serve single-clip playback; keeps VAT <-> BAT seamless).
CYK_CONSTANT(uint32_t, kDriverFlagVatViaBat, 0x80u)

/// 32-byte per-agent animation driver. Times are normalized [0..1].
struct CYK_ALIGN16 GpuAnimDriver {
    uint32_t clipA;       // clip index in the BAT/VAT atlas clip table
    float timeA;          // normalized time [0..1]
    uint32_t clipB;       // second clip when crossfading (== clipA otherwise)
    float timeB;          // normalized time [0..1]
    float blendAlpha;     // 0 = clipA only, 1 = clipB only
    uint32_t atlasId;     // atlas index (bindless slot / atlas table)
    uint32_t flags;       // tier (2 bits) | loop A/B | mirror | active | promoting
    uint32_t customData;  // free: morph offset, speed variation, palette slot...
};
CYK_STATIC_ASSERT_LAYOUT(GpuAnimDriver, 32)

// --- Atlas encodings ------------------------------------------------------
/// BAT record: unit dual quaternion (skinning transform model * invBind),
/// 8 x snorm16 = 16 bytes per bone per frame. Dual part scaled by dualScale.
CYK_CONSTANT(uint32_t, kBatEncodingDualQuatSnorm16, 1u)
/// VAT record: position delta 3 x snorm16 (scaled by positionScale) +
/// octahedral normal 2 x snorm8 = 8 bytes per vertex per frame.
CYK_CONSTANT(uint32_t, kVatEncodingDeltaSnorm16OctNormal8, 1u)

/// Clip table entry shared by BAT and VAT atlases (16 bytes).
struct CYK_ALIGN16 GpuAtlasClip {
    uint32_t frameOffset;  // first baked frame index inside the atlas
    uint32_t frameCount;   // baked frames (first and last inclusive, >= 2)
    float sampleRate;      // baked frames per second
    float duration;        // clip duration in seconds
};
CYK_STATIC_ASSERT_LAYOUT(GpuAtlasClip, 16)

/// GPU BAT atlas descriptor (32 bytes). Offsets are in bytes inside the atlas buffer.
struct CYK_ALIGN16 GpuBatAtlasDesc {
    uint32_t boneCount;
    uint32_t clipCount;
    uint32_t clipTableByteOffset;  // GpuAtlasClip[clipCount]
    uint32_t poseDataByteOffset;   // records: ((frameOffset + frame) * boneCount + bone) * 16
    float dualScale;               // dual part dequantization scale
    uint32_t encoding;             // kBatEncoding*
    uint32_t totalFrames;
    uint32_t reserved;
};
CYK_STATIC_ASSERT_LAYOUT(GpuBatAtlasDesc, 32)

/// GPU VAT atlas descriptor (32 bytes). Offsets are in bytes inside the atlas buffer.
struct CYK_ALIGN16 GpuVatAtlasDesc {
    uint32_t vertexCount;
    uint32_t clipCount;
    uint32_t clipTableByteOffset;  // GpuAtlasClip[clipCount]
    uint32_t frameDataByteOffset;  // records: ((frameOffset + frame) * vertexCount + vertex) * 8
    float positionScale;           // delta dequantization scale (meters)
    uint32_t encoding;             // kVatEncoding*
    uint32_t totalFrames;
    uint32_t reserved;
};
CYK_STATIC_ASSERT_LAYOUT(GpuVatAtlasDesc, 32)

CYK_NAMESPACE_END
