// CyKine — GPU BAT evaluation: decode + frame interpolation + clipA/clipB
// crossfade of skinning dual quaternions, no CPU skeleton involved.
// Same math as cykine::BatAtlas::evaluateBone (C++ reference decoder).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include "CyKineShared.slang"

CykDualQuat cykBatRecord(CYK_ATLAS_BUFFER atlas, GpuBatAtlasDesc desc, uint globalFrame, uint bone)
{
    uint4 w = atlas.Load4(desc.poseDataByteOffset + (globalFrame * desc.boneCount + bone) * 16u);
    CykDualQuat q;
    q.r = float4(cykUnpackSnorm16x2(w.x), cykUnpackSnorm16x2(w.y));
    q.d = float4(cykUnpackSnorm16x2(w.z), cykUnpackSnorm16x2(w.w)) * desc.dualScale;
    return q;
}

CykDualQuat cykBatSampleClip(CYK_ATLAS_BUFFER atlas, GpuBatAtlasDesc desc, uint clipIndex, float t, uint bone)
{
    GpuAtlasClip c = cykLoadClip(atlas, desc.clipTableByteOffset, min(clipIndex, desc.clipCount - 1u));
    uint f0;
    float a;
    cykFramePosition(c, t, f0, a);
    CykDualQuat q0 = cykBatRecord(atlas, desc, c.frameOffset + f0, bone);
    CykDualQuat q1 = cykBatRecord(atlas, desc, c.frameOffset + f0 + 1u, bone);
    float sgn = dot(q0.r, q1.r) < 0.0 ? -1.0 : 1.0;
    CykDualQuat o;
    o.r = q0.r + (q1.r * sgn - q0.r) * a;
    o.d = q0.d + (q1.d * sgn - q0.d) * a;
    return o;
}

/// Skinning dual quaternion (model * inverseBind) of `bone` for a driver.
CykDualQuat cykEvaluateBatBone(CYK_ATLAS_BUFFER atlas, GpuBatAtlasDesc desc, GpuAnimDriver d, uint bone)
{
    CykDualQuat q = cykBatSampleClip(atlas, desc, d.clipA, d.timeA, bone);
    if (d.blendAlpha > 0.0)
    {
        CykDualQuat b = cykBatSampleClip(atlas, desc, d.clipB, d.timeB, bone);
        float sgn = dot(q.r, b.r) < 0.0 ? -1.0 : 1.0;
        q.r = q.r + (b.r * sgn - q.r) * d.blendAlpha;
        q.d = q.d + (b.d * sgn - q.d) * d.blendAlpha;
    }
    return cykDqNormalize(q);
}

#ifndef CYK_NO_ENTRY_POINTS
struct CykBatEvalParams
{
    GpuBatAtlasDesc desc;
    uint agentCount;
    uint paletteStride;  // palette entries per agent (>= boneCount)
    uint firstAgent;
    uint reserved;
};

[[vk::binding(0, 0)]] ByteAddressBuffer gCykBatAtlas;
[[vk::binding(1, 0)]] StructuredBuffer<GpuAnimDriver> gCykBatDrivers;
[[vk::binding(2, 0)]] RWStructuredBuffer<GpuDualQuat> gCykBatPalette;
[[vk::push_constant]] ConstantBuffer<CykBatEvalParams> gCykBatParams;

/// One thread per (agent, bone): writes the skinning palette of every GpuBat agent.
[shader("compute")]
[numthreads(64, 1, 1)]
void cykBatEvalMain(uint3 id : SV_DispatchThreadID)
{
    CykBatEvalParams p = gCykBatParams;
    uint bones = p.desc.boneCount;
    uint agent = p.firstAgent + id.x / bones;
    uint bone = id.x % bones;
    if (agent >= p.firstAgent + p.agentCount)
        return;
    GpuAnimDriver d = gCykBatDrivers[agent];
    if (!cykDriverActive(d) || cykDriverTier(d) != kDriverTierGpuBat)
        return;
    CykDualQuat q = cykEvaluateBatBone(gCykBatAtlas, p.desc, d, bone);
    GpuDualQuat o;
    o.real = q.r;
    o.dual = q.d;
    gCykBatPalette[agent * p.paletteStride + bone] = o;
}
#endif
