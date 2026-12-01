// CyKine — GPU VAT evaluation: decode + frame interpolation + clipA/clipB
// crossfade of vertex deltas (50k+ crowds, no bones, no skinning).
// Same math as cykine::VatAtlas::evaluateVertex (C++ reference decoder).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include "CyKineShared.slang"

void cykVatRecord(CYK_ATLAS_BUFFER atlas, GpuVatAtlasDesc desc, uint globalFrame, uint vertex, out float3 delta,
                  out float3 normal)
{
    uint2 w = atlas.Load2(desc.frameDataByteOffset + (globalFrame * desc.vertexCount + vertex) * 8u);
    float2 xy = cykUnpackSnorm16x2(w.x);
    float z = cykUnpackSnorm16(w.y);
    delta = float3(xy, z) * desc.positionScale;
    normal = cykOctDecode(float2(cykUnpackSnorm8(w.y >> 16), cykUnpackSnorm8(w.y >> 24)));
}

void cykVatSampleClip(CYK_ATLAS_BUFFER atlas, GpuVatAtlasDesc desc, uint clipIndex, float t, uint vertex,
                      out float3 delta, out float3 normal)
{
    GpuAtlasClip c = cykLoadClip(atlas, desc.clipTableByteOffset, min(clipIndex, desc.clipCount - 1u));
    uint f0;
    float a;
    cykFramePosition(c, t, f0, a);
    float3 d0, n0, d1, n1;
    cykVatRecord(atlas, desc, c.frameOffset + f0, vertex, d0, n0);
    cykVatRecord(atlas, desc, c.frameOffset + f0 + 1u, vertex, d1, n1);
    delta = d0 + (d1 - d0) * a;
    normal = n0 + (n1 - n0) * a;
}

/// Position delta (relative to the rest vertex) and normal for a driver.
void cykEvaluateVatVertex(CYK_ATLAS_BUFFER atlas, GpuVatAtlasDesc desc, GpuAnimDriver d, uint vertex,
                          out float3 delta, out float3 normal)
{
    cykVatSampleClip(atlas, desc, d.clipA, d.timeA, vertex, delta, normal);
    if (d.blendAlpha > 0.0)
    {
        float3 db, nb;
        cykVatSampleClip(atlas, desc, d.clipB, d.timeB, vertex, db, nb);
        delta = delta + (db - delta) * d.blendAlpha;
        normal = normal + (nb - normal) * d.blendAlpha;
    }
    normal = normalize(normal);
}

#ifndef CYK_NO_ENTRY_POINTS
struct CykVatEvalParams
{
    GpuVatAtlasDesc desc;
    uint agentCount;
    uint firstAgent;
    uint reserved0;
    uint reserved1;
};

[[vk::binding(0, 0)]] ByteAddressBuffer gCykVatAtlas;
[[vk::binding(1, 0)]] StructuredBuffer<GpuAnimDriver> gCykVatDrivers;
[[vk::binding(2, 0)]] StructuredBuffer<float4> gCykVatRestPositions;
[[vk::binding(3, 0)]] RWStructuredBuffer<float4> gCykVatPositions;
[[vk::binding(4, 0)]] RWStructuredBuffer<float4> gCykVatNormals;
[[vk::push_constant]] ConstantBuffer<CykVatEvalParams> gCykVatParams;

/// One thread per (agent, vertex): animated positions / normals of every GpuVat agent.
[shader("compute")]
[numthreads(64, 1, 1)]
void cykVatEvalMain(uint3 id : SV_DispatchThreadID)
{
    CykVatEvalParams p = gCykVatParams;
    uint verts = p.desc.vertexCount;
    uint agent = p.firstAgent + id.x / verts;
    uint vertex = id.x % verts;
    if (agent >= p.firstAgent + p.agentCount)
        return;
    GpuAnimDriver d = gCykVatDrivers[agent];
    if (!cykDriverActive(d) || cykDriverTier(d) != kDriverTierGpuVat)
        return;
    float3 delta, normal;
    cykEvaluateVatVertex(gCykVatAtlas, p.desc, d, vertex, delta, normal);
    uint o = agent * verts + vertex;
    gCykVatPositions[o] = float4(gCykVatRestPositions[vertex].xyz + delta, 1.0);
    gCykVatNormals[o] = float4(normal, 0.0);
}
#endif
