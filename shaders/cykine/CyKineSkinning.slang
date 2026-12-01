// CyKine — Compute skinning helpers for Cyveyl (dual quaternion DLB and
// Mat3x4 linear blend), same math as cykine::skinDualQuat / skinLinear.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include "CyKineShared.slang"

void cykUnpackInfluence(GpuSkinInfluence inf, out uint4 joints, out float4 weights)
{
    joints = uint4(inf.joints01 & 0xFFFFu, inf.joints01 >> 16, inf.joints23 & 0xFFFFu, inf.joints23 >> 16);
    weights = float4(float(inf.weights01 & 0xFFFFu), float(inf.weights01 >> 16), float(inf.weights23 & 0xFFFFu),
                     float(inf.weights23 >> 16)) / 65535.0;
}

CykDualQuat cykLoadDualQuat(StructuredBuffer<GpuDualQuat> palette, uint index)
{
    GpuDualQuat g = palette[index];
    CykDualQuat q;
    q.r = g.real;
    q.d = g.dual;
    return q;
}

/// Dual quaternion linear blending (antipodality resolved against the first influence).
float3 cykSkinDualQuat(StructuredBuffer<GpuDualQuat> palette, uint paletteBase, GpuSkinInfluence inf, float3 position,
                       inout float3 normal)
{
    uint4 j;
    float4 w;
    cykUnpackInfluence(inf, j, w);
    CykDualQuat first = cykLoadDualQuat(palette, paletteBase + j.x);
    CykDualQuat acc;
    acc.r = float4(0.0, 0.0, 0.0, 0.0);
    acc.d = float4(0.0, 0.0, 0.0, 0.0);
    [unroll]
    for (uint k = 0u; k < 4u; ++k)
    {
        if (w[k] <= 0.0)
            continue;
        CykDualQuat q = cykLoadDualQuat(palette, paletteBase + j[k]);
        float s = dot(q.r, first.r) < 0.0 ? -w[k] : w[k];
        acc.r += q.r * s;
        acc.d += q.d * s;
    }
    CykDualQuat n = cykDqNormalize(acc);
    normal = cykDqTransformVector(n, normal);
    return cykDqTransformPoint(n, position);
}

float3 cykMat3x4Point(GpuMat3x4 m, float3 p)
{
    return float3(dot(m.row0.xyz, p) + m.row0.w, dot(m.row1.xyz, p) + m.row1.w, dot(m.row2.xyz, p) + m.row2.w);
}

float3 cykMat3x4Vector(GpuMat3x4 m, float3 v)
{
    return float3(dot(m.row0.xyz, v), dot(m.row1.xyz, v), dot(m.row2.xyz, v));
}

/// Linear blend skinning with a Mat3x4 palette (CPU tiers upload SkinPalette as GpuMat3x4[]).
float3 cykSkinLinear(StructuredBuffer<GpuMat3x4> palette, uint paletteBase, GpuSkinInfluence inf, float3 position,
                     inout float3 normal)
{
    uint4 j;
    float4 w;
    cykUnpackInfluence(inf, j, w);
    float3 p = float3(0.0, 0.0, 0.0);
    float3 n = float3(0.0, 0.0, 0.0);
    [unroll]
    for (uint k = 0u; k < 4u; ++k)
    {
        if (w[k] <= 0.0)
            continue;
        GpuMat3x4 m = palette[paletteBase + j[k]];
        p += cykMat3x4Point(m, position) * w[k];
        n += cykMat3x4Vector(m, normal) * w[k];
    }
    normal = normalize(n);
    return p;
}

#ifndef CYK_NO_ENTRY_POINTS
[[vk::binding(0, 0)]] StructuredBuffer<GpuSkinInstance> gCykSkinInstances;
[[vk::binding(1, 0)]] StructuredBuffer<GpuDualQuat> gCykSkinPalette;
[[vk::binding(2, 0)]] StructuredBuffer<float4> gCykSkinRestPositions;
[[vk::binding(3, 0)]] StructuredBuffer<float4> gCykSkinRestNormals;
[[vk::binding(4, 0)]] StructuredBuffer<GpuSkinInfluence> gCykSkinInfluences;
[[vk::binding(5, 0)]] RWStructuredBuffer<float4> gCykSkinnedPositions;
[[vk::binding(6, 0)]] RWStructuredBuffer<float4> gCykSkinnedNormals;

struct CykSkinningParams
{
    uint instance;
    uint outputOffset;
    uint reserved0;
    uint reserved1;
};
[[vk::push_constant]] ConstantBuffer<CykSkinningParams> gCykSkinParams;

/// One thread per vertex of one skinned instance (dual quaternion palette).
[shader("compute")]
[numthreads(64, 1, 1)]
void cykSkinningMain(uint3 id : SV_DispatchThreadID)
{
    GpuSkinInstance inst = gCykSkinInstances[gCykSkinParams.instance];
    if (id.x >= inst.vertexCount)
        return;
    uint v = inst.vertexOffset + id.x;
    float3 n = gCykSkinRestNormals[v].xyz;
    float3 p = cykSkinDualQuat(gCykSkinPalette, inst.paletteOffset, gCykSkinInfluences[v], gCykSkinRestPositions[v].xyz, n);
    gCykSkinnedPositions[gCykSkinParams.outputOffset + id.x] = float4(p, 1.0);
    gCykSkinnedNormals[gCykSkinParams.outputOffset + id.x] = float4(normalize(n), 0.0);
}
#endif
