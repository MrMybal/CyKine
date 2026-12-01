// CyKine — Shared Slang helpers (imports include/cykine/shared/*.h verbatim).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Compile with: -I <CyKine_SHADERS_DIR> (installed layout ships the shared
// headers under cykine/shared) or -I <repo>/include in the source tree.
// Define CYK_ATLAS_BUFFER (default ByteAddressBuffer) to read atlases from a
// bindless RWByteAddressBuffer (Cyveyl gStorageBuffers[]).
#pragma once

#include "cykine/shared/GpuAnimDriver.h"
#include "cykine/shared/GpuSkinPalette.h"

#ifndef CYK_ATLAS_BUFFER
#define CYK_ATLAS_BUFFER ByteAddressBuffer
#endif

struct CykDualQuat
{
    float4 r;  // real (rotation)
    float4 d;  // dual (0.5 * t * r)
};

float cykUnpackSnorm16(uint bits)
{
    int s = int(bits << 16) >> 16;
    return max(float(s) / 32767.0, -1.0);
}

float2 cykUnpackSnorm16x2(uint w)
{
    return float2(cykUnpackSnorm16(w & 0xFFFFu), cykUnpackSnorm16(w >> 16));
}

float cykUnpackSnorm8(uint bits)
{
    int s = int(bits << 24) >> 24;
    return max(float(s) / 127.0, -1.0);
}

float3 cykOctDecode(float2 e)
{
    float3 n = float3(e.x, e.y, 1.0 - abs(e.x) - abs(e.y));
    float t = clamp(-n.z, 0.0, 1.0);
    n.x += n.x >= 0.0 ? -t : t;
    n.y += n.y >= 0.0 ? -t : t;
    return normalize(n);
}

float4 cykQuatMul(float4 a, float4 b)
{
    return float4(a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                  a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                  a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                  a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
}

float3 cykQuatRotate(float4 q, float3 v)
{
    float3 t = cross(q.xyz, v) * 2.0;
    return v + t * q.w + cross(q.xyz, t);
}

/// Unit dual quaternion normalization (same as cykine::normalizeDualQuat):
/// divide by |real| then remove the dual component parallel to the real part.
CykDualQuat cykDqNormalize(CykDualQuat q)
{
    float len = length(q.r);
    float inv = len > 0.0 ? 1.0 / len : 0.0;
    CykDualQuat o;
    o.r = q.r * inv;
    o.d = q.d * inv;
    o.d = o.d - o.r * dot(o.r, o.d);
    return o;
}

/// Rigid transform of a point by a unit dual quaternion: rotate + 2 * (d * conj(r)).xyz.
float3 cykDqTransformPoint(CykDualQuat q, float3 p)
{
    float4 t = cykQuatMul(q.d, float4(-q.r.xyz, q.r.w));
    return cykQuatRotate(q.r, p) + t.xyz * 2.0;
}

float3 cykDqTransformVector(CykDualQuat q, float3 v)
{
    return cykQuatRotate(q.r, v);
}

GpuAtlasClip cykLoadClip(CYK_ATLAS_BUFFER atlas, uint tableByteOffset, uint clip)
{
    uint4 w = atlas.Load4(tableByteOffset + clip * 16u);
    GpuAtlasClip c;
    c.frameOffset = w.x;
    c.frameCount = w.y;
    c.sampleRate = asfloat(w.z);
    c.duration = asfloat(w.w);
    return c;
}

/// Same frame addressing as the C++ reference decoders.
void cykFramePosition(GpuAtlasClip c, float t, out uint f0, out float alpha)
{
    t = clamp(t, 0.0, 1.0);
    float pos = t * float(c.frameCount - 1u);
    f0 = min(uint(pos), c.frameCount - 2u);
    alpha = pos - float(f0);
}

bool cykDriverActive(GpuAnimDriver d)
{
    return (d.flags & kDriverFlagActive) != 0u;
}

uint cykDriverTier(GpuAnimDriver d)
{
    return d.flags & kDriverTierMask;
}
