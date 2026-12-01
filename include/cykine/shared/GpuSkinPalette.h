// CyKine — Compact skinning palette structures consumed by Cyveyl compute skinning.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include "GpuCommon.h"

CYK_NAMESPACE_BEGIN

/// Affine skinning matrix: three rows (xyz = rotation*scale, w = translation).
struct CYK_ALIGN16 GpuMat3x4 {
    GpuFloat4 row0;
    GpuFloat4 row1;
    GpuFloat4 row2;
};
CYK_STATIC_ASSERT_LAYOUT(GpuMat3x4, 48)

/// Unit dual quaternion (real = rotation, dual = 0.5 * t * real).
struct CYK_ALIGN16 GpuDualQuat {
    GpuFloat4 real;
    GpuFloat4 dual;
};
CYK_STATIC_ASSERT_LAYOUT(GpuDualQuat, 32)

/// Per-instance skinning dispatch record (16 bytes).
struct CYK_ALIGN16 GpuSkinInstance {
    uint32_t paletteOffset;  // first GpuMat3x4 / GpuDualQuat of this instance
    uint32_t boneCount;
    uint32_t vertexOffset;   // first vertex in the shared vertex stream
    uint32_t vertexCount;
};
CYK_STATIC_ASSERT_LAYOUT(GpuSkinInstance, 16)

/// Four bone influences: joints as 4 x uint16, weights as 4 x unorm16 (16 bytes).
struct CYK_ALIGN16 GpuSkinInfluence {
    uint32_t joints01;   // joint0 | joint1 << 16
    uint32_t joints23;   // joint2 | joint3 << 16
    uint32_t weights01;  // unorm16 weight0 | weight1 << 16
    uint32_t weights23;  // unorm16 weight2 | weight3 << 16
};
CYK_STATIC_ASSERT_LAYOUT(GpuSkinInfluence, 16)

CYK_NAMESPACE_END
