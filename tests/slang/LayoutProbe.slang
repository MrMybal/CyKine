// CyKine — Slang layout probe: binds every shared struct so that slangc
// reflection exposes its std430 layout (compared to the C++ layout by
// tests/SlangLayoutCheck.py).
#include "cykine/shared/GpuAnimDriver.h"
#include "cykine/shared/GpuSkinPalette.h"

StructuredBuffer<GpuAnimDriver> gProbeGpuAnimDriver;
StructuredBuffer<GpuAtlasClip> gProbeGpuAtlasClip;
StructuredBuffer<GpuBatAtlasDesc> gProbeGpuBatAtlasDesc;
StructuredBuffer<GpuVatAtlasDesc> gProbeGpuVatAtlasDesc;
StructuredBuffer<GpuMat3x4> gProbeGpuMat3x4;
StructuredBuffer<GpuDualQuat> gProbeGpuDualQuat;
StructuredBuffer<GpuSkinInstance> gProbeGpuSkinInstance;
StructuredBuffer<GpuSkinInfluence> gProbeGpuSkinInfluence;
RWStructuredBuffer<float> gProbeOut;

[shader("compute")]
[numthreads(1, 1, 1)]
void probeMain(uint3 id : SV_DispatchThreadID)
{
    float v = gProbeGpuAnimDriver[id.x].timeA;
    v += gProbeGpuAtlasClip[id.x].sampleRate;
    v += gProbeGpuBatAtlasDesc[id.x].dualScale;
    v += gProbeGpuVatAtlasDesc[id.x].positionScale;
    v += gProbeGpuMat3x4[id.x].row2.w;
    v += gProbeGpuDualQuat[id.x].dual.w;
    v += float(gProbeGpuSkinInstance[id.x].vertexCount);
    v += float(gProbeGpuSkinInfluence[id.x].weights23);
    gProbeOut[id.x] = v;
}
