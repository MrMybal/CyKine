---
id: gpu
title: GPU crowds and animation tiers
description: Bake BAT/VAT atlases and promote agents between GPU and CPU evaluation.
section: CyKine
order: 60
parent: overview
revision: 1
---
## Four tiers, one driver {#tiers}

| Tier | Evaluation |
| --- | --- |
| `FullPhysicalRig` | CPU graph/motion matching, IK, physics and morphs |
| `CpuSkeletonLod` | CPU skeleton LOD and reduced update frequency |
| `GpuBat` | GPU bone animation texture/buffer evaluation and skinning |
| `GpuVat` | GPU vertex animation, without CPU bones or runtime skinning |

All agents share the 32-byte, 16-byte-aligned `GpuAnimDriver` layout from `cykine/shared/GpuAnimDriver.h`. Times A/B are normalized. `AnimTierManager` chooses desired tiers from distance, speed and hysteresis, then updates drivers.

## Bake and upload {#atlas}

`BatVatBaker` produces both atlases from the same clips. BAT stores a skinning dual quaternion as eight snorm16 values: 16 bytes/bone/frame. VAT stores position deltas and octahedral normals: 8 bytes/vertex/frame. VAT is baked from decoded BAT frames. Adaptive sampling uses `interpolationTolerance` in cm.

Upload `BatAtlas::gpuBuffer()`, `VatAtlas::gpuBuffer()` and `AnimTierManager::drivers()`, along with descriptors and influence records. Keep atlas clip tables consistent with driver clip indices.

## Promote without a discontinuity {#promotion}

`OnDemandPromoter` decodes the current BAT pose into a CPU slot and starts inertialization from that exact pose. CPU-to-GPU demotion first converges to the BAT pose, then releases the CPU slot. Preallocate enough slots for the desired CPU population. Apply host IK/physics after CPU animation evaluation.

## Compile the shaders {#shaders}

Use `slangc -I ${CyKine_SHADERS_DIR}`. Installed files live under `share/CyKine/shaders/cykine/`, with shared headers in `cykine/shared/`. Entry points are `cykBatEvalMain`, `cykVatEvalMain` and `cykSkinningMain`.

Define `CYK_NO_ENTRY_POINTS` to import functions only, or `CYK_ATLAS_BUFFER RWByteAddressBuffer` for a compatible bindless heap. Route by `driver.flags & kDriverTierMask`: a VAT agent blending through BAT carries `GpuBat | kDriverFlagVatViaBat`. See `examples/UnifiedTierPromotionBatVat.cpp`.
