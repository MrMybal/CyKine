---
id: api
title: Public API map
description: Find public headers, functions, data types and package exports.
section: CyKine
order: 80
parent: overview
revision: 1
---
## Includes and targets {#headers}

Include `cykine/CyKine.h` for Core. Optional APIs have separate includes and link targets:

| Include | Target | Main entry points |
| --- | --- | --- |
| `cykine/skeleton/Skeleton.h` | Core | `Skeleton::build`, topological bone indices |
| `cykine/skeleton/Pose.h` | Core | `LocalPose`, `ModelPose`, `SkinPalette`, `localToModel`, `buildSkinPalette` |
| `cykine/clip/ClipSampler.h` | Core | `ClipSampler::create`, `sample`, `sampleCurves`, `rootMotionDelta` |
| `cykine/graph/AnimGraph.h` | Core | `AnimGraph`, `AnimGraphInstance` |
| `cykine/locomotion/MotionMatcher.h` | Core | `MotionMatchingController` |
| `cykine/cook/ClipCompressor.h` | Cook | `compressClip`, `measureClipError` |
| `cykine/cook/BatVatBaker.h` | Cook | BAT/VAT cooking |
| `cykine/cook/BinaryCodec.h` | Core | `CykineAsset`, binary readers/writers |
| `cykine/io/GltfAnimImporter.h` | Gltf | `importGltfFile`, `importGltfMemory` |
| `cykine/bridge/CyphysBridge.h` | CyphysBridge | `CyphysRigBridge`, `CyphysTerrainRaycaster` |

Target names use the `CyKine::` prefix. Types are explicitly `cyskalyr::Vec3`, `Quat`, `Transform`, `Mat3x4` and `DualQuat`; integer/size types use `cysokl::`. No CyKine math aliases are provided.

## Pose and clip functions {#functions}

```cpp
Status compressClip(const Skeleton& skeleton, const RawAnimClip& raw,
                    const CompressionSettings& settings, AnimClip& out,
                    CompressionReport* report = nullptr);
void localToModel(const Skeleton& skeleton, const LocalPose& local,
                  ModelPose& model, cysokl::u32 lod = 0);
void buildSkinPalette(const Skeleton& skeleton, const ModelPose& model,
                      SkinPalette& palette);
Status loadCykineFile(const std::string& path, CykineAsset& out,
                      std::string* message = nullptr);
```

Allocate output poses for the skeleton before evaluation. Check status with `failed()` / `succeeded()`. Compression requires Cook; reading containers requires Core. Keep skeletons and clips alive while objects hold references to them.

## Exported package information {#exports}

The package exports `CyKine_SHADERS_DIR`, `CyKine_SHADER_INCLUDE_DIRS`, `CyKine_HAS_COOK`, `CyKine_HAS_GLTF` and `CyKine_HAS_CYPHYS_BRIDGE`. `CyKine::GpuShaders` carries the `CYKINE_SHADERS_DIR` property. `versionString()` returns the linked library version; `libraryFloatEnvironmentIsStrict()` reports its floating-point compilation mode.
