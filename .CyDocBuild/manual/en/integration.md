---
id: integration
title: Integrate a character
description: Link the installed package and evaluate a first pose.
section: CyKine
order: 20
parent: overview
revision: 1
---
## Link the package {#cmake}

Add the installed CyKine, CySkalyr and CySokl prefixes to `CMAKE_PREFIX_PATH`. Use this `CMakeLists.txt` beside a `main.cpp`:

```cmake
cmake_minimum_required(VERSION 3.24)
project(Character LANGUAGES CXX)
find_package(CyKine 0.2 CONFIG REQUIRED)
add_executable(character main.cpp)
target_compile_features(character PRIVATE cxx_std_20)
target_link_libraries(character PRIVATE CyKine::CyKine)
```

`CyKine::CyKine` aggregates Core, Cook when enabled, and GpuShaders. Link only `CyKine::Core` when the application loads prebuilt assets and does not cook them. Optional `CyKine::Gltf` and `CyKine::CyphysBridge` require their own headers and targets.

## Evaluate a pose {#pose}

This complete example creates a two-bone skeleton with a child 100 cm above the root, compresses a rotating clip and evaluates a skin palette:

```cpp
#include <cykine/CyKine.h>
#include <cykine/cook/ClipCompressor.h>
#include <vector>

int main() {
    using namespace cykine;
    std::vector<BoneDesc> bones(2);
    bones[0].name = "root";
    bones[1].name = "child";
    bones[1].parent = 0;
    bones[1].bindLocal.translation = {0, 0, 100.0f};
    Skeleton skeleton;
    if (failed(Skeleton::build(bones, skeleton))) return 1;

    RawAnimClip raw;
    raw.name = "spin";
    raw.frameCount = 31;
    raw.tracks.resize(2);
    for (cysokl::u32 f = 0; f < raw.frameCount; ++f)
        raw.tracks[1].rotations.push_back(cyskalyr::Quat::fromAxisAngle(
            cyskalyr::Vec3::up(), 0.1f * static_cast<float>(f)));
    AnimClip clip;
    if (failed(compressClip(skeleton, raw, CompressionSettings{}, clip))) return 2;

    ClipSampler sampler;
    LocalPose local;
    ModelPose model;
    SkinPalette palette;
    if (failed(sampler.create(skeleton)) || failed(local.create(skeleton)) ||
        failed(model.create(skeleton)) || failed(palette.create(skeleton))) return 3;
    sampler.sample(clip, 0.25f, local);
    localToModel(skeleton, local, model);
    buildSkinPalette(skeleton, model, palette);
    return 0;
}
```

Creation and cooking happen during loading. Keep pose buffers, samplers and per-thread `EvalContext` objects alive for subsequent frames; resize or recreate them when the skeleton changes. The resulting `palette.gpuData()` contains `GpuMat3x4` records for upload.

## Connect the engine {#engine}

| Host subsystem | Integration |
| --- | --- |
| Renderer / Cyveyl | Upload palettes, atlas buffers and 32-byte drivers; compile Slang with `CyKine_SHADERS_DIR` |
| Physics | Implement `IPhysicsRigBridge`, or use the optional Cyphys adapter |
| Terrain / CyVekyr | Implement `ITerrainRaycastProvider`; provide character-relative up |
| ECS / CyOrbe | Keep an animation instance per CPU character and update the tier manager once per world |
| Audio / CyPhonyr | Consume weighted notifies and drive facial overrides from visemes |
| Meshlets / Cyprisme | Consume the same `GpuMat3x4`, `GpuDualQuat` and influence layouts |

The host schedules jobs through `IJobSystem`, advances physics and submits GPU work. Apply root-motion deltas through navigation or character movement rather than moving the same root twice.
