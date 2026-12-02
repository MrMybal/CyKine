---
id: integration
title: Intégrer un personnage
description: Lier le package installé et évaluer une première pose.
section: CyKine
order: 20
parent: overview
sourceRevision: 1
---
## Lier le package {#cmake}

Ajoutez les préfixes installés de CyKine, CySkalyr et CySokl à `CMAKE_PREFIX_PATH`. Placez ce `CMakeLists.txt` à côté d'un `main.cpp` :

```cmake
cmake_minimum_required(VERSION 3.24)
project(Character LANGUAGES CXX)
find_package(CyKine 0.2 CONFIG REQUIRED)
add_executable(character main.cpp)
target_compile_features(character PRIVATE cxx_std_20)
target_link_libraries(character PRIVATE CyKine::CyKine)
```

`CyKine::CyKine` regroupe Core, Cook lorsqu'il est activé, et GpuShaders. Liez seulement `CyKine::Core` si l'application charge des assets déjà cuits. Les modules optionnels `CyKine::Gltf` et `CyKine::CyphysBridge` demandent leurs en-têtes et cibles propres.

## Évaluer une pose {#pose}

Cet exemple complet crée un squelette de deux os dont l'enfant est 100 cm au-dessus de la racine, compresse un clip de rotation et évalue une palette de skinning :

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

La création et la cuisson se font au chargement. Conservez les buffers de pose, les samplers et les objets `EvalContext` propres à chaque thread pour les images suivantes ; recréez-les ou redimensionnez-les si le squelette change. `palette.gpuData()` contient les enregistrements `GpuMat3x4` à transférer.

## Raccorder le moteur {#engine}

| Sous-système hôte | Intégration |
| --- | --- |
| Rendu / Cyveyl | Transférer palettes, buffers d'atlas et drivers de 32 octets ; compiler Slang avec `CyKine_SHADERS_DIR` |
| Physique | Implémenter `IPhysicsRigBridge`, ou utiliser l'adaptateur optionnel Cyphys |
| Terrain / CyVekyr | Implémenter `ITerrainRaycastProvider` ; fournir le haut relatif au personnage |
| ECS / CyOrbe | Conserver une instance d'animation par personnage CPU et mettre à jour le gestionnaire de tiers une fois par monde |
| Audio / CyPhonyr | Consommer les notifies pondérés et piloter les overrides faciaux par les visèmes |
| Meshlets / Cyprisme | Consommer les mêmes dispositions `GpuMat3x4`, `GpuDualQuat` et influences |

L'hôte ordonnance les tâches avec `IJobSystem`, avance la physique et soumet le travail GPU. Appliquez les deltas de root motion dans la navigation ou le déplacement du personnage sans déplacer deux fois la même racine.
