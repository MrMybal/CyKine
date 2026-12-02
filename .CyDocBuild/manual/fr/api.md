---
id: api
title: Plan de l'API publique
description: Retrouver en-têtes, fonctions, types publics et exports du package.
section: CyKine
order: 80
parent: overview
sourceRevision: 1
---
## En-têtes et cibles {#headers}

Incluez `cykine/CyKine.h` pour Core. Les API optionnelles ont leurs propres en-têtes et cibles de liaison :

| En-tête | Cible | Points d'entrée principaux |
| --- | --- | --- |
| `cykine/skeleton/Skeleton.h` | Core | `Skeleton::build`, indices topologiques des os |
| `cykine/skeleton/Pose.h` | Core | `LocalPose`, `ModelPose`, `SkinPalette`, `localToModel`, `buildSkinPalette` |
| `cykine/clip/ClipSampler.h` | Core | `ClipSampler::create`, `sample`, `sampleCurves`, `rootMotionDelta` |
| `cykine/graph/AnimGraph.h` | Core | `AnimGraph`, `AnimGraphInstance` |
| `cykine/locomotion/MotionMatcher.h` | Core | `MotionMatchingController` |
| `cykine/cook/ClipCompressor.h` | Cook | `compressClip`, `measureClipError` |
| `cykine/cook/BatVatBaker.h` | Cook | Cuisson BAT/VAT |
| `cykine/cook/BinaryCodec.h` | Core | `CykineAsset`, lecture/écriture binaire |
| `cykine/io/GltfAnimImporter.h` | Gltf | `importGltfFile`, `importGltfMemory` |
| `cykine/bridge/CyphysBridge.h` | CyphysBridge | `CyphysRigBridge`, `CyphysTerrainRaycaster` |

Les noms de cibles portent le préfixe `CyKine::`. Les types sont explicitement `cyskalyr::Vec3`, `Quat`, `Transform`, `Mat3x4` et `DualQuat` ; entiers et tailles utilisent `cysokl::`. CyKine ne fournit pas d'alias mathématiques propres.

## Fonctions de pose et de clip {#functions}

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

Allouez les poses de sortie pour le squelette avant l'évaluation. Vérifiez les statuts avec `failed()` / `succeeded()`. La compression demande Cook ; la lecture de conteneurs demande Core. Gardez squelettes et clips en vie tant que des objets les référencent.

## Informations exportées du package {#exports}

Le package exporte `CyKine_SHADERS_DIR`, `CyKine_SHADER_INCLUDE_DIRS`, `CyKine_HAS_COOK`, `CyKine_HAS_GLTF` et `CyKine_HAS_CYPHYS_BRIDGE`. `CyKine::GpuShaders` porte la propriété `CYKINE_SHADERS_DIR`. `versionString()` retourne la version de la bibliothèque liée ; `libraryFloatEnvironmentIsStrict()` indique son mode de compilation flottante.
