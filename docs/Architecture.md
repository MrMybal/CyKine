# CyKine — Architecture

CyKine est la librairie d'animation de **Cyngine** : squelettes SoA SIMD, clips compressés,
graphe d'animation, Motion Matching, IK, Physical Animation / Active Ragdoll et workflow
unifié 4 tiers CPU ↔ GPU BAT ↔ GPU VAT. C++20 pur + Slang, licence MIT.

## Cibles CMake

| Cible | Contenu | Dépendances |
| --- | --- | --- |
| `CyKine::Core` | core, shared, skeleton, clip, graph, locomotion, rigging, physical, tiers, lecture `.cykine` | CySkalyr 0.12.0, CySokl 0.3.1, bibliothèque standard C++20 |
| `CyKine::Cook` | `ClipCompressor`, `MotionDbBuilder`, `BatVatBaker` | `CyKine::Core` |
| `CyKine::GpuShaders` | interface : propriété `CYKINE_SHADERS_DIR`, shaders `shaders/cykine/*.slang` | `CyKine::Core` |
| `CyKine::Gltf` (opt-in `CYKINE_BUILD_GLTF`) | `importGltfFile` / `importGltfMemory` (cgltf 1.15 vendorisé) | `CyKine::Cook` |
| `CyKine::CyphysBridge` (opt-in `CYKINE_ENABLE_CYPHYS`, OFF par défaut) | `CyphysRigBridge`, `CyphysTerrainRaycaster` | `CyKine::Core`, `Cyphys::Runtime` |
| `CyKine::CyKine` | interface Core + Cook + GpuShaders | — |

Le build ordinaire ne télécharge rien à la configuration. Le mode optionnel `CYKINE_TRACE` peut récupérer CyInsightLib si le runtime partagé n'est pas fourni par l'hôte ou un package installé. `CyKine::Core` ne connaît ni Vulkan, ni Cyveyl, ni Cyphys,
ni Cyprisme : la physique passe par `IPhysicsRigBridge`, le sol par `ITerrainRaycastProvider`,
le parallélisme par `IJobSystem`.

## Flux de données par frame

```
              ┌──────────── CPU tiers (FullPhysicalRig / CpuSkeletonLod) ───────────┐
 params ──► AnimGraphInstance / MotionMatchingController ──► LocalPose (SoA)       │
              │  (ClipSampler: décodage clés + blend SIMD, SyncGroups,             │
              │   Inertializer, notifies, root motion)                             │
              ▼                                                                    │
           IK / FootLock / SecondaryMotion / FacialRig / Retargeter                │
              ▼                                                                    │
           PhysicalAnimationController ◄──► IPhysicsRigBridge (Cyphys)             │
              ▼                                                                    │
           localToModel (FK) ──► SkinPalette (Mat3x4) / DualQuat ──► Cyveyl skinning │
              └────────────────────────────────────────────────────────────────────┘
 AnimTierManager.updateTiers()  ──►  GpuAnimDriver[] (32 o/agent)  ──► SSBO
 OnDemandPromoter.update()      ──►  bascules zéro-pop GPU ↔ CPU
 CyKineBatEval.slang / CyKineVatEval.slang (Cyveyl) lisent le même driver + atlas BAT/VAT
```

## Principes

* **Zéro allocation** dans `evaluate()` / `update()` / `updateTiers()` : tous les buffers sont
  créés à l'initialisation (`AlignedArray`, `FrameAllocator`, `EvalContext`). Les tests remplacent
  `operator new` et comptent aussi `alignedAllocate()` (`cyktest::AllocationProbe`).
* **SoA + SIMD** : `LocalPose` = 10 flux float (`rx ry rz rw tx ty tz sx sy sz`) paddés à 16 voies.
  Les kernels (`src/simd/KernelBody.inl`) sont instanciés par ISA (`Scalar`, `Sse2`, `Avx2`,
  `Avx512`, `Neon`, `Sve`) avec des flags par fichier ; le dispatch suit le palier de Cyngine
  (`cysokl::activeCpuBackend`, borné par `CYSOKL_MAX_CPU_BACKEND` ou `setSimdLevel`). Même séquence d'opérations IEEE partout ⇒ **parité bit à bit**
  vérifiée (pas de `-march=native`, pas de `-ffast-math`, `/fp:strict`, `-ffp-contract=off`).
* **Squelette topologique** : parents avant enfants ⇒ FK linéaire, masques de LOD hiérarchiques.
* **Déterminisme** : pas fixe, pas d'aléatoire, résultats identiques entre ISA.

## Modules (headers publics)

| Dossier | Rôle |
| --- | --- |
| `core/` | `Types` (types de CySkalyr, SoaTransform4/8), `Cpu`, `Memory`, `FrameAllocator`, `Hash` (ids 64 bits FNV-1a), `JobSystem`, `Status`, `Version` |
| `shared/` | `GpuCommon`, `GpuAnimDriver` (32 o), `GpuSkinPalette` — compilés tels quels en C++20 et Slang |
| `skeleton/` | `Skeleton`, `Pose` (LocalPose / ModelPose / SkinPalette / MorphWeights / BoneMask / EvalContext), `Retargeting` |
| `clip/` | `AnimClip` (brut + compressé), `ClipSampler`, `AnimNotifies` |
| `graph/` | `Blending` (+ SyncGroups), `BlendSpace` 1D/2D, `Inertializer`, `StateMachine`, `AnimGraph` |
| `locomotion/` | `MotionDatabase`, `MotionMatcher` (+ contrôleur, prédiction de trajectoire) |
| `rigging/` | `IkSolvers` (Two-Bone, Aim, FABRIK, FBIK), `FootLock`, `SecondaryMotion`, `FacialRig` |
| `physical/` | `PhysicsRigBridge`, `PhysicalProfile`, `BalanceController`, `ReflexBehaviors`, `RagdollTransition` (+ `PhysicalAnimationController`) |
| `tiers/` | `BatAtlas`, `VatAtlas`, `Skinning`, `AnimTierManager`, `OnDemandPromoter` |
| `cook/` | `ClipCompressor`, `MotionDbBuilder`, `BatVatBaker`, `BinaryCodec` |
| `io/`, `bridge/` | `GltfAnimImporter`, `CyphysBridge` (cibles optionnelles) |

Voir aussi : [UnifiedTieringBatVat.md](UnifiedTieringBatVat.md),
[PhysicalAnimationEuphoria.md](PhysicalAnimationEuphoria.md),
[MotionMatchingAndInertial.md](MotionMatchingAndInertial.md), [RiggingAndIk.md](RiggingAndIk.md),
[BinaryFormat.md](BinaryFormat.md), [Validation.md](Validation.md),
[ConsumerHandoff.md](ConsumerHandoff.md).
