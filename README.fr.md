# CyKine

**CyKine** est la librairie d'animation squelettique, de rigging procédural, de physical animation et
d'animation de foules GPU unifiée de **Cyngine** — C++20 + Slang standalone, licence MIT
(Copyright © 2026 MrMybal CyberAlien).

* **Animation CPU SIMD** : squelettes SoA topologiques, dispatch SIMD runtime
  (`scalar / sse2 / avx2 / avx512 / neon / sve`, parité bit à bit, sans `-march=native` ni fast-math),
  compression de clips style ACL (pistes statiques supprimées, Smallest-Three adaptatif, erreur
  < 0,5 mm), graphe d'animation, state machines hiérarchiques, SyncGroups, BlendSpaces 1D/2D,
  Inertialization, Motion Matching SIMD.
* **Rigging** : Two-Bone, Aim/Look-At, FABRIK, Full-Body IK, Foot Locking sol / escaliers / surfaces
  90° et 180°, retargeting, secondary motion, morph targets / rig facial ARKit-FACS.
* **Physical Animation (style GTA / Euphoria)** : pont physique agnostique `IPhysicsRigBridge`,
  profils PD par os, équilibre (centre de masse, polygone de sustentation, capture point, pas de
  rattrapage), réflexes (réaction localisée, catch-fall, protection de la tête), transitions sans
  couture Animation ↔ ActiveRagdoll ↔ FullRagdoll ↔ GetUp.
* **Workflow unifié 4 tiers** : `FullPhysicalRig` / `CpuSkeletonLod` / `GpuBat` / `GpuVat`, tous
  pilotés par le même `GpuAnimDriver` de 32 octets ; atlas BAT/VAT cuits depuis les mêmes clips ;
  promotion à la demande `GpuVat → GpuBat → FullPhysicalRig` avec une discontinuité < 1 mm.

`CyKine::Core` ne dépend que de la bibliothèque standard. Cibles optionnelles : `CyKine::Gltf`
(cgltf vendorisé, MIT), `CyKine::CyphysBridge` (Cyphys::Runtime, OFF par défaut).

## Construire

```powershell
python scripts/build.py --preset windows-x64-tests
python scripts/validate.py
```

ou directement avec CMake ≥ 3.24 (`cmake --preset windows-x64-tests`, `portable-tests` avec Ninja,
`android-arm64` avec le NDK, `windows-x64-cyphys` pour le pont Cyphys).

## Consommer

```cmake
find_package(CyKine CONFIG REQUIRED)
target_link_libraries(jeu PRIVATE CyKine::CyKine)   # + CyKine::Gltf / CyKine::CyphysBridge si construits
# Slang : slangc -I ${CyKine_SHADERS_DIR} ...
```

Documentation : [docs/Architecture.md](docs/Architecture.md),
[docs/ConsumerHandoff.md](docs/ConsumerHandoff.md), [docs/Validation.md](docs/Validation.md),
[docs/ExecutionPlan.md](docs/ExecutionPlan.md).
