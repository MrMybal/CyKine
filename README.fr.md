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

Repère : +X avant, +Y droite, +Z haut (main gauche), 1 unité = 1 cm. `CyKine::Core` repose sur la base commune de Cyngine : **CySkalyr 0.10** (mathématiques) et
**CySokl 0.2** (types de base, détection du CPU), trouvés par `find_package(CySkalyr 0.10)`.
Cibles optionnelles : `CyKine::Gltf`
(cgltf vendorisé, MIT), `CyKine::CyphysBridge` (Cyphys::Runtime, OFF par défaut).

## Construire

Prérequis : les préfixes installés de CySkalyr et de CySokl à côté de ce dépôt
(`../CySkalyr/build/install*`, `../CySokl/build/install*`), dans la même variante (statique ou
partagée). Les presets les désignent ; pour Debug et les sanitizers,
`python scripts/build_deps.py --variant windows-debug|windows-asan|linux-tsan` les construit depuis
leur commit dans `build/deps/`.

```powershell
python scripts/build.py --preset windows-x64-tests
python scripts/validate.py
```

ou directement avec CMake ≥ 3.24 (`cmake --preset windows-x64-tests` ou `windows-x64-tests-shared`,
`portable-tests` / `portable-tests-shared` / `portable-tsan` avec Ninja, `android-arm64` /
`android-arm64-shared` avec le NDK ; le pont Cyphys 0.3.1 avec `windows-x64-cyphys`, `windows-x64-cyphys-shared`,
`portable-cyphys`, `portable-cyphys-shared` ou `android-arm64-cyphys`). Les assets sont au format `.cykine` 2
(centimètres, repère Cyngine) ; les fichiers de CyKine 0.1 sont refusés avec un message.

## Consommer

```cmake
find_package(CyKine CONFIG REQUIRED)
target_link_libraries(jeu PRIVATE CyKine::CyKine)   # + CyKine::Gltf / CyKine::CyphysBridge si construits
# Slang : slangc -I ${CyKine_SHADERS_DIR} ...
```

Documentation : [docs/Architecture.md](docs/Architecture.md),
[docs/ConsumerHandoff.md](docs/ConsumerHandoff.md), [docs/Validation.md](docs/Validation.md),
[docs/ExecutionPlan.md](docs/ExecutionPlan.md).
