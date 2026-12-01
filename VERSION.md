# CyKine — Versions

## 0.1.0 (2026-11-29)

Première version complète, implémentée jalon par jalon selon [docs/ExecutionPlan.md](docs/ExecutionPlan.md).

* **Jalon 0** — socle CMake (export `find_package(CyKine)`), `core/`, structs partagées C++20 ↔ Slang
  (`GpuAnimDriver` = 32 o), squelette SoA topologique + LOD, poses, dispatch SIMD runtime
  (scalar / SSE2 / AVX2 / AVX-512 / NEON / SVE), compression ACL-style, `ClipSampler`, codec `.cykine`.
* **Jalon 1** — notifies, blending + SyncGroups, BlendSpaces 1D/2D, Inertialization quintique/cubique,
  state machines, graphe compilé, base et contrôleur Motion Matching SIMD.
* **Jalon 2** — Two-Bone / Aim / FABRIK / FBIK, Foot Locking (`ITerrainRaycastProvider`, surfaces 90°/180°),
  secondary motion, rig facial FACS + morph targets, retargeting.
* **Jalon 3** — `IPhysicsRigBridge`, `PhysicalProfile`, `BalanceController`, `ReflexBehaviors`,
  `RagdollTransition`, `PhysicalAnimationController`, simulateur rig mock de test.
* **Jalon 4** — `BatVatBaker` (taux adaptatif), `BatAtlas`, `VatAtlas`, `AnimTierManager`,
  `OnDemandPromoter`, shaders `CyKineShared/BatEval/VatEval/Skinning.slang`, `CyKine::GpuShaders`,
  `CyKine_SHADERS_DIR`.
* **Jalon 5** — `CyKine::Gltf` (cgltf 1.15), `CyKine::CyphysBridge`, mesures, scripts, exemples,
  documentation et `docs/ConsumerHandoff.md`.

Format binaire `.cykine` : 1.0.
