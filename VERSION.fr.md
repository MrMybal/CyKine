# CyKine — Versions

## Non publié

- Instrumentation optionnelle CyInsightLib de CyKine : portées CPU, jauges, avertissements, exemple de capture et intégration du package CMake. Les dépendances restent inchangées.

## 0.2.0 (2026-12-01)

Portage sur la base commune de Cyngine. Incompatible avec la 0.1 (API, unités, format).

* **Base Cyngine** — types et maths de **CySkalyr 0.10** (`cyskalyr::Vec3`, `Quat`, `Transform`,
  `Mat3x4`, `DualQuat`, fonctions élémentaires exactes), entiers et détection CPU de **CySokl 0.2** ;
  palier SIMD commun (`CYSOKL_MAX_CPU_BACKEND`), variantes statique et partagée.
* **Repère et unités** — +X avant, +Y droite, +Z haut, main gauche ; 1 unité = 1 cm, radians,
  secondes ; couples et raideurs en kg·cm² (1 N·m = 1e4). Import glTF par `cyskalyr::kGltfFrame`.
* **API** — `IkResult::distanceError` / `angleError` ; `CompressionSettings::tolerance`,
  `CompressionReport::maxError` ; poses sans échelle en `cyskalyr::RigidTransform`
  (`PhysicsBodyState::pose`, cibles cinématiques) ; ordre stable des notifies et sync markers ;
  `compressedSizeBytes()` = octets du fichier.
* **Format `.cykine` 2** — cm, repère Cyngine, chaque structure écrite champ par champ (plus aucun
  octet de bourrage dans les fichiers) ; le format 1 est refusé avec un message.
* **Pont Cyphys 0.3.1** — `WorldRigidTransform` / `RigidTransform`, capsules le long de Z local,
  ConeTwist d'axe principal X, collisions internes comme les squelettes de Cyphys, presets pour les
  cinq préfixes de Cyphys.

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


## Limites et suivi

La 0.2.0 change les API, unités et assets de la 0.1 ; recuire les anciens fichiers depuis leurs sources.
macOS, Windows ARM64 et l'exécution SVE ne sont pas vérifiés dans la matrice du projet.
Le pont Cyphys est optionnel ; le moteur hôte gère le rendu et la physique.
Aucun statut Alpha/Beta/Stable n'est déclaré dans les métadonnées du projet.
Les problèmes sont suivis dans [GitHub Issues](https://github.com/MrMybal/CyKine/issues).
