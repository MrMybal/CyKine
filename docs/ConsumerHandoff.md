# CyKine — Handoff consommateurs Cyngine

Contrat d'intégration de CyKine 0.1.0 pour **Cyveyl**, **Cyphys**, **Cyprisme**, **CyOrbe**,
**CyVekyr** et **CyPhonyr**. Tout ce qui suit est disponible via un package installé :

```cmake
find_package(CyKine CONFIG REQUIRED)            # lib/cmake/CyKine
target_link_libraries(app PRIVATE CyKine::CyKine)   # Core + Cook + GpuShaders
# optionnel : CyKine::Gltf (CyKine_HAS_GLTF), CyKine::CyphysBridge (CyKine_HAS_CYPHYS_BRIDGE)
```

Variables exportées : `CyKine_SHADERS_DIR` (`share/CyKine/shaders`), `CyKine_SHADER_INCLUDE_DIRS`,
`CyKine_HAS_COOK`, `CyKine_HAS_GLTF`, `CyKine_HAS_CYPHYS_BRIDGE` ; propriété
`CYKINE_SHADERS_DIR` sur `CyKine::GpuShaders`. Dépendance transitive : **CySkalyr 0.10** (et, par
lui, **CySokl 0.2**), retrouvée par `find_dependency` ; le consommateur ajoute leurs préfixes à
`CMAKE_PREFIX_PATH`, dans la même variante (statique ou partagée) pour tout le processus. En plus :
Threads sous POSIX, `Cyphys` si le pont est construit.

Repère et unités : ceux de Cyngine, +X avant, +Y droite, +Z haut (main gauche), 1 unité = 1 cm,
radians, secondes ; couples, raideurs et amortissements angulaires en kg·cm² (1 N·m = 1e4). Les
assets glTF sont convertis à l'import par `cyskalyr::kGltfFrame` ; `GltfImportSettings::unitScale`
est le nombre de mètres par unité du fichier.

Palier SIMD : celui de Cyngine, `cysokl::activeCpuBackend()`, commun à CySokl, CySkalyr et CyKine.
On le borne avec `CYSOKL_MAX_CPU_BACKEND` ou `cykine::setSimdLevel()` ; la variable `CYKINE_SIMD`
n'existe plus. `cykine::libraryFloatEnvironmentIsStrict()` vaut faux si CyKine a été compilé avec
contraction FMA ou fast-math.

---

## Cyveyl (rendu Vulkan)

**Ce que CyKine fournit**

| Donnée | Source | Format GPU |
| --- | --- | --- |
| Drivers d'agents | `AnimTierManager::drivers()` | `GpuAnimDriver[]` (32 o, SSBO, upload par frame) |
| Atlas os | `BatAtlas::gpuBuffer()` + `desc()` | `ByteAddressBuffer` + `GpuBatAtlasDesc` (push constant) |
| Atlas sommets | `VatAtlas::gpuBuffer()` + `desc()` | `ByteAddressBuffer` + `GpuVatAtlasDesc` |
| Palettes CPU (tiers 0/1) | `SkinPalette::gpuData()` ou `OnDemandPromoter::slotDualQuats()` | `GpuMat3x4[]` (48 o) / `GpuDualQuat[]` (32 o) |
| Influences | `SkinnedMesh::packInfluences()` | `GpuSkinInfluence[]` (16 o) |
| Morphs | `MorphWeights` / `MorphTargetSet` | poids float + deltas creux |

**Shaders** (`${CyKine_SHADERS_DIR}/cykine/`) : `CyKineShared.slang`, `CyKineBatEval.slang`
(`cykEvaluateBatBone`, entrée `cykBatEvalMain`), `CyKineVatEval.slang` (`cykEvaluateVatVertex`,
entrée `cykVatEvalMain`), `CyKineSkinning.slang` (`cykSkinDualQuat`, `cykSkinLinear`, entrée
`cykSkinningMain`).

* Compiler avec `slangc -I ${CyKine_SHADERS_DIR}` (les headers partagés sont copiés sous
  `cykine/shared/`).
* `#define CYK_ATLAS_BUFFER RWByteAddressBuffer` avant l'include pour lire depuis le heap bindless
  `gStorageBuffers[]` ; `#define CYK_NO_ENTRY_POINTS` pour n'importer que les fonctions.
* Router par `driver.flags & kDriverTierMask` (et non par le tier logique) : un agent VAT en fondu
  porte `GpuBat | kDriverFlagVatViaBat`.
* Layout vérifié : `tests/SlangLayoutCheck.py` compare les offsets C++ à la réflexion `slangc`.

## Cyphys (physique)

* `CyKine::CyphysBridge` (`CYKINE_ENABLE_CYPHYS=ON`, OFF par défaut ; preset
  `windows-x64-cyphys` qui pointe sur `../Cyphys/build/install` et `../Cyprism/build/install`).
* `bridge::CyphysRigBridge::create(world, joints, skeleton, bones, characterWorld, pose)` : une capsule
  par os, ConeTwist à l'origine de l'os enfant, canal `Pawn` par défaut.
* Boucle : `PhysicalAnimationController::update()` → `CyphysRigBridge::step(world, dt, 4)` (4 sous-pas
  { couples PD stables CyKine → `PhysicsWorld::step(dt/4)` }). Si Cyphys est avancé ailleurs, appeler
  `applyDrives(h)` avant chaque `step(h)`.
* `bridge::CyphysTerrainRaycaster` pour `FootLock` / `BalanceController` (sol, escaliers, murs).
* Déterminisme : CyKine est déterministe à pas fixe ; les hitboxes peuvent suivre
  `PhysicalAnimationController::bodies()` ou `ModelPose`.
* Tout autre moteur physique : implémenter `IPhysicsRigBridge` (11 méthodes).

## Cyprisme (meshlets)

* Les meshlets skinnés consomment les mêmes palettes (`GpuMat3x4` / `GpuDualQuat`) et
  `GpuSkinInfluence` ; aucune dépendance directe dans `CyKine::Core`.
* Pour des bornes de meshlets animés : `VatAtlas` donne des positions exactes par frame (calcul de
  bornes au cook), `BatAtlas::evaluatePalette` donne les transformations par os.

## CyOrbe (ECS)

* Composants recommandés : `AnimAgent { int32 agentId; }` (index `AnimTierManager`),
  `CpuRigSlot { int32 slot; }` (`OnDemandPromoter::slotOf`), `AnimGraphInstance` /
  `MotionMatchingController` par entité de tier 0/1, `PhysicalAnimationController` pour les
  entités physiques.
* Systèmes : `updateTiers(dt, camera)` (une fois par monde) → `OnDemandPromoter::update(dt)` → graphes
  CPU (parallélisables via `IJobSystem` / `ThreadPoolJobSystem`, aucune allocation) → upload.
* Tous les buffers sont alloués à la création ; aucune API d'évaluation n'alloue.

## CyVekyr (navigation de foules, surfaces)

* `AnimTierManager::setPosition` / `setSpeed` / `play(agent, clip, fade)` depuis la navigation ;
  root motion disponible via `ClipSampler::rootMotionDelta` / `AnimGraphInstance::rootMotionDelta`.
* Surfaces arbitraires : `FootLock` et `BalanceController` utilisent l'axe up du personnage
  (`characterWorld.rotation`) ⇒ murs (90°), plafonds (180°), planètes ; fournir un
  `ITerrainRaycastProvider` sur le navmesh.
* Foules : tier `GpuVat` (8 o/sommet/frame), promotion `requestPromote(agent, FullPhysicalRig)` sur
  impact / zoom / dialogue, démotion automatique (`PromoterSettings::followDesiredTiers`).

## CyPhonyr (audio)

* Notifies temporels : `AnimGraphInstance::notifies()` (ou `collectNotifies`) — `NotifyEvent { id,
  clip, payload, phase (Instant/Begin/End), time, weight }`. Convention : `NotifyId("Footstep")`,
  `payload` = indice du pied ; `weight` = poids de mélange du clip émetteur (filtrer < 0,5).
* Lip sync : `FacialRig::setOverride(channel, value, weight)` sur les canaux ARKit (visèmes →
  `jawOpen`, `mouthPucker`, `mouthFunnel`, ...).

---

## Garanties vérifiées

* 0 allocation dynamique dans `evaluate()` (échantillonnage, blend, FK, palettes, graphe, MM, IK,
  physical animation) et `updateTiers()` / `OnDemandPromoter::update()`.
* Parité bit à bit des kernels SIMD (SSE2 / AVX2 / AVX-512 vs scalaire sur x64).
* Promotion `GpuVat → GpuBat → FullPhysicalRig` et retour : < 1 mm de discontinuité.
* Voir [Validation.md](Validation.md) pour la liste des tests et les mesures.
