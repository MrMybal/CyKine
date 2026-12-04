# CyKine — Handoff consommateurs Cyngine

Contrat d'intégration de CyKine 0.3.0 pour **Cyveyl**, **Cyphys**, **Cyprisme**, **CyOrbe**,
**CyVekyr** et **CyPhonyr**. Tout ce qui suit est disponible via un package installé :

```cmake
find_package(CyKine CONFIG REQUIRED)            # lib/cmake/CyKine
target_link_libraries(app PRIVATE CyKine::CyKine)   # Core + Cook + GpuShaders
# optionnel : CyKine::Gltf (CyKine_HAS_GLTF), CyKine::CyphysBridge (CyKine_HAS_CYPHYS_BRIDGE)
```

Variables exportées : `CyKine_SHADERS_DIR` (`share/CyKine/shaders`), `CyKine_SHADER_INCLUDE_DIRS`,
`CyKine_HAS_COOK`, `CyKine_HAS_GLTF`, `CyKine_HAS_CYPHYS_BRIDGE` ; propriété
`CYKINE_SHADERS_DIR` sur `CyKine::GpuShaders`. Dépendance transitive : **CySkalyr 0.12.0** (et, par
lui, **CySokl 0.3.1**), retrouvée par `find_dependency` ; le consommateur ajoute leurs préfixes à
`CMAKE_PREFIX_PATH`, dans la même variante (statique ou partagée) pour tout le processus. En plus :
Threads sous POSIX, `Cyphys` si le pont est construit.

Repère et unités : ceux de Cyngine, +X avant, +Y droite, +Z haut (main gauche), 1 unité = 1 cm,
radians, secondes ; couples, raideurs et amortissements angulaires en kg·cm² (1 N·m = 1e4). Les
assets glTF sont convertis à l'import par `cyskalyr::kGltfFrame` ; `GltfImportSettings::unitScale`
est le nombre de mètres par unité du fichier.

Types : ceux de CySkalyr, écrits en clair (`cyskalyr::Vec3`, `cyskalyr::Quat`,
`cyskalyr::Transform`, `cyskalyr::Mat3x4`…), entiers et tailles de CySokl (`cysokl::u32`…). Une pose
sans échelle est un `cyskalyr::RigidTransform` (`PhysicsBodyState::pose`, cibles cinématiques de
`IPhysicsRigBridge`) ; une pose dans le monde de Cyphys, un `cyskalyr::WorldRigidTransform`.

Assets : format `.cykine` **2** (cm, repère Cyngine, écrit champ par champ). Un fichier de CyKine 0.1
(format 1, mètres, +Y haut) est refusé avec `Status::VersionMismatch` et un message
(`readCykine(bytes, out, &message)`, `loadCykineFile(path, out, &message)`) : il faut le recuire depuis
sa source. Voir [BinaryFormat.md](BinaryFormat.md).

Changements d'API de la 0.2 (en plus des types et des unités) :

| Avant (0.1) | 0.2 |
| --- | --- |
| `IkResult::error` (distance ou angle selon le solveur) | `distanceError` (cm : two-bone, FABRIK, full body) et `angleError` (rad : aim), l'autre à zéro |
| `CompressionSettings::toleranceMeters`, `CompressionReport::maxErrorMeters` | `tolerance`, `maxError` (cm) |
| `PhysicsBodyState::position` + `rotation` | `PhysicsBodyState::pose` (`cyskalyr::RigidTransform`) |
| `IPhysicsRigBridge::setKinematicTargets(span<const Transform>)` | `span<const cyskalyr::RigidTransform>` |
| `AnimClip::compressedSizeBytes()` : mémoire, `sizeof` des conteneurs compris | octets de la section `CLIP` du fichier, nom exclu (identique partout) |
| notifies et sync markers à temps égal : ordre de `std::sort` | ordre de la source (`std::stable_sort`) |
| `BinaryWriter::pod` / `podArray`, `BinaryReader::pod` / `podArray` | supprimés : scalaires et tableaux de scalaires seulement (`f32Array`, `u32Array`, `vec3Array`, `count`) |

`TwoBoneIkSettings`, `ReflexOutput` et `PhysicsBodyState` ont leur membre aligné sur 16 octets en
premier : plus d'avertissement C4324 chez les consommateurs MSVC (`/W4`).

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

* `CyKine::CyphysBridge` (`CYKINE_ENABLE_CYPHYS=ON`, OFF par défaut) sur **Cyphys 0.3.1**, même repère et
  mêmes unités que CyKine, types de CySkalyr : aucune conversion à la frontière. Presets :
  `windows-x64-cyphys` (`../Cyphys/build/install`, avec `../Cyprism/build/install` dont ce préfixe
  dépend), `windows-x64-cyphys-shared` (`install-shared`), `portable-cyphys` (`install-linux`),
  `portable-cyphys-shared` (`install-linux-shared`), `android-arm64-cyphys`
  (`install-android-arm64-v8a`, construit contre le CySkalyr statique). Les bibliothèques de Cyphys sont
  statiques ; la variante de CySkalyr / CySokl doit être celle du préfixe Cyphys.
* `bridge::CyphysRigBridge::create(world, joints, skeleton, bones, characterWorld, pose, settings)` : une
  capsule par os (rayon en cm, le long du segment vers l'enfant), ConeTwist à l'origine de l'os enfant
  (X local = torsion le long du segment, balancements autour de Y et Z), canal `Pawn` par défaut.
  Collisions internes comme les squelettes de Cyphys : ni les paires articulées ni celles qui se
  chevauchent à la création (`disableSelfCollision` : aucune).
* Poses : `PhysicsBodyState::pose` et `boneWorldPose(i)` (`cyskalyr::WorldRigidTransform`, celle que
  Cyphys tient). Passages : `WorldRigidTransform(DRigidTransform(pose))` à l'aller,
  `RigidTransform(pose.widened())` au retour ; un `Transform` à échelle passe d'abord par `rigidPart()`.
  (La forme `WorldRigidTransform(rigidPart(t))` ne compile qu'avec un `cyskalyr::DTransform` ; les
  `Transform` de CyKine sont en f32.)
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

## Suivi CyInsightLib optionnel

`CYKINE_TRACE=ON` instrumente seulement les modules propres à CyKine. Le package expose
`CyKine_HAS_TRACE` et retrouve le runtime partagé CyInsightLib avec `find_dependency`.
L'application possède l'unique session et doit utiliser le même runtime ; elle marque ses
frames et arrête la session après fermeture des portées et jonction des producteurs.
Les dépendances de CyKine ne sont pas instrumentées par cette option.
Le [manuel](../Documentation/Documentation.html#/fr/tracing) décrit les presets,
le déploiement, les jauges et l'exemple `cykine_ex_trace`.
