# CyKine — Plan d'Architecture & Spécification Complète

> **Document de référence & brief d'implémentation** destiné à guider le développement complet de **CyKine** (Moteur d'Animation, Rigging Procédural, Physical Animation & GPU Crowd Animation Unifié de **Cyngine**), **100 % standalone** et aligné sur les standards de **`CyDSP`**, **`Cyprisme`**, **`Cyveyl`**, **`Cyphys`** et **`CyVekyr`**.

---

## 1. Vision & Positionnement dans l'écosystème Cyngine

**CyKine** est une librairie **C++20 + Slang standalone (licence MIT)** qui résout d'un seul bloc trois défis majeurs des moteurs AAA modernes :

1. **Animation & Rigging Moderne (CPU SIMD)** :
   * Squelettes **SoA** évalués en **AVX2 / AVX-512 / NEON**, compression de clips *(style ACL : Smallest-Three adaptatif)*, **Animation Graph**, **State Machines + Sync Groups**, **BlendSpaces 1D/2D**, **Inertialization**, **Motion Matching**, **IK complet** *(Two-Bone, Look-At/Aim, FABRIK, Full-Body IK, Foot Locking sol & surfaces)*, **Retargeting**, **Secondary Motion** et **Morph Targets / Facial FACS**.
2. **Physical Animation & Active Ragdoll *(style GTA / Euphoria)*** :
   * Contrôleurs PD par os/membre (`stiffness`, `damping`, `maxTorque`, `physicsWeight`), **équilibre dynamique (Center of Mass / Support Polygon)**, **pas de rattrapage (*Stumble / Recovery Step*)**, réflexes protecteurs (*Catch-Fall*, protection tête, hit-reactions directionnelles localisées) et **transitions sans couture** `Animation ↔ Active Ragdoll ↔ Full Ragdoll ↔ Get-Up` (par *Inertialization*).
3. **Workflow Unifié 4 Tiers : `CPU Rig ↔ GPU BAT ↔ GPU VAT` *(avec promotion à la demande zéro-pop)*** :
   * Fini les deux pipelines incompatibles (squelette CPU d'un côté, VAT/BAT bricolé de l'autre) !
   * **Un seul état léger `AnimDriverState` (32 octets en SoA)** pilote indifféremment :
     * **Tier 0 — `FullPhysicalRig`** : graphe complet + IK + Physical Animation `Cyphys` + Morphs → matrices `Mat3x4[]` CPU → Compute Skinning `Cyveyl`.
     * **Tier 1 — `CpuSkeletonLod`** : squelette réduit + Update Rate Optimization (URO) → `Mat3x4[]`.
     * **Tier 2 — `GpuBat` *(Bone Animation Texture/Buffer — ZÉRO squelette CPU !)*** : `CyKine::Cook` génère un atlas compact de poses (`GpuBatAtlas`, Dual-Quaternions / `Mat3x4` quantifiés). Le CPU n'évalue **aucun os** et n'envoie que les **32 octets** `(clipA, timeA, clipB, timeB, blendAlpha)` au shader Slang `CyKineGpu.slang` qui interpole et blend directement sur GPU !
     * **Tier 3 — `GpuVat` *(Vertex Animation Texture/Buffer — ZÉRO skinning ni os !)*** : pour 50 000+ foules lointaines (`CyVekyr`), `CyKine::Cook` génère les deltas de sommets quantifiés sur le LOD grossier, pilotés par le **exact même `AnimDriverState` de 32 octets**.
   * **Promotion instantanée à la demande sans pop** : si un PNJ lointain en `GpuVat` ou `GpuBat` est touché par un tir, zoomé au sniper ou entre en collision → `CyKine` reconstruit instantanément sa pose squelettique exacte au même `(clipA, timeA, clipB, timeB, blendAlpha)` + **Inertialization** et le passe en `FullPhysicalRig` / Active Ragdoll sans le moindre saut visuel !

---

## 2. Standards d'ingénierie (alignés sur `CyDSP` & `Cyphys`)

* **Langage & Build** : CMake **3.24+**, **C++20** + **Slang** (shaders partagés), bibliothèques statiques portables exportées via `find_package(CyKine CONFIG REQUIRED)`.
* **Plateformes cibles** : Windows x64, Linux x64, macOS (ARM64/x64), Android ARM64.
* **Zéro dépendance externe dans `CyKine::Core`** : pas de Vulkan, pas de `Cyphys`, pas de `Cyprisme`, pas de `Cyveyl` requis (zéro téléchargement réseau au configure CMake). Seul `cgltf` (MIT, vendored) est utilisé dans la cible optionnelle `CyKine::Gltf`.
* **Portabilité SIMD** :
  * **Interdiction** de `-march=native` global et de `-ffast-math` / `/fp:fast`.
  * **Dispatch runtime** (`automatic`, `scalar`, `sse2`, `avx2`, `avx512`, `neon`, `sve`) dans `src/simd/`, avec parité vérifiée SIMD vs Scalar.
* **Zéro allocation dans `evaluate()`** : tous les buffers de pose (`LocalPose`, `ModelPose`, `SkinPalette`) sont préalloués dans des `EvalContext` / `FrameAllocator` par thread.
* **Déterminisme** : évaluation déterministe à pas fixe (cohérent avec les hitboxes et le rollback `Cyphys`).
* **Validation opt-in** : `CYKINE_BUILD_TESTS`, `CYKINE_BUILD_MEASUREMENTS`, `CYKINE_SANITIZE_ADDRESS` (OFF par défaut).
* **Licence** : MIT, Copyright © 2026 MrMybal CyberAlien.

---

## 3. Architecture des Cibles CMake & Arborescence

### 3.1 Cibles exportées
| Cible CMake | Rôle | Dépendances |
| --- | --- | --- |
| `CyKine::Core` | Squelette SoA SIMD, décompression clips `.cykine`, Graph/StateMachine/BlendSpaces/Inertialization, Motion Matching, IK/FBIK/FootLock/Retargeting/SecondaryMotion, Morphs/FACS, Physical Animation (`IPhysicsRigBridge` + Active Balance / Reflexes), Gestionnaire 4 Tiers (`FullPhysicalRig`/`CpuLod`/`GpuBat`/`GpuVat`) + promotion à la demande, structs partagées C++20 ↔ Slang. | Aucune (STL C++20) |
| `CyKine::Cook` | Compression de clips (Smallest-Three adaptatif), génération du **Database Motion Matching**, baking automatique des atlas **`GpuBatAtlas`** (os) et **`GpuVatAtlas`** (sommets), écriture `.cykine`. | `CyKine::Core` |
| `CyKine::GpuShaders` | Shaders Slang (`CyKineShared.slang`, `CyKineBatEval.slang`, `CyKineVatEval.slang`, `CyKineSkinning.slang`) + export `CyKine_SHADERS_DIR` consommé directement par **`Cyveyl`**. | `CyKine::Core` |
| `CyKine::Gltf` *(opt-in)* | Import de squelettes, skins, clips d'animation et morph targets depuis glTF 2.0 / GLB (`cgltf` vendored MIT). | `CyKine::Cook`, `cgltf` |
| `CyKine::CyphysBridge` *(opt-in, OFF par défaut)* | Implémente `IPhysicsRigBridge` et `ITerrainRaycastProvider` sur **`Cyphys::Runtime`** (Active Ragdoll PD motors + Foot IK raycasts). | `CyKine::Core`, `Cyphys::Runtime` |
| `CyKine::CyKine` | Cible principale (`Core` + `Cook` + `GpuShaders`). | — |

### 3.2 Arborescence du dépôt
```text
CyKine/
├── CMakeLists.txt
├── CMakePresets.json
├── LICENSE
├── README.md
├── README.fr.md
├── VERSION.md
├── .clang-format
├── .gitignore
├── cmake/
│   ├── CyKineConfig.cmake.in
│   ├── SimdTargets.cmake
│   └── toolchains/
├── docs/
│   ├── Architecture.md
│   ├── UnifiedTieringBatVat.md        # Architecture 4 Tiers CPU Rig <-> GPU BAT <-> GPU VAT & promotion
│   ├── PhysicalAnimationEuphoria.md   # PD Controllers, Balance/Stumble, Catch-Fall, Get-Up
│   ├── MotionMatchingAndInertial.md   # Base de poses SIMD, trajectoires, Inertialization
│   ├── RiggingAndIk.md                # Two-Bone, Aim, FABRIK, FBIK, Foot Lock, Retargeting, FACS
│   ├── BinaryFormat.md                # Format .cykine + atlas BAT/VAT
│   ├── ConsumerHandoff.md             # Contrat prêt pour Cyveyl, Cyphys, Cyprisme, CyOrbe, CyPhonyr
│   └── Validation.md
├── include/
│   └── cykine/
│       ├── CyKine.h                   # Umbrella header
│       ├── core/
│       │   ├── Cpu.h                  # Dispatch SIMD runtime
│       │   ├── FrameAllocator.h
│       │   ├── Hash.h                 # ClipId / BoneId / StateId / NotifyId 64-bit
│       │   ├── JobSystem.h            # IJobSystem injectable + pool par défaut
│       │   ├── Status.h
│       │   ├── Types.h                # Vec3, Quat, Transform, Mat3x4, SoaTransform4/8
│       │   └── Version.h
│       ├── shared/
│       │   ├── GpuCommon.h            # Macros compatibilité C++20 <-> Slang
│       │   ├── GpuAnimDriver.h        # GpuAnimDriver (32B!), GpuBatAtlasDesc, GpuVatAtlasDesc (align 16B)
│       │   └── GpuSkinPalette.h       # Mat3x4 & DualQuat compacts pour Cyveyl
│       ├── skeleton/
│       │   ├── Skeleton.h             # Hiérarchie topologique SoA, bind pose, invBindMatrices, LOD masks
│       │   ├── Pose.h                 # LocalPose, ModelPose, SkinPalette, MorphWeights (zero-alloc)
│       │   └── Retargeting.h          # IK/Proportion retargeting entre squelettes de tailles différentes
│       ├── clip/
│       │   ├── AnimClip.h             # Clip compressé (Smallest-Three adaptatif, tracks constantes, RootMotion)
│       │   ├── AnimNotifies.h         # Événements temporels (Footstep -> CyPhonyr, VFX, Hitbox windows)
│       │   └── ClipSampler.h          # Échantillonnage SIMD rapide + extraction RootMotion delta
│       ├── graph/
│       │   ├── Blending.h             # Lerp/Nlerp SIMD, Layered BoneMask, Additive, SyncGroups
│       │   ├── BlendSpace.h           # BlendSpace 1D & 2D (triangulation / grille)
│       │   ├── Inertializer.h         # Inertialization quintique/cubique (zéro double-évaluation!)
│       │   ├── StateMachine.h         # State Machine hiérarchique + conditions + transitions
│       │   └── AnimGraph.h            # Graphe compilé plat (évaluation cache-friendly)
│       ├── locomotion/
│       │   ├── MotionDatabase.h       # Indexation de features (pieds, hanches, trajectoire future)
│       │   └── MotionMatcher.h        # Recherche SIMD rapide + sélection + Inertialization auto
│       ├── rigging/
│       │   ├── IkSolvers.h            # Two-Bone IK, Aim/Look-At IK, FABRIK, Full-Body IK (FBIK)
│       │   ├── FootLock.h             # Foot Locking + ITerrainRaycastProvider (sol & surfaces CyVekyr!)
│       │   ├── SecondaryMotion.h      # Ressorts amortis / chaînes dynamiques légères (capes/antennes)
│       │   └── FacialRig.h            # Morph Targets / FACS blendshape curves & rig overrides
│       ├── physical/
│       │   ├── PhysicsRigBridge.h     # Interface agnostique IPhysicsRigBridge (zéro couplage Cyphys!)
│       │   ├── PhysicalProfile.h      # Stiffness/Damping/MaxTorque/PhysicsWeight par os/membre
│       │   ├── BalanceController.h    # Center of Mass, Support Polygon, Stumble / Recovery Step (Euphoria-like)
│       │   ├── ReflexBehaviors.h      # Catch-Fall, HeadProtect, LocalizedHitReaction, Grab
│       │   └── RagdollTransition.h    # Blending continu Anim <-> ActiveRagdoll <-> Ragdoll <-> GetUp
│       ├── tiers/
│       │   ├── AnimTierManager.h      # Orchestrateur 4 Tiers (FullPhysicalRig / CpuLod / GpuBat / GpuVat)
│       │   ├── BatAtlas.h             # Données CPU/GPU de l'atlas BAT (poses os quantifiées)
│       │   ├── VatAtlas.h             # Données CPU/GPU de l'atlas VAT (deltas sommets quantifiés)
│       │   └── OnDemandPromoter.h     # Promotion/Démotion instantanée zéro-pop (GPU <-> CPU + Inertialization)
│       ├── cook/
│       │   ├── ClipCompressor.h       # Compression ACL-style + vérif erreur max (mm / degrés)
│       │   ├── MotionDbBuilder.h      # Précalcul base Motion Matching
│       │   ├── BatVatBaker.h          # Baking automatique GpuBatAtlas & GpuVatAtlas depuis clips CyKine!
│       │   └── BinaryCodec.h          # Lecture/écriture format .cykine
│       ├── io/
│       │   └── GltfAnimImporter.h     # Cible optionnelle CyKine::Gltf (cgltf vendored)
│       └── bridge/
│           └── CyphysBridge.h         # Cible optionnelle CyKine::CyphysBridge
├── shaders/
│   └── cykine/
│       ├── CyKineShared.slang         # Importe include/cykine/shared/*
│       ├── CyKineBatEval.slang        # Décodage GPU BAT + interpolation + crossfade 2 clips (sans squelette CPU!)
│       ├── CyKineVatEval.slang        # Décodage GPU VAT + crossfade 2 clips pour 50k+ foules
│       └── CyKineSkinning.slang       # Helper Compute Skinning DualQuat / Mat3x4 pour Cyveyl
├── src/
│   ├── core/
│   ├── skeleton/
│   ├── clip/
│   ├── graph/
│   ├── locomotion/
│   ├── rigging/
│   ├── physical/
│   ├── tiers/
│   ├── cook/
│   ├── io/
│   ├── bridge/
│   └── simd/                          # Scalar.cpp, Avx2.cpp, Avx512.cpp, Neon.cpp
├── examples/
│   ├── MotionMatchingAndIkDemo.cpp
│   ├── PhysicalAnimationBalanceDemo.cpp
│   ├── UnifiedTierPromotionBatVat.cpp
│   └── RetargetingAndFacialDemo.cpp
├── tests/
│   ├── Contracts.cpp                  # sizeof/alignof 16B C++<->Slang (GpuAnimDriver == 32B), SoA ABI
│   ├── CompressionAndSimdRegression.cpp # Erreur compression < tolérance, parité AVX2/AVX-512/NEON vs Scalar
│   ├── GraphAndMotionMatchRegression.cpp # StateMachine, SyncGroups, Inertialization, Motion Matching
│   ├── IkAndRetargetRegression.cpp    # Two-Bone, FABRIK, FBIK, FootLock sol/mur, Retargeting, Morphs
│   ├── PhysicalAnimationRegression.cpp# Mock IPhysicsRigBridge: PD drive, Balance/Stumble, CatchFall, GetUp
│   ├── UnifiedTierBatVatRegression.cpp# Parité CPU Pose == GPU BAT Eval (ref CPU), promotion zéro-pop!
│   └── Measurements.cpp               # 1 000 rigs CPU SIMD + 50 000 drivers GPU BAT/VAT ms/frame + 0 alloc
├── scripts/
│   ├── build.py
│   ├── validate.py
│   ├── verify_simd.py
│   └── build_android.py
└── third_party/
    ├── manifest.json
    ├── licenses/
    └── cgltf/                         # Optionnel pour CyKine::Gltf (MIT)
```

---

## 4. Spécifications Techniques Clés

### 4.1 Architecture Unifiée 4 Tiers : `CPU Rig ↔ GPU BAT ↔ GPU VAT` (`tiers/`)
Le cœur de l'innovation de **`CyKine`** : **tous les personnages** (du héros en gros plan jusqu'aux 50 000 passants de `CyVekyr`) sont pilotés par le **même `AnimTierManager`** et le **même `GpuAnimDriver` de 32 octets** :

```cpp
struct alignas(16) GpuAnimDriver {
    uint32_t clipA;        // Index clip actif dans le BatAtlas / VatAtlas
    float    timeA;        // Temps normalisé [0..1]
    uint32_t clipB;        // Second clip si crossfade actif (sinon clipA)
    float    timeB;
    float    blendAlpha;   // [0..1] fondu sur GPU entre clipA et clipB
    uint32_t atlasId;      // ID de l'atlas BAT/VAT
    uint32_t flags;        // Tier (BAT / VAT), Loop, Mirror, Active
    uint32_t customData;   // Ex. offset morph / variation vitesse
}; // Exactement 32 octets, partageable tel quel avec Cyveyl en Slang!
```

* **Tier 0 (`FullPhysicalRig`)** : évaluation CPU complète (Graph / Motion Matching + IK + Foot Lock + Physical Animation `Cyphys` + Morphs) → `SkinPalette` (`Mat3x4[]`).
* **Tier 1 (`CpuSkeletonLod`)** : sous-ensemble d'os majeurs (`lodMask`) + URO (évalué 1 frame sur 2–4, interpolé entre-temps).
* **Tier 2 (`GpuBat` — GPU sans squelette CPU !)** :
  * `BatVatBaker` cuit les clips en **`GpuBatAtlas`** (matrices `Mat3x4` ou **Dual-Quaternions quantifiés `snorm16`** : 16 octets par os par frame → 100 clips de 1 s à 30 Hz sur 40 os = ~1,9 Mo seulement en VRAM pour **toute la foule** !).
  * Sur CPU : **`AnimTierManager` n'avance que les timers (`timeA += dt * speed`)** dans un tableau SoA contigu (50 000 agents en < 0.15 ms !) et upload le SSBO `GpuAnimDriver[]`.
  * Sur GPU (`CyKineBatEval.slang` dans `Cyveyl`) : lit `clipA/timeA` et `clipB/timeB` dans le `GpuBatAtlas`, interpole entre frames + blend `A ↔ B`, et applique le skinning directement !
* **Tier 3 (`GpuVat` — Ultra-Crowd sans os ni skinning)** :
  * `BatVatBaker` bake aussi le LOD grossier du mesh en **`GpuVatAtlas`** (deltas de positions quantifiés `fp16` / `snorm16` + normales octaédriques), lu par `CyKineVatEval.slang` avec le **exact même `GpuAnimDriver`**.
* **Promotion / Démotion à la demande (`OnDemandPromoter`)** :
  * **Promotion (`GpuVat/GpuBat → FullPhysicalRig`)** : déclenchée automatiquement par distance, zoom caméra, impact `Cyphys`, dialogue ou appel explicite `requestPromoteToSkeleton(agentId)` → `CyKine` échantillonne exactement `(clipA, timeA, clipB, timeB, blendAlpha)` côté CPU, reconstruit la pose exacte du squelette à la milliseconde près, active l'**Inertialization** si un IK/Ragdoll s'enclenche immédiatement → **zéro pop visuel, continuité parfaite** !
  * **Démotion (`FullPhysicalRig → GpuBat/GpuVat`)** : une fois l'agent redevenu calme/lointain, transition douce via `blendAlpha` vers le clip de l'atlas correspondant, puis libération du slot de squelette CPU !

### 4.2 Physical Animation & Active Ragdoll (`physical/`, style GTA / Euphoria)
Conçu de façon **100 % découplée de `Cyphys`** via l'interface `IPhysicsRigBridge` *(puis connecté proprement dans `CyKine::CyphysBridge`)* :
* **Contrôleurs PD par os (`PhysicalProfile`)** : pour chaque os, calcule les couples/vitesses angulaires cibles permettant au ragdoll de suivre la pose `CyKine` avec une rigidité réaliste (les membres cèdent sous un vrai choc au lieu de traverser les murs !).
* **Équilibre Dynamique (`BalanceController`)** :
  * Calcule le **Centre de Masse (CoM)** global et sa projection sur le polygone de sustentation entre les pieds (selon le vecteur gravité courant — marche aussi sur une planète ou un vaisseau !).
  * Si la vitesse du CoM sort du polygone d'équilibre → déclenche un **Stumble / Recovery Step** procédural en plaçant une cible IK dynamique devant la chute pour tenter de rattraper l'équilibre !
* **Comportements Réflexes (`ReflexBehaviors`)** :
  * **`LocalizedHitReaction`** : baisse temporairement la rigidité sur la zone touchée (`shoulder/chest/leg`) pour absorber l'impulsion réelle de `Cyphys` tout en gardant le reste du corps animé.
  * **`CatchFall`** : oriente les bras vers le point d'impact anticipé et protège la tête lors d'une chute.
  * **`SeamlessGetUp`** : une fois la vélocité du ragdoll sous le seuil de repos, détecte l'orientation du torse (*FaceUp / FaceDown*), sélectionne le clip de relevé, aligne le Root sur le bassin, et fond proprement via **Inertialization** depuis la pose physique exacte !

### 4.3 Compression, Motion Matching, IK & Facial
* **Compression `.cykine`** : suppression des pistes statiques, quantification *Smallest-Three* à largeur de bits adaptative par piste selon une tolérance géométrique (ex. `< 0.5 mm` d'erreur aux extrémités des doigts/pieds !).
* **Motion Matching** : recherche de plus proche voisin SIMD sur vecteurs de features normalisés (position/vélocité des 2 pieds, vélocité hanches, 3 points de trajectoire future à +0.2 s / +0.5 s / +1.0 s) + inertie de changement de clip + transition **Inertialization**.
* **IK & Foot Locking** : Two-Bone analytique, Look-At/Aim, FABRIK, FBIK multi-effecteurs, et Foot Lock avec `ITerrainRaycastProvider` *(compatible sol plat, escaliers, ET surfaces 90°/180° de `CyVekyr` !)*.
* **Morph Targets / FACS** : courbes de poids de blendshapes compressées (52+ canaux ARKit/FACS pour visages) évaluées en parallèle du squelette.

---

## 5. Feuille de Route par Jalons (Exécution Séquentielle)

Chaque jalon doit compiler sans warnings critiques (`/W4` / `-Wall -Wextra`) et passer tous ses tests avant d'entamer le suivant.

### Jalon 0 — Socle Projet, Squelette SoA SIMD, Structs C++ ↔ Slang & Compression
* [ ] Initialiser le dépôt (`LICENSE` MIT © 2026 MrMybal CyberAlien, `CMakeLists.txt`, `CMakePresets.json`, export `CyKineConfig.cmake`, `SimdTargets.cmake`).
* [ ] Implémenter `core/` (`Cpu.h`, `FrameAllocator.h`, `Hash.h`, `JobSystem.h`, `Types.h`), `shared/` (`GpuCommon.h`, `GpuAnimDriver.h` = 32B exacts, `GpuSkinPalette.h`), `skeleton/Skeleton.h` (SoA topologique + LOD masks), `skeleton/Pose.h`.
* [ ] Implémenter `cook/ClipCompressor.h`, `clip/AnimClip.h`, `clip/ClipSampler.h`, `cook/BinaryCodec.h` (`.cykine`) + kernels `src/simd/` (`Scalar/Avx2/Avx512/Neon`).
* **Validation** : `Contracts.cpp` (`sizeof(GpuAnimDriver) == 32`, alignement 16B C++ ↔ Slang) + `CompressionAndSimdRegression.cpp` (erreur < 1 mm, ratio compression > 5x, parité SIMD vs Scalar).

### Jalon 1 — Animation Graph, State Machines, BlendSpaces, Inertialization & Motion Matching
* [ ] Implémenter `graph/` (`Blending.h` + SyncGroups + Layered/Additive, `BlendSpace.h` 1D/2D, `Inertializer.h`, `StateMachine.h`, `AnimGraph.h`), `clip/AnimNotifies.h` (déclenchement précis sur les fenêtres temporelles).
* [ ] Implémenter `locomotion/MotionDatabase.h`, `MotionMatcher.h`, et `cook/MotionDbBuilder.h`.
* **Validation** : `GraphAndMotionMatchRegression.cpp` (continuité C1 de l'Inertialization, SyncGroups sans dérive, recherche Motion Matching sur base synthétique de locomotion).

### Jalon 2 — Rigging Procédural, IK Complet, Foot Locking, Retargeting & Facial
* [ ] Implémenter `rigging/IkSolvers.h` (Two-Bone, Aim/Look-At, FABRIK, Full-Body IK), `rigging/FootLock.h` (`ITerrainRaycastProvider`), `rigging/SecondaryMotion.h`, `rigging/FacialRig.h` (Morph/FACS), `skeleton/Retargeting.h`.
* **Validation** : `IkAndRetargetRegression.cpp` (convergence exacte des effecteurs IK, respect des limites angulaires, Foot Lock sur escalier + mur à 90°, retargeting humain 1.80 m → géant 3.20 m).

### Jalon 3 — Physical Animation & Active Ragdoll *(style GTA / Euphoria)*
* [ ] Implémenter `physical/PhysicsRigBridge.h` (interface agnostique `IPhysicsRigBridge`), `PhysicalProfile.h`, `BalanceController.h` (CoM, Support Polygon, Stumble/Recovery Step), `ReflexBehaviors.h` (LocalizedHitReaction, Catch-Fall, HeadProtect), `RagdollTransition.h` (Anim ↔ ActiveRagdoll ↔ FullRagdoll ↔ SeamlessGetUp).
* **Validation** : `PhysicalAnimationRegression.cpp` (simulateur rig articulé mock léger intégré aux tests : choc latéral → pas de rattrapage ; chute forte → réflexe Catch-Fall → repos → détection FaceUp/FaceDown + Get-Up continu par Inertialization sans pop).

### Jalon 4 — Workflow Unifié 4 Tiers (`CPU Rig ↔ GPU BAT ↔ GPU VAT`) & Shaders Slang
* [ ] Implémenter `cook/BatVatBaker.h` (génération automatique `GpuBatAtlas` quantifié + `GpuVatAtlas`), `tiers/BatAtlas.h`, `VatAtlas.h`, `AnimTierManager.h`, `OnDemandPromoter.h` (promotion/démotion instantanée zéro-pop).
* [ ] Écrire `shaders/cykine/CyKineShared.slang`, `CyKineBatEval.slang`, `CyKineVatEval.slang`, `CyKineSkinning.slang` (et exporter `CyKine_SHADERS_DIR` dans `CyKineConfig.cmake`).
* **Validation** : `UnifiedTierBatVatRegression.cpp` :
  * Parité stricte entre la pose évaluée par le décodeur BAT de référence (même maths que `CyKineBatEval.slang`) et le squelette CPU `CyKine` (erreur < tolérance de quantification).
  * Test de **promotion à la demande `GpuVat → GpuBat → FullPhysicalRig`** vérifiant l'absence totale de saut de pose (discontinuité < 1 mm) !

### Jalon 5 — Import glTF, Pont `Cyphys`, Benchmarks & Handoff **Cyngine**
* [ ] Implémenter `io/GltfAnimImporter.h` (`CyKine::Gltf`, `cgltf` vendored MIT).
* [ ] Préparer le pont optionnel `CyKine::CyphysBridge` (`CYKINE_ENABLE_CYPHYS=OFF` par défaut, auto-activable quand `../Cyphys/build/install` est présent).
* [ ] Implémenter `tests/Measurements.cpp` (1 000 squelettes CPU SIMD + 50 000 drivers GPU BAT/VAT en ms/frame + preuve **0 allocation dans `evaluate()`**).
* [ ] Finaliser `scripts/build.py`, `scripts/validate.py`, `scripts/verify_simd.py`, `scripts/build_android.py`, les 4 exemples dans `examples/` et `docs/ConsumerHandoff.md` (prêt pour **`Cyveyl`**, **`Cyphys`**, **`CyOrbe`**, **`CyVekyr`** et **`CyPhonyr`**).

---

## 6. Consignes Opérationnelles pour l'Agent d'Implémentation

1. **Un seul moteur d'animation pour tous les Tiers** : `GpuBat` et `GpuVat` ne sont **jamais** un système à part ; ils sont cuits depuis les mêmes clips `CyKine` et pilotés par le même `GpuAnimDriver` (32B) afin que `OnDemandPromoter` puisse basculer n'importe quel agent entre GPU et CPU/Ragdoll à la demande sans pop.
2. **Zéro dépendance externe dans `CyKine::Core`** : pas d'Assimp, pas d'Ozz, pas de Vulkan, pas de dépendance obligatoire à `Cyphys` (tout passe par `IPhysicsRigBridge` et `ITerrainRaycastProvider`). Seul `cgltf` (MIT vendored) est autorisé dans `CyKine::Gltf`.
3. **Zéro allocation dans `evaluate()` et `updateTiers()`** : prouvé automatiquement dans les tests.
4. **Compatibilité Slang vérifiée** : `include/cykine/shared/*.h` strictement aligné 16B et compilable en C++20 et Slang (vérifier avec `slangc` dans `validate.py` si présent sur la machine).
5. **Avancer jalon par jalon** : compiler sans warnings critiques (`/W4` / `-Wall -Wextra`) et passer 100 % des tests du jalon `N` avant d'ouvrir le jalon `N+1`.
