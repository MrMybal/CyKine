# Workflow unifié 4 tiers : CPU Rig ↔ GPU BAT ↔ GPU VAT

Un seul moteur d'animation pour tous les personnages : du héros en gros plan aux 50 000 passants,
chaque agent possède le **même** `GpuAnimDriver` de 32 octets (`include/cykine/shared/GpuAnimDriver.h`).

```cpp
struct alignas(16) GpuAnimDriver {      // identique en Slang (vérifié par réflexion slangc)
    uint32_t clipA;  float timeA;        // temps normalisés [0..1]
    uint32_t clipB;  float timeB;
    float blendAlpha;                    // fondu GPU A -> B
    uint32_t atlasId;
    uint32_t flags;                      // tier (2 bits) | LoopA | LoopB | Mirror | Active | Promoting | VatViaBat
    uint32_t customData;
};
```

## Tiers

| Tier | Évaluation | Données |
| --- | --- | --- |
| `FullPhysicalRig` | CPU complet : graphe/MM + IK + physique + morphs | `SkinPalette` / DualQuat d'un slot `OnDemandPromoter` |
| `CpuSkeletonLod` | CPU, squelette LOD (`lodLevel`) + URO (1 frame sur N, interpolation) | idem |
| `GpuBat` | GPU, aucun os CPU : `CyKineBatEval.slang` décode l'atlas, interpole les frames et fond A/B | `GpuBatAtlas` |
| `GpuVat` | GPU, ni os ni skinning : `CyKineVatEval.slang` lit les deltas de sommets | `GpuVatAtlas` |

## Atlas

* **BAT** : par os et par frame, le dual-quaternion **de skinning** (`model * inverseBind`) en
  8 × snorm16 = **16 octets** (partie duale normalisée par `dualScale`). Estimation du plan
  (100 clips × 1 s × 30 Hz × 40 os) : 1,89 Mo. Mesuré : 16 o/os/frame, erreur de quantification
  0,09 mm sur les articulations.
* **VAT** : par sommet et par frame, delta position 3 × snorm16 (`positionScale`) + normale
  octaédrique 2 × snorm8 = **8 octets**. Les VAT sont cuits à partir des enregistrements BAT
  **décodés** (même table de clips, mêmes frames) ⇒ VAT et BAT affichent la même forme.
* **Taux adaptatif** (`BatVatBakeSettings`) : entre deux frames le BAT interpole des
  dual-quaternions et le VAT des sommets. Le baker monte le taux de chaque clip, **par multiples
  entiers du taux de clés du clip** (chaque clé CPU devient une frame cuite), jusqu'à ce que la
  divergence soit < 0,5 mm. Exemple mesuré : idle 30 Hz, marche 60 Hz, course 120 Hz.

## Fondus

* GPU BAT : blend des dual-quaternions de skinning A/B (DLB), normalisation unitaire stricte
  (`d -= r·dot(r,d)`), identique en C++ (`normalizeDualQuat`) et Slang (`cykDqNormalize`).
* Un agent logique `GpuVat` **en cours de fondu est rendu par le chemin BAT** (bits de tier du
  driver = `GpuBat`, flag `kDriverFlagVatViaBat`) : un fondu en espace sommets diffère d'un fondu en
  espace transformations (jusqu'à ~14 mm mesurés sur des phases opposées). Le VAT ne sert qu'à la
  lecture mono-clip ⇒ toute bascule VAT ↔ BAT se fait avec un alpha nul.

## `AnimTierManager`

SoA alignés 64 o : temps, vitesses, masques de boucle, alpha, positions. `updateTiers()` :
1. trois passes SIMD `advanceNormalizedTimes` (temps A, temps B, alpha) ;
2. liste compacte des agents en fondu (fin de fondu : B devient A) ;
3. écriture des champs chauds des drivers ;
4. tier désiré par distance caméra avec hystérésis, amorti sur `tierUpdateSlices` frames.

Mesuré (AVX-512, Release) : **0,12 ms/frame pour 50 000 agents**, 1,6 Mo de drivers à uploader,
0 allocation.

## `OnDemandPromoter` (zéro pop)

* `GpuVat ↔ GpuBat` : même driver, mêmes frames ⇒ simple changement de flag.
* `GpuBat/GpuVat → CPU` : un slot est alloué, la pose BAT exacte du driver courant est décodée
  (même maths que le shader), convertie en pose locale et sert de point de départ d'un
  `Inertializer::startFromPose` : la première frame CPU **est** la frame GPU, puis l'offset décroît
  vers l'évaluation CPU (clips A/B, puis IK / physique par l'hôte).
* `CPU → GPU` : le rig CPU converge (inertialisation) vers la pose BAT de son driver ; quand
  l'offset est nul, le tier bascule et le slot est libéré.

Discontinuités mesurées (`UnifiedTierBatVatRegression.cpp`, en plein fondu marche → course) :

| Bascule | Saut max (sommets) |
| --- | --- |
| GpuVat → GpuBat | 0,0000 mm |
| GpuBat → FullPhysicalRig | 0,0005 mm |
| FullPhysicalRig → GpuBat | 0,0000 mm |
| GpuBat → GpuVat | 0,02 mm |

Parité CPU ↔ BAT : 0,09 mm aux frames cuites, 0,15 mm entre frames ; VAT ↔ BAT : 0,42 mm (mono-clip).

## Intégration Cyveyl

* `CyKine_SHADERS_DIR` (package installé : `share/CyKine/shaders`, contient `cykine/*.slang` et une
  copie de `cykine/shared/*.h`) — passer `-I ${CyKine_SHADERS_DIR}` à `slangc`.
* `#define CYK_ATLAS_BUFFER RWByteAddressBuffer` pour lire les atlas depuis le heap bindless.
* `#define CYK_NO_ENTRY_POINTS` pour n'importer que les fonctions (`cykEvaluateBatBone`,
  `cykEvaluateVatVertex`, `cykSkinDualQuat`, `cykSkinLinear`).
* Upload : `BatAtlas::gpuBuffer()`, `VatAtlas::gpuBuffer()`, `AnimTierManager::drivers()`,
  `SkinPalette::gpuData()` (`GpuMat3x4[]`) ou `OnDemandPromoter::slotDualQuats()`.
