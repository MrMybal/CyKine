---
id: gpu
title: Foules GPU et tiers d'animation
description: Cuire les atlas BAT/VAT et promouvoir les agents entre évaluations GPU et CPU.
section: CyKine
order: 60
parent: overview
sourceRevision: 1
---
## Quatre tiers, un driver {#tiers}

| Tier | Évaluation |
| --- | --- |
| `FullPhysicalRig` | Graphe/motion matching CPU, IK, physique et morphs |
| `CpuSkeletonLod` | LOD du squelette CPU et fréquence de mise à jour réduite |
| `GpuBat` | Évaluation GPU de l'animation des os dans un atlas et skinning |
| `GpuVat` | Animation GPU des sommets, sans os CPU ni skinning à l'exécution |

Tous les agents partagent la disposition `GpuAnimDriver` de 32 octets, alignée sur 16 octets, de `cykine/shared/GpuAnimDriver.h`. Les temps A/B sont normalisés. `AnimTierManager` choisit les tiers souhaités selon distance, vitesse et hystérésis, puis actualise les drivers.

## Cuire et transférer {#atlas}

`BatVatBaker` produit les deux atlas depuis les mêmes clips. BAT stocke le dual-quaternion de skinning en huit valeurs snorm16 : 16 octets/os/image. VAT stocke les deltas de position et les normales octaédriques : 8 octets/sommet/image. VAT est cuit depuis les images BAT décodées. L'échantillonnage adaptatif utilise `interpolationTolerance` en cm.

Transférez `BatAtlas::gpuBuffer()`, `VatAtlas::gpuBuffer()` et `AnimTierManager::drivers()`, ainsi que les descripteurs et influences. Gardez les tables de clips des atlas cohérentes avec les indices des drivers.

## Promouvoir sans discontinuité {#promotion}

`OnDemandPromoter` décode la pose BAT courante dans un slot CPU et démarre l'inertialisation depuis cette pose exacte. La démotion CPU vers GPU converge d'abord vers la pose BAT, puis libère le slot CPU. Préallouez assez de slots pour la population CPU souhaitée. Appliquez IK et physique de l'hôte après l'évaluation de l'animation CPU.

## Compiler les shaders {#shaders}

Utilisez `slangc -I ${CyKine_SHADERS_DIR}`. Les fichiers installés sont sous `share/CyKine/shaders/cykine/`, avec les en-têtes partagés dans `cykine/shared/`. Les points d'entrée sont `cykBatEvalMain`, `cykVatEvalMain` et `cykSkinningMain`.

Définissez `CYK_NO_ENTRY_POINTS` pour importer seulement les fonctions, ou `CYK_ATLAS_BUFFER RWByteAddressBuffer` pour un heap bindless compatible. Routez avec `driver.flags & kDriverTierMask` : un agent VAT en fondu par BAT porte `GpuBat | kDriverFlagVatViaBat`. Consultez `examples/UnifiedTierPromotionBatVat.cpp`.
