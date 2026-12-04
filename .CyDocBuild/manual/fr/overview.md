---
id: overview
title: CyKine 0.2.0
description: Animation squelettique, rigging procédural, animation physique et foules GPU.
section: CyKine
order: 0
sourceRevision: 3
---
CyKine est la bibliothèque d'animation C++20 et Slang de Cyngine. Elle permet aux développeurs de moteurs de partager les clips entre personnages CPU, rigs physiques et foules GPU. Elle utilise CySkalyr 0.12.0 pour les mathématiques et CySokl 0.3.1 pour les types de base et la détection du CPU.

## Commencer {#start}

1. [Compilez et installez](doc:quickstart) la bibliothèque et ses dépendances.
2. [Intégrez un premier personnage](doc:integration) avec le package CMake installé.
3. Choisissez les [graphes d'animation et le motion matching](doc:animation), le [rigging procédural](doc:rigging), l'[animation physique](doc:physical) ou les [foules GPU](doc:gpu).
4. [Importez et cuisez les assets](doc:assets), puis consultez le [plan de l'API publique](doc:api).

## Repère et unités {#coordinates}

Le repère Cyngine est main gauche : **+X avant, +Y droite, +Z haut**. Les longueurs sont en centimètres, les angles en radians et le temps en secondes. Un mètre vaut 100 unités. Raideur, amortissement et couple angulaires utilisent les unités correspondantes en kg·cm² ; 1 N·m vaut 10 000 kg·cm²/s². Ne mélangez pas de constantes en mètres avec ces API.

L'importeur glTF convertit par `cyskalyr::kGltfFrame`. Les poses sans échelle utilisent `cyskalyr::RigidTransform` ; les poses monde de Cyphys utilisent `cyskalyr::WorldRigidTransform`.

## Pipeline d'exécution {#pipeline}

```diagram
{"type":"flow","title":"Évaluation d'un personnage","description":"Évaluer l'animation, appliquer les contraintes procédurales, puis produire la palette de skinning destinée au moteur de rendu.","nodes":[{"id":"clips","label":"Clips et graphe","x":0,"y":0},{"id":"rig","label":"IK et physique","x":240,"y":0},{"id":"skin","label":"Palette de skinning","x":480,"y":0}],"edges":[{"from":"clips","to":"rig"},{"from":"rig","to":"skin"}]}
```

L'hôte gère le rendu et l'avancement de la physique. CyKine fournit poses, dispositions GPU partagées, buffers d'atlas et adaptateurs optionnels. Consultez l'[intégration](doc:integration#engine).

## Compatibilité des versions {#compatibility}

La version 0.2.0 change les types de l'API, les unités et le format binaire de la 0.1. Les assets utilisent le format `.cykine` **2** ; recuisez les assets du format 1 depuis leurs sources originales. Consultez la [compatibilité des assets](doc:assets#compatibility) et le [dépannage](doc:troubleshooting).

[Déboguer avec CyInsightLib](doc:tracing) pour capturer les durées, métriques et diagnostics de CyKine.
