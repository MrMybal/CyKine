---
id: troubleshooting
title: Dépannage et limites
description: Résoudre les problèmes de dépendances, version, repère, SIMD et shaders.
section: CyKine
order: 90
parent: overview
sourceRevision: 1
---
## CMake ne trouve pas CySkalyr {#dependencies}

Vérifiez les préfixes installés, pas seulement les dossiers source. Pointez `CMAKE_PREFIX_PATH` vers les installations CyKine, CySkalyr et CySokl. Choisissez la même variante statique/partagée. Si une DLL manque, déployez les dépendances partagées à côté de l'exécutable ou sur le chemin de recherche des bibliothèques. Le script de construction de CyKine copie les DLL d'exécution pour ses propres cibles Windows.

## Les assets retournent VersionMismatch {#version}

Examinez le message du lecteur. Recuisez les fichiers du format 1 depuis leurs sources avec CyKine 0.2 ; renommer le fichier ne change ni son repère ni sa disposition binaire. Consultez la [compatibilité des assets](doc:assets#compatibility).

## Les personnages sont tournés ou 100 fois trop grands {#units}

Vérifiez +X avant, +Y droite, +Z haut et les cm dans tout l'hôte. Pour glTF, `unitScale` est en mètres par unité du fichier ; ne convertissez pas une seconde fois en cm après l'import. Réglez la gravité sur `(0, 0, -981)` pour une gravité terrestre en cm/s².

## Le SIMD ou le déterminisme diffère {#simd}

Utilisez `CYSOKL_MAX_CPU_BACKEND` pour plafonner le palier Cyngine commun : par exemple `scalar`, `sse2`, `sse42`, `avx2`, `avx512`, `neon` ou `sve`, selon les noyaux compilés et le matériel. `CYKINE_SIMD` est obsolète. N'activez pas fast-math, la contraction FMA ou `-march=native` global. Examinez `libraryFloatEnvironmentIsStrict()` et conservez le pas de temps et l'ordre des entrées. Le palier demandé peut être limité aux noyaux disponibles.

## Les shaders ne trouvent pas les en-têtes partagés {#shaders}

Passez le `CyKine_SHADERS_DIR` installé comme racine d'inclusion et copiez tout l'arbre des shaders. Ne passez pas uniquement son sous-dossier `cykine`. Vérifiez la présence de `cykine/shared/GpuAnimDriver.h`.

## Limites des plateformes et du rendu {#limits}

La validation existante du projet couvre Windows x64, Linux x64 et Android arm64 sur Meta Quest 3. macOS, Windows ARM64 et l'exécution des noyaux SVE ne sont pas établis par cette validation. La soumission GPU et le rendu relèvent de l'hôte ; compiler Slang ne lance pas un moteur de rendu. Le suivi des problèmes du dépôt est [GitHub Issues](https://github.com/MrMybal/CyKine/issues).
