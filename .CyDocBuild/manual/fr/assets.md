---
id: assets
title: Import, compression et assets binaires
description: Convertir glTF, compresser les clips et charger les conteneurs du format 2.
section: CyKine
order: 70
parent: overview
sourceRevision: 1
---
## Importer glTF {#import}

Activez `CYKINE_BUILD_GLTF`, liez `CyKine::Gltf` et incluez `cykine/io/GltfAnimImporter.h`. `importGltfFile` résout les buffers externes ; `importGltfMemory` accepte GLB ou JSON avec des URI de données. L'importeur produit un squelette trié topologiquement, des clips bruts, un mesh skinné et des morph targets creux optionnels. Examinez `GltfImportResult::warnings` après l'import.

`GltfImportSettings::unitScale` est en **mètres par unité source** : utilisez 1 pour un glTF habituel et 0.01 pour une source définie en centimètres. L'importeur convertit ensuite vers le repère Cyngine et les cm. Réglez `skinIndex`, `sampleRate`, root motion et bouclage selon l'asset.

## Compresser les clips {#compression}

Liez `CyKine::Cook` et appelez `compressClip(skeleton, raw, settings, clip, &report)`. Les pistes doivent suivre l'ordre du squelette. `CompressionSettings::tolerance` vaut 0.05 cm par défaut ; les rotations utilisent Smallest-Three adaptatif, translations/échelles une réduction de plage et les pistes statiques sont supprimées. Vérifiez le `Status` retourné ; `NotConverged` indique que la tolérance demandée n'est pas atteinte. `report.maxError` mesure l'erreur des sommets virtuels en espace modèle aux images clés, en cm ; contrôlez aussi vos exigences d'interpolation.

## Stocker et charger {#format}

`CykineAsset` regroupe les sections typées. Utilisez `saveCykineFile` / `loadCykineFile` pour les chemins, ou `writeCykine` / `readCykine` pour les buffers d'octets. Le chargement à l'exécution appartient à Core. Le format 2 est little-endian, écrit champ par champ, avec un en-tête de 24 octets et un checksum FNV-1a du payload. Les sections comprennent `SKEL`, `CLIP`, `MDB0`, `BAT0`, `VAT0` et `MRPH` ; les sections inconnues sont conservées. Le checksum détecte la corruption, pas l'authenticité.

`AnimClip::compressedSizeBytes()` compte la section CLIP sérialisée hors nom, indépendamment de la taille des conteneurs de la plateforme.

## Passer du format 1 au format 2 {#compatibility}

Le format 1 utilisait les mètres et un autre repère. CyKine 0.2 le refuse avec `Status::VersionMismatch` ; il ne le convertit pas automatiquement. Passez une chaîne de message au lecteur pour obtenir l'explication, puis importez le glTF original et recuisez-le. `peekCykineFormat(bytes)` inspecte l'en-tête avant le chargement complet.
