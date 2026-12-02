---
id: assets
title: Import, compression and binary assets
description: Convert glTF, compress clips and load format 2 containers.
section: CyKine
order: 70
parent: overview
revision: 1
---
## Import glTF {#import}

Enable `CYKINE_BUILD_GLTF`, link `CyKine::Gltf` and include `cykine/io/GltfAnimImporter.h`. `importGltfFile` resolves external buffers; `importGltfMemory` accepts GLB or JSON with data URIs. The importer produces a topologically sorted skeleton, raw clips, a skinned mesh and optional sparse morph targets. Inspect `GltfImportResult::warnings` after import.

`GltfImportSettings::unitScale` is **metres per source unit**: use 1 for ordinary glTF and 0.01 for centimetre-authored input. The importer then converts to the Cyngine frame and cm. Set `skinIndex`, `sampleRate`, root-motion and loop settings for the intended asset.

## Compress clips {#compression}

Link `CyKine::Cook` and call `compressClip(skeleton, raw, settings, clip, &report)`. Tracks must be in skeleton order. `CompressionSettings::tolerance` defaults to 0.05 cm; rotations use adaptive Smallest-Three, translations/scales use range reduction and static tracks are removed. Check the returned `Status`; `NotConverged` means the requested tolerance was not met. `report.maxError` measures model-space virtual-vertex error at key frames, in cm; validate your own interpolation requirements too.

## Store and load {#format}

`CykineAsset` groups typed sections. Use `saveCykineFile` / `loadCykineFile` for paths, or `writeCykine` / `readCykine` for byte buffers. Runtime loading belongs to Core. Format 2 is little-endian, field-by-field, with a 24-byte header and an FNV-1a payload checksum. Sections include `SKEL`, `CLIP`, `MDB0`, `BAT0`, `VAT0` and `MRPH`; unknown sections are preserved. The checksum detects corruption, not authenticity.

`AnimClip::compressedSizeBytes()` counts the serialized CLIP section excluding its name, independently of platform container sizes.

## Upgrade from format 1 {#compatibility}

Format 1 used metres and a different frame. CyKine 0.2 refuses it with `Status::VersionMismatch`; it does not convert it automatically. Pass a message string to the reader to obtain the explanation, then import the original glTF and recook. `peekCykineFormat(bytes)` inspects the header before full loading.
