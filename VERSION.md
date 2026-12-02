# CyKine — Versions

## Unreleased

- Optional CyInsightLib instrumentation in CyKine: CPU scopes, workload gauges, warnings, a capture example and CMake package integration. Dependencies remain unchanged.

## 0.2.0 (2026-12-01)

Port to the common Cyngine base. Incompatible with 0.1 APIs, units and binary assets.

- **Cyngine base:** CySkalyr 0.10 math types and exact elementary functions; CySokl 0.2 integer types and CPU detection. Shared SIMD tier controlled by `CYSOKL_MAX_CPU_BACKEND`; static/shared dependency flavours.
- **Frame and units:** +X forward, +Y right, +Z up, left-handed; cm, radians, seconds. Angular gains use kg·cm² units (1 N·m = 1e4). glTF conversion through `cyskalyr::kGltfFrame`.
- **API:** `IkResult::distanceError` / `angleError`; `CompressionSettings::tolerance` / `CompressionReport::maxError` in cm; scale-free body poses and kinematic targets use `cyskalyr::RigidTransform`. Stable equal-time notifies/markers; `compressedSizeBytes()` counts serialized CLIP bytes excluding the name.
- **Binary format 2:** field-by-field serialization in the Cyngine frame and cm, with no structure padding. Format 1 is refused with an explanatory message.
- **Cyphys 0.3.1 bridge:** world/local rigid transforms, local-Z capsules, local-X ConeTwist primary axis, matching self-collision exclusions and platform presets.
- **Documentation:** bilingual CyDoc 0.2.0 manual, installed with the CMake package, and English/French README editions.

## 0.1.0 (2026-11-29)

First complete implementation of the six project milestones.

- **Milestone 0:** CMake package, shared C++20/Slang GPU layouts, 32-byte driver, topological SoA skeleton, poses, runtime scalar/SSE2/AVX2/AVX-512/NEON/SVE dispatch, adaptive Smallest-Three compression, sampling and binary codec.
- **Milestone 1:** notifies, blending, SyncGroups, 1D/2D BlendSpaces, quintic/cubic inertialization, state machines, animation graph and SIMD motion matching.
- **Milestone 2:** Two-Bone/Aim/FABRIK/full-body IK, terrain foot locking, secondary motion, FACS morphs and retargeting.
- **Milestone 3:** physics bridge interface, per-bone profiles, balance, reflexes, ragdoll transitions and physical animation controller.
- **Milestone 4:** adaptive BAT/VAT baking, atlas evaluation, tier manager, on-demand promotion and Slang shaders.
- **Milestone 5:** optional cgltf 1.15 importer and Cyphys adapter, examples, build tools and consumer integration notes.

Binary format at that version: 1.0.

## Limits and issue tracking

Version 0.2.0 changes 0.1 APIs, units and assets; recook older files from their sources.
macOS, Windows ARM64 and SVE execution are unverified in the project's matrix.
The Cyphys adapter is optional; the host engine owns rendering and physics stepping.
No Alpha/Beta/Stable stage is declared in the project metadata.
Issues are tracked in [GitHub Issues](https://github.com/MrMybal/CyKine/issues).
