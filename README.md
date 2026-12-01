# CyKine

**CyKine** is the skeletal animation, procedural rigging, physical animation and unified GPU crowd
animation library of **Cyngine** — standalone C++20 + Slang, MIT licensed
(Copyright © 2026 MrMybal CyberAlien).

* **CPU SIMD animation**: topological SoA skeletons, runtime SIMD dispatch
  (`scalar / sse2 / avx2 / avx512 / neon / sve`, bit-exact parity, no `-march=native`, no fast-math),
  ACL-style clip compression (static track removal, adaptive Smallest-Three, < 0.5 mm error),
  animation graph, hierarchical state machines, SyncGroups, BlendSpaces 1D/2D, inertialization,
  SIMD motion matching.
* **Rigging**: Two-Bone, Aim/Look-At, FABRIK, full-body IK, foot locking on floors, stairs and
  90°/180° surfaces, retargeting, secondary motion, morph targets / ARKit-FACS facial rig.
* **Physical animation (GTA / Euphoria style)**: physics-agnostic `IPhysicsRigBridge`, per-bone PD
  profiles, balance (center of mass, support polygon, capture point, recovery steps), reflexes
  (localized hit reaction, catch-fall, head protection), seamless
  Animation ↔ ActiveRagdoll ↔ FullRagdoll ↔ GetUp transitions.
* **Unified 4 tiers**: `FullPhysicalRig` / `CpuSkeletonLod` / `GpuBat` / `GpuVat`, all driven by the
  same 32-byte `GpuAnimDriver`; BAT/VAT atlases baked from the same clips; on-demand promotion
  `GpuVat → GpuBat → FullPhysicalRig` with < 1 mm discontinuity.

Frame: +X forward, +Y right, +Z up (left-handed), 1 unit = 1 cm. `CyKine::Core` is built on the shared Cyngine base: **CySkalyr 0.10** (maths) and **CySokl 0.2**
(base types, CPU detection), found by `find_package(CySkalyr 0.10)`. Optional targets: `CyKine::Gltf`
(vendored cgltf, MIT), `CyKine::CyphysBridge` (Cyphys::Runtime, OFF by default).

## Build

Requires the installed prefixes of CySkalyr and CySokl next to this repository
(`../CySkalyr/build/install*`, `../CySokl/build/install*`), in one flavour (static or shared). The
presets point at them; for Debug and the sanitizers, `python scripts/build_deps.py --variant
windows-debug|windows-asan|linux-tsan` builds them from their commits into `build/deps/`.

```powershell
python scripts/build.py --preset windows-x64-tests
python scripts/validate.py
```

or directly with CMake ≥ 3.24 (`cmake --preset windows-x64-tests`, `portable-tests` for Ninja,
`android-arm64` with the NDK; the Cyphys 0.3.1 bridge with `windows-x64-cyphys`, `windows-x64-cyphys-shared`,
`portable-cyphys`, `portable-cyphys-shared` or `android-arm64-cyphys`). Assets use the `.cykine` format 2
(centimetres, Cyngine frame); CyKine 0.1 files are refused with a message.

## Consume

```cmake
find_package(CyKine CONFIG REQUIRED)
target_link_libraries(game PRIVATE CyKine::CyKine)   # + CyKine::Gltf / CyKine::CyphysBridge when built
# Slang: slangc -I ${CyKine_SHADERS_DIR} ...
```

Documentation: [docs/Architecture.md](docs/Architecture.md),
[docs/ConsumerHandoff.md](docs/ConsumerHandoff.md), [docs/Validation.md](docs/Validation.md),
[docs/ExecutionPlan.md](docs/ExecutionPlan.md). French version: [README.fr.md](README.fr.md).
