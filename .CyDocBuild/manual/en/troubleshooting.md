---
id: troubleshooting
title: Troubleshooting and limits
description: Resolve dependency, version, coordinate, SIMD and shader problems.
section: CyKine
order: 90
parent: overview
revision: 1
---
## CMake cannot find CySkalyr {#dependencies}

Check installed prefixes, not just source directories. Point `CMAKE_PREFIX_PATH` at CyKine, CySkalyr and CySokl installations. Select the same static/shared flavour. If a DLL is missing, deploy the shared dependencies beside the executable or on the runtime library search path. CyKine's build helper copies runtime DLLs for its own Windows targets.

## Assets return VersionMismatch {#version}

Inspect the reader's diagnostic message. Recook format 1 files from their sources with CyKine 0.2; renaming the file cannot update its coordinate system or binary layout. See [asset compatibility](doc:assets#compatibility).

## Characters are rotated or 100 times too large {#units}

Check +X forward, +Y right, +Z up and cm throughout the host. For glTF, `unitScale` is metres per file unit; do not convert into cm a second time after import. Set gravity to `(0, 0, -981)` for Earth gravity in cm/s².

## SIMD or determinism differs {#simd}

Use `CYSOKL_MAX_CPU_BACKEND` to cap the shared Cyngine tier, for example `scalar`, `sse2`, `sse42`, `avx2`, `avx512`, `neon` or `sve`, subject to compiled and hardware support. `CYKINE_SIMD` is obsolete. Do not enable fast-math, FMA contraction or global `-march=native`. Inspect `libraryFloatEnvironmentIsStrict()` and keep the timestep/input order consistent. A requested tier can be clamped to available kernels.

## Shaders cannot find shared headers {#shaders}

Pass the installed `CyKine_SHADERS_DIR` as an include root and copy the whole shader tree. Do not pass only its `cykine` subdirectory. Verify that `cykine/shared/GpuAnimDriver.h` is present.

## Platform and renderer limits {#limits}

The existing project validation covers Windows x64, Linux x64 and Android arm64 on Meta Quest 3. macOS, Windows ARM64 and execution of SVE kernels are not established by that validation. GPU submission and rendering are host responsibilities; compiling Slang does not itself run a renderer. The repository's issue tracker is [GitHub Issues](https://github.com/MrMybal/CyKine/issues).
