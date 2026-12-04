---
id: quickstart
title: Build and install
description: Prepare dependencies, choose a preset and install the CMake package.
section: CyKine
order: 10
parent: overview
revision: 3
---
## Requirements {#requirements}

Use a C++20 compiler and CMake 3.24 or later. Windows presets use Visual Studio 2022 x64; portable Linux presets use Ninja. Android presets require an arm64 NDK toolchain. Slang is optional for shader validation and required when compiling the supplied shaders for your renderer.

Install **CySkalyr 0.12.0** and **CySokl 0.3.1** in sibling checkouts. Default Windows prefixes are `../CySkalyr/build/install` and `../CySokl/build/install`; Linux presets use `install-linux`. Keep static/shared flavours consistent across all libraries in a process. For other locations, supply `CMAKE_PREFIX_PATH` when configuring.

## Build on Windows {#windows}

```bash
git clone https://github.com/MrMybal/CyKine.git
cd CyKine
python scripts/build.py --preset windows-x64-tests --install-prefix build/install
```

This builds the runtime, cooking tools, glTF importer and examples, then installs libraries, headers, shaders, CMake files and this manual. `windows-x64-tests-shared` selects shared CySkalyr/CySokl dependencies; CyKine's own compiled libraries are static.

## Build on Linux {#linux}

```bash
cmake --preset portable-tests
cmake --build build/portable-tests --parallel
cmake --install build/portable-tests --prefix build/install
```

Use `portable-tests-shared` for shared base dependencies. Android uses `android-arm64` or `android-arm64-shared` and `scripts/build_android.py`.

## Choose modules {#modules}

| CMake option | Default | Purpose |
| --- | --- | --- |
| `CYKINE_TRACE` | OFF | [CyInsightLib tracing](doc:tracing) inside CyKine only |
| `CYKINE_BUILD_COOK` | ON | Compression, motion database and atlas baking |
| `CYKINE_BUILD_GLTF` | OFF | glTF/GLB importer; requires Cook |
| `CYKINE_ENABLE_CYPHYS` | OFF | Optional Cyphys 0.3.1 adapter |
| `CYKINE_ENABLE_SIMD` | ON | Architecture-specific kernels |
| `CYKINE_DETERMINISTIC` | ON | Strict floating-point compilation |
| `CYKINE_BUILD_EXAMPLES` | OFF | Command-line examples |

The test presets enable glTF and examples. Cyphys presets include `windows-x64-cyphys`, `windows-x64-cyphys-shared`, `portable-cyphys`, `portable-cyphys-shared` and `android-arm64-cyphys`. They expect matching installed Cyphys dependencies; the static Windows Cyphys prefix also needs its Cyprism prefix.

Next: [consume the package](doc:integration#cmake).
