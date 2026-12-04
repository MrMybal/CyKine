<table width="100%">
  <tr>
    <td width="300" align="left" valign="top">
      <a href="Documentation/Documentation.html#/en/overview">Local manual</a><br>
      <a href="https://github.com/MrMybal/CyKine">GitHub</a><br><br>
      <sub>README</sub><br>
      <a href="README.md">English</a> · <a href="README.fr.md">Français</a>
    </td>
    <td width="400" align="center" valign="middle"><strong>CyKine</strong><br><sub>C++20 · Slang</sub></td>
    <td width="300" align="right" valign="top">
      <p><sub>License</sub><br><a href="LICENSE"><strong>MIT</strong></a></p>
      <p><sub>Version</sub><br><a href="VERSION.md"><strong>0.3.0</strong></a><br><sub>Source distribution</sub></p>
      <sub>Windows x64 · Linux x64 · Android arm64</sub>
    </td>
  </tr>
</table>

<h1 align="center">CyKine</h1>

The C++20 and Slang skeletal animation, procedural rigging, physical animation and GPU crowd library of **Cyngine**, for engine and game developers.

> **0.3.0** — Optional CyInsightLib tracing, CySkalyr 0.12.0 and CySokl 0.3.1. Same API and `.cykine` format as 0.2. Read the [version notes and known limits](VERSION.md).

## Using CyKine

Import clips from glTF, compress them and share them between CPU characters, physical rigs and GPU crowds. The host manages rendering, navigation and the physics world. Frame: **+X forward, +Y right, +Z up**, left-handed; **1 unit = 1 cm**.

## Features

- **CPU animation:** SoA skeletons, SIMD dispatch, adaptive Smallest-Three compression, graphs, state machines, SyncGroups, BlendSpaces and inertialization.
- **Locomotion and rigging:** SIMD motion matching, Two-Bone/Aim/FABRIK/full-body IK, foot contacts, retargeting, secondary motion and ARKit/FACS facial channels.
- **Physical animation:** agnostic bridge, per-bone PD profiles, balance, hit reactions, protection and ragdoll/get-up transitions; optional Cyphys adapter.
- **CPU/GPU crowds:** four tiers, a shared 32-byte driver, BAT/VAT atlases and on-demand promotion.

---

## Installation

Build CyKine from source. The project provides Windows x64 (MSVC 2022), Linux x64 (Ninja) and Android arm64 (NDK) presets. The renderer compiles Slang shaders for its own integration.

After building, install the package with `--install-prefix build/install`, then link it from your application:

```cmake
find_package(CyKine 0.3 CONFIG REQUIRED)
target_link_libraries(game PRIVATE CyKine::CyKine)
# CyKine::Core / CyKine::Cook / CyKine::Gltf / CyKine::CyphysBridge
```

## Source, build and dependencies

Requirements: a **C++20** compiler, **CMake ≥ 3.24**, Python 3 for the scripts, and **CySkalyr 0.12.0** / **CySokl 0.3.1** installed in sibling checkouts. Windows presets expect `../CySkalyr/build/install` and `../CySokl/build/install`; Linux uses `install-linux`. Supply `CMAKE_PREFIX_PATH` for other locations. Keep static/shared flavours consistent in the process.

```bash
git clone https://github.com/MrMybal/CyKine.git
cd CyKine
python scripts/build.py --preset windows-x64-tests --install-prefix build/install
```

On Linux, use `--preset portable-tests`. `windows-x64-tests-shared` and `portable-tests-shared` select shared dependencies. For Android: `python scripts/build_android.py`. Test presets enable the glTF importer; the **Cyphys 0.3.1** adapter remains optional (`CYKINE_ENABLE_CYPHYS=OFF`). Ordinary CMake builds download no dependencies; the optional trace build can fetch the pinned CyInsightLib runtime.

Open [Documentation/Documentation.html](Documentation/Documentation.html#/en/overview) after cloning or from the installed package: the complete reader works locally without a server. GitHub displays HTML as source; clone the repository to read the manual.

To capture timings and diagnostics, use `--preset windows-x64-trace` (or `portable-trace`), then run `cykine_ex_trace`. `CYKINE_TRACE` is off by default and does not instrument dependencies. See the [CyInsightLib guide](Documentation/Documentation.html#/en/tracing).

---

## License

CyKine uses the [MIT license](LICENSE). Copyright © 2026 MrMybal CyberAlien.

| Library · source | License · terms | Use / scope |
| --- | --- | --- |
| [CySkalyr 0.12.0](https://github.com/MrMybal/CySkalyr) | [MIT](https://github.com/MrMybal/CySkalyr/blob/main/LICENSE) | Mathematics, required |
| [CySokl 0.3.1](https://github.com/MrMybal/CySokl) | [MIT](https://github.com/MrMybal/CySokl/blob/main/LICENSE) | Types and CPU detection, required |
| [cgltf 1.15](https://github.com/jkuhlmann/cgltf) | [MIT](third_party/licenses/cgltf.LICENSE.txt) | Optional vendored glTF importer |
| [Cyphys 0.3.1](https://github.com/MrMybal/Cyphys) | [MIT](https://github.com/MrMybal/Cyphys/blob/main/LICENSE) | Optional physics adapter; retain its third-party notices |
| [CyInsightLib 0.1.1](https://github.com/MrMybal/CyInsightLib) | [MIT](third_party/licenses/CyInsightLib.LICENSE.txt) | Optional shared debugging runtime |
| [CyDoc 0.2.0](https://github.com/MrMybal/CyDoc) | [MIT](Documentation/DocData/assets/notices/CyDoc.LICENSE.txt) | Manual reader only |
| [marked](https://github.com/markedjs/marked) / [PrismJS](https://github.com/PrismJS/prism) / [esbuild](https://github.com/evanw/esbuild) | [MIT: marked](Documentation/DocData/assets/notices/marked.LICENSE.txt) · [PrismJS](Documentation/DocData/assets/notices/prismjs.LICENSE.txt) · [esbuild](Documentation/DocData/assets/notices/esbuild.LICENSE.txt) | Manual generation only; notices in the npm toolchain |

Preserve the complete notices distributed with the components. This table is their index.

## References

- [Manual](Documentation/Documentation.html#/en/overview) · [Version notes](VERSION.md)
- [Repository](https://github.com/MrMybal/CyKine) · [Issues](https://github.com/MrMybal/CyKine/issues)
