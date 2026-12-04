---
id: overview
title: CyKine 0.2.0
description: Skeletal animation, procedural rigging, physical animation and GPU crowds.
section: CyKine
order: 0
revision: 3
---
CyKine is the C++20 and Slang animation library of Cyngine. It lets engine developers share clips between CPU characters, physical rigs and GPU crowds. It uses CySkalyr 0.12.0 for mathematics and CySokl 0.3.1 for base types and CPU detection.

## Start here {#start}

1. [Build and install](doc:quickstart) the library and its dependencies.
2. [Integrate a first character](doc:integration) with the installed CMake package.
3. Choose [animation graphs and motion matching](doc:animation), [procedural rigging](doc:rigging), [physical animation](doc:physical) or [GPU crowds](doc:gpu).
4. [Import and cook assets](doc:assets), then consult the [public API map](doc:api).

## Coordinates and units {#coordinates}

The Cyngine frame is left-handed: **+X forward, +Y right, +Z up**. Lengths are centimetres, angles radians and time seconds. One metre is 100 units. Angular stiffness, damping and torque use the corresponding kg·cm² units; 1 N·m is 10,000 kg·cm²/s². Do not mix metre-based constants with these APIs.

The glTF importer converts through `cyskalyr::kGltfFrame`. Scale-free poses use `cyskalyr::RigidTransform`; Cyphys world poses use `cyskalyr::WorldRigidTransform`.

## Runtime pipeline {#pipeline}

```diagram
{"type":"flow","title":"Character evaluation","description":"Evaluate animation, apply procedural constraints, then produce a skin palette for the renderer.","nodes":[{"id":"clips","label":"Clips and graph","x":0,"y":0},{"id":"rig","label":"IK and physics","x":240,"y":0},{"id":"skin","label":"Skin palette","x":480,"y":0}],"edges":[{"from":"clips","to":"rig"},{"from":"rig","to":"skin"}]}
```

The host owns the renderer and physics stepping. CyKine provides poses, shared GPU layouts, atlas buffers and optional adapters. See [integration](doc:integration#engine).

## Version compatibility {#compatibility}

Version 0.2.0 changes API types, units and the binary format from 0.1. Assets use `.cykine` format **2**; recook format 1 assets from their original sources. See [asset compatibility](doc:assets#compatibility) and [troubleshooting](doc:troubleshooting).

[Debug with CyInsightLib](doc:tracing) to capture CyKine timings, workload metrics and diagnostics.
