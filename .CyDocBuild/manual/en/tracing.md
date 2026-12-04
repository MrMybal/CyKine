---
id: tracing
title: Debugging with CyInsightLib
description: Capture CPU scopes, workload metrics and diagnostics from CyKine in the host session.
section: CyKine
order: 85
parent: overview
revision: 2
---
## Enable instrumentation {#build}

`CYKINE_TRACE=ON` instruments CyKine's own compiled modules. It does not enable instrumentation in CySkalyr, CySokl, Cyphys or cgltf. The default is OFF: no SDK lookup, download or runtime link is added by CyKine, and probe arguments are not evaluated. Build optimization and tracing are independent.

```bash
python scripts/build.py --preset windows-x64-trace
build/windows-x64-trace/Release/cykine_ex_trace.exe build/windows-x64-trace/cykine.cytrace
```

For Linux, use the `portable-trace` preset and run `build/portable-trace/cykine_ex_trace`. The example evaluates 120 frames and 128 agents and reports the number of captured/dropped events. With tracing OFF the same example performs the calculation without opening a trace file. It requires the Cook module.

The trace preset uses the same base dependency prefixes as the ordinary test preset. When no parent-provided target or installed package exists, CyKine fetches CyInsightLib from its public GitHub repository at tag `v0.1.1` (commit `bc844721f2c1be0d037cc506be4f7d0d921329a4`), the version every library of the application uses. No credentials belong in CMake files or URLs.

## Reuse the host's runtime {#runtime}

Prefer the host's existing `CyInsightLib::CyInsightLib` target. CyKine reuses it and requires a **shared** runtime so every instrumented DLL/plugin sees the same session. Alternatively provide an installed CyInsightLib 0.1.1 package in `CMAKE_PREFIX_PATH`. Set `CYKINE_TRACE_FETCH=OFF` to require these sources and prevent a download. `FETCHCONTENT_SOURCE_DIR_CYINSIGHTLIB` can point to an existing local SDK checkout.

CyKine remains static regardless of the runtime's shared setting. `BUILD_SHARED_LIBS` and the SDK's own build options are scoped to its configuration. Installed instrumented packages expose `CyKine_HAS_TRACE=ON` and resolve CyInsightLib with `find_dependency`; ordinary packages expose OFF. Deploy one matching `CyInsightLib.dll` beside the application on Windows, or resolve the same `.so` through your Linux/Android deployment. The CyKine example/test targets copy their Windows runtime DLLs automatically. Match compiler, architecture, C++ runtime and configuration across the process.

## Own the session in the application {#session}

Libraries emit probes; they do not start a session, mark application frames or open files. The host can collect CyKine alongside its own probes:

```cpp
#include <CyInsightLib/CyInsight.hpp>

cyi::Session session;
cyi::Config config;
config.file = "animation.cytrace";
std::string error;
const bool tracing = session.Start(config, error);
CYI_THREAD_NAME("Main");
for (std::uint64_t frame = 0; frame < 120; ++frame) {
    CYI_FRAME_BEGIN(frame);
    // Update and evaluate your CyKine objects here.
    CYI_FRAME_END();
}
// Close scopes and join all application/CyKine worker threads before Stop.
session.Stop();
```

Link the host to the same runtime target. Handle `Start` errors while allowing the application work to proceed. An empty `config.file` enables live-only collection. `session.Read()` can allocate: call it from an editor/overlay, outside the measured work. Default collection runs in the background; when `background_thread=false`, call `Pump()` from the control loop. Never manage a session in `DllMain` or a static DLL destructor. Stop before unloading modules that own probe descriptions.

## Read the capture {#events}

Scopes use the `CyKine.` prefix and identify clip sampling, graph update/evaluation, inertialization, motion search, pose blending/FK/skinning, IK, terrain contact, retargeting, facial/secondary motion, physical controllers, BAT/VAT reference evaluation, tiers/promotion, cooking, binary I/O and optional adapters. SIMD kernels, per-bone accessors and shader code are not instrumented. CPU spans around an adapter include calls into that adapter's dependency; they do not add probes inside the dependency or represent GPU timing.

Gauges report `CyKine.SampleBones`, `CyKine.MotionSearchEntries`, `CyKine.TierAgents`, `CyKine.CompressionError` (cm) and `CyKine.CompressionRatio`. Compression failures, invalid binary assets and glTF read/parse failures emit warnings. CyKine worker threads are named `CyKine.Worker` and batch ranges have their own CPU scope.

Open the `.cytrace` with your CyInsight tooling, or read it with `CyInsightLib::Trace` and `cyi::ReadTrace`. Increase thread/event capacities or collection frequency if the capture reports dropped events. Capture files contain timing, source locations and diagnostic messages; store them as development artifacts.
