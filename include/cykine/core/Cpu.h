// CyKine — Runtime CPU feature detection & SIMD dispatch selection.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Never compiled with -march=native: every ISA lives in its own translation unit
// (src/simd/*.cpp) with per-file flags, selected at runtime. The tier is the Cyngine one,
// cysokl::activeCpuBackend(): CyKine runs the best kernels it compiled within it. Clamp it
// with setSimdLevel(), cysokl::setMaxCpuBackend() (then cyskalyr::selectKernels()) or the
// environment variable CYSOKL_MAX_CPU_BACKEND (scalar|sse2|sse42|avx2|avx512|neon|sve);
// the setting is shared by every Cyngine library of the process.
#pragma once

#include <cysokl/types/Primitives.h>

#include "cykine/core/Status.h"

namespace cykine {

enum class SimdLevel : cysokl::u8 {
    Automatic = 0,
    Scalar,
    Sse2,
    Avx2,
    Avx512,
    Neon,
    Sve,
};

inline constexpr cysokl::u32 kSimdLevelCount = 7;

struct CpuFeatures {
    bool sse2 = false;
    bool avx = false;
    bool avx2 = false;
    bool avx512f = false;
    bool avx512dq = false;
    bool avx512bw = false;
    bool avx512vl = false;
    bool osAvx = false;
    bool osAvx512 = false;
    bool neon = false;
    bool sve = false;
};

const CpuFeatures& cpuFeatures();

/// True when the kernels for `level` were compiled into this binary.
bool isSimdLevelCompiled(SimdLevel level);
/// True when compiled AND supported by the running CPU/OS.
bool isSimdLevelSupported(SimdLevel level);
/// Best supported level on this machine.
SimdLevel bestSimdLevel();

/// Clamps the process-wide Cyngine tier to `level` (Automatic removes the clamp) and lets
/// CySkalyr's kernels follow. Returns Unsupported if the level is not compiled or not supported.
Status setSimdLevel(SimdLevel level);
/// Level CyKine runs now: the best compiled one within cysokl::activeCpuBackend() (never Automatic).
SimdLevel activeSimdLevel();

const char* simdLevelName(SimdLevel level);
bool parseSimdLevel(const char* text, SimdLevel& out);

}  // namespace cykine
