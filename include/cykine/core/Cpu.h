// CyKine — Runtime CPU feature detection & SIMD dispatch selection.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Never compiled with -march=native: every ISA lives in its own translation unit
// (src/simd/*.cpp) with per-file flags, selected at runtime. The CYKINE_SIMD
// environment variable (automatic|scalar|sse2|avx2|avx512|neon|sve) overrides it.
#pragma once

#include <cstdint>

#include "cykine/core/Status.h"

namespace cykine {

enum class SimdLevel : uint8_t {
    Automatic = 0,
    Scalar,
    Sse2,
    Avx2,
    Avx512,
    Neon,
    Sve,
};

inline constexpr uint32_t kSimdLevelCount = 7;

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

/// Forces a dispatch level (Automatic = best). Returns Unsupported if unavailable.
Status setSimdLevel(SimdLevel level);
/// Currently active (resolved, never Automatic) level.
SimdLevel activeSimdLevel();

const char* simdLevelName(SimdLevel level);
bool parseSimdLevel(const char* text, SimdLevel& out);

}  // namespace cykine
