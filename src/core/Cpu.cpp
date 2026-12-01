// CyKine — Runtime SIMD level selection on the Cyngine CPU dispatch (CySokl).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// CySokl detects the CPU once and owns the process-wide tier: cysokl::activeCpuBackend(),
// clamped by cysokl::setMaxCpuBackend() or the environment variable CYSOKL_MAX_CPU_BACKEND.
// CyKine runs the best kernels it compiled whose tier does not exceed that one, so CyKine,
// CySkalyr and every other Cyngine library follow one setting.
#include "cykine/core/Cpu.h"

#include <cctype>
#include <cstring>

#include <cyskalyr/batch/Dispatch.h>
#include <cysokl/platform/Cpu.h>

namespace cykine {
namespace {

using cysokl::CpuBackend;
using cysokl::CpuFeature;

/// The CySokl tier a CyKine level needs. CyKine's AVX2 kernels need AVX2 only, CySokl's Avx2 tier
/// also requires FMA, F16C, BMI1/2 and LZCNT: every x86-64 CPU with AVX2 has them.
CpuBackend backendOf(SimdLevel level) {
    switch (level) {
        case SimdLevel::Automatic:
        case SimdLevel::Scalar: return CpuBackend::Scalar;
        case SimdLevel::Sse2: return CpuBackend::Sse2;
        case SimdLevel::Avx2: return CpuBackend::Avx2;
        case SimdLevel::Avx512: return CpuBackend::Avx512;
        case SimdLevel::Neon: return CpuBackend::Neon;
        case SimdLevel::Sve: return CpuBackend::Sve;
    }
    return CpuBackend::Scalar;
}

/// The best compiled CyKine level for a CySokl tier (tiers within a family are nested).
SimdLevel levelFor(CpuBackend backend) {
    switch (backend) {
        case CpuBackend::Avx512:
            if (isSimdLevelCompiled(SimdLevel::Avx512)) {
                return SimdLevel::Avx512;
            }
            [[fallthrough]];
        case CpuBackend::Avx2:
            if (isSimdLevelCompiled(SimdLevel::Avx2)) {
                return SimdLevel::Avx2;
            }
            [[fallthrough]];
        case CpuBackend::Sse42:
        case CpuBackend::Sse2:
            return isSimdLevelCompiled(SimdLevel::Sse2) ? SimdLevel::Sse2 : SimdLevel::Scalar;
        case CpuBackend::Sve:
            if (isSimdLevelCompiled(SimdLevel::Sve)) {
                return SimdLevel::Sve;
            }
            [[fallthrough]];
        case CpuBackend::Neon:
            return isSimdLevelCompiled(SimdLevel::Neon) ? SimdLevel::Neon : SimdLevel::Scalar;
        case CpuBackend::Scalar: break;
    }
    return SimdLevel::Scalar;
}

CpuFeatures detect() {
    const cysokl::CpuInfo& info = cysokl::cpuInfo();
    CpuFeatures f;
    f.sse2 = info.has(CpuFeature::Sse2);
    f.avx = info.has(CpuFeature::Avx);
    f.avx2 = info.has(CpuFeature::Avx2);
    f.avx512f = info.has(CpuFeature::Avx512F);
    f.avx512dq = info.has(CpuFeature::Avx512DQ);
    f.avx512bw = info.has(CpuFeature::Avx512BW);
    f.avx512vl = info.has(CpuFeature::Avx512VL);
    // CySokl sets a feature bit only when the OS also saves the registers.
    f.osAvx = info.osSupportsAvx;
    f.osAvx512 = info.osSupportsAvx512;
    f.neon = info.has(CpuFeature::Neon);
    f.sve = info.has(CpuFeature::Sve);
    return f;
}

}  // namespace

const CpuFeatures& cpuFeatures() {
    static const CpuFeatures features = detect();
    return features;
}

bool isSimdLevelCompiled(SimdLevel level) {
    switch (level) {
        case SimdLevel::Automatic:
        case SimdLevel::Scalar: return true;
        case SimdLevel::Sse2: return CYKINE_HAS_SSE2 != 0;
        case SimdLevel::Avx2: return CYKINE_HAS_AVX2 != 0;
        case SimdLevel::Avx512: return CYKINE_HAS_AVX512 != 0;
        case SimdLevel::Neon: return CYKINE_HAS_NEON != 0;
        case SimdLevel::Sve: return CYKINE_HAS_SVE != 0;
    }
    return false;
}

bool isSimdLevelSupported(SimdLevel level) {
    return isSimdLevelCompiled(level) && cysokl::cpuInfo().supports(backendOf(level));
}

SimdLevel bestSimdLevel() { return levelFor(cysokl::cpuInfo().bestBackend); }

Status setSimdLevel(SimdLevel level) {
    if (level == SimdLevel::Automatic) {
        cysokl::resetMaxCpuBackend();
    } else {
        if (!isSimdLevelSupported(level)) {
            return Status::Unsupported;
        }
        (void)cysokl::setMaxCpuBackend(backendOf(level));
    }
    // The tier is shared: CySkalyr's batch kernels follow it too.
    (void)cyskalyr::selectKernels();
    return Status::Ok;
}

SimdLevel activeSimdLevel() { return levelFor(cysokl::activeCpuBackend()); }

const char* simdLevelName(SimdLevel level) {
    switch (level) {
        case SimdLevel::Automatic: return "automatic";
        case SimdLevel::Scalar: return "scalar";
        case SimdLevel::Sse2: return "sse2";
        case SimdLevel::Avx2: return "avx2";
        case SimdLevel::Avx512: return "avx512";
        case SimdLevel::Neon: return "neon";
        case SimdLevel::Sve: return "sve";
    }
    return "unknown";
}

bool parseSimdLevel(const char* text, SimdLevel& out) {
    if (text == nullptr) {
        return false;
    }
    char buf[16] = {};
    cysokl::usize n = 0;
    for (; text[n] != '\0' && n + 1 < sizeof(buf); ++n) {
        buf[n] = static_cast<char>(std::tolower(static_cast<unsigned char>(text[n])));
    }
    for (cysokl::u32 i = 0; i < kSimdLevelCount; ++i) {
        const auto l = static_cast<SimdLevel>(i);
        if (std::strcmp(buf, simdLevelName(l)) == 0) {
            out = l;
            return true;
        }
    }
    if (std::strcmp(buf, "auto") == 0) {
        out = SimdLevel::Automatic;
        return true;
    }
    return false;
}

}  // namespace cykine
