// CyKine — CPU feature detection and runtime SIMD level selection.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/core/Cpu.h"

#include <atomic>
#include <cctype>
#include <cstdlib>
#include <cstring>

#if defined(_M_X64) || defined(_M_IX86) || defined(__x86_64__) || defined(__i386__)
#define CYKINE_X86 1
#if defined(_MSC_VER)
#include <immintrin.h>
#include <intrin.h>
#else
#include <cpuid.h>
#endif
#else
#define CYKINE_X86 0
#endif

#if defined(__aarch64__) && defined(__linux__)
#include <sys/auxv.h>
#ifndef HWCAP_SVE
#define HWCAP_SVE (1 << 22)
#endif
#endif

namespace cykine {
namespace {

#if CYKINE_X86
void cpuidex(int leaf, int subleaf, int regs[4]) {
#if defined(_MSC_VER)
    __cpuidex(regs, leaf, subleaf);
#else
    unsigned a = 0, b = 0, c = 0, d = 0;
    __cpuid_count(static_cast<unsigned>(leaf), static_cast<unsigned>(subleaf), a, b, c, d);
    regs[0] = static_cast<int>(a);
    regs[1] = static_cast<int>(b);
    regs[2] = static_cast<int>(c);
    regs[3] = static_cast<int>(d);
#endif
}

uint64_t xgetbv0() {
#if defined(_MSC_VER)
    return _xgetbv(0);
#else
    uint32_t eax = 0, edx = 0;
    __asm__ volatile("xgetbv" : "=a"(eax), "=d"(edx) : "c"(0));
    return (static_cast<uint64_t>(edx) << 32) | eax;
#endif
}
#endif

CpuFeatures detect() {
    CpuFeatures f;
#if CYKINE_X86
    int regs[4] = {0, 0, 0, 0};
    cpuidex(0, 0, regs);
    const int maxLeaf = regs[0];
    if (maxLeaf >= 1) {
        cpuidex(1, 0, regs);
        f.sse2 = (regs[3] & (1 << 26)) != 0;
        const bool osxsave = (regs[2] & (1 << 27)) != 0;
        f.avx = (regs[2] & (1 << 28)) != 0;
        if (osxsave) {
            const uint64_t xcr0 = xgetbv0();
            f.osAvx = (xcr0 & 0x6) == 0x6;
            f.osAvx512 = (xcr0 & 0xE6) == 0xE6;
        }
    }
    if (maxLeaf >= 7) {
        cpuidex(7, 0, regs);
        f.avx2 = (regs[1] & (1 << 5)) != 0;
        f.avx512f = (regs[1] & (1 << 16)) != 0;
        f.avx512dq = (regs[1] & (1 << 17)) != 0;
        f.avx512bw = (regs[1] & (1 << 30)) != 0;
        f.avx512vl = (regs[1] & (1 << 31)) != 0;
    }
#elif defined(__aarch64__) || defined(_M_ARM64)
    f.neon = true;
#if defined(__linux__)
    f.sve = (getauxval(AT_HWCAP) & HWCAP_SVE) != 0;
#endif
#endif
    return f;
}

std::atomic<SimdLevel> gActive{SimdLevel::Automatic};

SimdLevel resolveInitial() {
    const char* env = std::getenv("CYKINE_SIMD");
    SimdLevel requested = SimdLevel::Automatic;
    if (env != nullptr && parseSimdLevel(env, requested) && requested != SimdLevel::Automatic &&
        isSimdLevelSupported(requested)) {
        return requested;
    }
    return bestSimdLevel();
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
    if (!isSimdLevelCompiled(level)) {
        return false;
    }
    const CpuFeatures& f = cpuFeatures();
    switch (level) {
        case SimdLevel::Automatic:
        case SimdLevel::Scalar: return true;
        case SimdLevel::Sse2: return f.sse2;
        case SimdLevel::Avx2: return f.avx2 && f.avx && f.osAvx;
        case SimdLevel::Avx512: return f.avx512f && f.osAvx512 && f.osAvx;
        case SimdLevel::Neon: return f.neon;
        case SimdLevel::Sve: return f.sve;
    }
    return false;
}

SimdLevel bestSimdLevel() {
    const SimdLevel order[] = {SimdLevel::Avx512, SimdLevel::Avx2, SimdLevel::Sse2, SimdLevel::Sve, SimdLevel::Neon};
    for (const SimdLevel l : order) {
        if (isSimdLevelSupported(l)) {
            return l;
        }
    }
    return SimdLevel::Scalar;
}

Status setSimdLevel(SimdLevel level) {
    if (level == SimdLevel::Automatic) {
        gActive.store(bestSimdLevel());
        return Status::Ok;
    }
    if (!isSimdLevelSupported(level)) {
        return Status::Unsupported;
    }
    gActive.store(level);
    return Status::Ok;
}

SimdLevel activeSimdLevel() {
    SimdLevel l = gActive.load(std::memory_order_relaxed);
    if (l == SimdLevel::Automatic) {
        l = resolveInitial();
        SimdLevel expected = SimdLevel::Automatic;
        gActive.compare_exchange_strong(expected, l);
        l = gActive.load();
    }
    return l;
}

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
    size_t n = 0;
    for (; text[n] != '\0' && n + 1 < sizeof(buf); ++n) {
        buf[n] = static_cast<char>(std::tolower(static_cast<unsigned char>(text[n])));
    }
    for (uint32_t i = 0; i < kSimdLevelCount; ++i) {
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
