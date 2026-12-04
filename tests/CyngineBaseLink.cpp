// CyKine — Link test of the Cyngine base: CySkalyr and CySokl are found, linked once, in the
// flavour the build asked for (static or shared), with a strict floating-point environment in
// this translation unit, in CySkalyr and in CyKine::Core.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cstdio>

#include <cyskalyr/batch/Dispatch.h>
#include <cyskalyr/batch/Kernels.h>
#include <cyskalyr/core/Approx.h>
#include <cyskalyr/core/Math.h>
#include <cyskalyr/core/Version.h>
#include <cyskalyr/linear/Mat3x4.h>
#include <cysokl/platform/Cpu.h>
#include <cysokl/types/Version.h>

#include "TestCommon.h"
#include "cykine/core/Cpu.h"
#include "cykine/core/Version.h"

namespace {

void printVersion(const char* what, const cysokl::Version& v) {
    std::printf("  %-34s %u.%u.%u\n", what, static_cast<unsigned>(v.major), static_cast<unsigned>(v.minor),
                static_cast<unsigned>(v.patch));
}

}  // namespace

int main() {
    CYK_SECTION("versions: headers == linked libraries, one CySokl per process");
    printVersion("CySkalyr headers", cyskalyr::kCySkalyrVersion);
    printVersion("CySkalyr linked", cyskalyr::linkedVersion());
    printVersion("CySokl headers", cysokl::kCySoklVersion);
    printVersion("CySokl linked", cysokl::linkedVersion());
    printVersion("CySokl seen by CySkalyr", cyskalyr::builtAgainstCySoklVersion());
    CYK_CHECK(cyskalyr::linkedVersion() == cyskalyr::kCySkalyrVersion);
    CYK_CHECK(cysokl::linkedVersion() == cysokl::kCySoklVersion);
    CYK_CHECK(cyskalyr::builtAgainstCySoklVersion() == cysokl::linkedVersion());
    CYK_CHECK(cyskalyr::kCySkalyrVersion.major == 0 && cyskalyr::kCySkalyrVersion.minor == 12);
    CYK_CHECK(cysokl::kCySoklVersion.major == 0 && cysokl::kCySoklVersion.minor == 3 && cysokl::kCySoklVersion.patch >= 1);
#if defined(CYSKALYR_SHARED)
    std::printf("  flavour                            shared\n");
#else
    std::printf("  flavour                            static\n");
#endif

    CYK_SECTION("strict floating-point environment (no contraction, no fast-math)");
    CYK_CHECK(cyskalyr::floatEnvironmentIsStrict());          // this test
    CYK_CHECK(cyskalyr::libraryFloatEnvironmentIsStrict());   // CySkalyr
    CYK_CHECK(cykine::libraryFloatEnvironmentIsStrict());     // CyKine::Core

    CYK_SECTION("symbols resolve: an exact function and a dispatched kernel");
    constexpr float kCompileTime = cyskalyr::sin(0.5f);
    volatile float input = 0.5f;
    CYK_CHECK(cyskalyr::sin(input) == kCompileTime);
    cyskalyr::Mat3x4 a[3];
    cyskalyr::Mat3x4 b[3];
    cyskalyr::Mat3x4 out[3];
    for (int i = 0; i < 3; ++i) {
        b[i].at(0, 3) = static_cast<float>(i);
    }
    cyskalyr::multiply(a, b, out, 3);
    CYK_CHECK(out[2].at(0, 3) == 2.0f && out[1].at(1, 1) == 1.0f);

    CYK_SECTION("dispatch");
    std::printf("  cpu                                %s\n", cysokl::cpuInfo().brand);
    std::printf("  cysokl::activeCpuBackend           %s\n", cysokl::toString(cysokl::activeCpuBackend()));
    std::printf("  cyskalyr::activeKernelBackend      %s (fused available: %d)\n",
                cysokl::toString(cyskalyr::activeKernelBackend()),
                static_cast<int>(cyskalyr::fusedKernelsAvailable()));
    std::printf("  cykine::activeSimdLevel            %s\n", cykine::simdLevelName(cykine::activeSimdLevel()));
    return cyktest::finish("cykine_cyngine_base_link");
}
