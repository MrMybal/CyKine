// Minimal consumer of the installed CyKine package.
#include <cysokl/types/Primitives.h>
#include <cstdio>

#include "cykine/CyKine.h"
#include "cykine/cook/ClipCompressor.h"

int main() {
    using namespace cykine;
    std::vector<BoneDesc> bones(2);
    bones[0].name = "root";
    bones[1].name = "child";
    bones[1].parent = 0;
    bones[1].bindLocal.translation = {0, 1, 0};
    Skeleton skeleton;
    if (failed(Skeleton::build(bones, skeleton))) {
        return 1;
    }
    RawAnimClip raw;
    raw.name = "spin";
    raw.frameCount = 31;
    raw.tracks.resize(2);
    for (cysokl::u32 f = 0; f < raw.frameCount; ++f) {
        raw.tracks[1].rotations.push_back(cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{0, 1, 0}, 0.1f * static_cast<float>(f)));
    }
    AnimClip clip;
    CompressionReport report;
    if (failed(compressClip(skeleton, raw, CompressionSettings{}, clip, &report))) {
        return 2;
    }
    static_assert(sizeof(gpu::GpuAnimDriver) == 32);
    std::printf("CyKine %s consumer OK: clip ratio %.2fx, max error %.3f mm, SIMD %s, shaders %s\n", versionString(),
                report.ratio, report.maxErrorMeters * 1000.0f, simdLevelName(activeSimdLevel()), CYKINE_SHADERS_DIR_STR);
    return 0;
}
