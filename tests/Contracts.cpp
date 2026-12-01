// CyKine — ABI / layout contracts (C++20 <-> Slang shared structs, SoA layout,
// skeleton topology, hashes, allocators, dispatch, job system).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// `cykine_contracts --layout-json <file>` dumps the C++ field offsets of every
// shared GPU struct; tests/SlangLayoutCheck.py compares them with slangc reflection.
#include <cysokl/types/Primitives.h>
#include <cstddef>
#include <cstring>
#include <string>
#include <vector>

#include "TestCommon.h"
#include "TestRig.h"
#include "cykine/core/Cpu.h"
#include "cykine/core/FrameAllocator.h"
#include "cykine/core/Hash.h"
#include "cykine/core/JobSystem.h"
#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/core/Version.h"
#include "cykine/shared/GpuAnimDriver.h"
#include "cykine/shared/GpuSkinPalette.h"
#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Skeleton.h"

using namespace cykine;
using namespace cykine::gpu;

namespace {

struct FieldDump {
    const char* name;
    cysokl::usize offset;
};

struct StructDump {
    const char* name;
    cysokl::usize size;
    std::vector<FieldDump> fields;
};

#define CYK_FIELD(type, field) FieldDump{#field, offsetof(type, field)}

std::vector<StructDump> sharedLayouts() {
    return {
        {"GpuAnimDriver",
         sizeof(GpuAnimDriver),
         {CYK_FIELD(GpuAnimDriver, clipA), CYK_FIELD(GpuAnimDriver, timeA), CYK_FIELD(GpuAnimDriver, clipB),
          CYK_FIELD(GpuAnimDriver, timeB), CYK_FIELD(GpuAnimDriver, blendAlpha), CYK_FIELD(GpuAnimDriver, atlasId),
          CYK_FIELD(GpuAnimDriver, flags), CYK_FIELD(GpuAnimDriver, customData)}},
        {"GpuAtlasClip",
         sizeof(GpuAtlasClip),
         {CYK_FIELD(GpuAtlasClip, frameOffset), CYK_FIELD(GpuAtlasClip, frameCount),
          CYK_FIELD(GpuAtlasClip, sampleRate), CYK_FIELD(GpuAtlasClip, duration)}},
        {"GpuBatAtlasDesc",
         sizeof(GpuBatAtlasDesc),
         {CYK_FIELD(GpuBatAtlasDesc, boneCount), CYK_FIELD(GpuBatAtlasDesc, clipCount),
          CYK_FIELD(GpuBatAtlasDesc, clipTableByteOffset), CYK_FIELD(GpuBatAtlasDesc, poseDataByteOffset),
          CYK_FIELD(GpuBatAtlasDesc, dualScale), CYK_FIELD(GpuBatAtlasDesc, encoding),
          CYK_FIELD(GpuBatAtlasDesc, totalFrames), CYK_FIELD(GpuBatAtlasDesc, reserved)}},
        {"GpuVatAtlasDesc",
         sizeof(GpuVatAtlasDesc),
         {CYK_FIELD(GpuVatAtlasDesc, vertexCount), CYK_FIELD(GpuVatAtlasDesc, clipCount),
          CYK_FIELD(GpuVatAtlasDesc, clipTableByteOffset), CYK_FIELD(GpuVatAtlasDesc, frameDataByteOffset),
          CYK_FIELD(GpuVatAtlasDesc, positionScale), CYK_FIELD(GpuVatAtlasDesc, encoding),
          CYK_FIELD(GpuVatAtlasDesc, totalFrames), CYK_FIELD(GpuVatAtlasDesc, reserved)}},
        {"GpuMat3x4",
         sizeof(GpuMat3x4),
         {CYK_FIELD(GpuMat3x4, row0), CYK_FIELD(GpuMat3x4, row1), CYK_FIELD(GpuMat3x4, row2)}},
        {"GpuDualQuat", sizeof(GpuDualQuat), {CYK_FIELD(GpuDualQuat, real), CYK_FIELD(GpuDualQuat, dual)}},
        {"GpuSkinInstance",
         sizeof(GpuSkinInstance),
         {CYK_FIELD(GpuSkinInstance, paletteOffset), CYK_FIELD(GpuSkinInstance, boneCount),
          CYK_FIELD(GpuSkinInstance, vertexOffset), CYK_FIELD(GpuSkinInstance, vertexCount)}},
        {"GpuSkinInfluence",
         sizeof(GpuSkinInfluence),
         {CYK_FIELD(GpuSkinInfluence, joints01), CYK_FIELD(GpuSkinInfluence, joints23),
          CYK_FIELD(GpuSkinInfluence, weights01), CYK_FIELD(GpuSkinInfluence, weights23)}},
    };
}

bool writeLayoutJson(const char* path) {
    std::FILE* f = std::fopen(path, "wb");
    if (f == nullptr) {
        return false;
    }
    std::fprintf(f, "{\n");
    const auto layouts = sharedLayouts();
    for (cysokl::usize i = 0; i < layouts.size(); ++i) {
        const StructDump& s = layouts[i];
        std::fprintf(f, "  \"%s\": {\"size\": %zu, \"fields\": {", s.name, s.size);
        for (cysokl::usize k = 0; k < s.fields.size(); ++k) {
            std::fprintf(f, "%s\"%s\": %zu", k == 0 ? "" : ", ", s.fields[k].name, s.fields[k].offset);
        }
        std::fprintf(f, "}}%s\n", i + 1 < layouts.size() ? "," : "");
    }
    std::fprintf(f, "}\n");
    std::fclose(f);
    return true;
}

void testSharedLayouts() {
    CYK_SECTION("shared GPU structs (C++20 <-> Slang)");
    static_assert(sizeof(GpuAnimDriver) == 32 && alignof(GpuAnimDriver) == 16);
    CYK_CHECK(sizeof(GpuAnimDriver) == 32);
    CYK_CHECK(alignof(GpuAnimDriver) == 16);
    CYK_CHECK(offsetof(GpuAnimDriver, clipA) == 0);
    CYK_CHECK(offsetof(GpuAnimDriver, timeA) == 4);
    CYK_CHECK(offsetof(GpuAnimDriver, clipB) == 8);
    CYK_CHECK(offsetof(GpuAnimDriver, timeB) == 12);
    CYK_CHECK(offsetof(GpuAnimDriver, blendAlpha) == 16);
    CYK_CHECK(offsetof(GpuAnimDriver, atlasId) == 20);
    CYK_CHECK(offsetof(GpuAnimDriver, flags) == 24);
    CYK_CHECK(offsetof(GpuAnimDriver, customData) == 28);
    for (const StructDump& s : sharedLayouts()) {
        CYK_CHECK(s.size % 16 == 0);
        for (cysokl::usize k = 1; k < s.fields.size(); ++k) {
            CYK_CHECK(s.fields[k].offset > s.fields[k - 1].offset);
        }
    }
    CYK_CHECK(sizeof(GpuMat3x4) == sizeof(cyskalyr::Mat3x4));
    // cyskalyr::Mat3x4 is byte-compatible with GpuMat3x4 rows.
    cyskalyr::Mat3x4 m = (cyskalyr::Transform{{1, 2, 3}, cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{0, 1, 0}, 0.3f), {1, 1, 1}}).toMat3x4();
    GpuMat3x4 g{};
    std::memcpy(&g, &m, sizeof(m));
    CYK_CHECK(g.row0.w == 1.0f && g.row1.w == 2.0f && g.row2.w == 3.0f);
    CYK_CHECK(g.row0.x == m.at(0, 0) && g.row2.z == m.at(2, 2));
    // Tier flags fit in the 2-bit mask.
    CYK_CHECK((kDriverTierGpuVat & ~kDriverTierMask) == 0);
    CYK_CHECK((kDriverFlagLoopA & kDriverTierMask) == 0);
}

void testSoaLayout() {
    CYK_SECTION("SoA pose layout");
    CYK_CHECK(sizeof(SoaTransform4) == 160);
    CYK_CHECK(sizeof(SoaTransform8) == 320);
    CYK_CHECK(alignof(SoaTransform8) == 32);
    const Skeleton skel = cyktest::makeHumanoid();
    LocalPose pose;
    CYK_CHECK(pose.create(skel) == Status::Ok);
    CYK_CHECK(pose.stride() % kSoaPadding == 0);
    CYK_CHECK(pose.stride() >= skel.boneCount());
    CYK_CHECK(reinterpret_cast<cysokl::uptr>(pose.data()) % 64 == 0);
    // Padded lanes are identity.
    bool paddedIdentity = true;
    for (cysokl::u32 i = skel.boneCount(); i < pose.stride(); ++i) {
        const cyskalyr::Transform t = pose.get(i);
        paddedIdentity &= t.rotation.w == 1.0f && t.rotation.x == 0.0f && t.scale.y == 1.0f && t.translation.z == 0.0f;
    }
    CYK_CHECK(paddedIdentity);
    pose.setBind(skel);
    const cyskalyr::Transform t = pose.get(cyktest::kLCalf);
    CYK_CHECK_NEAR(t.translation.z, -45.0f, 1e-4f);  // cm, +Z up
    CYK_CHECK(pose.stream(SoaStream::Tz)[cyktest::kLCalf] == t.translation.z);
}

void testSkeletonTopology() {
    CYK_SECTION("skeleton topological sort + LOD masks");
    std::vector<BoneDesc> descs = cyktest::humanoidDescs();
    // Shuffle: reverse order, remapping parent indices.
    const cysokl::usize n = descs.size();
    std::vector<BoneDesc> shuffled(n);
    for (cysokl::usize i = 0; i < n; ++i) {
        BoneDesc d = descs[i];
        d.parent = d.parent < 0 ? -1 : static_cast<cysokl::i32>(n - 1 - static_cast<cysokl::usize>(d.parent));
        shuffled[n - 1 - i] = d;
    }
    Skeleton s;
    std::vector<cysokl::u16> remap;
    CYK_CHECK(Skeleton::build(shuffled, s, &remap) == Status::Ok);
    CYK_CHECK(s.boneCount() == n);
    bool sorted = true;
    for (cysokl::u32 i = 0; i < s.boneCount(); ++i) {
        sorted &= s.parent(i) < static_cast<cysokl::i16>(i);
    }
    CYK_CHECK(sorted);
    CYK_CHECK(s.findBone("l_calf") >= 0);
    CYK_CHECK(s.boneName(remap[n - 1]) == "root");
    const cysokl::i32 calf = s.findBone("l_calf");
    const cysokl::i32 thigh = s.findBone("l_thigh");
    CYK_CHECK(s.parent(static_cast<cysokl::u32>(calf)) == thigh);
    CYK_CHECK(s.isAncestorOrSelf(static_cast<cysokl::u32>(thigh), static_cast<cysokl::u32>(s.findBone("l_toe"))));
    // Bind model / inverse bind consistency.
    const cyskalyr::Mat3x4 id = (s.bindModel(5) * s.inverseBindModel(5));
    CYK_CHECK_NEAR(id.at(0, 0), 1.0f, 1e-5f);
    CYK_CHECK_NEAR(id.at(1, 3), 0.0f, 1e-5f);
    // LOD: children never outlive parents; lod counts monotonic.
    const Skeleton h = cyktest::makeHumanoid();
    CYK_CHECK(h.lodBoneCount(0) == h.boneCount());
    CYK_CHECK(h.lodBoneCount(2) < h.lodBoneCount(1));
    CYK_CHECK(h.boneMaxLod(cyktest::kLFinger) <= h.boneMaxLod(cyktest::kLHand));
    CYK_CHECK(h.boneMaxLod(cyktest::kLUpperArm) <= h.boneMaxLod(cyktest::kLClavicle));
    // Height of the reference humanoid ~180 cm (+Z up).
    CYK_CHECK_NEAR(h.bindModel(cyktest::kHeadEnd).translation().z, 180.0f, 2.0f);
    // Cycles are rejected.
    std::vector<BoneDesc> cyc(2);
    cyc[0].name = "a";
    cyc[0].parent = 1;
    cyc[1].name = "b";
    cyc[1].parent = 0;
    Skeleton bad;
    CYK_CHECK(Skeleton::build(cyc, bad) == Status::InvalidArgument);
}

void testHashesAndStatus() {
    CYK_SECTION("hashes / status / version");
    static_assert(fnv1a64("") == kFnvOffset64);
    static_assert(fnv1a64("a") == 0xaf63dc4c8601ec8cull);
    constexpr ClipId walk("walk");
    static_assert(walk.valid());
    CYK_CHECK(ClipId("walk") == walk);
    CYK_CHECK(ClipId("run") != walk);
    CYK_CHECK(std::string(toString(Status::CorruptData)) == "CorruptData");
    CYK_CHECK(std::string(versionString()) == CYKINE_VERSION_STRING);
}

void testFrameAllocator() {
    CYK_SECTION("frame allocator");
    FrameAllocator fa;
    CYK_CHECK(fa.create(1024) == Status::Ok);
    void* a = fa.allocate(10, 64);
    CYK_CHECK(a != nullptr && reinterpret_cast<cysokl::uptr>(a) % 64 == 0);
    const auto marker = fa.mark();
    {
        FrameScope scope(fa);
        CYK_CHECK(fa.allocate(500) != nullptr);
    }
    CYK_CHECK(fa.mark() == marker);
    CYK_CHECK(fa.allocate(4096) == nullptr);  // exhaustion never touches the heap
    fa.reset();
    CYK_CHECK(fa.used() == 0 && fa.highWater() >= 500);
}

void testDispatch() {
    CYK_SECTION("SIMD dispatch");
    SimdLevel l{};
    CYK_CHECK(parseSimdLevel("AVX2", l) && l == SimdLevel::Avx2);
    CYK_CHECK(parseSimdLevel("auto", l) && l == SimdLevel::Automatic);
    CYK_CHECK(!parseSimdLevel("mmx", l));
    CYK_CHECK(isSimdLevelSupported(SimdLevel::Scalar));
    CYK_CHECK(isSimdLevelSupported(activeSimdLevel()));
    CYK_CHECK(activeSimdLevel() != SimdLevel::Automatic);
    std::printf("  active=%s best=%s compiled:", simdLevelName(activeSimdLevel()), simdLevelName(bestSimdLevel()));
    for (cysokl::u32 i = 1; i < kSimdLevelCount; ++i) {
        const auto lv = static_cast<SimdLevel>(i);
        if (isSimdLevelCompiled(lv)) {
            std::printf(" %s%s", simdLevelName(lv), isSimdLevelSupported(lv) ? "" : "(cpu-unsupported)");
        }
    }
    std::printf("\n");
    CYK_CHECK(setSimdLevel(SimdLevel::Scalar) == Status::Ok && activeSimdLevel() == SimdLevel::Scalar);
    CYK_CHECK(setSimdLevel(SimdLevel::Automatic) == Status::Ok && activeSimdLevel() == bestSimdLevel());
}

void testJobSystem() {
    CYK_SECTION("job system");
    ThreadPoolJobSystem pool(3);
    std::vector<cysokl::u32> data(10000, 0);
    struct Ctx {
        std::vector<cysokl::u32>* data;
    } ctx{&data};
    for (int pass = 0; pass < 50; ++pass) {
        pool.parallelFor(static_cast<cysokl::u32>(data.size()), 64, [](void* c, cysokl::u32 b, cysokl::u32 e) {
            auto* d = static_cast<Ctx*>(c)->data;
            for (cysokl::u32 i = b; i < e; ++i) {
                (*d)[i] += i;
            }
        }, &ctx);
    }
    bool ok = true;
    for (cysokl::u32 i = 0; i < data.size(); ++i) {
        ok &= data[i] == i * 50u;
    }
    CYK_CHECK(ok);
    CYK_CHECK(pool.workerCount() == 4);
}

void testMath() {
    CYK_SECTION("math");
    const cyskalyr::Quat q = cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{0, 1, 0}, kHalfPi);
    const cyskalyr::Vec3 v = rotate(q, {0, 0, 1});
    CYK_CHECK_NEAR(v.x, 1.0f, 1e-6f);
    CYK_CHECK_NEAR(v.z, 0.0f, 1e-6f);
    const cyskalyr::Transform a{{1, 2, 3}, cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{1, 0, 0}, 0.4f), {1, 1, 1}};
    const cyskalyr::Transform b{{0.5f, -1, 0.25f}, cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{0, 0, 1}, -0.7f), {1, 1, 1}};
    const cyskalyr::Mat3x4 m = (a.toMat3x4() * b.toMat3x4());
    const cyskalyr::Transform c = (a * b);
    const cyskalyr::Vec3 p{0.3f, -0.2f, 0.9f};
    CYK_CHECK_NEAR(distance(transformPoint(m, p), transformPoint(c, p)), 0.0f, 1e-5f);
    const cyskalyr::Transform inv = cyskalyr::inverse(c);
    CYK_CHECK_NEAR(distance(transformPoint(inv, transformPoint(c, p)), p), 0.0f, 1e-5f);
    const cyskalyr::DualQuat dq = cyskalyr::DualQuat::fromRotationTranslation(c.rotation, c.translation);
    cyskalyr::Quat r;
    cyskalyr::Vec3 t;
    fromDualQuat(dq, r, t);
    CYK_CHECK_NEAR(distance(t, c.translation), 0.0f, 1e-5f);
    CYK_CHECK_NEAR(cyskalyr::rotationAngle(r * cyskalyr::conjugate(c.rotation)), 0.0f, 1e-3f);
    const cyskalyr::Vec3 sa = cyskalyr::rotationVector(q);
    CYK_CHECK_NEAR(cyskalyr::rotationAngle(cyskalyr::fromRotationVector(sa) * cyskalyr::conjugate(q)), 0.0f, 1e-3f);
    CYK_CHECK_NEAR(cyskalyr::decompose(c.toMat3x4()).transform.translation.y, c.translation.y, 1e-5f);
}

}  // namespace

int main(int argc, char** argv) {
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::strcmp(argv[i], "--layout-json") == 0) {
            return writeLayoutJson(argv[i + 1]) ? 0 : 1;
        }
    }
    testSharedLayouts();
    testSoaLayout();
    testSkeletonTopology();
    testHashesAndStatus();
    testFrameAllocator();
    testDispatch();
    testJobSystem();
    testMath();
    return cyktest::finish("cykine_contracts");
}
