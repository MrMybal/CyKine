// CyKine — Invariance across the change of frame and unit of the port (glTF frame and metres ->
// Cyngine frame and centimetres): the same animation, converted, gives the same results.
//
// The reference values (tests/data/FrameInvarianceGolden.h) were produced by this same file,
// built with CYKINE_INVARIANCE_GENERATE=1 against the code just before the change (the test rig
// then produced its clips in glTF's frame, in metres). Here they are converted with
// cyskalyr::kGltfFrame and compared with what the current code computes from the same authored
// inputs. Covered:
//   1. poses: raw key interpolation and compressed sampling, then FK (every bone, 12 times, walk and run);
//   2. motion matching: the entry chosen at every frame of a 10 s scripted run (decision 6: same choice);
//   3. BAT / VAT bakes: adaptive rate, frame counts and bytes (decision 9: interpolationTolerance in cm).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <algorithm>
#include <cstdio>
#include <vector>

#include <cyskalyr/conventions/CoordinateSystems.h>
#include <cyskalyr/core/Math.h>
#include <cysokl/types/Primitives.h>

#if !CYKINE_INVARIANCE_GENERATE
#include "TestCommon.h"
#endif
#include "TestRig.h"
#include "cykine/CyKine.h"
#include "cykine/cook/BatVatBaker.h"
#include "cykine/cook/ClipCompressor.h"
#include "cykine/cook/MotionDbBuilder.h"
#include "cykine/tiers/BatAtlas.h"
#include "cykine/tiers/VatAtlas.h"

using namespace cykine;
using namespace cyktest;

namespace {

constexpr float kDt = 1.0f / 60.0f;
constexpr cysokl::u32 kPoseTimes = 12;
constexpr cysokl::u32 kMotionFrames = 600;

float poseTime(cysokl::u32 k) { return 0.05f + 0.13f * static_cast<float>(k); }

// --- Inputs written in the authored frame (glTF: x = left, y = up, z = forward; metres) ----------
#if CYKINE_INVARIANCE_GENERATE
// Before the change the authored frame was the library's frame: no conversion.
cyskalyr::Vec3 engineOffset(float x, float y, float z) { return {x, y, z}; }
cyskalyr::Vec3 engineDirection(float x, float y, float z) { return {x, y, z}; }
/// Ground-plane vector of the character space: (x, z) in metres per second.
cyskalyr::Vec2 engineGround(float x, float z, float) { return {x, z}; }
#else
cyskalyr::Vec3 engineOffset(float x, float y, float z) { return authoredPoint(x, y, z); }
cyskalyr::Vec3 engineDirection(float x, float y, float z) { return authoredDirection(x, y, z); }
/// The authored ground vector (x, z) is (z, -x) on the Cyngine ground plane (x forward, y right),
/// times `scale` (100 for a speed in m/s -> cm/s, 1 for a unit direction).
cyskalyr::Vec2 engineGround(float x, float z, float scale) { return {z * scale, -x * scale}; }
#endif

struct Scenario {
    Skeleton skel = makeHumanoid();
    RawAnimClip walkRaw, runRaw;
    AnimClip walk, run;
    std::vector<float> poses;           // per clip, time, mode (raw, compressed), bone: px py pz qx qy qz qw
    std::vector<cysokl::u32> entries;   // motion matching: entry at every frame
    std::vector<cysokl::u32> bake;      // BAT / VAT: bytes, frames, rates
};

void buildPoses(Scenario& s) {
    LocomotionParams wp;
    LocomotionParams rp;
    rp.name = "run";
    rp.duration = 0.7f;
    rp.velocity = {0, 0, 4.0f};
    rp.stride = 0.8f;
    rp.bounce = 0.06f;
    s.walkRaw = makeLocomotionClip(s.skel, wp);
    s.runRaw = makeLocomotionClip(s.skel, rp);
    (void)compressClip(s.skel, s.walkRaw, CompressionSettings{}, s.walk);
    (void)compressClip(s.skel, s.runRaw, CompressionSettings{}, s.run);
    LocalPose pose;
    ModelPose model;
    ClipSampler sampler;
    (void)pose.create(s.skel);
    (void)model.create(s.skel);
    (void)sampler.create(s.skel);
    const RawAnimClip* raws[2] = {&s.walkRaw, &s.runRaw};
    const AnimClip* clips[2] = {&s.walk, &s.run};
    for (int c = 0; c < 2; ++c) {
        for (cysokl::u32 k = 0; k < kPoseTimes; ++k) {
            const float t = poseTime(k);
            for (int mode = 0; mode < 2; ++mode) {
                if (mode == 0) {
                    for (cysokl::u32 b = 0; b < s.skel.boneCount(); ++b) {
                        pose.set(b, sampleRawInterpolated(s.skel, *raws[c], b, t));
                    }
                } else {
                    sampler.sample(*clips[c], t, pose, false);
                }
                localToModel(s.skel, pose, model);
                for (cysokl::u32 b = 0; b < s.skel.boneCount(); ++b) {
                    const cyskalyr::Vec3 p = model.position(b);
                    const cyskalyr::Quat q = cyskalyr::decompose(model[b]).transform.rotation;
                    s.poses.insert(s.poses.end(), {p.x, p.y, p.z, q.x, q.y, q.z, q.w});
                }
            }
        }
    }
}

void runMotionMatching(Scenario& s) {
    std::vector<AnimClip> clips(5);
    LocomotionParams idle;
    idle.name = "idle";
    idle.velocity = {0, 0, 0};
    idle.stride = 0.05f;
    idle.bounce = 0.005f;
    LocomotionParams walk;
    LocomotionParams left = walk;
    left.name = "strafe_left";
    left.velocity = {1.4f, 0, 0};  // authored +X: the character's left
    left.stride = 0.3f;
    LocomotionParams right = left;
    right.name = "strafe_right";
    right.velocity = {-1.4f, 0, 0};
    LocomotionParams run;
    run.name = "run";
    run.duration = 0.7f;
    run.velocity = {0, 0, 4.0f};
    run.stride = 0.8f;
    const LocomotionParams* params[5] = {&idle, &walk, &left, &right, &run};
    std::vector<const AnimClip*> ptrs;
    for (int i = 0; i < 5; ++i) {
        (void)compressClip(s.skel, makeLocomotionClip(s.skel, *params[i]), CompressionSettings{}, clips[static_cast<cysokl::usize>(i)]);
        ptrs.push_back(&clips[static_cast<cysokl::usize>(i)]);
    }
    MotionDbSettings settings;
    settings.leftFoot = kLFoot;
    settings.rightFoot = kRFoot;
    settings.hip = kPelvis;
    MotionDatabase db;
    (void)buildMotionDatabase(s.skel, ptrs, settings, db);
    MotionMatchSettings mms;
    MotionMatchingController ctl;
    (void)ctl.create(s.skel, db, ptrs, mms, 0);
    LocalPose pose;
    (void)pose.create(s.skel);
    for (cysokl::u32 f = 0; f < kMotionFrames; ++f) {
        const float t = static_cast<float>(f) * kDt;
        // Scripted request in the authored ground plane (x = left, z = forward), m/s.
        float vx = 0.0f, vz = 0.0f, fx = 0.0f, fz = 1.0f;
        if (t >= 1.0f && t < 3.0f) vz = 1.4f;
        if (t >= 3.0f && t < 5.0f) vz = 4.0f;
        if (t >= 5.0f && t < 6.5f) vx = 1.4f;
        if (t >= 6.5f && t < 8.0f) vx = -1.4f;
        if (t >= 4.0f && t < 5.0f) {
            fx = 0.6f;  // turn the requested facing toward the left
            fz = 0.8f;
        }
        ctl.update(kDt, engineGround(vx, vz, 100.0f), engineGround(fx, fz, 1.0f));
        ctl.evaluate(pose);
        s.entries.push_back(ctl.currentEntry());
    }
}

void bakeAtlases(Scenario& s) {
    // A small mesh: one vertex 3 cm beside each bone, fully weighted to it.
    SkinnedMesh mesh;
    for (cysokl::u32 b = 1; b < s.skel.boneCount(); ++b) {
        mesh.positions.push_back(s.skel.bindModel(b).translation() + engineOffset(0.03f, 0.0f, 0.0f));
        mesh.normals.push_back(engineDirection(0.0f, 1.0f, 0.0f));
        mesh.joints.push_back({static_cast<cysokl::u16>(b), 0, 0, 0});
        mesh.weights.push_back({1.0f, 0.0f, 0.0f, 0.0f});
    }
    const AnimClip* clips[2] = {&s.walk, &s.run};
    BatAtlas bat;
    BakeReport br;
    (void)bakeBatAtlas(s.skel, clips, BatVatBakeSettings{}, bat, &br, &mesh);
    VatAtlas vat;
    BakeReport vr;
    (void)bakeVatAtlas(mesh, bat, vat, &vr);
    s.bake = {static_cast<cysokl::u32>(br.gpuBytes), br.totalFrames, static_cast<cysokl::u32>(br.maxSampleRate + 0.5f),
              static_cast<cysokl::u32>(vr.gpuBytes), vr.totalFrames};
    for (cysokl::u32 c = 0; c < bat.clipCount(); ++c) {
        s.bake.push_back(bat.clip(c).frameCount);
    }
}

}  // namespace

#if CYKINE_INVARIANCE_GENERATE

int main() {
    Scenario s;
    buildPoses(s);
    runMotionMatching(s);
    bakeAtlases(s);
    std::printf("// Generated by tests/FrameInvarianceRegression.cpp (CYKINE_INVARIANCE_GENERATE=1) from the code\n");
    std::printf("// before the change of frame and unit: glTF frame, metres. Do not edit.\n#pragma once\n\n");
    std::printf("namespace golden {\n\ninline constexpr float kPoses[] = {\n");
    for (cysokl::usize i = 0; i < s.poses.size(); ++i) {
        // Hexadecimal float literals: the exact bits, whatever the decimal rounding.
        std::printf("%af%s", static_cast<double>(s.poses[i]), (i + 1) % 7 == 0 ? ",\n" : ", ");
    }
    std::printf("};\n\ninline constexpr unsigned kEntries[] = {\n");
    for (cysokl::usize i = 0; i < s.entries.size(); ++i) {
        std::printf("%u%s", s.entries[i], (i + 1) % 20 == 0 ? ",\n" : ", ");
    }
    std::printf("};\n\ninline constexpr unsigned kBake[] = {");
    for (const cysokl::u32 v : s.bake) {
        std::printf("%u, ", v);
    }
    std::printf("};\n\n}  // namespace golden\n");
    return 0;
}

#else

#include "data/FrameInvarianceGolden.h"

int main() {
    Scenario s;
    buildPoses(s);
    runMotionMatching(s);
    bakeAtlases(s);

    CYK_SECTION("poses: raw interpolation and compressed sampling + FK, glTF/m reference converted to Cyngine/cm");
    CYK_CHECK(s.poses.size() == sizeof(golden::kPoses) / sizeof(float));
    const cysokl::u32 bones = s.skel.boneCount();
    float worstPos[2] = {0, 0}, worstRot[2] = {0, 0};
    for (cysokl::usize i = 0; i + 7 <= s.poses.size() && i + 7 <= sizeof(golden::kPoses) / sizeof(float); i += 7) {
        const cysokl::usize sample = i / 7 / bones;  // (clip, time, mode)
        const int mode = static_cast<int>(sample % 2);
        const cyskalyr::Vec3 p{s.poses[i], s.poses[i + 1], s.poses[i + 2]};
        const cyskalyr::Quat q{s.poses[i + 3], s.poses[i + 4], s.poses[i + 5], s.poses[i + 6]};
        const cyskalyr::Vec3 gp = fromAuthoredPoint({golden::kPoses[i], golden::kPoses[i + 1], golden::kPoses[i + 2]});
        const cyskalyr::Quat gq = fromAuthoredRotation({golden::kPoses[i + 3], golden::kPoses[i + 4], golden::kPoses[i + 5], golden::kPoses[i + 6]});
        worstPos[mode] = std::max(worstPos[mode], distance(p, gp));
        worstRot[mode] = std::max(worstRot[mode], cyskalyr::rotationAngle(q * cyskalyr::conjugate(gq)));
    }
    std::printf("  raw keys + FK: max position difference %.3g cm, rotation %.3g rad\n", worstPos[0], worstRot[0]);
    std::printf("  compressed + FK: max position difference %.3g cm, rotation %.3g rad\n", worstPos[1], worstRot[1]);
    // Raw keys: only rounding differs (the reference was rounded in metres, then multiplied by 100;
    // here the keys are converted first). Positions reach 180 cm through chains of 8 bones: a few
    // float epsilons (1.2e-7) of 180 cm per bone, 1e-3 cm (10 micrometres) leaves a wide margin.
    CYK_CHECK(worstPos[0] < 1.0e-3f);
    CYK_CHECK(worstRot[0] < 1.0e-5f);
    // Compressed: both compressions meet the same tolerance (0.5 mm at the virtual vertices, 10 cm
    // away) but may pick other bit widths: two errors of 0.05 cm each, hence 0.1 cm, and their
    // rotation error over the 10 cm lever, 0.1 / 10 = 1e-2 rad.
    CYK_CHECK(worstPos[1] < 0.1f);
    CYK_CHECK(worstRot[1] < 1.0e-2f);

    CYK_SECTION("motion matching: the same entry at every frame (requests converted to cm/s, x forward)");
    CYK_CHECK(s.entries.size() == sizeof(golden::kEntries) / sizeof(unsigned));
    cysokl::u32 differing = 0;
    for (cysokl::usize f = 0; f < s.entries.size() && f < sizeof(golden::kEntries) / sizeof(unsigned); ++f) {
        differing += s.entries[f] != golden::kEntries[f] ? 1u : 0u;
    }
    std::printf("  %zu frames, %u with another entry\n", s.entries.size(), differing);
    CYK_CHECK(differing == 0);

    CYK_SECTION("BAT / VAT: same adaptive rate, frames and bytes (interpolationTolerance in cm)");
    CYK_CHECK(s.bake.size() == sizeof(golden::kBake) / sizeof(unsigned));
    bool same = s.bake.size() == sizeof(golden::kBake) / sizeof(unsigned);
    for (cysokl::usize i = 0; same && i < s.bake.size(); ++i) {
        same &= s.bake[i] == golden::kBake[i];
    }
    std::printf("  BAT %u bytes, %u frames, up to %u Hz; VAT %u bytes, %u frames\n", s.bake[0], s.bake[1], s.bake[2],
                s.bake[3], s.bake[4]);
    CYK_CHECK(same);
    return cyktest::finish("cykine_frame_invariance");
}

#endif
