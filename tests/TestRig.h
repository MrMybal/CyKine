// CyKine — Synthetic humanoid rig and procedural locomotion clips shared by tests,
// examples and measurements (no external assets).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cyskalyr/core/Math.h>
#include <cysokl/types/Primitives.h>
#include <string>
#include <vector>

#include <cyskalyr/conventions/CoordinateSystems.h>

#include "cykine/clip/AnimClip.h"
#include "cykine/skeleton/Skeleton.h"

namespace cyktest {

using namespace cykine;

/// Bone indices of the synthetic humanoid (already topologically sorted).
enum HumanBone : cysokl::u32 {
    kRoot = 0,
    kPelvis,
    kSpine,
    kSpine1,
    kChest,
    kNeck,
    kHead,
    kHeadEnd,
    kLClavicle,
    kLUpperArm,
    kLForeArm,
    kLHand,
    kLFinger,
    kRClavicle,
    kRUpperArm,
    kRForeArm,
    kRHand,
    kRFinger,
    kLThigh,
    kLCalf,
    kLFoot,
    kLToe,
    kRThigh,
    kRCalf,
    kRFoot,
    kRToe,
    kHumanBoneCount
};

/// The rig and its clips are authored like an imported asset: in glTF's frame (+Y up, +Z forward,
/// right-handed, metres), then converted once by cyskalyr::kGltfFrame into the Cyngine frame
/// (+X forward, +Y right, +Z up, left-handed, cm). Every value the tests read is in the Cyngine frame.
inline cyskalyr::Vec3 fromAuthoredPoint(const cyskalyr::Vec3& p) { return cyskalyr::pointFromFrame(cyskalyr::kGltfFrame, p); }
inline cyskalyr::Quat fromAuthoredRotation(const cyskalyr::Quat& q) { return cyskalyr::rotationFromFrame(cyskalyr::kGltfFrame, q); }
inline cyskalyr::Vec3 fromAuthoredScale(const cyskalyr::Vec3& s) { return cyskalyr::scaleFromFrame(cyskalyr::kGltfFrame, s); }
/// Shorthands for values written in the authored frame inside the tests: a point or an offset in
/// metres, a unit direction (a polar vector), and a rotation about an authored axis.
inline cyskalyr::Vec3 authoredPoint(float x, float y, float z) { return fromAuthoredPoint(cyskalyr::Vec3{x, y, z}); }
inline cyskalyr::Vec3 authoredDirection(float x, float y, float z) {
    return cyskalyr::directionFromFrame(cyskalyr::kGltfFrame, cyskalyr::Vec3{x, y, z});
}
inline cyskalyr::Quat authoredRotation(const cyskalyr::Vec3& axis, float angle) {
    return fromAuthoredRotation(cyskalyr::Quat::fromAxisAngle(axis, angle));
}

/// Humanoid of `height` metres (1.80 m reference proportions), +Z up / +X forward once converted.
inline std::vector<BoneDesc> humanoidDescs(float height = 1.80f) {
    const float s = height / 1.80f;
    auto bone = [&](const char* name, cysokl::i32 parent, cyskalyr::Vec3 t, cysokl::u8 lod = 7) {
        BoneDesc d;
        d.name = name;
        d.parent = parent;
        d.bindLocal.translation = fromAuthoredPoint(t * s);
        d.maxLod = lod;
        return d;
    };
    std::vector<BoneDesc> b;
    b.push_back(bone("root", -1, {0, 0, 0}));
    b.push_back(bone("pelvis", kRoot, {0, 1.00f, 0}));
    b.push_back(bone("spine", kPelvis, {0, 0.10f, 0}));
    b.push_back(bone("spine1", kSpine, {0, 0.15f, 0}, 2));
    b.push_back(bone("chest", kSpine1, {0, 0.15f, 0}));
    b.push_back(bone("neck", kChest, {0, 0.15f, 0}));
    b.push_back(bone("head", kNeck, {0, 0.10f, 0}));
    b.push_back(bone("head_end", kHead, {0, 0.15f, 0}, 1));
    b.push_back(bone("l_clavicle", kChest, {0.05f, 0.10f, 0}, 2));
    b.push_back(bone("l_upperarm", kLClavicle, {0.15f, 0, 0}));
    b.push_back(bone("l_forearm", kLUpperArm, {0.28f, 0, 0}));
    b.push_back(bone("l_hand", kLForeArm, {0.25f, 0, 0}));
    b.push_back(bone("l_finger", kLHand, {0.08f, 0, 0}, 1));
    b.push_back(bone("r_clavicle", kChest, {-0.05f, 0.10f, 0}, 2));
    b.push_back(bone("r_upperarm", kRClavicle, {-0.15f, 0, 0}));
    b.push_back(bone("r_forearm", kRUpperArm, {-0.28f, 0, 0}));
    b.push_back(bone("r_hand", kRForeArm, {-0.25f, 0, 0}));
    b.push_back(bone("r_finger", kRHand, {-0.08f, 0, 0}, 1));
    b.push_back(bone("l_thigh", kPelvis, {0.10f, -0.05f, 0}));
    b.push_back(bone("l_calf", kLThigh, {0, -0.45f, 0}));
    b.push_back(bone("l_foot", kLCalf, {0, -0.45f, 0}));
    b.push_back(bone("l_toe", kLFoot, {0, -0.04f, 0.12f}, 1));
    b.push_back(bone("r_thigh", kPelvis, {-0.10f, -0.05f, 0}));
    b.push_back(bone("r_calf", kRThigh, {0, -0.45f, 0}));
    b.push_back(bone("r_foot", kRCalf, {0, -0.45f, 0}));
    b.push_back(bone("r_toe", kRFoot, {0, -0.04f, 0.12f}, 1));
    return b;
}

inline Skeleton makeHumanoid(float height = 1.80f) {
    Skeleton s;
    (void)Skeleton::build(humanoidDescs(height), s);
    return s;
}

struct LocomotionParams {
    std::string name = "walk";
    float duration = 2.0f;       // one full cycle (two steps)
    float sampleRate = 30.0f;
    cyskalyr::Vec3 velocity{0, 0, 1.4f};   // root velocity (m/s), authored frame (glTF: +Z forward)
    float stride = 0.5f;         // thigh swing amplitude (rad)
    float bounce = 0.03f;        // pelvis vertical bob (m, authored)
    float armSwing = 0.3f;
    float turnRate = 0.0f;       // yaw rad/s (root)
    bool animateScale = false;
    bool withCurves = false;
    float jitter = 0.0f;         // deterministic pseudo-noise amplitude (rad)
};

/// Converts every key of a clip authored in glTF's frame (see fromAuthoredPoint).
inline RawAnimClip fromAuthoredClip(RawAnimClip c) {
    for (RawBoneTrack& t : c.tracks) {
        for (cyskalyr::Vec3& v : t.translations) {
            v = fromAuthoredPoint(v);
        }
        for (cyskalyr::Quat& q : t.rotations) {
            q = fromAuthoredRotation(q);
        }
        for (cyskalyr::Vec3& v : t.scales) {
            v = fromAuthoredScale(v);
        }
    }
    return c;
}

/// Procedural locomotion cycle with root motion on the `root` bone (authored, then converted).
inline RawAnimClip makeLocomotionClip(const Skeleton& skeleton, const LocomotionParams& p) {
    RawAnimClip c;
    c.name = p.name;
    c.sampleRate = p.sampleRate;
    c.frameCount = static_cast<cysokl::u32>(cyskalyr::roundToInt(p.duration * p.sampleRate)) + 1;
    c.loop = true;
    c.rootMotion = RootMotionMode::TranslationAndYaw;
    c.rootBone = kRoot;
    c.tracks.resize(skeleton.boneCount());
    const float w = kTwoPi / p.duration;
    auto rotX = [](float a) { return cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{1, 0, 0}, a); };
    auto rotY = [](float a) { return cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{0, 1, 0}, a); };
    auto rotZ = [](float a) { return cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{0, 0, 1}, a); };
    cysokl::u32 seed = 12345u;
    auto noise = [&]() {
        seed = seed * 1664525u + 1013904223u;
        return (static_cast<float>(seed >> 8) / 16777216.0f - 0.5f) * 2.0f * p.jitter;
    };
    for (cysokl::u32 f = 0; f < c.frameCount; ++f) {
        const float t = static_cast<float>(f) / p.sampleRate;
        const float ph = w * t;
        auto& tr = c.tracks;
        // Root motion: translation + yaw.
        const float yaw = p.turnRate * t;
        tr[kRoot].translations.push_back(p.velocity * t);
        tr[kRoot].rotations.push_back(rotY(yaw));
        // Pelvis bob and sway.
        tr[kPelvis].translations.push_back({0.0f, 1.0f + p.bounce * cyskalyr::sin(2.0f * ph), 0.0f});
        tr[kPelvis].rotations.push_back(rotY(0.08f * cyskalyr::sin(ph)) * rotZ(0.03f * cyskalyr::sin(ph)));
        tr[kSpine].rotations.push_back(rotY(-0.06f * cyskalyr::sin(ph)) * rotX(0.05f + noise()));
        tr[kChest].rotations.push_back(rotY(-0.05f * cyskalyr::sin(ph)));
        tr[kHead].rotations.push_back(rotX(0.04f * cyskalyr::sin(2.0f * ph) + noise()));
        // Legs (opposite phases).
        const float l = cyskalyr::sin(ph), r = cyskalyr::sin(ph + kPi);
        tr[kLThigh].rotations.push_back(rotX(-p.stride * l));
        tr[kRThigh].rotations.push_back(rotX(-p.stride * r));
        tr[kLCalf].rotations.push_back(rotX(0.6f * p.stride * (1.0f - cyskalyr::cos(ph)) + noise()));
        tr[kRCalf].rotations.push_back(rotX(0.6f * p.stride * (1.0f - cyskalyr::cos(ph + kPi)) + noise()));
        tr[kLFoot].rotations.push_back(rotX(0.25f * p.stride * l));
        tr[kRFoot].rotations.push_back(rotX(0.25f * p.stride * r));
        // Arms counter-swing.
        tr[kLUpperArm].rotations.push_back(rotZ(-1.2f) * rotX(p.armSwing * r));
        tr[kRUpperArm].rotations.push_back(rotZ(1.2f) * rotX(p.armSwing * l));
        tr[kLForeArm].rotations.push_back(rotY(0.3f + 0.15f * cyskalyr::sin(ph + 0.5f)));
        tr[kRForeArm].rotations.push_back(rotY(-0.3f - 0.15f * cyskalyr::sin(ph + 0.5f)));
        if (p.animateScale) {
            const float sq = 1.0f + 0.05f * cyskalyr::sin(2.0f * ph);
            tr[kChest].scales.push_back({1.0f / cyskalyr::sqrt(sq), sq, 1.0f / cyskalyr::sqrt(sq)});
        }
    }
    // Constant (non-bind) pose on the hands, bind elsewhere.
    c.tracks[kLHand].rotations = {rotX(0.2f)};
    c.tracks[kRHand].rotations = {rotX(0.2f)};
    if (p.withCurves) {
        RawCurveTrack jaw;
        jaw.name = "jawOpen";
        jaw.id = CurveId("jawOpen");
        RawCurveTrack blink;
        blink.name = "eyeBlinkLeft";
        blink.id = CurveId("eyeBlinkLeft");
        RawCurveTrack constant;
        constant.name = "browInnerUp";
        constant.id = CurveId("browInnerUp");
        constant.values = {0.25f};
        for (cysokl::u32 f = 0; f < c.frameCount; ++f) {
            const float t = static_cast<float>(f) / p.sampleRate;
            jaw.values.push_back(0.5f + 0.5f * cyskalyr::sin(w * t));
            blink.values.push_back(cyskalyr::abs(cyskalyr::sin(3.0f * w * t)));
        }
        c.curves = {jaw, blink, constant};
    }
    // Footstep notifies (CyPhonyr) and sync markers (SyncGroups).
    c.notifies.push_back({NotifyId("Footstep"), p.duration * 0.25f, 0.0f, 0u});
    c.notifies.push_back({NotifyId("Footstep"), p.duration * 0.75f, 0.0f, 1u});
    c.notifies.push_back({NotifyId("HitWindow"), p.duration * 0.4f, p.duration * 0.2f, 7u});
    c.syncMarkers.push_back({SyncMarkerId("LeftFootDown"), p.duration * 0.25f});
    c.syncMarkers.push_back({SyncMarkerId("RightFootDown"), p.duration * 0.75f});
    return fromAuthoredClip(std::move(c));
}

/// Raw key-frame interpolation (reference for compressed sampling tests).
inline cyskalyr::Transform sampleRawInterpolated(const Skeleton& skeleton, const RawAnimClip& raw, cysokl::u32 bone, float time) {
    float f = time * raw.sampleRate;
    cysokl::u32 k = static_cast<cysokl::u32>(f);
    if (k > raw.frameCount - 2) {
        k = raw.frameCount - 2;
    }
    const float a = cyskalyr::clamp(f - static_cast<float>(k), 0.0f, 1.0f);
    return cyskalyr::lerp(raw.sampleBone(skeleton, bone, k), raw.sampleBone(skeleton, bone, k + 1), a);
}

/// Simple deterministic RNG.
struct Rng {
    cysokl::u32 state = 0x9E3779B9u;
    float next01() {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return static_cast<float>(state >> 8) / 16777216.0f;
    }
    float range(float a, float b) { return a + (b - a) * next01(); }
    cyskalyr::Quat quat() {
        return cyskalyr::normalizeOr(cyskalyr::Quat{range(-1, 1), range(-1, 1), range(-1, 1), range(-1, 1)}, cyskalyr::Quat::identity(), kUnitEpsilon);
    }
};

}  // namespace cyktest
