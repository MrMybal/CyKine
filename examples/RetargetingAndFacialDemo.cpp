// CyKine example — Retargeting a 1.80 m walk onto a 3.20 m giant (A-pose,
// longer arms) + ARKit/FACS facial rig driven by clip curves and a procedural
// viseme override (e.g. from CyPhonyr lip sync).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include <cstdio>
#include <vector>

#include "TestRig.h"
#include "cykine/CyKine.h"
#include "cykine/cook/ClipCompressor.h"
#include "cykine/rigging/FacialRig.h"
#include "cykine/skeleton/Retargeting.h"

using namespace cykine;
using namespace cyktest;

int main() {
    const Skeleton human = makeHumanoid(1.80f);
    std::vector<BoneDesc> giantDescs = humanoidDescs(3.20f);
    for (const cysokl::u32 b : {kLForeArm, kLHand, kRForeArm, kRHand}) {
        giantDescs[b].bindLocal.translation = giantDescs[b].bindLocal.translation * 1.15f;
    }
    giantDescs[kLUpperArm].bindLocal.rotation = cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{0, 0, 1}, -0.6f);
    giantDescs[kRUpperArm].bindLocal.rotation = cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{0, 0, 1}, 0.6f);
    Skeleton giant;
    (void)Skeleton::build(giantDescs, giant);

    LocomotionParams p;
    p.withCurves = true;
    AnimClip walk;
    (void)compressClip(human, makeLocomotionClip(human, p), CompressionSettings{}, walk);

    RetargetSettings rs;
    rs.sourceHips = kPelvis;
    rs.targetHips = kPelvis;
    rs.ikLimbs = {{kLThigh, kLCalf, kLFoot}, {kRThigh, kRCalf, kRFoot}};
    Retargeter retargeter;
    (void)retargeter.create(human, giant, {}, rs);
    std::printf("Retargeter: %u bones mapped, translation scale %.3f\n", retargeter.mappedCount(),
                retargeter.translationScale());

    ClipSampler sampler;
    LocalPose src, dst;
    ModelPose sm, gm;
    (void)sampler.create(human);
    (void)src.create(human);
    (void)dst.create(giant);
    (void)sm.create(human);
    (void)gm.create(giant);
    for (float t = 0.0f; t < walk.duration(); t += 0.5f) {
        sampler.sample(walk, t, src, false);
        retargeter.retarget(src, dst);
        localToModel(human, src, sm);
        localToModel(giant, dst, gm);
        const cyskalyr::Vec3 hs = sm.position(kLFoot), hg = gm.position(kLFoot);
        std::printf("  t=%.1fs human foot (%.2f %.2f %.2f) -> giant foot (%.2f %.2f %.2f)\n", t, hs.x, hs.y, hs.z, hg.x,
                    hg.y, hg.z);
    }

    // Facial rig: 52 ARKit targets on a tiny face mesh.
    MorphTargetSet targets;
    for (cysokl::u32 i = 0; i < kArkitBlendshapeCount; ++i) {
        MorphTarget t;
        t.name = arkitBlendshapeName(i);
        t.vertices = {i % 16};
        t.positionDeltas = {{0.0f, 0.002f, 0.0f}};
        (void)targets.add(std::move(t), 16);
    }
    FacialRigDesc fd;
    fd.boneDrivers = {{17, kHead, {1, 0, 0}, 0.3f}};  // jawOpen -> head pitch (stand-in for a jaw bone)
    FacialRig face;
    (void)face.create(fd, targets);
    std::vector<cysokl::i32> binding;
    (void)face.bindClip(walk, binding);
    MorphWeights weights;
    (void)weights.create(targets.count());
    float curves[3] = {};
    for (float t = 0.0f; t < 1.0f; t += 0.25f) {
        sampler.sampleCurves(walk, t, curves, 3);
        face.setOverride(20, t > 0.5f ? 1.0f : 0.0f, 1.0f);  // mouthPucker viseme "OO"
        face.evaluate(curves, binding, weights);
        std::printf("  t=%.2fs jawOpen=%.2f eyeBlinkLeft=%.2f mouthPucker=%.2f browInnerUp=%.2f\n", t, weights[17],
                    weights[0], weights[20], weights[43]);
    }
    return 0;
}
