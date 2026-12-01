// CyKine example — Motion matching locomotion + foot locking on stairs.
// A synthetic locomotion database (idle / walk / strafes / run) is built, a
// motion matching controller follows a scripted desired velocity, and the
// resulting pose is adapted to a staircase through FootLock + Two-Bone IK.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include <algorithm>
#include <cyskalyr/core/Math.h>
#include <cstdio>
#include <vector>

#include "TestRig.h"
#include "cykine/CyKine.h"
#include "cykine/cook/ClipCompressor.h"
#include "cykine/cook/MotionDbBuilder.h"
#include "cykine/rigging/FootLock.h"

using namespace cykine;
using namespace cyktest;

namespace {

struct Stairs final : ITerrainRaycastProvider {
    /// 6 steps of 17 cm (30 cm deep) starting at z = 2 m, then a landing.
    static float heightAt(float z) {
        return z < 2.0f ? 0.0f : std::min(cyskalyr::floor((z - 2.0f) / 0.3f) + 1.0f, 6.0f) * 0.17f;
    }
    bool raycast(cyskalyr::Vec3 o, cyskalyr::Vec3 d, float maxDist, RaycastHit& hit) const override {
        if (d.y > -0.99f) {
            return false;
        }
        const float h = heightAt(o.z);
        if (o.y - h < 0.0f || o.y - h > maxDist) {
            return false;
        }
        hit = {{o.x, h, o.z}, {0, 1, 0}, o.y - h};
        return true;
    }
};

AnimClip compress(const Skeleton& s, const LocomotionParams& p) {
    AnimClip c;
    (void)compressClip(s, makeLocomotionClip(s, p), CompressionSettings{}, c);
    return c;
}

}  // namespace

int main() {
    const Skeleton skel = makeHumanoid();
    LocomotionParams idle, walk, left, right, run;
    idle.name = "idle";
    idle.velocity = {0, 0, 0};
    idle.stride = 0.05f;
    walk.duration = 1.0f;
    left = walk;
    left.name = "strafe_left";
    left.velocity = {1.4f, 0, 0};
    right = walk;
    right.name = "strafe_right";
    right.velocity = {-1.4f, 0, 0};
    run.name = "run";
    run.duration = 0.7f;
    run.velocity = {0, 0, 4.0f};
    run.stride = 0.8f;
    std::vector<AnimClip> clips = {compress(skel, idle), compress(skel, walk), compress(skel, left),
                                   compress(skel, right), compress(skel, run)};
    std::vector<const AnimClip*> ptrs;
    for (const AnimClip& c : clips) {
        ptrs.push_back(&c);
    }
    MotionDbSettings dbs;
    dbs.leftFoot = kLFoot;
    dbs.rightFoot = kRFoot;
    dbs.hip = kPelvis;
    MotionDatabase db;
    if (failed(buildMotionDatabase(skel, ptrs, dbs, db))) {
        return 1;
    }
    std::printf("Motion database: %u entries x %u features\n", db.entryCount(), db.dims());

    MotionMatchSettings mms;
    mms.useDatabaseWeights = false;
    mms.weights = MotionFeatureWeights{{0.5f, 0.5f, 0.5f, 2.0f, 1.5f}};
    MotionMatchingController mm;
    (void)mm.create(skel, db, ptrs, mms, 0);

    const FootDesc feet[] = {{kLThigh, kLCalf, kLFoot, 0.05f}, {kRThigh, kRCalf, kRFoot, 0.05f}};
    FootLock footLock;
    (void)footLock.create(skel, feet, kPelvis, FootLockSettings{});
    Stairs stairs;

    LocalPose pose;
    ModelPose model;
    (void)pose.create(skel);
    (void)model.create(skel);
    cyskalyr::Transform world{};
    cysokl::u32 lastClip = 0xFFFFFFFFu;
    const float dt = 1.0f / 60.0f;
    for (int frame = 0; frame < 600; ++frame) {
        const float t = static_cast<float>(frame) * dt;
        cyskalyr::Vec2 desired{0, 0};
        if (t > 1.0f && t < 4.0f) desired = {0, 1.4f};
        if (t >= 4.0f && t < 6.0f) desired = {0, 4.0f};
        if (t >= 6.0f && t < 8.0f) desired = {1.4f, 0};
        mm.update(dt, desired, {0, 1});
        mm.evaluate(pose);
        // Integrate root motion in world space.
        const cyskalyr::Transform delta = mm.rootMotionDelta();
        world.translation += rotate(world.rotation, delta.translation);
        world.rotation = cyskalyr::normalizeOr(world.rotation * delta.rotation, cyskalyr::Quat::identity(), kEpsilon);
        // Minimal character controller: the root follows the ground under it.
        world.translation.y = Stairs::heightAt(world.translation.z);
        localToModel(skel, pose, model);
        footLock.update(dt, world, &stairs, pose, model);
        if (mm.currentClip() != lastClip) {
            lastClip = mm.currentClip();
            std::printf("t=%.2fs  clip -> %-12s (cost %.3f, jumps %u)\n", t, clips[lastClip].name().c_str(),
                        mm.lastCost(), mm.jumpCount());
        }
        if (frame % 60 == 0) {
            const cyskalyr::Vec3 l = transformPoint(world, model.position(kLFoot));
            const cyskalyr::Vec3 r = transformPoint(world, model.position(kRFoot));
            std::printf("t=%.2fs  root z=%.2f  ankles y=(%.3f, %.3f) locked=(%d, %d) pelvis offset %.3f\n", t,
                        world.translation.z, l.y, r.y, footLock.foot(0).locked, footLock.foot(1).locked,
                        footLock.pelvisOffset());
        }
    }
    return 0;
}
