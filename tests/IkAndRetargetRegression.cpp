// CyKine — Jalon 2 regression: Two-Bone (pole, limits, soft), Aim (cone limit),
// FABRIK (joint cones), Full-Body IK, Foot Lock on stairs / 90° wall / 180°
// ceiling / slope, secondary motion, FACS + morph targets, retargeting
// human 1.80 m -> giant 3.20 m (A-pose, longer arms), zero allocation.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include <algorithm>
#include <cyskalyr/core/Math.h>
#include <cstdio>
#include <cstring>
#include <vector>

#include "TestCommon.h"
#include "TestRig.h"
#include "cykine/CyKine.h"
#include "cykine/cook/ClipCompressor.h"
#include "cykine/rigging/FacialRig.h"
#include "cykine/rigging/FootLock.h"
#include "cykine/rigging/IkSolvers.h"
#include "cykine/rigging/SecondaryMotion.h"
#include "cykine/skeleton/Retargeting.h"

using namespace cykine;
using namespace cyktest;

namespace {

constexpr float kDt = 1.0f / 60.0f;

void stancePose(const Skeleton& skel, LocalPose& pose) {
    pose.setBind(skel);
    for (cysokl::u32 side = 0; side < 2; ++side) {
        const cysokl::u32 thigh = side == 0 ? kLThigh : kRThigh;
        const cysokl::u32 calf = side == 0 ? kLCalf : kRCalf;
        const cysokl::u32 foot = side == 0 ? kLFoot : kRFoot;
        pose.setRotation(thigh, cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, -0.15f));
        pose.setRotation(calf, cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, 0.30f));
        pose.setRotation(foot, cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, -0.15f));
    }
    pose.setRotation(kLUpperArm, cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, -1.1f));
    pose.setRotation(kRUpperArm, cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, 1.1f));
    pose.setRotation(kLForeArm, cyktest::authoredRotation(cyskalyr::Vec3{0, 1, 0}, 0.4f));
    pose.setRotation(kRForeArm, cyktest::authoredRotation(cyskalyr::Vec3{0, 1, 0}, -0.4f));
}

float interiorAngle(const ModelPose& m, cysokl::u32 a, cysokl::u32 b, cysokl::u32 c) {
    const cyskalyr::Vec3 u = cyskalyr::normalizeOr(m.position(a) - m.position(b), kNormalizeFallback, kLengthEpsilon);
    const cyskalyr::Vec3 v = cyskalyr::normalizeOr(m.position(c) - m.position(b), kNormalizeFallback, kLengthEpsilon);
    return cyskalyr::acos(cyskalyr::clamp(dot(u, v), -1.0f, 1.0f));
}

void testTwoBone(const Skeleton& skel) {
    CYK_SECTION("two-bone IK: convergence, pole, hinge limits, soft IK, end alignment");
    LocalPose pose;
    ModelPose model;
    CYK_CHECK(pose.create(skel) == Status::Ok && model.create(skel) == Status::Ok);
    Rng rng;
    float worst = 0.0f;
    for (int i = 0; i < 200; ++i) {
        stancePose(skel, pose);
        localToModel(skel, pose, model);
        const cyskalyr::Vec3 hip = model.position(kLThigh);
        const cyskalyr::Vec3 dir = cyskalyr::normalizeOr(cyskalyr::Vec3{rng.range(-1, 1), rng.range(-1.0f, 0.2f), rng.range(-1, 1)}, kNormalizeFallback, kUnitEpsilon);
        TwoBoneIkSettings s;
        s.target = hip + cyktest::fromAuthoredPoint(dir * rng.range(0.25f, 0.85f));
        const IkResult r = solveTwoBoneIk(skel, pose, model, kLThigh, kLCalf, kLFoot, s);
        worst = std::max(worst, r.distanceError);
        CYK_CHECK(r.reachable);
    }
    std::printf("  200 reachable targets: max end error = %.3g cm\n", worst);
    CYK_CHECK(worst < 1.0e-2f);  // cm
    // Pole: knee plane faces the pole.
    stancePose(skel, pose);
    localToModel(skel, pose, model);
    const cyskalyr::Vec3 hip = model.position(kLThigh);
    TwoBoneIkSettings s;
    s.target = hip + cyktest::authoredPoint(0.1f, -0.6f, 0.1f);
    s.usePole = true;
    s.pole = hip + cyktest::authoredPoint(0.6f, -0.3f, 0.4f);
    const IkResult rp = solveTwoBoneIk(skel, pose, model, kLThigh, kLCalf, kLFoot, s);
    const cyskalyr::Vec3 n = cyskalyr::normalizeOr(s.target - hip, kNormalizeFallback, kLengthEpsilon);
    const cyskalyr::Vec3 kneeDir = cyskalyr::normalizeOr(projectOnPlane(model.position(kLCalf) - hip, n), kNormalizeFallback, kLengthEpsilon);
    const cyskalyr::Vec3 poleDir = cyskalyr::normalizeOr(projectOnPlane(s.pole - hip, n), kNormalizeFallback, kLengthEpsilon);
    CYK_CHECK(rp.distanceError < 1.0e-2f);
    CYK_CHECK(cyskalyr::acos(cyskalyr::clamp(dot(kneeDir, poleDir), -1.0f, 1.0f)) < 2.0e-3f);
    // Hinge limits: target at the hip (fold) -> interior angle >= min.
    stancePose(skel, pose);
    localToModel(skel, pose, model);
    s = TwoBoneIkSettings{};
    s.target = hip + cyktest::authoredPoint(0.0f, -0.01f, 0.0f);
    s.minMidAngle = 0.5f;
    (void)solveTwoBoneIk(skel, pose, model, kLThigh, kLCalf, kLFoot, s);
    CYK_CHECK(interiorAngle(model, kLThigh, kLCalf, kLFoot) >= 0.5f - 1.0e-3f);
    // Unreachable target: fully extended up to the max angle, pointing at the target.
    stancePose(skel, pose);
    localToModel(skel, pose, model);
    s = TwoBoneIkSettings{};
    s.target = hip + cyktest::authoredPoint(0.0f, -2.0f, 0.5f);
    s.maxMidAngle = kPi - 0.05f;
    const IkResult ru = solveTwoBoneIk(skel, pose, model, kLThigh, kLCalf, kLFoot, s);
    CYK_CHECK(!ru.reachable);
    CYK_CHECK(interiorAngle(model, kLThigh, kLCalf, kLFoot) <= kPi - 0.05f + 1.0e-3f);
    CYK_CHECK(cyskalyr::acos(cyskalyr::clamp(dot(cyskalyr::normalizeOr(model.position(kLFoot) - hip, kNormalizeFallback, kLengthEpsilon), cyskalyr::normalizeOr(s.target - hip, kNormalizeFallback, kLengthEpsilon)), -1.0f, 1.0f)) < 1e-3f);
    // Soft IK keeps a bend near full extension.
    stancePose(skel, pose);
    localToModel(skel, pose, model);
    s = TwoBoneIkSettings{};
    s.target = hip + cyktest::authoredPoint(0.0f, -0.899f, 0.0f);
    s.softness = 5.0f;  // cm
    (void)solveTwoBoneIk(skel, pose, model, kLThigh, kLCalf, kLFoot, s);
    CYK_CHECK(interiorAngle(model, kLThigh, kLCalf, kLFoot) < kPi - 0.1f);
    // End alignment.
    stancePose(skel, pose);
    localToModel(skel, pose, model);
    s = TwoBoneIkSettings{};
    s.target = hip + cyktest::authoredPoint(0.05f, -0.7f, 0.2f);
    s.alignEnd = true;
    s.endRotation = cyktest::authoredRotation(cyskalyr::Vec3{0, 1, 0}, 0.7f);
    (void)solveTwoBoneIk(skel, pose, model, kLThigh, kLCalf, kLFoot, s);
    CYK_CHECK(cyskalyr::rotationAngle((modelRotation(model, kLFoot)) * cyskalyr::conjugate(s.endRotation)) < 1e-3f);
}

void testAim(const Skeleton& skel) {
    CYK_SECTION("aim / look-at IK: distributed chain + cone limit");
    LocalPose pose;
    ModelPose model;
    CYK_CHECK(pose.create(skel) == Status::Ok && model.create(skel) == Status::Ok);
    const cysokl::u32 chain[] = {kSpine, kChest, kNeck, kHead};
    const float dist[] = {0.1f, 0.2f, 0.3f, 0.4f};
    stancePose(skel, pose);
    localToModel(skel, pose, model);
    AimIkSettings s;
    s.target = model.position(kHead) + cyktest::authoredPoint(1.2f, 0.6f, 2.0f);
    s.eyeOffset = cyktest::authoredPoint(0, 0.08f, 0.1f);
    const IkResult r = solveAimIk(skel, pose, model, chain, dist, s);
    std::printf("  aim error = %.4f deg\n", r.angleError * 180.0f / kPi);
    CYK_CHECK(r.angleError < 0.5f * kPi / 180.0f && r.distanceError == 0.0f);
    // Every chain bone took part of the rotation.
    for (const cysokl::u32 b : chain) {
        CYK_CHECK(cyskalyr::rotationAngle(pose.rotation(b)) > 1.0e-3f);
    }
    // Cone limit: a target behind the character.
    stancePose(skel, pose);
    localToModel(skel, pose, model);
    const cyskalyr::Vec3 fwd0 = rotate(modelRotation(model, kHead), cyktest::authoredDirection(0, 0, 1));
    s.target = model.position(kHead) + cyktest::authoredPoint(0.5f, 0.0f, -2.0f);
    s.maxAngle = 1.0f;
    (void)solveAimIk(skel, pose, model, chain, dist, s);
    const cyskalyr::Vec3 fwd = rotate(modelRotation(model, kHead), cyktest::authoredDirection(0, 0, 1));
    CYK_CHECK(cyskalyr::acos(cyskalyr::clamp(dot(fwd, fwd0), -1.0f, 1.0f)) <= 1.0f + 2.0e-3f);
}

void testFabrik(const Skeleton& skel) {
    CYK_SECTION("FABRIK: convergence + joint cone limits");
    LocalPose pose;
    ModelPose model;
    CYK_CHECK(pose.create(skel) == Status::Ok && model.create(skel) == Status::Ok);
    const cysokl::u32 chain[] = {kLClavicle, kLUpperArm, kLForeArm, kLHand, kLFinger};
    stancePose(skel, pose);
    localToModel(skel, pose, model);
    FabrikSettings s;
    s.target = model.position(kLClavicle) + cyktest::authoredPoint(0.35f, -0.3f, 0.35f);
    const IkResult r = solveFabrik(skel, pose, model, chain, s);
    std::printf("  reachable: error %.3g cm in %u iterations\n", r.distanceError, r.iterations);
    CYK_CHECK(r.distanceError < 0.1f && r.angleError == 0.0f);  // cm
    // Cone limits 0.6 rad per joint.
    stancePose(skel, pose);
    localToModel(skel, pose, model);
    const float limits[] = {0.6f, 0.6f, 0.6f, 0.6f, 0.6f};
    s.coneLimits = limits;
    s.target = model.position(kLClavicle) + cyktest::authoredPoint(0.3f, 0.1f, 0.45f);
    (void)solveFabrik(skel, pose, model, chain, s);
    float worst = 0.0f;
    for (int i = 1; i + 1 < 5; ++i) {
        const cyskalyr::Vec3 a = cyskalyr::normalizeOr(model.position(chain[i]) - model.position(chain[i - 1]), kNormalizeFallback, kLengthEpsilon);
        const cyskalyr::Vec3 b = cyskalyr::normalizeOr(model.position(chain[i + 1]) - model.position(chain[i]), kNormalizeFallback, kLengthEpsilon);
        worst = std::max(worst, cyskalyr::acos(cyskalyr::clamp(dot(a, b), -1.0f, 1.0f)));
    }
    std::printf("  cone-limited max joint angle = %.3f rad (limit 0.6)\n", worst);
    CYK_CHECK(worst <= 0.6f + 2.0e-3f);
    // Unreachable: chain stretched toward the target.
    stancePose(skel, pose);
    localToModel(skel, pose, model);
    s = FabrikSettings{};
    s.target = model.position(kLClavicle) + cyktest::authoredPoint(3.0f, 0.0f, 0.0f);
    const IkResult ru = solveFabrik(skel, pose, model, chain, s);
    CYK_CHECK(!ru.reachable);
    const cyskalyr::Vec3 d = cyskalyr::normalizeOr(s.target - model.position(kLClavicle), kNormalizeFallback, kLengthEpsilon);
    CYK_CHECK(dot(cyskalyr::normalizeOr(model.position(kLFinger) - model.position(kLClavicle), kNormalizeFallback, kLengthEpsilon), d) > 0.9999f);
}

void testFullBody(const Skeleton& skel) {
    CYK_SECTION("full-body IK: feet pinned, hands beyond arm reach");
    LocalPose pose;
    ModelPose model;
    CYK_CHECK(pose.create(skel) == Status::Ok && model.create(skel) == Status::Ok);
    stancePose(skel, pose);
    localToModel(skel, pose, model);
    const cyskalyr::Vec3 lFoot = model.position(kLFoot);
    const cyskalyr::Vec3 rFoot = model.position(kRFoot);
    FbikEffector e[4];
    e[0] = {kLThigh, kLCalf, kLFoot, lFoot, 1.0f, 1.0f, false, {}};
    e[1] = {kRThigh, kRCalf, kRFoot, rFoot, 1.0f, 1.0f, false, {}};
    e[2] = {kLUpperArm, kLForeArm, kLHand, model.position(kLUpperArm) + cyktest::authoredPoint(0.05f, -0.1f, 0.68f), 1.0f, 1.0f, false, {}};
    e[3] = {kRUpperArm, kRForeArm, kRHand, model.position(kRUpperArm) + cyktest::authoredPoint(-0.05f, -0.1f, 0.68f), 1.0f, 1.0f, false, {}};
    const float armReach = distance(model.position(kLUpperArm), model.position(kLForeArm)) +
                           distance(model.position(kLForeArm), model.position(kLHand));
    CYK_CHECK(length(e[2].target - model.position(kLUpperArm)) > armReach);
    FullBodyIkSettings s;
    s.pelvis = kPelvis;
    s.chest = kChest;
    s.iterations = 32;
    const cyskalyr::Vec3 pelvisBefore = model.position(kPelvis);
    const IkResult r = solveFullBodyIk(skel, pose, model, e, s);
    float worst = 0.0f;
    for (const FbikEffector& f : e) {
        worst = std::max(worst, distance(model.position(f.endBone), f.target));
    }
    std::printf("  max effector error %.4f cm after %u iterations, pelvis moved %.3f cm\n", worst, r.iterations,
                distance(model.position(kPelvis), pelvisBefore));
    CYK_CHECK(worst < 1.0f);  // cm
    CYK_CHECK(distance(model.position(kPelvis), pelvisBefore) > 2.0f);
}

// --- Terrain providers ------------------------------------------------------------
struct PlaneProvider final : ITerrainRaycastProvider {
    cyskalyr::Vec3 point{};
    cyskalyr::Vec3 normal{0, 0, 1};
    bool raycast(cyskalyr::Vec3 o, cyskalyr::Vec3 d, float maxDist, RaycastHit& hit) const override {
        const float den = dot(d, normal);
        if (cyskalyr::abs(den) < 1.0e-6f) {
            return false;
        }
        const float t = dot(point - o, normal) / den;
        if (t < 0.0f || t > maxDist) {
            return false;
        }
        hit.position = o + d * t;
        hit.normal = normal;
        hit.distance = t;
        return true;
    }
};

/// Vertical raycasts on a staircase: steps of `rise` every `run` cm toward the character's left
/// (-Y, the authored +X), for -y >= 0.
struct StairsProvider final : ITerrainRaycastProvider {
    float rise = 18.0f;
    float run = 30.0f;
    float heightAt(float left) const { return left < 0.0f ? 0.0f : (cyskalyr::floor(left / run) + 1.0f) * rise; }
    bool raycast(cyskalyr::Vec3 o, cyskalyr::Vec3 d, float maxDist, RaycastHit& hit) const override {
        if (d.z > -0.999f) {
            return false;
        }
        const float h = heightAt(-o.y);
        const float t = o.z - h;
        if (t < 0.0f || t > maxDist) {
            return false;
        }
        hit.position = {o.x, o.y, h};
        hit.normal = {0, 0, 1};
        hit.distance = t;
        return true;
    }
};

struct FootLockRig {
    LocalPose pose;
    ModelPose model;
    FootLock lock;
};

void setupFootLock(const Skeleton& skel, FootLockRig& rig) {
    CYK_CHECK(rig.pose.create(skel) == Status::Ok && rig.model.create(skel) == Status::Ok);
    const FootDesc feet[] = {{kLThigh, kLCalf, kLFoot, 5.0f}, {kRThigh, kRCalf, kRFoot, 5.0f}};
    FootLockSettings s;
    CYK_CHECK(rig.lock.create(skel, feet, kPelvis, s) == Status::Ok);
    stancePose(skel, rig.pose);
    localToModel(skel, rig.pose, rig.model);
}

void testFootLock(const Skeleton& skel) {
    CYK_SECTION("foot lock: stairs (one foot on a 18 cm step)");
    {
        FootLockRig rig;
        setupFootLock(skel, rig);
        StairsProvider stairs;
        // Left foot (10 cm to the left, -Y) above the first step, right foot on the ground.
        const cyskalyr::Transform world{};
        rig.lock.update(kDt, world, &stairs, rig.pose, rig.model);
        const cyskalyr::Vec3 l = rig.model.position(kLFoot);
        const cyskalyr::Vec3 r = rig.model.position(kRFoot);
        std::printf("  left ankle z=%.3f (expect 23), right ankle z=%.3f (expect 5), pelvis offset %.3f cm\n", l.z, r.z,
                    rig.lock.pelvisOffset());
        CYK_CHECK_NEAR(l.z, 23.0f, 0.3f);
        CYK_CHECK_NEAR(r.z, 5.0f, 0.3f);
        CYK_CHECK(rig.lock.foot(0).grounded && rig.lock.foot(1).grounded);
        CYK_CHECK(rig.lock.pelvisOffset() <= 0.0f);
    }
    CYK_SECTION("foot lock: planted feet stay locked while the root slides");
    {
        FootLockRig rig;
        setupFootLock(skel, rig);
        PlaneProvider ground;
        cyskalyr::Transform world{};
        LocalPose animated;
        CYK_CHECK(animated.create(skel) == Status::Ok);
        stancePose(skel, animated);
        rig.lock.update(kDt, world, &ground, rig.pose, rig.model);
        const cyskalyr::Vec3 lockedL = transformPoint(world, rig.model.position(kLFoot));
        CYK_CHECK(rig.lock.foot(0).locked);
        bool stayed = true;
        cyktest::AllocationProbe probe;
        for (int i = 1; i <= 20; ++i) {
            world.translation = cyktest::authoredPoint(0.0f, 0.0f, 0.002f * static_cast<float>(i));  // slow slide (12 cm/s)
            rig.pose.copyFrom(animated);
            localToModel(skel, rig.pose, rig.model);
            rig.lock.update(kDt, world, &ground, rig.pose, rig.model);
            stayed &= distance(transformPoint(world, rig.model.position(kLFoot)), lockedL) < 0.2f;
        }
        CYK_CHECK(stayed);
        CYK_CHECK(probe.count() == 0);
    }
    CYK_SECTION("foot lock: wall at 90 deg (up = +X) and ceiling at 180 deg (up = -Y)");
    {
        FootLockRig rig;
        setupFootLock(skel, rig);
        PlaneProvider wall;
        wall.point = {0, 0, 0};
        wall.normal = cyktest::authoredDirection(1, 0, 0);
        cyskalyr::Transform world;
        world.rotation = cyskalyr::Quat::fromTo(cyskalyr::Vec3::up(), wall.normal);
        world.translation = cyktest::authoredPoint(0.0f, 2.0f, 0.0f);
        rig.lock.update(kDt, world, &wall, rig.pose, rig.model);
        const cyskalyr::Vec3 l = transformPoint(world, rig.model.position(kLFoot));
        const cyskalyr::Vec3 r = transformPoint(world, rig.model.position(kRFoot));
        std::printf("  wall: ankle height above the wall = %.3f / %.3f cm (expect 5)\n", dot(l, wall.normal), dot(r, wall.normal));
        CYK_CHECK_NEAR(dot(l, wall.normal), 5.0f, 0.3f);
        CYK_CHECK_NEAR(dot(r, wall.normal), 5.0f, 0.3f);
    }
    {
        FootLockRig rig;
        setupFootLock(skel, rig);
        PlaneProvider ceiling;
        ceiling.point = cyktest::authoredPoint(0, 3.0f, 0);
        ceiling.normal = cyktest::authoredDirection(0, -1, 0);
        cyskalyr::Transform world;
        world.rotation = cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, kPi);
        world.translation = cyktest::authoredPoint(0.0f, 3.0f, 0.0f);
        rig.lock.update(kDt, world, &ceiling, rig.pose, rig.model);
        const cyskalyr::Vec3 l = transformPoint(world, rig.model.position(kLFoot));
        std::printf("  ceiling: ankle z = %.3f cm (expect 295)\n", l.z);
        CYK_CHECK_NEAR(l.z, 295.0f, 0.3f);
        // Sole orientation: foot up axis follows the ceiling normal.
        const cyskalyr::Vec3 footUp = rotate(world.rotation * modelRotation(rig.model, kLFoot), cyktest::authoredDirection(0, 1, 0));
        CYK_CHECK(dot(footUp, ceiling.normal) > 0.9f);
    }
    CYK_SECTION("foot lock: 20 deg slope, sole aligned to the normal");
    {
        FootLockRig rig;
        setupFootLock(skel, rig);
        const cyskalyr::Quat bindFootRot = modelRotation(rig.model, kLFoot);
        PlaneProvider slope;
        slope.normal = cyktest::authoredDirection(0.0f, cyskalyr::cos(0.35f), cyskalyr::sin(0.35f));
        rig.lock.update(kDt, cyskalyr::Transform{}, &slope, rig.pose, rig.model);
        const cyskalyr::Vec3 footUpBefore = rotate(bindFootRot, cyktest::authoredDirection(0, 1, 0));
        const cyskalyr::Vec3 footUp = rotate(modelRotation(rig.model, kLFoot), cyktest::authoredDirection(0, 1, 0));
        const float tilt = cyskalyr::acos(cyskalyr::clamp(dot(footUp, footUpBefore), -1.0f, 1.0f));
        CYK_CHECK_NEAR(tilt, 0.35f, 0.02f);
        const cyskalyr::Vec3 l = rig.model.position(kLFoot);
        const float planeDist = dot(l - slope.point, slope.normal);
        CYK_CHECK_NEAR(planeDist, 5.0f, 0.4f);
    }
}

void testSecondaryMotion() {
    CYK_SECTION("secondary motion: tail lags then settles, deterministic, zero alloc");
    std::vector<BoneDesc> d(6);
    d[0] = {"root", -1, {}, 7};
    d[1] = {"spine", 0, {cyktest::authoredPoint(0, 1.0f, 0), cyskalyr::Quat::identity(), {1, 1, 1}}, 7};
    d[2] = {"tail1", 1, {cyktest::authoredPoint(0, 0, -0.2f), cyskalyr::Quat::identity(), {1, 1, 1}}, 7};
    d[3] = {"tail2", 2, {cyktest::authoredPoint(0, 0, -0.2f), cyskalyr::Quat::identity(), {1, 1, 1}}, 7};
    d[4] = {"tail3", 3, {cyktest::authoredPoint(0, 0, -0.2f), cyskalyr::Quat::identity(), {1, 1, 1}}, 7};
    d[5] = {"tail4", 4, {cyktest::authoredPoint(0, 0, -0.2f), cyskalyr::Quat::identity(), {1, 1, 1}}, 7};
    Skeleton skel;
    CYK_CHECK(Skeleton::build(d, skel) == Status::Ok);
    auto run = [&](std::vector<float>& out, float& maxLag, float& finalDev) {
        SecondaryMotion sm;
        SecondaryChainDesc chain;
        chain.bones = {2, 3, 4, 5};
        CYK_CHECK(sm.create(skel, std::span<const SecondaryChainDesc>(&chain, 1)) == Status::Ok);
        LocalPose pose;
        ModelPose model;
        CYK_CHECK(pose.create(skel) == Status::Ok && model.create(skel) == Status::Ok);
        cyskalyr::Transform world{};
        maxLag = 0.0f;
        cyktest::AllocationProbe probe;
        for (int i = 0; i < 300; ++i) {
            if (i < 30) {
                world.translation = world.translation + cyktest::authoredPoint(3.0f * kDt, 0.0f, 0.0f);
            }
            pose.setBind(skel);
            localToModel(skel, pose, model);
            sm.update(kDt, world, pose, model, cyskalyr::Vec3{0, 0, 0});
            maxLag = std::max(maxLag, sm.lastMaxDeviation());
        }
        CYK_CHECK(probe.count() == 0);
        finalDev = sm.lastMaxDeviation();
        out.assign(pose.data(), pose.data() + pose.stride() * kSoaStreamCount);
    };
    std::vector<float> a, b;
    float lagA = 0, devA = 0, lagB = 0, devB = 0;
    run(a, lagA, devA);
    run(b, lagB, devB);
    std::printf("  max lag %.3f rad while moving, residual %.4f rad after settling\n", lagA, devA);
    CYK_CHECK(lagA > 0.1f);
    CYK_CHECK(devA < 0.02f);
    CYK_CHECK(a == b);
}

void testFacial(const Skeleton& skel) {
    CYK_SECTION("facial rig: ARKit 52 channels, curves, overrides, correctives, morphs, jaw driver");
    CYK_CHECK(std::strcmp(arkitBlendshapeName(17), "jawOpen") == 0);
    CYK_CHECK(std::strcmp(arkitBlendshapeName(51), "tongueOut") == 0);
    const cysokl::u32 vertexCount = 100;
    MorphTargetSet targets;
    for (cysokl::u32 i = 0; i < kArkitBlendshapeCount; ++i) {
        MorphTarget t;
        t.name = arkitBlendshapeName(i);
        t.vertices = {i, (i + 50) % vertexCount};
        t.positionDeltas = {{0.0f, 0.01f * static_cast<float>(i + 1), 0.0f}, {0.001f, 0.0f, 0.0f}};
        CYK_CHECK(targets.add(std::move(t), vertexCount) == Status::Ok);
    }
    std::vector<cysokl::u8> bytes;
    CYK_CHECK(targets.encode(bytes) == Status::Ok);
    MorphTargetSet decoded;
    CYK_CHECK(decoded.decode(bytes) == Status::Ok && decoded.count() == kArkitBlendshapeCount);
    FacialRigDesc desc;
    const cysokl::u32 jaw = 17, blinkL = 0, mouthClose = 18;
    desc.correctives = {{jaw, blinkL, mouthClose, 0.5f}};
    desc.boneDrivers = {{jaw, kHead, {0, 1, 0}, 0.35f}};
    FacialRig rig;
    CYK_CHECK(rig.create(desc, targets) == Status::Ok);
    CYK_CHECK(rig.channelCount() == kArkitBlendshapeCount);
    LocomotionParams p;
    p.withCurves = true;
    AnimClip clip;
    CYK_CHECK(compressClip(skel, makeLocomotionClip(skel, p), CompressionSettings{}, clip) == Status::Ok);
    std::vector<cysokl::i32> binding;
    CYK_CHECK(rig.bindClip(clip, binding) == Status::Ok);
    CYK_CHECK(binding.size() == 3 && binding[0] == static_cast<cysokl::i32>(jaw) && binding[1] == 0 && binding[2] == 43);
    ClipSampler sampler;
    CYK_CHECK(sampler.create(skel) == Status::Ok);
    MorphWeights weights;
    CYK_CHECK(weights.create(targets.count()) == Status::Ok);
    float curves[3];
    std::vector<cyskalyr::Vec3> base(vertexCount, cyskalyr::Vec3{0, 0, 0}), out(vertexCount);
    LocalPose pose;
    CYK_CHECK(pose.create(skel) == Status::Ok);
    sampler.sampleCurves(clip, 0.37f, curves, 3);
    rig.evaluate(curves, binding, weights);
    CYK_CHECK_NEAR(weights[jaw], curves[0], 1e-6f);
    CYK_CHECK_NEAR(weights[43], 0.25f, 1e-4f);
    CYK_CHECK_NEAR(weights[mouthClose], 0.5f * curves[0] * curves[1], 1e-5f);
    CYK_CHECK(weights[5] == 0.0f);
    rig.setOverride(blinkL, 1.0f, 1.0f);
    rig.evaluate(curves, binding, weights);
    CYK_CHECK_NEAR(weights[blinkL], 1.0f, 1e-6f);
    targets.apply(base, weights.data(), out);
    CYK_CHECK_NEAR(out[jaw].y, 0.01f * 18.0f * weights[jaw], 1e-6f);
    CYK_CHECK_NEAR(out[0].y, 0.01f * 1.0f, 1e-6f);
    pose.setBind(skel);
    rig.applyBoneDrivers(pose);
    CYK_CHECK_NEAR(cyskalyr::rotationAngle(pose.rotation(kHead)), 0.35f * rig.channelValue(jaw), 1e-4f);
    cyktest::AllocationProbe probe;
    for (int i = 0; i < 200; ++i) {
        sampler.sampleCurves(clip, static_cast<float>(i) * kDt, curves, 3);
        rig.evaluate(curves, binding, weights);
        targets.apply(base, weights.data(), out);
        rig.applyBoneDrivers(pose);
    }
    CYK_CHECK(probe.count() == 0);
}

std::vector<BoneDesc> giantDescs() {
    std::vector<BoneDesc> d = humanoidDescs(3.20f);
    // Longer arms (x1.15) and an A-pose bind (arms down 35 deg, legs spread 6 deg).
    for (const cysokl::u32 b : {kLForeArm, kLHand, kRForeArm, kRHand}) {
        d[b].bindLocal.translation = d[b].bindLocal.translation * 1.15f;
    }
    d[kLUpperArm].bindLocal.rotation = cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, -0.6f);
    d[kRUpperArm].bindLocal.rotation = cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, 0.6f);
    d[kLThigh].bindLocal.rotation = cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, 0.1f);
    d[kRThigh].bindLocal.rotation = cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, -0.1f);
    d[kLCalf].bindLocal.rotation = cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, -0.1f);
    d[kRCalf].bindLocal.rotation = cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, 0.1f);
    return d;
}

void testRetargeting(const Skeleton& human) {
    CYK_SECTION("retargeting human 1.80 m -> giant 3.20 m (A-pose, longer arms)");
    Skeleton giant;
    CYK_CHECK(Skeleton::build(giantDescs(), giant) == Status::Ok);
    RetargetSettings s;
    s.sourceHips = kPelvis;
    s.targetHips = kPelvis;
    s.ikLimbs = {{kLThigh, kLCalf, kLFoot}, {kRThigh, kRCalf, kRFoot}};
    Retargeter rt;
    CYK_CHECK(rt.create(human, giant, {}, s) == Status::Ok);
    CYK_CHECK(rt.mappedCount() == giant.boneCount());
    CYK_CHECK_NEAR(rt.translationScale(), 3.2f / 1.8f, 1e-4f);
    LocomotionParams p;
    AnimClip walk;
    CYK_CHECK(compressClip(human, makeLocomotionClip(human, p), CompressionSettings{}, walk) == Status::Ok);
    ClipSampler sampler;
    CYK_CHECK(sampler.create(human) == Status::Ok);
    LocalPose src, dst;
    ModelPose sm, gm;
    CYK_CHECK(src.create(human) == Status::Ok && dst.create(giant) == Status::Ok);
    CYK_CHECK(sm.create(human) == Status::Ok && gm.create(giant) == Status::Ok);
    float worstDir = 0.0f, worstFoot = 0.0f, worstHips = 0.0f;
    const cysokl::u32 dirBones[][2] = {{kSpine, kSpine1}, {kChest, kNeck}, {kLUpperArm, kLForeArm}, {kLForeArm, kLHand},
                                    {kRUpperArm, kRForeArm}, {kHead, kHeadEnd}};
    for (float t = 0.0f; t < walk.duration(); t += 0.1f) {
        sampler.sample(walk, t, src, false);
        rt.retarget(src, dst);
        localToModel(human, src, sm);
        localToModel(giant, dst, gm);
        const float k = rt.translationScale();
        worstHips = std::max(worstHips, distance(gm.position(kPelvis), sm.position(kPelvis) * k));
        worstFoot = std::max(worstFoot, distance(gm.position(kLFoot), sm.position(kLFoot) * k));
        worstFoot = std::max(worstFoot, distance(gm.position(kRFoot), sm.position(kRFoot) * k));
        for (const auto& db : dirBones) {
            const cyskalyr::Vec3 a = cyskalyr::normalizeOr(sm.position(db[1]) - sm.position(db[0]), kNormalizeFallback, kLengthEpsilon);
            const cyskalyr::Vec3 b = cyskalyr::normalizeOr(gm.position(db[1]) - gm.position(db[0]), kNormalizeFallback, kLengthEpsilon);
            worstDir = std::max(worstDir, cyskalyr::acos(cyskalyr::clamp(dot(a, b), -1.0f, 1.0f)));
        }
    }
    std::printf("  hips err %.2g cm, feet err %.2g cm (IK corrected), limb direction err %.3g rad\n", worstHips,
                worstFoot, worstDir);
    CYK_CHECK(worstHips < 1.0e-2f);  // cm
    CYK_CHECK(worstFoot < 0.1f);
    CYK_CHECK(worstDir < 2.0e-3f);
    // Root motion scaled.
    sampler.sample(walk, 0.5f, src, false);
    rt.retarget(src, dst);
    CYK_CHECK_NEAR(dst.translation(kRoot).x, src.translation(kRoot).x * rt.translationScale(), 1e-2f);
    cyktest::AllocationProbe probe;
    for (int i = 0; i < 200; ++i) {
        rt.retarget(src, dst);
    }
    CYK_CHECK(probe.count() == 0);
}

}  // namespace

int main() {
    const Skeleton skel = makeHumanoid();
    testTwoBone(skel);
    testAim(skel);
    testFabrik(skel);
    testFullBody(skel);
    testFootLock(skel);
    testSecondaryMotion();
    testFacial(skel);
    testRetargeting(skel);
    return finish("cykine_ik_retarget_regression");
}
