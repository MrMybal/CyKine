// CyKine — Jalon 5 regression: CyKine::CyphysBridge on the real Cyphys::Runtime.
//  * rig creation (capsules + ConeTwist joints) matches the animated pose,
//  * kinematic targets move the bodies,
//  * CyKine PD torques hold an arm against gravity (pelvis pinned) vs limp sag,
//  * terrain raycasts on Cyphys scene queries,
//  * PhysicalAnimationController running on Cyphys (finite, state machine sane).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include <cyskalyr/core/Math.h>
#include <cstdio>
#include <memory>
#include <vector>

#include <cyphys/collision/Primitives.h>

#include "TestCommon.h"
#include "TestRig.h"
#include "cykine/CyKine.h"
#include "cykine/bridge/CyphysBridge.h"
#include "cykine/physical/PhysicalProfile.h"
#include "cykine/physical/RagdollTransition.h"

using namespace cykine;
using namespace cyktest;

namespace {

constexpr float kDt = 1.0f / 60.0f;

const bridge::CyphysRigBone kBones[] = {
    {kPelvis, 11.0f, 0.12f},   {kSpine, 6.0f, 0.10f},    {kChest, 11.0f, 0.12f},  {kNeck, 1.5f, 0.05f},
    {kHead, 5.0f, 0.10f},      {kLUpperArm, 2.2f, 0.05f}, {kLForeArm, 1.4f, 0.04f}, {kLHand, 0.5f, 0.04f},
    {kRUpperArm, 2.2f, 0.05f}, {kRForeArm, 1.4f, 0.04f}, {kRHand, 0.5f, 0.04f},   {kLThigh, 8.5f, 0.07f},
    {kLCalf, 4.0f, 0.05f},     {kLFoot, 1.2f, 0.04f},    {kRThigh, 8.5f, 0.07f},  {kRCalf, 4.0f, 0.05f},
    {kRFoot, 1.2f, 0.04f}};

struct Scene {
    cyphys::PhysicsWorld world;
    cyphys::JointManager joints{world};
    Skeleton skel = makeHumanoid();
    LocalPose pose;
    bridge::CyphysRigBridge rig;
    cyskalyr::Transform charWorld{};
    explicit Scene(bool ground) {
        if (ground) {
            cyphys::BodyDesc g;
            g.motionType = cyphys::MotionType::Static;
            g.shape = std::make_shared<cyphys::BoxShape>(cyphys::Vec3{50.0f, 0.5f, 50.0f});
            g.transform.position = {0.0, -0.5, 0.0};
            (void)world.createBody(g);
        }
        (void)pose.create(skel);
        pose.setBind(skel);
        pose.setRotation(kLUpperArm, cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{0, 0, 1}, -0.3f));
        pose.setRotation(kRUpperArm, cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3{0, 0, 1}, 0.3f));
        charWorld.translation = {0.0f, 0.02f, 0.0f};
    }
};

void testCreation() {
    CYK_SECTION("rig creation matches the animated pose");
    Scene s(true);
    CYK_CHECK(s.rig.create(s.world, s.joints, s.skel, kBones, s.charWorld, s.pose) == Status::Ok);
    CYK_CHECK(s.rig.bodyCount() == 17);
    CYK_CHECK(s.rig.bodyParent(0) == -1 && s.rig.bodyParent(1) == 0);
    std::vector<PhysicsBodyState> bodies(s.rig.bodyCount());
    s.rig.readBodies(bodies);
    ModelPose model;
    CYK_CHECK(model.create(s.skel) == Status::Ok);
    localToModel(s.skel, s.pose, model);
    float worst = 0.0f, worstRot = 0.0f;
    for (cysokl::u32 b = 0; b < s.rig.bodyCount(); ++b) {
        const cysokl::u32 bone = s.rig.bodyBone(b);
        const cyskalyr::Transform expected = (s.charWorld * cyskalyr::decompose(model[bone]).transform);
        worst = std::max(worst, distance(bodies[b].position, expected.translation));
        worstRot = std::max(worstRot, cyskalyr::rotationAngle(bodies[b].rotation * cyskalyr::conjugate(expected.rotation)));
    }
    std::printf("  bodies vs pose: %.2g m / %.2g rad\n", worst, worstRot);
    CYK_CHECK(worst < 1.0e-4f && worstRot < 1.0e-3f);
    CYK_CHECK_NEAR(s.rig.gravity().y, -9.81f, 1e-4f);
}

void testKinematicAndDrives() {
    CYK_SECTION("kinematic targets + PD drives holding the arms (pelvis pinned)");
    float errDriven = 0.0f, errLimp = 0.0f;
    for (int pass = 0; pass < 2; ++pass) {
        Scene s(false);
        CYK_CHECK(s.rig.create(s.world, s.joints, s.skel, kBones, s.charWorld, s.pose) == Status::Ok);
        const PhysicalProfile profile = PhysicalProfile::makeActive(s.skel);
        std::vector<JointDriveTarget> drives(s.rig.bodyCount());
        profile.buildDrives(s.rig, s.pose, nullptr, 1.0f, 1.0f, drives);
        s.rig.writeDrives(drives);
        s.rig.setMotorsEnabled(pass == 0);
        // Pin the trunk: kinematic pelvis / spine / chest.
        std::vector<cyskalyr::Transform> targets(s.rig.bodyCount());
        std::vector<PhysicsBodyState> bodies(s.rig.bodyCount());
        s.rig.readBodies(bodies);
        for (cysokl::u32 b = 0; b < s.rig.bodyCount(); ++b) {
            targets[b] = cyskalyr::Transform{bodies[b].position, bodies[b].rotation, {1, 1, 1}};
            const cysokl::u32 bone = s.rig.bodyBone(b);
            if (bone == kPelvis || bone == kSpine || bone == kChest || bone == kNeck || bone == kHead ||
                bone == kLThigh || bone == kRThigh || bone == kLCalf || bone == kRCalf || bone == kLFoot ||
                bone == kRFoot) {
                s.rig.setBodyMode(b, PhysicsBodyMode::Kinematic);
            }
        }
        for (int i = 0; i < 120; ++i) {
            s.rig.setKinematicTargets(targets, kDt);
            s.rig.step(s.world, kDt, 4);
        }
        s.rig.readBodies(bodies);
        float err = 0.0f;
        const cysokl::u32 arm = s.rig.bodyBone(5) == kLUpperArm ? 5u : 0u;
        const cyskalyr::Quat parentRot = bodies[2].rotation;  // chest
        const cyskalyr::Quat local = cyskalyr::normalizeOr(conjugate(parentRot) * bodies[arm].rotation, cyskalyr::Quat::identity(), kUnitEpsilon);
        err = cyskalyr::rotationAngle(local * cyskalyr::conjugate(s.pose.rotation(kLUpperArm)));
        (pass == 0 ? errDriven : errLimp) = err;
        // Kinematic pelvis stayed where it was asked.
        CYK_CHECK(distance(bodies[0].position, targets[0].translation) < 1.0e-3f);
        bool finite = true;
        for (const PhysicsBodyState& b : bodies) {
            finite &= cyskalyr::isFinite(b.position.x + b.position.y + b.position.z);
        }
        CYK_CHECK(finite);
    }
    std::printf("  upper arm error after 2 s: driven %.3f rad, limp %.3f rad\n", errDriven, errLimp);
    CYK_CHECK(errDriven < 0.25f);
    CYK_CHECK(errLimp > errDriven * 2.0f);
}

void testRaycast() {
    CYK_SECTION("terrain raycasts on Cyphys scene queries");
    Scene s(true);
    s.world.step(kDt);  // registers bodies in the broad phase
    bridge::CyphysTerrainRaycaster ray(s.world);
    RaycastHit hit;
    const bool ok = ray.raycast({3.0f, 2.0f, 1.0f}, {0, -1, 0}, 5.0f, hit);
    CYK_CHECK(ok);
    if (ok) {
        CYK_CHECK_NEAR(hit.position.y, 0.0f, 1e-3f);
        CYK_CHECK(hit.normal.y > 0.99f);
        CYK_CHECK_NEAR(hit.distance, 2.0f, 1e-3f);
    }
    CYK_CHECK(!ray.raycast({3.0f, 2.0f, 1.0f}, {0, 1, 0}, 5.0f, hit));
}

void testController() {
    CYK_SECTION("PhysicalAnimationController on Cyphys: active ragdoll + push");
    Scene s(true);
    CYK_CHECK(s.rig.create(s.world, s.joints, s.skel, kBones, s.charWorld, s.pose) == Status::Ok);
    PhysicalCharacterDesc d;
    d.pelvis = kPelvis;
    d.chest = kChest;
    d.neck = kNeck;
    d.head = kHead;
    d.legs[0] = {kLThigh, kLCalf, kLFoot, 0.05f};
    d.legs[1] = {kRThigh, kRCalf, kRFoot, 0.05f};
    d.leftArm[0] = kLUpperArm;
    d.leftArm[1] = kLForeArm;
    d.leftArm[2] = kLHand;
    d.rightArm[0] = kRUpperArm;
    d.rightArm[1] = kRForeArm;
    d.rightArm[2] = kRHand;
    PhysicalAnimationController ctl;
    CYK_CHECK(ctl.create(s.skel, s.rig, d, PhysicalControllerSettings{}, nullptr, nullptr) == Status::Ok);
    LocalPose displayed;
    CYK_CHECK(displayed.create(s.skel) == Status::Ok);
    bool finite = true;
    bool wasActive = false;
    for (int i = 0; i < 180; ++i) {
        if (i == 20) {
            ctl.onHit(kChest, {0.0f, 0.0f, 40.0f}, cyskalyr::Vec3{0.0f, 1.4f, 0.0f});
        }
        ctl.update(kDt, s.pose, s.charWorld, displayed);
        s.rig.step(s.world, kDt, 4);
        wasActive |= ctl.transition().state() != RagdollState::Animated;
        for (const PhysicsBodyState& b : ctl.bodies()) {
            finite &= cyskalyr::isFinite(b.position.x + b.position.y + b.position.z);
        }
    }
    std::printf("  final state %s, pelvis y = %.3f\n", toString(ctl.transition().state()), ctl.bodies()[0].position.y);
    CYK_CHECK(finite);
    CYK_CHECK(wasActive);
    CYK_CHECK(ctl.bodies()[0].position.y < 1.5f && ctl.bodies()[0].position.y > -0.1f);  // no energy injection
}

void testLimpDrop() {
    CYK_SECTION("limp ragdoll dropped on the ground stays bounded (no energy injection)");
    for (int motors = 0; motors < 2; ++motors) {
        Scene s(true);
        CYK_CHECK(s.rig.create(s.world, s.joints, s.skel, kBones, s.charWorld, s.pose) == Status::Ok);
        const PhysicalProfile limp = PhysicalProfile::makeLimp(s.skel);
        std::vector<JointDriveTarget> drives(s.rig.bodyCount());
        limp.buildDrives(s.rig, s.pose, nullptr, 1.0f, 1.0f, drives);
        s.rig.writeDrives(drives);
        s.rig.setMotorsEnabled(motors != 0);
        std::vector<PhysicsBodyState> bodies(s.rig.bodyCount());
        float maxY = 0.0f, maxSpeed = 0.0f;
        for (int i = 0; i < 300; ++i) {
            s.rig.step(s.world, kDt, 4);
            s.rig.readBodies(bodies);
            if (i > 120) {
                for (const PhysicsBodyState& b : bodies) {
                    maxY = std::max(maxY, b.position.y);
                    maxSpeed = std::max(maxSpeed, length(b.linearVelocity));
                }
            }
        }
        std::printf("  motors=%d: after 2 s max body height %.3f m, max speed %.3f m/s, pelvis (%.2f %.2f %.2f)\n", motors,
                    maxY, maxSpeed, bodies[0].position.x, bodies[0].position.y, bodies[0].position.z);
        CYK_CHECK(maxY < 1.0f);
        CYK_CHECK(maxSpeed < 2.0f);
    }
}

}  // namespace

int main() {
    testCreation();
    testKinematicAndDrives();
    testRaycast();
    testLimpDrop();
    testController();
    return finish("cykine_cyphys_bridge_regression");
}
