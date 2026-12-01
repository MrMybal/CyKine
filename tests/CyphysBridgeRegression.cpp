// CyKine — Jalon 5 regression: CyKine::CyphysBridge on the real Cyphys::Runtime (0.3.1: Cyngine
// frame, cm, CySkalyr types; the rig is authored in glTF's frame and converted, like every test).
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

// Bone, mass (kg), capsule radius (cm).
const bridge::CyphysRigBone kBones[] = {
    {kPelvis, 11.0f, 12.0f},   {kSpine, 6.0f, 10.0f},    {kChest, 11.0f, 12.0f},  {kNeck, 1.5f, 5.0f},
    {kHead, 5.0f, 10.0f},      {kLUpperArm, 2.2f, 5.0f}, {kLForeArm, 1.4f, 4.0f}, {kLHand, 0.5f, 4.0f},
    {kRUpperArm, 2.2f, 5.0f}, {kRForeArm, 1.4f, 4.0f}, {kRHand, 0.5f, 4.0f},   {kLThigh, 8.5f, 7.0f},
    {kLCalf, 4.0f, 5.0f},     {kLFoot, 1.2f, 4.0f},    {kRThigh, 8.5f, 7.0f},  {kRCalf, 4.0f, 5.0f},
    {kRFoot, 1.2f, 4.0f}};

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
            // 100 m x 100 m, 1 m thick, its top face at z = 0.
            g.shape = std::make_shared<cyphys::BoxShape>(cyskalyr::Vec3{5000.0f, 5000.0f, 50.0f});
            g.transform = cyskalyr::WorldRigidTransform::fromTranslation(cyskalyr::DVec3{0.0, 0.0, -50.0});
            (void)world.createBody(g);
        }
        (void)pose.create(skel);
        pose.setBind(skel);
        pose.setRotation(kLUpperArm, authoredRotation(cyskalyr::Vec3{0, 0, 1}, -0.3f));
        pose.setRotation(kRUpperArm, authoredRotation(cyskalyr::Vec3{0, 0, 1}, 0.3f));
        charWorld.translation = authoredPoint(0.0f, 0.02f, 0.0f);  // 2 cm above the ground
    }
};

void testCreation() {
    CYK_SECTION("rig creation matches the animated pose");
    Scene s(true);
    CYK_CHECK(s.rig.create(s.world, s.joints, s.skel, kBones, s.charWorld, s.pose) == Status::Ok);
    CYK_CHECK(s.rig.bodyCount() == 17);
    CYK_CHECK(s.rig.bodyParent(0) == -1 && s.rig.bodyParent(1) == 0);
    // Self collision: jointed pairs and pairs whose capsules overlap at creation never collide; the
    // other pairs of the rig do.
    cysokl::u32 jointedPairs = 0, overlapPairs = 0, collidingPairs = 0;
    for (cysokl::u32 i = 0; i < s.rig.bodyCount(); ++i) {
        for (cysokl::u32 j = i + 1; j < s.rig.bodyCount(); ++j) {
            const bool jointed = s.rig.bodyParent(j) == static_cast<cysokl::i32>(i) || s.rig.bodyParent(i) == static_cast<cysokl::i32>(j);
            const bool excluded = s.world.isCollisionExcluded(s.rig.body(i), s.rig.body(j));
            jointedPairs += jointed ? 1u : 0u;
            overlapPairs += (!jointed && excluded) ? 1u : 0u;
            collidingPairs += excluded ? 0u : 1u;
            CYK_CHECK(!jointed || excluded);
        }
    }
    std::printf("  self collision: %u jointed pairs, %u overlapping at creation (excluded), %u colliding pairs\n", jointedPairs,
                overlapPairs, collidingPairs);
    CYK_CHECK(jointedPairs == 16 && collidingPairs > 0);
    {
        Scene t(false);
        bridge::CyphysRigSettings none;
        none.disableSelfCollision = true;
        CYK_CHECK(t.rig.create(t.world, t.joints, t.skel, kBones, t.charWorld, t.pose, none) == Status::Ok);
        bool all = true;
        for (cysokl::u32 i = 0; i < t.rig.bodyCount(); ++i) {
            for (cysokl::u32 j = i + 1; j < t.rig.bodyCount(); ++j) {
                all &= t.world.isCollisionExcluded(t.rig.body(i), t.rig.body(j));
            }
        }
        CYK_CHECK(all);
        const cyphys::BodyId b0 = t.rig.body(0), b16 = t.rig.body(16);
        t.rig.destroy();  // removes the exclusions it added (before destroying the bodies)
        CYK_CHECK(!t.world.isBodyValid(b0) && !t.world.isBodyValid(b16));
    }
    std::vector<PhysicsBodyState> bodies(s.rig.bodyCount());
    s.rig.readBodies(bodies);
    ModelPose model;
    CYK_CHECK(model.create(s.skel) == Status::Ok);
    localToModel(s.skel, s.pose, model);
    float worst = 0.0f, worstRot = 0.0f;
    for (cysokl::u32 b = 0; b < s.rig.bodyCount(); ++b) {
        const cysokl::u32 bone = s.rig.bodyBone(b);
        const cyskalyr::Transform expected = (s.charWorld * cyskalyr::decompose(model[bone]).transform);
        worst = std::max(worst, distance(bodies[b].pose.translation, expected.translation));
        worstRot = std::max(worstRot, cyskalyr::rotationAngle(bodies[b].pose.rotation * cyskalyr::conjugate(expected.rotation)));
        // The pose Cyphys holds is the same one, in f64.
        const cyskalyr::RigidTransform held(s.rig.boneWorldPose(b).widened());
        CYK_CHECK(distance(held.translation, bodies[b].pose.translation) < 1.0e-3f);
    }
    std::printf("  bodies vs pose: %.2g cm / %.2g rad\n", worst, worstRot);
    CYK_CHECK(worst < 1.0e-2f && worstRot < 1.0e-3f);
    CYK_CHECK_NEAR(s.rig.gravity().z, -981.0f, 1e-3f);
    CYK_CHECK(s.rig.gravity().x == 0.0f && s.rig.gravity().y == 0.0f);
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
        std::vector<cyskalyr::RigidTransform> targets(s.rig.bodyCount());
        std::vector<PhysicsBodyState> bodies(s.rig.bodyCount());
        s.rig.readBodies(bodies);
        for (cysokl::u32 b = 0; b < s.rig.bodyCount(); ++b) {
            targets[b] = bodies[b].pose;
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
        const cyskalyr::Quat parentRot = bodies[2].pose.rotation;  // chest
        const cyskalyr::Quat local = cyskalyr::normalizeOr(conjugate(parentRot) * bodies[arm].pose.rotation, cyskalyr::Quat::identity(), kUnitEpsilon);
        err = cyskalyr::rotationAngle(local * cyskalyr::conjugate(s.pose.rotation(kLUpperArm)));
        (pass == 0 ? errDriven : errLimp) = err;
        // Kinematic pelvis stayed where it was asked.
        CYK_CHECK(distance(bodies[0].pose.translation, targets[0].translation) < 0.1f);  // cm
        bool finite = true;
        for (const PhysicsBodyState& b : bodies) {
            finite &= cyskalyr::isFinite(b.pose.translation.x + b.pose.translation.y + b.pose.translation.z);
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
    const cyskalyr::Vec3 origin = authoredPoint(3.0f, 2.0f, 1.0f);  // 2 m above the ground
    const bool ok = ray.raycast(origin, cyskalyr::Vec3::down(), 500.0f, hit);
    CYK_CHECK(ok);
    if (ok) {
        CYK_CHECK_NEAR(hit.position.z, 0.0f, 0.1f);
        CYK_CHECK_NEAR(hit.position.x, origin.x, 0.1f);
        CYK_CHECK_NEAR(hit.position.y, origin.y, 0.1f);
        CYK_CHECK(hit.normal.z > 0.99f);
        CYK_CHECK_NEAR(hit.distance, 200.0f, 0.1f);
    }
    CYK_CHECK(!ray.raycast(origin, cyskalyr::Vec3::up(), 500.0f, hit));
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
    d.legs[0] = {kLThigh, kLCalf, kLFoot, 5.0f};
    d.legs[1] = {kRThigh, kRCalf, kRFoot, 5.0f};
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
            ctl.onHit(kChest, authoredPoint(0.0f, 0.0f, 40.0f), authoredPoint(0.0f, 1.4f, 0.0f));  // 40 kg.m/s forward
        }
        ctl.update(kDt, s.pose, s.charWorld, displayed);
        s.rig.step(s.world, kDt, 4);
        wasActive |= ctl.transition().state() != RagdollState::Animated;
        for (const PhysicsBodyState& b : ctl.bodies()) {
            finite &= cyskalyr::isFinite(b.pose.translation.x + b.pose.translation.y + b.pose.translation.z);
        }
    }
    const float pelvisZ = ctl.bodies()[0].pose.translation.z;
    std::printf("  final state %s, pelvis z = %.1f cm\n", toString(ctl.transition().state()), pelvisZ);
    CYK_CHECK(finite);
    CYK_CHECK(wasActive);
    CYK_CHECK(pelvisZ < 150.0f && pelvisZ > -10.0f);  // no energy injection
}

/// Mechanical energy of the rig (kg.cm^2/s^2): kinetic energy of translation and of rotation (with
/// the inertia Cyphys computed for each body) and potential energy, all read from Cyphys.
double mechanicalEnergy(const Scene& s) {
    double e = 0.0;
    for (cysokl::u32 k = 0; k < s.rig.bodyCount(); ++k) {
        const cyphys::BodyId id = s.rig.body(k);
        const cyskalyr::WorldRigidTransform pose = s.world.getBodyTransform(id);
        const cyskalyr::Vec3 v = s.world.getBodyLinearVelocity(id);
        const cyskalyr::Vec3 w = cyskalyr::inverseRotate(pose.rotation, s.world.getBodyAngularVelocity(id));  // body frame
        const cyskalyr::Mat3 inertia = cyskalyr::inverse(s.world.bodies().localInvInertia[id.index]);  // kg.cm^2
        const double m = kBones[k].mass;
        e += 0.5 * m * static_cast<double>(dot(v, v)) + 0.5 * static_cast<double>(dot(w, inertia * w)) -
             m * static_cast<double>(s.world.gravity().z) * pose.translation.z;
    }
    return e;
}

void testLimpDrop() {
    CYK_SECTION("limp ragdoll dropped on the ground: no energy injection, at rest at the end");
    for (int motors = 0; motors < 2; ++motors) {
        Scene s(true);
        CYK_CHECK(s.rig.create(s.world, s.joints, s.skel, kBones, s.charWorld, s.pose) == Status::Ok);
        const PhysicalProfile limp = PhysicalProfile::makeLimp(s.skel);
        std::vector<JointDriveTarget> drives(s.rig.bodyCount());
        limp.buildDrives(s.rig, s.pose, nullptr, 1.0f, 1.0f, drives);
        s.rig.writeDrives(drives);
        s.rig.setMotorsEnabled(motors != 0);
        std::vector<PhysicsBodyState> bodies(s.rig.bodyCount());
        const double e0 = mechanicalEnergy(s);
        double eMax = e0, eMin = e0, climb = 0.0;
        float maxZ = 0.0f, restSpeed = 0.0f;
        for (int i = 0; i < 300; ++i) {
            s.rig.step(s.world, kDt, 4);
            s.rig.readBodies(bodies);
            const double e = mechanicalEnergy(s);
            eMax = std::max(eMax, e);
            climb = std::max(climb, e - eMin);
            eMin = std::min(eMin, e);
            for (cysokl::u32 k = 0; k < s.rig.bodyCount(); ++k) {
                if (i > 120) {
                    maxZ = std::max(maxZ, bodies[k].pose.translation.z);
                }
                if (i >= 240) {  // the last second
                    restSpeed = std::max(restSpeed, length(s.world.getBodyLinearVelocity(s.rig.body(k))));
                }
            }
        }
        const cyskalyr::Vec3 pelvis = bodies[0].pose.translation;
        std::printf("  motors=%d: energy %.3g -> %.3g (max %.4g x E0, largest climb %.2g x E0), after 2 s max body height %.1f cm,\n"
                    "            last second max centre speed %.1f cm/s, pelvis (%.1f %.1f %.1f) cm\n",
                    motors, e0, eMin, eMax / e0, climb / e0, maxZ, restSpeed, pelvis.x, pelvis.y, pelvis.z);
        if (motors == 0) {
            // Motors off: the bridge applies nothing during a step, so nothing may add energy.
            // (While the bodies hit the ground, Cyphys' contacts give back up to ~8 % of E0 for a
            // few frames; the total still never exceeds E0.)
            CYK_CHECK(eMax <= e0 * 1.001);
        }
        CYK_CHECK(eMin < e0 * 0.2);     // the fall happened (most of the energy is gone)
        CYK_CHECK(maxZ < 100.0f);
        CYK_CHECK(restSpeed < 100.0f);  // at rest in the last second (cm/s)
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
