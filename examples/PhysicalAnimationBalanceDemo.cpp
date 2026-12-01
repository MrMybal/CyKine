// CyKine example — Euphoria-like balance, reflexes and seamless get-up.
//  * Always: a standalone linear-inverted-pendulum walkthrough of
//    BalanceController (capture point, recovery step) and ReflexBehaviors.
//  * With CYKINE_ENABLE_CYPHYS=ON: a full active ragdoll on Cyphys::Runtime
//    through CyKine::CyphysBridge + PhysicalAnimationController.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cyskalyr/core/Math.h>
#include <cstdio>
#include <memory>
#include <vector>

#include "TestRig.h"
#include "cykine/CyKine.h"
#include "cykine/physical/BalanceController.h"
#include "cykine/physical/RagdollTransition.h"
#include "cykine/physical/ReflexBehaviors.h"

#if CYKINE_EXAMPLE_WITH_CYPHYS
#include <cyphys/collision/Primitives.h>

#include "cykine/bridge/CyphysBridge.h"
#endif

using namespace cykine;
using namespace cyktest;

namespace {

void standaloneBalance() {
    std::printf("== Standalone balance walkthrough (LIPM) ==\n");
    BalanceSettings bs;
    bs.stepDuration = 0.2f;
    BalanceController balance;
    (void)balance.create(bs);
    cyskalyr::Vec3 feet[2] = {authoredPoint(0.1f, 0.05f, 0.0f), authoredPoint(-0.1f, 0.05f, 0.0f)};
    const cyskalyr::Quat rots[2] = {cyskalyr::Quat::identity(), cyskalyr::Quat::identity()};
    cyskalyr::Vec3 com = authoredPoint(0.0f, 0.95f, 0.0f);
    cyskalyr::Vec3 vel = authoredPoint(0.55f, 0.0f, 0.0f);  // lateral push (cm/s, toward the left)
    const float dt = 1.0f / 120.0f;
    const float w0 = cyskalyr::sqrt(981.0f / 90.0f);
    BalanceState last = BalanceState::Balanced;
    for (int i = 0; i < 240; ++i) {
        const BalanceStatus& st = balance.update(dt, com, vel, {0, 0, -981.0f}, feet, rots);
        if (st.steppingFoot >= 0) {
            feet[st.steppingFoot] = st.swingTarget;  // ideal tracking of the swing foot
        }
        // LIPM: the center of pressure is the capture point clamped to the support polygon.
        const cyskalyr::Vec2 cp = st.polygon.project(st.capturePoint);
        const cyskalyr::Vec3 cop = st.polygon.unproject(st.polygon.closestPoint(cp));
        const cyskalyr::Vec3 acc = (cyskalyr::Vec3{com.x, com.y, 0} - cyskalyr::Vec3{cop.x, cop.y, 0}) * (w0 * w0);
        vel += acc * dt;
        com += cyskalyr::Vec3{vel.x, vel.y, 0} * dt;
        if (st.state != last || i % 40 == 0) {
            std::printf("  t=%.3fs state=%d margin=%+.2f cm cp.y=%.2f com.y=%.2f v=%.2f cm/s steps=%u\n",
                        static_cast<float>(i) * dt, static_cast<int>(st.state), st.margin, st.capturePoint.y, com.y,
                        vel.y, st.stepsTaken);
            last = st.state;
        }
    }
    ReflexBehaviors reflex;
    const Skeleton skel = makeHumanoid();
    ReflexBones rb{kLUpperArm, kRUpperArm, kLHand, kRHand, kNeck, kHead};
    (void)reflex.create(skel, rb);
    reflex.onHit(kChest, authoredPoint(30, 0, 0));  // kg.cm/s
    BalanceStatus falling;
    falling.state = BalanceState::Falling;
    falling.fallDirection = cyskalyr::Vec3::forward();
    const ReflexOutput& out = reflex.update(1.0f / 60.0f, falling, cyskalyr::Vec3::up(), authoredPoint(0.2f, 1.4f, 0), authoredPoint(-0.2f, 1.4f, 0),
                                             cyskalyr::Vec3::forward());
    std::printf("  hit chest -> stiffness chest %.2f, neck %.2f | falling forward -> catch-fall hands at x=%.1f cm, "
                "head stiffness x%.1f\n",
                reflex.stiffnessScale(kChest), reflex.stiffnessScale(kNeck), out.leftHandTarget.x,
                reflex.stiffnessScale(kHead));
}

#if CYKINE_EXAMPLE_WITH_CYPHYS
void cyphysRagdoll() {
    std::printf("== Active ragdoll on Cyphys::Runtime ==\n");
    cyphys::PhysicsWorld world;
    cyphys::JointManager joints(world);
    cyphys::BodyDesc ground;
    ground.motionType = cyphys::MotionType::Static;
    ground.shape = std::make_shared<cyphys::BoxShape>(cyskalyr::Vec3{5000.0f, 5000.0f, 50.0f});  // top face at z = 0
    ground.transform = cyskalyr::WorldRigidTransform::fromTranslation(cyskalyr::DVec3{0.0, 0.0, -50.0});
    (void)world.createBody(ground);
    const Skeleton skel = makeHumanoid();
    LocalPose pose, displayed;
    (void)pose.create(skel);
    (void)displayed.create(skel);
    pose.setBind(skel);
    // Bone, mass (kg), capsule radius (cm).
    const bridge::CyphysRigBone bones[] = {{kPelvis, 11, 12.0f}, {kSpine, 6, 10.0f},     {kChest, 11, 12.0f},
                                           {kNeck, 1.5f, 5.0f}, {kHead, 5, 10.0f},      {kLUpperArm, 2.2f, 5.0f},
                                           {kLForeArm, 1.4f, 4.0f}, {kLHand, 0.5f, 4.0f}, {kRUpperArm, 2.2f, 5.0f},
                                           {kRForeArm, 1.4f, 4.0f}, {kRHand, 0.5f, 4.0f}, {kLThigh, 8.5f, 7.0f},
                                           {kLCalf, 4, 5.0f},   {kLFoot, 1.2f, 4.0f}, {kRThigh, 8.5f, 7.0f},
                                           {kRCalf, 4, 5.0f},   {kRFoot, 1.2f, 4.0f}};
    bridge::CyphysRigBridge rig;
    cyskalyr::Transform charWorld{};
    if (failed(rig.create(world, joints, skel, bones, charWorld, pose))) {
        std::printf("  bridge creation failed\n");
        return;
    }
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
    if (failed(ctl.create(skel, rig, d, PhysicalControllerSettings{}, nullptr, nullptr))) {
        std::printf("  controller creation failed\n");
        return;
    }
    const float dt = 1.0f / 60.0f;
    for (int i = 0; i < 240; ++i) {
        if (i == 30) {
            ctl.onHit(kChest, cyskalyr::Vec3{4000.0f, 0, 0}, cyskalyr::Vec3{0, 0, 140.0f});  // 40 kg.m/s forward, at the chest
        }
        ctl.update(dt, pose, charWorld, displayed);
        rig.step(world, dt, 4);
        if (i % 30 == 0) {
            const PhysicsBodyState& pelvis = ctl.bodies()[0];
            std::printf("  t=%.2fs state=%-13s pelvis=(%.1f %.1f %.1f) cm\n", static_cast<float>(i) * dt,
                        toString(ctl.transition().state()), pelvis.pose.translation.x, pelvis.pose.translation.y, pelvis.pose.translation.z);
        }
    }
}
#endif

}  // namespace

int main() {
    standaloneBalance();
#if CYKINE_EXAMPLE_WITH_CYPHYS
    cyphysRagdoll();
#else
    std::printf("(Configure with -DCYKINE_ENABLE_CYPHYS=ON to run the Cyphys active ragdoll part.)\n");
#endif
    return 0;
}
