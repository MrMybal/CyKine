// CyKine — Ragdoll transitions and the physical animation controller.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/physical/RagdollTransition.h"
#include "core/Trace.h"

#include <algorithm>
#include <cyskalyr/core/Math.h>

#include "cykine/rigging/IkSolvers.h"

namespace cykine {

const char* toString(RagdollState state) {
    switch (state) {
        case RagdollState::Animated: return "Animated";
        case RagdollState::ActiveRagdoll: return "ActiveRagdoll";
        case RagdollState::FullRagdoll: return "FullRagdoll";
        case RagdollState::Resting: return "Resting";
        case RagdollState::GettingUp: return "GettingUp";
    }
    return "Unknown";
}

// --- RagdollTransition ---------------------------------------------------------------
Status RagdollTransition::create(const Skeleton& skeleton, const IPhysicsRigBridge& bridge,
                                 const RagdollTransitionSettings& settings, const AnimClip* faceUp,
                                 const AnimClip* faceDown) {
    if (settings.pelvis >= skeleton.boneCount() || settings.chest >= skeleton.boneCount() ||
        settings.head >= skeleton.boneCount()) {
        return Status::InvalidArgument;
    }
    skeleton_ = &skeleton;
    settings_ = settings;
    faceUp_ = faceUp;
    faceDown_ = faceDown;
    bodyOfBone_.assign(skeleton.boneCount(), -1);
    for (cysokl::u32 b = 0; b < bridge.bodyCount(); ++b) {
        if (bridge.bodyBone(b) < skeleton.boneCount()) {
            bodyOfBone_[bridge.bodyBone(b)] = static_cast<cysokl::i32>(b);
        }
    }
    if (bodyOfBone_[settings.pelvis] < 0 || bodyOfBone_[settings.chest] < 0 || bodyOfBone_[settings.head] < 0) {
        return Status::InvalidArgument;
    }
    Status s = sampler_.create(skeleton);
    if (failed(s) || failed(s = inertializer_.create(skeleton.boneCount())) || failed(s = physicsPose_.create(skeleton)) ||
        failed(s = clipPose_.create(skeleton)) || failed(s = displayed_.create(skeleton)) ||
        failed(s = model_.create(skeleton))) {
        return s;
    }
    physicsPose_.setBind(skeleton);
    displayed_.setBind(skeleton);
    state_ = RagdollState::Animated;
    physicsWeight_ = 0.0f;
    stiffness_ = 1.0f;
    return Status::Ok;
}

void RagdollTransition::requestActiveRagdoll() {
    if (state_ == RagdollState::Animated || state_ == RagdollState::GettingUp) {
        state_ = RagdollState::ActiveRagdoll;
        inertializer_.cancel();
        stiffness_ = 1.0f;
    }
}

void RagdollTransition::requestFullRagdoll() {
    if (state_ != RagdollState::FullRagdoll && state_ != RagdollState::Resting) {
        if (state_ == RagdollState::Animated || state_ == RagdollState::GettingUp) {
            physicsWeight_ = 1.0f;
        }
        state_ = RagdollState::FullRagdoll;
        restTimer_ = 0.0f;
        inertializer_.cancel();
    }
}

void RagdollTransition::requestAnimated() {
    if (state_ == RagdollState::ActiveRagdoll || state_ == RagdollState::FullRagdoll || state_ == RagdollState::Resting) {
        pendingRecover_ = true;
    }
}

void RagdollTransition::bodiesToLocal(std::span<const PhysicsBodyState> bodies, const LocalPose& animated,
                                      const cyskalyr::Transform& world, LocalPose& out) {
    const cyskalyr::Transform toModel = cyskalyr::inverse(world);
    const cysokl::u32 n = skeleton_->boneCount();
    for (cysokl::u32 i = 0; i < n; ++i) {
        const cysokl::i16 p = skeleton_->parent(i);
        const cysokl::i32 body = bodyOfBone_[i];
        if (body >= 0 && static_cast<cysokl::u32>(body) < bodies.size()) {
            const PhysicsBodyState& b = bodies[static_cast<cysokl::u32>(body)];
            model_[i] = (toModel * b.pose.toTransform()).toMat3x4();
        } else {
            const cyskalyr::Mat3x4 l = animated.get(i).toMat3x4();
            model_[i] = p < 0 ? l : ((model_[static_cast<cysokl::u32>(p)]) * l);
        }
        const cyskalyr::Mat3x4 rel = p < 0 ? model_[i] : ((affineInverseOrZero(model_[static_cast<cysokl::u32>(p)])) * model_[i]);
        cyskalyr::Transform t = cyskalyr::decompose(rel).transform;
        t.scale = animated.get(i).scale;
        out.set(i, t);
    }
}

void RagdollTransition::beginGetUp(std::span<const PhysicsBodyState> bodies, const LocalPose& animated,
                                   cyskalyr::Transform& world) {
    const cyskalyr::Vec3 up = cyskalyr::normalizeOr(rotate(world.rotation, cyskalyr::Vec3::up()), kNormalizeFallback, kUnitEpsilon);
    const PhysicsBodyState& pelvis = bodies[static_cast<cysokl::u32>(bodyOfBone_[settings_.pelvis])];
    const PhysicsBodyState& chest = bodies[static_cast<cysokl::u32>(bodyOfBone_[settings_.chest])];
    const PhysicsBodyState& head = bodies[static_cast<cysokl::u32>(bodyOfBone_[settings_.head])];
    const cyskalyr::Vec3 chestFwd = rotate(chest.pose.rotation, settings_.chestForwardLocal);
    side_ = dot(chestFwd, up) >= 0.0f ? GetUpSide::FaceUp : GetUpSide::FaceDown;
    const AnimClip* clip = side_ == GetUpSide::FaceUp ? faceUp_ : faceDown_;
    if (clip == nullptr) {
        clip = side_ == GetUpSide::FaceUp ? faceDown_ : faceUp_;
    }
    if (clip == nullptr) {
        state_ = RagdollState::Resting;
        return;
    }
    // Align the character root with the lying body: yaw from pelvis->head, position under the pelvis.
    sampler_.sample(*clip, 0.0f, clipPose_, true);
    localToModel(*skeleton_, clipPose_, model_);
    const cyskalyr::Vec3 clipPelvis = model_.position(settings_.pelvis);
    const cyskalyr::Vec3 clipHead = model_.position(settings_.head);
    const cyskalyr::Quat upRot = cyskalyr::Quat::fromTo(cyskalyr::Vec3::up(), up);
    const cyskalyr::Vec3 dirClip = rotate(upRot, cyskalyr::normalizeOr(projectOnPlane(clipHead - clipPelvis, cyskalyr::Vec3::up()), cyskalyr::Vec3::forward(), kLengthEpsilon));
    const cyskalyr::Vec3 dirPhys = cyskalyr::normalizeOr(projectOnPlane(head.pose.translation - pelvis.pose.translation, up), dirClip, kLengthEpsilon);
    cyskalyr::Transform aligned;
    aligned.rotation = cyskalyr::normalizeOr(cyskalyr::Quat::fromTo(dirClip, dirPhys) * upRot, cyskalyr::Quat::identity(), kUnitEpsilon);
    const cyskalyr::Vec3 clipPelvisGround = rotate(aligned.rotation, projectOnPlane(clipPelvis, cyskalyr::Vec3::up()));
    aligned.translation = projectOnPlane(pelvis.pose.translation - clipPelvisGround, up) + up * dot(world.translation, up);
    world = aligned;
    // Seed the inertializer with the exact physical pose expressed in the new root frame.
    bodiesToLocal(bodies, animated, world, physicsPose_);
    inertializer_.startFromPose(physicsPose_, clipPose_, settings_.getUpBlendTime);
    clipTime_ = 0.0f;
    state_ = RagdollState::GettingUp;
    getUpStarted_ = true;
    physicsWeight_ = 0.0f;
    stiffness_ = 1.0f;
}

void RagdollTransition::update(float dt, std::span<const PhysicsBodyState> bodies, const LocalPose& animated,
                               cyskalyr::Transform& world, LocalPose& out) {
    CYKINE_TRACE_SCOPE("CyKine.RagdollTransition::update");
    getUpStarted_ = false;
    if (state_ != RagdollState::Animated && state_ != RagdollState::GettingUp) {
        bodiesToLocal(bodies, animated, world, physicsPose_);
    }
    if (pendingRecover_) {
        pendingRecover_ = false;
        inertializer_.startFromPose(displayed_, animated, settings_.recoverBlendTime);
        state_ = RagdollState::Animated;
        physicsWeight_ = 0.0f;
        stiffness_ = 1.0f;
    }
    switch (state_) {
        case RagdollState::Animated:
            physicsWeight_ = 0.0f;
            if (inertializer_.active()) {
                inertializer_.apply(animated, dt, out);
            } else {
                out.copyFrom(animated);
            }
            break;
        case RagdollState::ActiveRagdoll:
            physicsWeight_ = std::min(1.0f, physicsWeight_ + (settings_.activeBlendIn > 0.0f ? dt / settings_.activeBlendIn : 1.0f));
            stiffness_ = 1.0f;
            blendPoses(animated, physicsPose_, physicsWeight_, out);
            break;
        case RagdollState::FullRagdoll:
        case RagdollState::Resting: {
            physicsWeight_ = std::min(1.0f, physicsWeight_ + (settings_.activeBlendIn > 0.0f ? dt / settings_.activeBlendIn : 1.0f));
            stiffness_ = std::max(0.0f, stiffness_ - (settings_.limpBlend > 0.0f ? dt / settings_.limpBlend : 1.0f));
            blendPoses(animated, physicsPose_, physicsWeight_, out);
            float maxSpeed = 0.0f;
            for (const PhysicsBodyState& b : bodies) {
                maxSpeed = std::max(maxSpeed, length(b.linearVelocity));
            }
            restTimer_ = maxSpeed < settings_.restVelocity ? restTimer_ + dt : 0.0f;
            if (restTimer_ >= settings_.restTime && stiffness_ <= 0.0f) {
                state_ = RagdollState::Resting;
                beginGetUp(bodies, animated, world);
                if (state_ == RagdollState::GettingUp) {
                    inertializer_.apply(clipPose_, 0.0f, out);  // == physics pose (zero pop)
                }
            }
            break;
        }
        case RagdollState::GettingUp: {
            const AnimClip* clip = side_ == GetUpSide::FaceUp ? (faceUp_ != nullptr ? faceUp_ : faceDown_)
                                                              : (faceDown_ != nullptr ? faceDown_ : faceUp_);
            clipTime_ += dt;
            sampler_.sample(*clip, std::min(clipTime_, clip->duration()), clipPose_, true);
            inertializer_.apply(clipPose_, dt, out);
            if (clipTime_ >= clip->duration()) {
                state_ = RagdollState::Animated;
                inertializer_.startFromPose(out, animated, settings_.recoverBlendTime);
            }
            break;
        }
    }
    displayed_.copyFrom(out);
}

// --- PhysicalAnimationController ---------------------------------------------------------
Status PhysicalAnimationController::create(const Skeleton& skeleton, IPhysicsRigBridge& bridge,
                                           const PhysicalCharacterDesc& desc, const PhysicalControllerSettings& settings,
                                           const AnimClip* faceUp, const AnimClip* faceDown) {
    skeleton_ = &skeleton;
    bridge_ = &bridge;
    desc_ = desc;
    settings_ = settings;
    active_ = PhysicalProfile::makeActive(skeleton);
    limp_ = PhysicalProfile::makeLimp(skeleton);
    blended_ = active_;
    Status s = balance_.create(settings.balance);
    if (failed(s)) {
        return s;
    }
    ReflexBones rb;
    rb.leftShoulder = desc.leftArm[0];
    rb.rightShoulder = desc.rightArm[0];
    rb.leftHand = desc.leftArm[2];
    rb.rightHand = desc.rightArm[2];
    rb.neck = desc.neck;
    rb.head = desc.head;
    if (failed(s = reflexes_.create(skeleton, rb, settings.reflex))) {
        return s;
    }
    RagdollTransitionSettings ts = settings.transition;
    ts.pelvis = desc.pelvis;
    ts.chest = desc.chest;
    ts.head = desc.head;
    if (failed(s = transition_.create(skeleton, bridge, ts, faceUp, faceDown))) {
        return s;
    }
    bodies_.assign(bridge.bodyCount(), PhysicsBodyState{});
    drives_.assign(bridge.bodyCount(), JointDriveTarget{});
    kinematic_.assign(bridge.bodyCount(), cyskalyr::RigidTransform{});
    for (int i = 0; i < 2; ++i) {
        footBody_[i] = findBodyForBone(bridge, desc.legs[i].ankle);
    }
    shoulderBody_[0] = findBodyForBone(bridge, desc.leftArm[0]);
    shoulderBody_[1] = findBodyForBone(bridge, desc.rightArm[0]);
    if (footBody_[0] < 0 || footBody_[1] < 0 || shoulderBody_[0] < 0 || shoulderBody_[1] < 0) {
        return Status::InvalidArgument;
    }
    if (failed(s = target_.create(skeleton)) || failed(s = previousTarget_.create(skeleton)) ||
        failed(s = model_.create(skeleton))) {
        return s;
    }
    previousTargetValid_ = false;
    modesApplied_ = false;
    return Status::Ok;
}

void PhysicalAnimationController::onHit(cysokl::u32 bone, cyskalyr::Vec3 impulse, cyskalyr::Vec3 worldPoint) {
    const cysokl::i32 body = findBodyForBone(*bridge_, bone);
    if (body >= 0) {
        transition_.requestActiveRagdoll();
        applyModes(transition_.state());
        bridge_->applyImpulse(static_cast<cysokl::u32>(body), impulse, worldPoint);
    }
    reflexes_.onHit(bone, impulse);
}

void PhysicalAnimationController::applyModes(RagdollState state) {
    if (modesApplied_ && state == appliedState_) {
        return;
    }
    const bool dynamic = state == RagdollState::ActiveRagdoll || state == RagdollState::FullRagdoll ||
                         state == RagdollState::Resting;
    for (cysokl::u32 b = 0; b < bridge_->bodyCount(); ++b) {
        bridge_->setBodyMode(b, dynamic ? PhysicsBodyMode::Dynamic : PhysicsBodyMode::Kinematic);
    }
    bridge_->setMotorsEnabled(state == RagdollState::ActiveRagdoll || state == RagdollState::FullRagdoll);
    if (state == RagdollState::ActiveRagdoll) {
        balance_.reset();
    }
    appliedState_ = state;
    modesApplied_ = true;
}

void PhysicalAnimationController::update(float dt, const LocalPose& animated, cyskalyr::Transform& world, LocalPose& displayed) {
    CYKINE_TRACE_SCOPE("CyKine.PhysicalAnimationController::update");
    bridge_->readBodies(bodies_);
    const cyskalyr::Vec3 gravity = bridge_->gravity();
    const float g = length(gravity);
    const cyskalyr::Vec3 up = g > 0.0f ? gravity * (-1.0f / g) : cyskalyr::Vec3::up();
    cyskalyr::Vec3 comVel{};
    const cyskalyr::Vec3 com = computeCenterOfMass(bodies_, &comVel);
    const cyskalyr::Transform toModel = cyskalyr::inverse(world);

    RagdollState state = transition_.state();
    // Balance + fall detection in active ragdoll.
    if (state == RagdollState::ActiveRagdoll && settings_.autoBalance) {
        const cyskalyr::Vec3 feet[2] = {bodies_[static_cast<cysokl::u32>(footBody_[0])].pose.translation,
                              bodies_[static_cast<cysokl::u32>(footBody_[1])].pose.translation};
        const cyskalyr::Quat rots[2] = {bodies_[static_cast<cysokl::u32>(footBody_[0])].pose.rotation,
                              bodies_[static_cast<cysokl::u32>(footBody_[1])].pose.rotation};
        const BalanceStatus& st = balance_.update(dt, com, comVel, gravity, feet, rots);
        const float comHeight = dot(com, up) - dot(st.polygon.origin, up);
        if (st.state == BalanceState::Falling && comHeight < settings_.limpComHeight) {
            transition_.requestFullRagdoll();
        }
    }
    const ReflexOutput& reflex = reflexes_.update(dt, balance_.status(), up,
                                                  bodies_[static_cast<cysokl::u32>(shoulderBody_[0])].pose.translation,
                                                  bodies_[static_cast<cysokl::u32>(shoulderBody_[1])].pose.translation,
                                                  rotate(world.rotation, cyskalyr::Vec3::forward()));

    // Target pose = animation, re-rooted on the physical pelvis, + IK (steps / catch-fall) + head reflex.
    target_.copyFrom(animated);
    if (state == RagdollState::ActiveRagdoll || state == RagdollState::FullRagdoll) {
        transition_.bodiesToLocal(bodies_, animated, world, target_);
        for (cysokl::u32 i = 0; i < skeleton_->boneCount(); ++i) {
            if (i != desc_.pelvis && skeleton_->parent(i) >= 0) {
                target_.setRotation(i, animated.rotation(i));
            }
        }
        localToModel(*skeleton_, target_, model_);
        const BalanceStatus& st = balance_.status();
        if (state == RagdollState::ActiveRagdoll && st.state != BalanceState::Falling) {
            // Wide recovery steps: lower the pelvis so the swing leg can reach the landing.
            if (st.steppingFoot >= 0) {
                const cyskalyr::Vec3 upModel = rotate(toModel.rotation, up);
                const FootDesc& leg = desc_.legs[static_cast<cysokl::u32>(st.steppingFoot)];
                const cyskalyr::Vec3 hip = model_.position(leg.hip);
                const cyskalyr::Vec3 landing = transformPoint(toModel, st.stepLanding);
                const float legLength = distance((skeleton_->bindModel(leg.hip)).translation(), (skeleton_->bindModel(leg.knee)).translation()) +
                                        distance((skeleton_->bindModel(leg.knee)).translation(), (skeleton_->bindModel(leg.ankle)).translation());
                const float lateral = length(projectOnPlane(landing - hip, upModel));
                const float reach = 0.97f * legLength;
                const float need = cyskalyr::sqrt(std::max(reach * reach - lateral * lateral, 900.0f)  /* (30 cm)^2 */);
                const float drop = cyskalyr::clamp(dot(hip - landing, upModel) - need, 0.0f, settings_.maxPelvisDrop);
                if (drop > 0.0f) {
                    setModelPosition(*skeleton_, target_, model_, desc_.pelvis, model_.position(desc_.pelvis) - upModel * drop);
                }
            }
            for (cysokl::u32 f = 0; f < 2; ++f) {
                const cyskalyr::Vec3 goal = static_cast<cysokl::i32>(f) == st.steppingFoot ? st.swingTarget : balance_.plantedFoot(f);
                TwoBoneIkSettings ik;
                ik.target = transformPoint(toModel, goal);
                const FootDesc& leg = desc_.legs[f];
                const cyskalyr::Vec3 knee = model_.position(leg.knee);
                ik.usePole = true;
                ik.pole = knee + rotate(toModel.rotation, rotate(world.rotation, cyskalyr::Vec3::forward())) * 50.0f;
                (void)solveTwoBoneIk(*skeleton_, target_, model_, leg.hip, leg.knee, leg.ankle, ik);
            }
        }
        if (reflex.catchFall) {
            const cysokl::u32* arms[2] = {desc_.leftArm, desc_.rightArm};
            const cyskalyr::Vec3 goals[2] = {reflex.leftHandTarget, reflex.rightHandTarget};
            for (cysokl::u32 a = 0; a < 2; ++a) {
                TwoBoneIkSettings ik;
                ik.target = transformPoint(toModel, goals[a]);
                (void)solveTwoBoneIk(*skeleton_, target_, model_, arms[a][0], arms[a][1], arms[a][2], ik);
            }
        }
        if (reflex.headProtect) {
            target_.setRotation(desc_.head, cyskalyr::normalizeOr(target_.rotation(desc_.head) * reflex.headOffset, cyskalyr::Quat::identity(), kUnitEpsilon));
        }
    }

    // Drives (active profile faded toward limp by the transition stiffness).
    PhysicalProfile::blend(limp_, active_, transition_.stiffness(), blended_);
    blended_.buildDrives(*bridge_, target_, reflex.stiffnessScale, 1.0f, 1.0f, drives_);
    // Feed-forward: target angular velocity from the target pose motion (reduces PD lag).
    if (previousTargetValid_ && dt > 0.0f) {
        for (cysokl::u32 b = 0; b < bridge_->bodyCount(); ++b) {
            const cysokl::u32 bone = bridge_->bodyBone(b);
            const cyskalyr::Quat q0 = previousTarget_.rotation(bone);
            const cyskalyr::Quat q1 = alignHemisphere(target_.rotation(bone), q0);
            drives_[b].targetAngularVelocity = cyskalyr::rotationVector(cyskalyr::normalizeOr(q1 * conjugate(q0), cyskalyr::Quat::identity(), kUnitEpsilon)) * (1.0f / dt);
        }
    }
    previousTarget_.copyFrom(target_);
    previousTargetValid_ = state == RagdollState::ActiveRagdoll;
    bridge_->writeDrives(drives_);

    transition_.update(dt, bodies_, animated, world, displayed);
    state = transition_.state();
    applyModes(state);
    if (state == RagdollState::Animated || state == RagdollState::GettingUp) {
        // Kinematic bodies follow the displayed pose.
        localToModel(*skeleton_, displayed, model_);
        for (cysokl::u32 b = 0; b < bridge_->bodyCount(); ++b) {
            const cyskalyr::Transform m = cyskalyr::decompose(model_[bridge_->bodyBone(b)]).transform;
            kinematic_[b] = cyskalyr::rigidPart(world * cyskalyr::Transform{m.translation, m.rotation, {1, 1, 1}});
        }
        bridge_->setKinematicTargets(kinematic_, dt);
    }
}

}  // namespace cykine
