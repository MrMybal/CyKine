// CyKine — Seamless Animation <-> ActiveRagdoll <-> FullRagdoll <-> GetUp
// transitions (inertialized from the exact physical pose), plus the
// PhysicalAnimationController gluing profile + balance + reflexes + IK + bridge.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <vector>

#include "cykine/clip/AnimClip.h"
#include "cykine/clip/ClipSampler.h"
#include "cykine/graph/Inertializer.h"
#include "cykine/physical/BalanceController.h"
#include "cykine/physical/PhysicalProfile.h"
#include "cykine/physical/PhysicsRigBridge.h"
#include "cykine/physical/ReflexBehaviors.h"
#include "cykine/rigging/FootLock.h"
#include "cykine/skeleton/Pose.h"

namespace cykine {

enum class RagdollState : cysokl::u8 { Animated = 0, ActiveRagdoll, FullRagdoll, Resting, GettingUp };
enum class GetUpSide : cysokl::u8 { FaceUp = 0, FaceDown = 1 };

const char* toString(RagdollState state);

struct RagdollTransitionSettings {
    cysokl::u32 pelvis = 0;
    cysokl::u32 chest = 0;
    cysokl::u32 head = 0;
    cyskalyr::Vec3 chestForwardLocal{1, 0, 0};  // chest axis pointing out of the torso front (local)
    float activeBlendIn = 0.15f;      // physics weight ramp (Animated -> Active)
    float limpBlend = 0.25f;          // stiffness ramp to zero (Active -> Full ragdoll)
    float restVelocity = 20.0f;       // cm/s: every body slower than this...
    float restTime = 0.4f;            // ...during this long -> resting
    float getUpBlendTime = 0.6f;      // inertialization physics pose -> get-up clip
    float recoverBlendTime = 0.3f;    // inertialization physics pose -> animation
};

class RagdollTransition {
public:
    Status create(const Skeleton& skeleton, const IPhysicsRigBridge& bridge, const RagdollTransitionSettings& settings,
                  const AnimClip* getUpFaceUp, const AnimClip* getUpFaceDown);

    void requestActiveRagdoll();
    void requestFullRagdoll();
    /// Seamless return to the animation (inertialized from the displayed pose).
    void requestAnimated();

    /// bodies: current physics states (world). animated: animation pose.
    /// characterWorld is re-aligned on the pelvis when a get-up starts. Zero allocation.
    void update(float dt, std::span<const PhysicsBodyState> bodies, const LocalPose& animated,
                cyskalyr::Transform& characterWorld, LocalPose& out);

    RagdollState state() const { return state_; }
    GetUpSide getUpSide() const { return side_; }
    float physicsWeight() const { return physicsWeight_; }
    float stiffness() const { return stiffness_; }
    bool getUpStartedThisFrame() const { return getUpStarted_; }
    const LocalPose& physicsPose() const { return physicsPose_; }
    /// Physics pose (bodies) expressed in `characterWorld` space.
    void bodiesToLocal(std::span<const PhysicsBodyState> bodies, const LocalPose& animated,
                       const cyskalyr::Transform& characterWorld, LocalPose& out);

private:
    void beginGetUp(std::span<const PhysicsBodyState> bodies, const LocalPose& animated, cyskalyr::Transform& characterWorld);

    const Skeleton* skeleton_ = nullptr;
    RagdollTransitionSettings settings_{};
    std::vector<cysokl::i32> bodyOfBone_;
    const AnimClip* faceUp_ = nullptr;
    const AnimClip* faceDown_ = nullptr;
    ClipSampler sampler_;
    Inertializer inertializer_;
    LocalPose physicsPose_;
    LocalPose clipPose_;
    LocalPose displayed_;
    ModelPose model_;
    RagdollState state_ = RagdollState::Animated;
    GetUpSide side_ = GetUpSide::FaceUp;
    float physicsWeight_ = 0.0f;
    float stiffness_ = 1.0f;
    float restTimer_ = 0.0f;
    float clipTime_ = 0.0f;
    bool getUpStarted_ = false;
    bool pendingRecover_ = false;
};

// ---------------------------------------------------------------------------
// High-level glue: profile + balance + reflexes + IK + transitions + bridge.
// ---------------------------------------------------------------------------
struct PhysicalCharacterDesc {
    cysokl::u32 pelvis = 0;
    cysokl::u32 chest = 0;
    cysokl::u32 neck = 0;
    cysokl::u32 head = 0;
    FootDesc legs[2]{};
    cysokl::u32 leftArm[3] = {0, 0, 0};   // upper arm, forearm, hand
    cysokl::u32 rightArm[3] = {0, 0, 0};
};

struct PhysicalControllerSettings {
    BalanceSettings balance{};
    ReflexSettings reflex{};
    RagdollTransitionSettings transition{};
    float limpComHeight = 55.0f;  // falling: switch to full ragdoll when the CoM drops below this
    float maxPelvisDrop = 30.0f;  // pelvis lowering allowed for wide recovery steps
    bool autoBalance = true;      // recovery steps while in active ragdoll
};

class PhysicalAnimationController {
public:
    Status create(const Skeleton& skeleton, IPhysicsRigBridge& bridge, const PhysicalCharacterDesc& desc,
                  const PhysicalControllerSettings& settings, const AnimClip* getUpFaceUp,
                  const AnimClip* getUpFaceDown);

    /// Applies an impulse through the bridge, triggers the localized hit
    /// reaction and switches to active ragdoll.
    void onHit(cysokl::u32 bone, cyskalyr::Vec3 impulse, cyskalyr::Vec3 worldPoint);
    void goLimp() { transition_.requestFullRagdoll(); }
    void recover() { transition_.requestAnimated(); }

    /// One control step (call before stepping the physics world). Zero allocation.
    void update(float dt, const LocalPose& animated, cyskalyr::Transform& characterWorld, LocalPose& displayed);

    RagdollTransition& transition() { return transition_; }
    const BalanceController& balance() const { return balance_; }
    const ReflexBehaviors& reflexes() const { return reflexes_; }
    const PhysicalProfile& activeProfile() const { return active_; }
    std::span<const JointDriveTarget> drives() const { return drives_; }
    std::span<const PhysicsBodyState> bodies() const { return bodies_; }
    const LocalPose& targetPose() const { return target_; }

private:
    void applyModes(RagdollState state);

    const Skeleton* skeleton_ = nullptr;
    IPhysicsRigBridge* bridge_ = nullptr;
    PhysicalCharacterDesc desc_{};
    PhysicalControllerSettings settings_{};
    PhysicalProfile active_;
    PhysicalProfile limp_;
    PhysicalProfile blended_;
    BalanceController balance_;
    ReflexBehaviors reflexes_;
    RagdollTransition transition_;
    std::vector<PhysicsBodyState> bodies_;
    std::vector<JointDriveTarget> drives_;
    std::vector<cyskalyr::RigidTransform> kinematic_;
    cysokl::i32 footBody_[2] = {-1, -1};
    cysokl::i32 shoulderBody_[2] = {-1, -1};
    LocalPose target_;
    LocalPose previousTarget_;
    bool previousTargetValid_ = false;
    ModelPose model_;
    RagdollState appliedState_ = RagdollState::Animated;
    bool modesApplied_ = false;
};

}  // namespace cykine
