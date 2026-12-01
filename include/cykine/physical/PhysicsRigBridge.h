// CyKine — Physics-engine agnostic articulated rig bridge (implemented by
// CyKine::CyphysBridge on Cyphys::Runtime, or by any other physics engine).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// One rigid body per simulated bone; bodies are expressed in world space with
// their origin at the bone origin. CyKine never steps the physics world: the
// host steps it (Cyphys / mock) between PhysicalAnimationController updates.
#pragma once

#include <cyskalyr/linear/RigidTransform.h>
#include <cysokl/types/Primitives.h>
#include <span>

#include "cykine/core/Types.h"

namespace cykine {

struct PhysicsBodyState {
    cyskalyr::RigidTransform pose{};  // world pose of the bone origin (a body has no scale)
    cyskalyr::Vec3 linearVelocity{};  // of the bone origin
    cyskalyr::Vec3 angularVelocity{};
    float mass = 1.0f;
};

enum class PhysicsBodyMode : cysokl::u8 {
    Kinematic = 0,  // follows setKinematicTargets() exactly (animation driven)
    Dynamic = 1,    // simulated, joint motors track the drive targets
};

/// Per-joint motor target (joint = body relative to its parent body).
struct JointDriveTarget {
    cyskalyr::Quat targetLocalRotation{};  // parent-relative target (the animated / IK pose)
    cyskalyr::Vec3 targetAngularVelocity{};
    float stiffness = 0.0f;      // kg.cm^2 / s^2 / rad (1 N.m / rad = 1e4)
    float damping = 0.0f;        // kg.cm^2 / s / rad
    float maxTorque = 0.0f;      // kg.cm^2 / s^2 (1 N.m = 1e4)
    float physicsWeight = 1.0f;  // 0 = kinematic, 1 = fully simulated
};

class IPhysicsRigBridge {
public:
    virtual ~IPhysicsRigBridge() = default;

    virtual cysokl::u32 bodyCount() const = 0;
    /// Skeleton bone simulated by `body`.
    virtual cysokl::u32 bodyBone(cysokl::u32 body) const = 0;
    /// Parent body index (-1 for the root body, usually the pelvis).
    virtual cysokl::i32 bodyParent(cysokl::u32 body) const = 0;

    virtual void readBodies(std::span<PhysicsBodyState> out) const = 0;
    /// Kinematic targets (world poses of the bone origins, one per body).
    virtual void setKinematicTargets(std::span<const cyskalyr::RigidTransform> worldPoses, float dt) = 0;
    virtual void writeDrives(std::span<const JointDriveTarget> drives) = 0;
    virtual void setBodyMode(cysokl::u32 body, PhysicsBodyMode mode) = 0;
    virtual void setMotorsEnabled(bool enabled) = 0;
    virtual void applyImpulse(cysokl::u32 body, cyskalyr::Vec3 impulse, cyskalyr::Vec3 worldPoint) = 0;
    /// Places bodies (positions, rotations and velocities) instantly.
    virtual void teleport(std::span<const PhysicsBodyState> states) = 0;
    virtual cyskalyr::Vec3 gravity() const = 0;
};

/// Reference PD controller (for bridges applying torques manually):
/// tau = k * log(target * current^-1) - d * (omega - omegaTarget), clamped to maxTorque.
inline cyskalyr::Vec3 computePdTorque(cyskalyr::Quat current, cyskalyr::Vec3 angularVelocity, const JointDriveTarget& drive) {
    const cyskalyr::Quat err = cyskalyr::normalizeOr(drive.targetLocalRotation * conjugate(alignHemisphere(current, drive.targetLocalRotation)), cyskalyr::Quat::identity(), kUnitEpsilon);
    const cyskalyr::Vec3 tau = cyskalyr::rotationVector(err) * drive.stiffness - (angularVelocity - drive.targetAngularVelocity) * drive.damping;
    const float m = length(tau);
    return (drive.maxTorque > 0.0f && m > drive.maxTorque) ? tau * (drive.maxTorque / m) : tau;
}

/// Index of the body simulating `bone` (-1 if none).
inline cysokl::i32 findBodyForBone(const IPhysicsRigBridge& bridge, cysokl::u32 bone) {
    for (cysokl::u32 b = 0; b < bridge.bodyCount(); ++b) {
        if (bridge.bodyBone(b) == bone) {
            return static_cast<cysokl::i32>(b);
        }
    }
    return -1;
}

}  // namespace cykine
