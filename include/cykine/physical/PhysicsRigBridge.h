// CyKine — Physics-engine agnostic articulated rig bridge (implemented by
// CyKine::CyphysBridge on Cyphys::Runtime, or by any other physics engine).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// One rigid body per simulated bone; bodies are expressed in world space with
// their origin at the bone origin. CyKine never steps the physics world: the
// host steps it (Cyphys / mock) between PhysicalAnimationController updates.
#pragma once

#include <cstdint>
#include <span>

#include "cykine/core/Types.h"

namespace cykine {

struct PhysicsBodyState {
    Vec3 position{};
    Quat rotation{};
    Vec3 linearVelocity{};
    Vec3 angularVelocity{};
    float mass = 1.0f;
};

enum class PhysicsBodyMode : uint8_t {
    Kinematic = 0,  // follows setKinematicTargets() exactly (animation driven)
    Dynamic = 1,    // simulated, joint motors track the drive targets
};

/// Per-joint motor target (joint = body relative to its parent body).
struct JointDriveTarget {
    Quat targetLocalRotation{};  // parent-relative target (the animated / IK pose)
    Vec3 targetAngularVelocity{};
    float stiffness = 0.0f;      // N.m / rad
    float damping = 0.0f;        // N.m.s / rad
    float maxTorque = 0.0f;      // N.m
    float physicsWeight = 1.0f;  // 0 = kinematic, 1 = fully simulated
};

class IPhysicsRigBridge {
public:
    virtual ~IPhysicsRigBridge() = default;

    virtual uint32_t bodyCount() const = 0;
    /// Skeleton bone simulated by `body`.
    virtual uint32_t bodyBone(uint32_t body) const = 0;
    /// Parent body index (-1 for the root body, usually the pelvis).
    virtual int32_t bodyParent(uint32_t body) const = 0;

    virtual void readBodies(std::span<PhysicsBodyState> out) const = 0;
    /// Kinematic targets (world transforms, one per body).
    virtual void setKinematicTargets(std::span<const Transform> worldTransforms, float dt) = 0;
    virtual void writeDrives(std::span<const JointDriveTarget> drives) = 0;
    virtual void setBodyMode(uint32_t body, PhysicsBodyMode mode) = 0;
    virtual void setMotorsEnabled(bool enabled) = 0;
    virtual void applyImpulse(uint32_t body, Vec3 impulse, Vec3 worldPoint) = 0;
    /// Places bodies (positions, rotations and velocities) instantly.
    virtual void teleport(std::span<const PhysicsBodyState> states) = 0;
    virtual Vec3 gravity() const = 0;
};

/// Reference PD controller (for bridges applying torques manually):
/// tau = k * log(target * current^-1) - d * (omega - omegaTarget), clamped to maxTorque.
inline Vec3 computePdTorque(Quat current, Vec3 angularVelocity, const JointDriveTarget& drive) {
    const Quat err = normalize(drive.targetLocalRotation * conjugate(alignHemisphere(current, drive.targetLocalRotation)));
    const Vec3 tau = quatToScaledAxis(err) * drive.stiffness - (angularVelocity - drive.targetAngularVelocity) * drive.damping;
    const float m = length(tau);
    return (drive.maxTorque > 0.0f && m > drive.maxTorque) ? tau * (drive.maxTorque / m) : tau;
}

/// Index of the body simulating `bone` (-1 if none).
inline int32_t findBodyForBone(const IPhysicsRigBridge& bridge, uint32_t bone) {
    for (uint32_t b = 0; b < bridge.bodyCount(); ++b) {
        if (bridge.bodyBone(b) == bone) {
            return static_cast<int32_t>(b);
        }
    }
    return -1;
}

}  // namespace cykine
