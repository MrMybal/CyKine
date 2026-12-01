// CyKine — Per-bone physical drive profile (PD stiffness / damping / max torque /
// physics weight), body regions, presets and drive target generation.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/physical/PhysicsRigBridge.h"
#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

enum class BodyRegion : uint8_t {
    Pelvis = 0,
    Spine,
    Chest,
    Neck,
    Head,
    LeftArm,
    RightArm,
    LeftHand,
    RightHand,
    LeftLeg,
    RightLeg,
    LeftFoot,
    RightFoot,
    Other,
    Count
};
inline constexpr uint32_t kBodyRegionCount = static_cast<uint32_t>(BodyRegion::Count);

struct BoneDrive {
    float stiffness = 600.0f;
    float damping = 60.0f;
    float maxTorque = 800.0f;
    float physicsWeight = 1.0f;
};

class PhysicalProfile {
public:
    Status create(const Skeleton& skeleton, const BoneDrive& defaultDrive = {});
    /// Assigns regions from bone names (pelvis/spine/chest/neck/head, l_/r_ + arm/hand/leg/foot...).
    void autoAssignRegions(const Skeleton& skeleton);

    uint32_t boneCount() const { return static_cast<uint32_t>(drives_.size()); }
    BoneDrive& drive(uint32_t bone) { return drives_[bone]; }
    const BoneDrive& drive(uint32_t bone) const { return drives_[bone]; }
    BodyRegion region(uint32_t bone) const { return regions_[bone]; }
    void setRegion(uint32_t bone, BodyRegion region) { regions_[bone] = region; }
    void setRegionDrive(BodyRegion region, const BoneDrive& drive);
    void scaleAll(float stiffnessScale, float dampingScale = 1.0f);

    /// Presets (stiffness scaled by subtree mass inside the bridge is up to the host).
    static PhysicalProfile makeActive(const Skeleton& skeleton);    // strong motors, Euphoria-like
    static PhysicalProfile makeLimp(const Skeleton& skeleton);      // motors off (pure ragdoll)
    static PhysicalProfile makeAnimated(const Skeleton& skeleton);  // physicsWeight 0
    static void blend(const PhysicalProfile& a, const PhysicalProfile& b, float t, PhysicalProfile& out);

    /// Drive targets for every body of `bridge` from a target local pose and per-bone
    /// stiffness multipliers. Targets are expressed relative to the parent *body*: the local
    /// rotations of non-simulated bones in between (e.g. clavicles) are composed in.
    /// `stiffnessScale` is nullable; `globalStiffness` scales every drive. Zero allocation.
    void buildDrives(const IPhysicsRigBridge& bridge, const LocalPose& target, const float* stiffnessScale,
                     float globalStiffness, float globalWeight, std::span<JointDriveTarget> out) const;

private:
    std::vector<BoneDrive> drives_;
    std::vector<BodyRegion> regions_;
    std::vector<int16_t> parents_;
};

}  // namespace cykine
