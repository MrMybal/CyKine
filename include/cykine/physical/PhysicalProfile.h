// CyKine — Per-bone physical drive profile (PD stiffness / damping / max torque /
// physics weight), body regions, presets and drive target generation.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/physical/PhysicsRigBridge.h"
#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

enum class BodyRegion : cysokl::u8 {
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
inline constexpr cysokl::u32 kBodyRegionCount = static_cast<cysokl::u32>(BodyRegion::Count);

struct BoneDrive {
    float stiffness = 6.0e6f;  // kg.cm^2 / s^2 / rad (x1e4 from N.m / rad)
    float damping = 6.0e5f;    // kg.cm^2 / s / rad
    float maxTorque = 8.0e6f;  // kg.cm^2 / s^2
    float physicsWeight = 1.0f;
};

class PhysicalProfile {
public:
    Status create(const Skeleton& skeleton, const BoneDrive& defaultDrive = {});
    /// Assigns regions from bone names (pelvis/spine/chest/neck/head, l_/r_ + arm/hand/leg/foot...).
    void autoAssignRegions(const Skeleton& skeleton);

    cysokl::u32 boneCount() const { return static_cast<cysokl::u32>(drives_.size()); }
    BoneDrive& drive(cysokl::u32 bone) { return drives_[bone]; }
    const BoneDrive& drive(cysokl::u32 bone) const { return drives_[bone]; }
    BodyRegion region(cysokl::u32 bone) const { return regions_[bone]; }
    void setRegion(cysokl::u32 bone, BodyRegion region) { regions_[bone] = region; }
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
    std::vector<cysokl::i16> parents_;
};

}  // namespace cykine
