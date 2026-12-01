// CyKine — Physical drive profiles.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/physical/PhysicalProfile.h"

#include <cctype>
#include <cyskalyr/core/Math.h>
#include <string>

namespace cykine {
namespace {

bool has(const std::string& s, const char* token) { return s.find(token) != std::string::npos; }

std::string lower(const std::string& s) {
    std::string r = s;
    for (char& c : r) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return r;
}

}  // namespace

Status PhysicalProfile::create(const Skeleton& skeleton, const BoneDrive& defaultDrive) {
    drives_.assign(skeleton.boneCount(), defaultDrive);
    regions_.assign(skeleton.boneCount(), BodyRegion::Other);
    parents_.assign(skeleton.parents().begin(), skeleton.parents().end());
    autoAssignRegions(skeleton);
    return Status::Ok;
}

void PhysicalProfile::autoAssignRegions(const Skeleton& skeleton) {
    for (cysokl::u32 i = 0; i < skeleton.boneCount(); ++i) {
        const std::string n = lower(skeleton.boneName(i));
        const bool left = n.rfind("l_", 0) == 0 || has(n, "left") || has(n, ".l") || has(n, "_l_");
        const bool right = n.rfind("r_", 0) == 0 || has(n, "right") || has(n, ".r") || has(n, "_r_");
        BodyRegion r = BodyRegion::Other;
        if (has(n, "pelvis") || has(n, "hips")) {
            r = BodyRegion::Pelvis;
        } else if (has(n, "spine")) {
            r = BodyRegion::Spine;
        } else if (has(n, "chest")) {
            r = BodyRegion::Chest;
        } else if (has(n, "neck")) {
            r = BodyRegion::Neck;
        } else if (has(n, "head")) {
            r = BodyRegion::Head;
        } else if (has(n, "hand") || has(n, "finger")) {
            r = left ? BodyRegion::LeftHand : (right ? BodyRegion::RightHand : BodyRegion::Other);
        } else if (has(n, "arm") || has(n, "clavicle") || has(n, "shoulder")) {
            r = left ? BodyRegion::LeftArm : (right ? BodyRegion::RightArm : BodyRegion::Other);
        } else if (has(n, "foot") || has(n, "toe")) {
            r = left ? BodyRegion::LeftFoot : (right ? BodyRegion::RightFoot : BodyRegion::Other);
        } else if (has(n, "thigh") || has(n, "calf") || has(n, "leg") || has(n, "knee")) {
            r = left ? BodyRegion::LeftLeg : (right ? BodyRegion::RightLeg : BodyRegion::Other);
        }
        regions_[i] = r;
    }
}

void PhysicalProfile::setRegionDrive(BodyRegion region, const BoneDrive& drive) {
    for (cysokl::usize i = 0; i < drives_.size(); ++i) {
        if (regions_[i] == region) {
            drives_[i] = drive;
        }
    }
}

void PhysicalProfile::scaleAll(float stiffnessScale, float dampingScale) {
    for (BoneDrive& d : drives_) {
        d.stiffness *= stiffnessScale;
        d.damping *= dampingScale;
    }
}

PhysicalProfile PhysicalProfile::makeActive(const Skeleton& skeleton) {
    PhysicalProfile p;
    (void)p.create(skeleton, BoneDrive{600.0f, 60.0f, 900.0f, 1.0f});
    p.setRegionDrive(BodyRegion::Spine, {900.0f, 90.0f, 1200.0f, 1.0f});
    p.setRegionDrive(BodyRegion::Chest, {800.0f, 80.0f, 1100.0f, 1.0f});
    p.setRegionDrive(BodyRegion::Neck, {300.0f, 30.0f, 300.0f, 1.0f});
    p.setRegionDrive(BodyRegion::Head, {200.0f, 20.0f, 200.0f, 1.0f});
    p.setRegionDrive(BodyRegion::LeftHand, {80.0f, 8.0f, 80.0f, 1.0f});
    p.setRegionDrive(BodyRegion::RightHand, {80.0f, 8.0f, 80.0f, 1.0f});
    p.setRegionDrive(BodyRegion::LeftArm, {250.0f, 25.0f, 300.0f, 1.0f});
    p.setRegionDrive(BodyRegion::RightArm, {250.0f, 25.0f, 300.0f, 1.0f});
    p.setRegionDrive(BodyRegion::LeftLeg, {1200.0f, 120.0f, 1500.0f, 1.0f});
    p.setRegionDrive(BodyRegion::RightLeg, {1200.0f, 120.0f, 1500.0f, 1.0f});
    return p;
}

PhysicalProfile PhysicalProfile::makeLimp(const Skeleton& skeleton) {
    PhysicalProfile p;
    (void)p.create(skeleton, BoneDrive{0.0f, 4.0f, 0.0f, 1.0f});
    return p;
}

PhysicalProfile PhysicalProfile::makeAnimated(const Skeleton& skeleton) {
    PhysicalProfile p;
    (void)p.create(skeleton, BoneDrive{2000.0f, 200.0f, 4000.0f, 0.0f});
    return p;
}

void PhysicalProfile::blend(const PhysicalProfile& a, const PhysicalProfile& b, float t, PhysicalProfile& out) {
    const cysokl::usize n = a.drives_.size() < b.drives_.size() ? a.drives_.size() : b.drives_.size();
    if (out.drives_.size() != n) {
        out = a;
    }
    for (cysokl::usize i = 0; i < n; ++i) {
        const BoneDrive& x = a.drives_[i];
        const BoneDrive& y = b.drives_[i];
        out.drives_[i] = {cyskalyr::lerp(x.stiffness, y.stiffness, t), cyskalyr::lerp(x.damping, y.damping, t),
                          cyskalyr::lerp(x.maxTorque, y.maxTorque, t), cyskalyr::lerp(x.physicsWeight, y.physicsWeight, t)};
    }
}

void PhysicalProfile::buildDrives(const IPhysicsRigBridge& bridge, const LocalPose& target, const float* scale,
                                  float globalStiffness, float globalWeight, std::span<JointDriveTarget> out) const {
    const cysokl::u32 n = bridge.bodyCount() < out.size() ? bridge.bodyCount() : static_cast<cysokl::u32>(out.size());
    for (cysokl::u32 b = 0; b < n; ++b) {
        const cysokl::u32 bone = bridge.bodyBone(b);
        const BoneDrive& d = drives_[bone];
        const float s = (scale != nullptr ? scale[bone] : 1.0f) * globalStiffness;
        JointDriveTarget& t = out[b];
        cyskalyr::Quat q = target.rotation(bone);
        const cysokl::i32 parentBody = bridge.bodyParent(b);
        if (parentBody >= 0 && !parents_.empty()) {
            const cysokl::i32 stop = static_cast<cysokl::i32>(bridge.bodyBone(static_cast<cysokl::u32>(parentBody)));
            for (cysokl::i32 a = parents_[bone]; a >= 0 && a != stop; a = parents_[static_cast<cysokl::u32>(a)]) {
                q = target.rotation(static_cast<cysokl::u32>(a)) * q;
            }
        }
        t.targetLocalRotation = cyskalyr::normalizeOr(q, cyskalyr::Quat::identity(), kEpsilon);
        t.targetAngularVelocity = {};
        t.stiffness = d.stiffness * s;
        // Critical-damping-like scaling keeps the joint response stable when stiffness drops.
        t.damping = d.damping * cyskalyr::sqrt(s > 0.0f ? s : 0.0f) + (s <= 0.0f ? d.damping : 0.0f);
        t.maxTorque = d.maxTorque * (s > 1.0f ? s : 1.0f);
        t.physicsWeight = d.physicsWeight * globalWeight;
    }
}

}  // namespace cykine
