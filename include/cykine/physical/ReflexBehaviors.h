// CyKine — Protective reflexes: LocalizedHitReaction (temporary stiffness drop
// around the hit bone with hop falloff), Catch-Fall (hands toward the predicted
// impact) and HeadProtect (stiff neck + chin tuck / head turn).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/physical/BalanceController.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

struct ReflexBones {
    cysokl::u32 leftShoulder = 0;  // upper arm
    cysokl::u32 rightShoulder = 0;
    cysokl::u32 leftHand = 0;
    cysokl::u32 rightHand = 0;
    cysokl::u32 neck = 0;
    cysokl::u32 head = 0;
};

struct ReflexSettings {
    float hitStiffnessDrop = 0.85f;  // fraction of stiffness removed on the hit bone
    cysokl::u32 hitHops = 2;            // neighbors affected (bone graph distance)
    float hopFalloff = 0.5f;         // drop multiplier per hop
    float hitRecoveryTime = 0.6f;    // seconds to recover the stiffness
    float catchFallArmStiffness = 1.6f;
    float headProtectStiffness = 2.0f;
    float catchReach = 55.0f;        // hands ahead of the shoulders along the fall
    float catchHeight = 10.0f;       // hand target height above the ground
    float tuckAngle = 0.5f;          // chin tuck (backward falls) / head turn (forward falls)
};

inline constexpr cysokl::u32 kMaxActiveHits = 8;
inline constexpr cysokl::u32 kMaxHitBones = 48;

struct ReflexOutput {
    cyskalyr::Quat headOffset{};            // extra local rotation of the head target (first: 16-byte aligned)
    cyskalyr::Vec3 leftHandTarget{};        // world
    cyskalyr::Vec3 rightHandTarget{};       // world
    const float* stiffnessScale = nullptr;  // per bone multiplier
    bool catchFall = false;
    bool headProtect = false;
};

class ReflexBehaviors {
public:
    Status create(const Skeleton& skeleton, const ReflexBones& bones, const ReflexSettings& settings = {});
    /// Localized hit reaction (zero allocation).
    void onHit(cysokl::u32 bone, cyskalyr::Vec3 impulse);
    /// up: world up (-gravity). shoulders: current world positions. Zero allocation.
    const ReflexOutput& update(float dt, const BalanceStatus& balance, cyskalyr::Vec3 up, cyskalyr::Vec3 leftShoulderWorld,
                               cyskalyr::Vec3 rightShoulderWorld, cyskalyr::Vec3 forwardWorld);
    const ReflexOutput& output() const { return output_; }
    float stiffnessScale(cysokl::u32 bone) const { return scale_[bone]; }

private:
    struct Hit {
        float age = 0.0f;
        float strength = 0.0f;
        cysokl::u32 count = 0;
        cysokl::u16 bones[kMaxHitBones];
        cysokl::u8 hops[kMaxHitBones];
    };

    const Skeleton* skeleton_ = nullptr;
    ReflexBones bones_{};
    ReflexSettings settings_{};
    std::vector<float> scale_;
    std::vector<std::vector<cysokl::u16>> neighbors_;
    std::vector<cysokl::u8> visit_;
    Hit hits_[kMaxActiveHits];
    cysokl::u32 nextHit_ = 0;
    ReflexOutput output_{};
};

}  // namespace cykine
