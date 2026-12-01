// CyKine — Protective reflexes: LocalizedHitReaction (temporary stiffness drop
// around the hit bone with hop falloff), Catch-Fall (hands toward the predicted
// impact) and HeadProtect (stiff neck + chin tuck / head turn).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/physical/BalanceController.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

struct ReflexBones {
    uint32_t leftShoulder = 0;  // upper arm
    uint32_t rightShoulder = 0;
    uint32_t leftHand = 0;
    uint32_t rightHand = 0;
    uint32_t neck = 0;
    uint32_t head = 0;
};

struct ReflexSettings {
    float hitStiffnessDrop = 0.85f;  // fraction of stiffness removed on the hit bone
    uint32_t hitHops = 2;            // neighbors affected (bone graph distance)
    float hopFalloff = 0.5f;         // drop multiplier per hop
    float hitRecoveryTime = 0.6f;    // seconds to recover the stiffness
    float catchFallArmStiffness = 1.6f;
    float headProtectStiffness = 2.0f;
    float catchReach = 0.55f;        // hands ahead of the shoulders along the fall
    float catchHeight = 0.10f;       // hand target height above the ground
    float tuckAngle = 0.5f;          // chin tuck (backward falls) / head turn (forward falls)
};

inline constexpr uint32_t kMaxActiveHits = 8;
inline constexpr uint32_t kMaxHitBones = 48;

struct ReflexOutput {
    const float* stiffnessScale = nullptr;  // per bone multiplier
    bool catchFall = false;
    Vec3 leftHandTarget{};   // world
    Vec3 rightHandTarget{};  // world
    bool headProtect = false;
    Quat headOffset{};       // extra local rotation of the head target
};

class ReflexBehaviors {
public:
    Status create(const Skeleton& skeleton, const ReflexBones& bones, const ReflexSettings& settings = {});
    /// Localized hit reaction (zero allocation).
    void onHit(uint32_t bone, Vec3 impulse);
    /// up: world up (-gravity). shoulders: current world positions. Zero allocation.
    const ReflexOutput& update(float dt, const BalanceStatus& balance, Vec3 up, Vec3 leftShoulderWorld,
                               Vec3 rightShoulderWorld, Vec3 forwardWorld);
    const ReflexOutput& output() const { return output_; }
    float stiffnessScale(uint32_t bone) const { return scale_[bone]; }

private:
    struct Hit {
        float age = 0.0f;
        float strength = 0.0f;
        uint32_t count = 0;
        uint16_t bones[kMaxHitBones];
        uint8_t hops[kMaxHitBones];
    };

    const Skeleton* skeleton_ = nullptr;
    ReflexBones bones_{};
    ReflexSettings settings_{};
    std::vector<float> scale_;
    std::vector<std::vector<uint16_t>> neighbors_;
    std::vector<uint8_t> visit_;
    Hit hits_[kMaxActiveHits];
    uint32_t nextHit_ = 0;
    ReflexOutput output_{};
};

}  // namespace cykine
