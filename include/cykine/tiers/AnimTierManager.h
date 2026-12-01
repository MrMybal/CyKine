// CyKine — Unified 4-tier orchestrator: every agent (hero to 50k crowd) owns
// the same 32-byte GpuAnimDriver. Timers / crossfades live in SoA arrays and
// are advanced with the SIMD kernels; tiers are chosen by distance with
// hysteresis. updateTiers() never allocates.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <vector>

#include "cykine/core/Memory.h"
#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/shared/GpuAnimDriver.h"

namespace cykine {

enum class AnimTier : cysokl::u8 {
    FullPhysicalRig = 0,  // CPU graph + IK + physics + morphs
    CpuSkeletonLod = 1,   // CPU reduced skeleton + update rate optimization
    GpuBat = 2,           // GPU bone atlas, no CPU skeleton
    GpuVat = 3,           // GPU vertex atlas, no bones, no skinning
};

const char* toString(AnimTier tier);

struct TierSettings {
    float fullRigDistance = 10.0f;   // closer -> FullPhysicalRig
    float cpuLodDistance = 25.0f;    // closer -> CpuSkeletonLod
    float batDistance = 80.0f;       // closer -> GpuBat, farther -> GpuVat
    float hysteresis = 2.0f;         // meters
    cysokl::u32 tierUpdateSlices = 8;   // distance tests amortized over N frames (round robin)
};

struct AgentDesc {
    cysokl::u32 clip = 0;
    float speed = 1.0f;
    bool loop = true;
    cysokl::u32 atlasId = 0;
    cyskalyr::Vec3 position{};
    AnimTier tier = AnimTier::GpuVat;
    float startTime = 0.0f;  // normalized
    cysokl::u32 customData = 0;
};

class AnimTierManager {
public:
    /// clipDurations: duration (seconds) of each atlas clip index.
    Status create(cysokl::u32 maxAgents, std::span<const float> clipDurations, const TierSettings& settings = {});

    /// Returns the agent id or -1 when full (no allocation).
    cysokl::i32 addAgent(const AgentDesc& desc);
    void removeAgent(cysokl::u32 agent);
    bool alive(cysokl::u32 agent) const { return agent < capacity_ && active_[agent] != 0; }

    /// Plays `clip`, crossfading from the current clip over `fadeSeconds` (GPU blendAlpha).
    void play(cysokl::u32 agent, cysokl::u32 clip, float fadeSeconds, bool loop = true);
    void setSpeed(cysokl::u32 agent, float speed);
    void setPosition(cysokl::u32 agent, cyskalyr::Vec3 position);
    /// Raw tier assignment (used by OnDemandPromoter).
    void setTier(cysokl::u32 agent, AnimTier tier);
    AnimTier tier(cysokl::u32 agent) const { return static_cast<AnimTier>(tier_[agent]); }
    /// Tier suggested by the camera distance at the last updateTiers().
    AnimTier desiredTier(cysokl::u32 agent) const { return static_cast<AnimTier>(desired_[agent]); }

    /// Advances every timer / crossfade (SIMD), writes the drivers and evaluates the
    /// desired tiers of one round-robin slice of agents. Zero allocation.
    void updateTiers(float dt, cyskalyr::Vec3 camera);
    /// Evaluates the desired tier of every agent immediately (teleports, tests).
    void refreshDesiredTiers(cyskalyr::Vec3 camera);

    std::span<const gpu::GpuAnimDriver> drivers() const { return {drivers_.data(), capacity_}; }
    const gpu::GpuAnimDriver& driver(cysokl::u32 agent) const { return drivers_[agent]; }
    cysokl::u32 capacity() const { return capacity_; }
    cysokl::u32 agentCount() const { return agentCount_; }
    float clipDuration(cysokl::u32 clip) const { return clipDurations_[clip]; }
    float speed(cysokl::u32 agent) const { return speed_[agent]; }
    cysokl::u32 tierCount(AnimTier tier) const { return tierCounts_[static_cast<cysokl::u32>(tier)]; }

private:
    void writeDriver(cysokl::u32 agent);
    float rateFor(cysokl::u32 clip, float speed) const;
    void addFading(cysokl::u32 agent);
    void countTier(cysokl::u8 tier, int delta) { tierCounts_[tier] = static_cast<cysokl::u32>(static_cast<int>(tierCounts_[tier]) + delta); }

    TierSettings settings_{};
    cysokl::u32 capacity_ = 0;
    cysokl::u32 stride_ = 0;
    cysokl::u32 agentCount_ = 0;
    std::vector<float> clipDurations_;
    AlignedArray<float> timeA_, timeB_, rateA_, rateB_, loopA_, loopB_, alpha_, alphaRate_, zeroMask_;
    AlignedArray<float> posX_, posY_, posZ_, speed_;
    AlignedArray<cysokl::u32> clipA_, clipB_, atlas_, custom_, freeList_;
    AlignedArray<cysokl::u8> tier_, desired_, active_;
    AlignedArray<gpu::GpuAnimDriver> drivers_;
    AlignedArray<cysokl::u32> fading_;   // compact list of crossfading agents
    AlignedArray<cysokl::u8> inFading_;
    cysokl::u32 fadingCount_ = 0;
    cysokl::u32 freeCount_ = 0;
    cysokl::u32 sliceCursor_ = 0;
    cysokl::u32 tierCounts_[4] = {0, 0, 0, 0};
};

}  // namespace cykine
