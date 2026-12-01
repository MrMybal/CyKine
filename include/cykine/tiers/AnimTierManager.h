// CyKine — Unified 4-tier orchestrator: every agent (hero to 50k crowd) owns
// the same 32-byte GpuAnimDriver. Timers / crossfades live in SoA arrays and
// are advanced with the SIMD kernels; tiers are chosen by distance with
// hysteresis. updateTiers() never allocates.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "cykine/core/Memory.h"
#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/shared/GpuAnimDriver.h"

namespace cykine {

enum class AnimTier : uint8_t {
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
    uint32_t tierUpdateSlices = 8;   // distance tests amortized over N frames (round robin)
};

struct AgentDesc {
    uint32_t clip = 0;
    float speed = 1.0f;
    bool loop = true;
    uint32_t atlasId = 0;
    Vec3 position{};
    AnimTier tier = AnimTier::GpuVat;
    float startTime = 0.0f;  // normalized
    uint32_t customData = 0;
};

class AnimTierManager {
public:
    /// clipDurations: duration (seconds) of each atlas clip index.
    Status create(uint32_t maxAgents, std::span<const float> clipDurations, const TierSettings& settings = {});

    /// Returns the agent id or -1 when full (no allocation).
    int32_t addAgent(const AgentDesc& desc);
    void removeAgent(uint32_t agent);
    bool alive(uint32_t agent) const { return agent < capacity_ && active_[agent] != 0; }

    /// Plays `clip`, crossfading from the current clip over `fadeSeconds` (GPU blendAlpha).
    void play(uint32_t agent, uint32_t clip, float fadeSeconds, bool loop = true);
    void setSpeed(uint32_t agent, float speed);
    void setPosition(uint32_t agent, Vec3 position);
    /// Raw tier assignment (used by OnDemandPromoter).
    void setTier(uint32_t agent, AnimTier tier);
    AnimTier tier(uint32_t agent) const { return static_cast<AnimTier>(tier_[agent]); }
    /// Tier suggested by the camera distance at the last updateTiers().
    AnimTier desiredTier(uint32_t agent) const { return static_cast<AnimTier>(desired_[agent]); }

    /// Advances every timer / crossfade (SIMD), writes the drivers and evaluates the
    /// desired tiers of one round-robin slice of agents. Zero allocation.
    void updateTiers(float dt, Vec3 camera);
    /// Evaluates the desired tier of every agent immediately (teleports, tests).
    void refreshDesiredTiers(Vec3 camera);

    std::span<const gpu::GpuAnimDriver> drivers() const { return {drivers_.data(), capacity_}; }
    const gpu::GpuAnimDriver& driver(uint32_t agent) const { return drivers_[agent]; }
    uint32_t capacity() const { return capacity_; }
    uint32_t agentCount() const { return agentCount_; }
    float clipDuration(uint32_t clip) const { return clipDurations_[clip]; }
    float speed(uint32_t agent) const { return speed_[agent]; }
    uint32_t tierCount(AnimTier tier) const { return tierCounts_[static_cast<uint32_t>(tier)]; }

private:
    void writeDriver(uint32_t agent);
    float rateFor(uint32_t clip, float speed) const;
    void addFading(uint32_t agent);
    void countTier(uint8_t tier, int delta) { tierCounts_[tier] = static_cast<uint32_t>(static_cast<int>(tierCounts_[tier]) + delta); }

    TierSettings settings_{};
    uint32_t capacity_ = 0;
    uint32_t stride_ = 0;
    uint32_t agentCount_ = 0;
    std::vector<float> clipDurations_;
    AlignedArray<float> timeA_, timeB_, rateA_, rateB_, loopA_, loopB_, alpha_, alphaRate_, zeroMask_;
    AlignedArray<float> posX_, posY_, posZ_, speed_;
    AlignedArray<uint32_t> clipA_, clipB_, atlas_, custom_, freeList_;
    AlignedArray<uint8_t> tier_, desired_, active_;
    AlignedArray<gpu::GpuAnimDriver> drivers_;
    AlignedArray<uint32_t> fading_;   // compact list of crossfading agents
    AlignedArray<uint8_t> inFading_;
    uint32_t fadingCount_ = 0;
    uint32_t freeCount_ = 0;
    uint32_t sliceCursor_ = 0;
    uint32_t tierCounts_[4] = {0, 0, 0, 0};
};

}  // namespace cykine
