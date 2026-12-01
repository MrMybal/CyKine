// CyKine — Blending: SIMD pose blends (re-exported from Pose.h), layered masks,
// additive, and SyncGroups (normalized-phase or sync-marker based, drift free).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>

#include "cykine/clip/AnimClip.h"
#include "cykine/skeleton/Pose.h"

namespace cykine {

enum class SyncMode : cysokl::u8 {
    NormalizedPhase = 0,  // members share one normalized phase
    Markers = 1,          // members align on matching sync markers (foot downs)
};

inline constexpr cysokl::u32 kMaxSyncMembers = 16;

/// Drift-free synchronization of several clips. The group owns a single phase
/// accumulator (leader driven); every member time is derived from it, so no
/// per-member accumulation error can build up.
class SyncGroup {
public:
    struct Member {
        float duration = 0.0f;
        float weight = 0.0f;
        std::span<const SyncMarkerDesc> markers;
        float time = 0.0f;           // output: member time (seconds)
        float previousTime = 0.0f;   // output: member time before advance()
        bool wrapped = false;        // output: looped during advance()
    };

    void setMode(SyncMode mode) { mode_ = mode; }
    SyncMode mode() const { return mode_; }

    /// Starts a frame: forget members registered last frame.
    void begin() { count_ = 0; }
    /// Registers a member for this frame; returns its index or -1 when full.
    cysokl::i32 addMember(float duration, float weight, std::span<const SyncMarkerDesc> markers = {});
    /// Advances the group phase by dt (scaled by `rate`) and resolves member times.
    void advance(float dt, float rate = 1.0f);
    /// Restarts the group at a normalized phase.
    void reset(float normalizedPhase = 0.0f) { phase_ = normalizedPhase; }

    float phase() const { return phase_; }
    cysokl::u32 leader() const { return leader_; }
    cysokl::u32 memberCount() const { return count_; }
    const Member& member(cysokl::u32 i) const { return members_[i]; }
    /// Weighted group cycle duration of the last advance().
    float groupDuration() const { return groupDuration_; }

private:
    float memberTimeFromLeader(const Member& leader, float leaderTime, const Member& m) const;

    Member members_[kMaxSyncMembers];
    cysokl::u32 count_ = 0;
    cysokl::u32 leader_ = 0;
    float phase_ = 0.0f;
    float groupDuration_ = 0.0f;
    SyncMode mode_ = SyncMode::NormalizedPhase;
};

/// Marker phase helper: returns (segment start marker index, fraction in segment).
bool markerPhase(std::span<const SyncMarkerDesc> markers, float duration, float time, cysokl::u32& segment,
                 float& fraction);

}  // namespace cykine
