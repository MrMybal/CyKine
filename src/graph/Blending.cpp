// CyKine — SyncGroups (normalized phase and sync markers).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/graph/Blending.h"

#include <cyskalyr/core/Math.h>

namespace cykine {

cysokl::i32 SyncGroup::addMember(float duration, float weight, std::span<const SyncMarkerDesc> markers) {
    if (count_ >= kMaxSyncMembers || duration <= 0.0f) {
        return -1;
    }
    Member& m = members_[count_];
    m.duration = duration;
    m.weight = weight;
    m.markers = markers;
    m.wrapped = false;
    return static_cast<cysokl::i32>(count_++);
}

bool markerPhase(std::span<const SyncMarkerDesc> markers, float duration, float time, cysokl::u32& segment,
                 float& fraction) {
    const cysokl::u32 n = static_cast<cysokl::u32>(markers.size());
    if (n == 0 || duration <= 0.0f) {
        return false;
    }
    // Segment k spans [marker k, marker k+1) with wrap from the last marker to the first.
    cysokl::u32 k = n - 1;
    for (cysokl::u32 i = 0; i < n; ++i) {
        if (markers[i].time <= time) {
            k = i;
        }
    }
    const float start = markers[k].time;
    float end = (k + 1 < n) ? markers[k + 1].time : markers[0].time + duration;
    float t = time;
    if (t < start) {
        t += duration;  // before the first marker: belongs to the wrapping segment
    }
    if (end <= start) {
        end += duration;
    }
    segment = k;
    fraction = cyskalyr::clamp((t - start) / (end - start), 0.0f, 1.0f);
    return true;
}

float SyncGroup::memberTimeFromLeader(const Member& leader, float leaderTime, const Member& m) const {
    if (mode_ == SyncMode::Markers && !leader.markers.empty() && !m.markers.empty()) {
        cysokl::u32 seg = 0;
        float frac = 0.0f;
        if (markerPhase(leader.markers, leader.duration, leaderTime, seg, frac)) {
            const SyncMarkerId startId = leader.markers[seg].id;
            const SyncMarkerId endId = leader.markers[(seg + 1) % leader.markers.size()].id;
            const cysokl::u32 n = static_cast<cysokl::u32>(m.markers.size());
            for (cysokl::u32 i = 0; i < n; ++i) {
                if (m.markers[i].id != startId) {
                    continue;
                }
                const cysokl::u32 j = (i + 1) % n;
                if (m.markers[j].id != endId) {
                    continue;
                }
                const float start = m.markers[i].time;
                float end = m.markers[j].time;
                if (end <= start) {
                    end += m.duration;
                }
                float t = start + (end - start) * frac;
                if (t >= m.duration) {
                    t -= m.duration;
                }
                return t;
            }
        }
    }
    // Normalized phase fallback.
    return (leaderTime / leader.duration) * m.duration;
}

void SyncGroup::advance(float dt, float rate) {
    if (count_ == 0) {
        return;
    }
    float totalWeight = 0.0f;
    float weightedDuration = 0.0f;
    leader_ = 0;
    for (cysokl::u32 i = 0; i < count_; ++i) {
        totalWeight += members_[i].weight;
        weightedDuration += members_[i].weight * members_[i].duration;
        if (members_[i].weight > members_[leader_].weight) {
            leader_ = i;
        }
    }
    groupDuration_ = totalWeight > kUnitEpsilon ? weightedDuration / totalWeight : members_[leader_].duration;
    const Member& lead = members_[leader_];

    // Resolve previous member times from the previous phase.
    const float prevLeaderTime = phase_ * lead.duration;
    for (cysokl::u32 i = 0; i < count_; ++i) {
        members_[i].previousTime = i == leader_ ? prevLeaderTime : memberTimeFromLeader(lead, prevLeaderTime, members_[i]);
    }
    // Single phase accumulator (drift free).
    float p = phase_ + (dt * rate) / groupDuration_;
    const bool wrapped = p >= 1.0f || p < 0.0f;
    p = p - cyskalyr::floor(p);
    phase_ = p;
    const float leaderTime = p * lead.duration;
    for (cysokl::u32 i = 0; i < count_; ++i) {
        Member& m = members_[i];
        m.time = i == leader_ ? leaderTime : memberTimeFromLeader(lead, leaderTime, m);
        m.wrapped = i == leader_ ? wrapped : (m.time < m.previousTime);
    }
}

}  // namespace cykine
