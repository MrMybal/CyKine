// CyKine — Precise notify triggering (instant events and begin/end windows)
// with loop wrap handling. Feeds CyPhonyr (footsteps), VFX and hitbox windows.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>

#include "cykine/clip/AnimClip.h"
#include "cykine/core/Memory.h"

namespace cykine {

enum class NotifyPhase : cysokl::u8 { Instant = 0, Begin = 1, End = 2 };

struct NotifyEvent {
    NotifyId id{};
    ClipId clip{};
    cysokl::u32 payload = 0;
    NotifyPhase phase = NotifyPhase::Instant;
    float time = 0.0f;    // notify time inside the clip (seconds)
    float weight = 1.0f;  // blend weight of the emitting clip
};

/// Fixed-capacity event queue (allocated once, never grows in update()).
class NotifyQueue {
public:
    Status create(cysokl::u32 capacity) {
        if (!events_.resize(capacity)) {
            return Status::OutOfMemory;
        }
        count_ = 0;
        dropped_ = 0;
        return Status::Ok;
    }
    void clear() {
        count_ = 0;
        dropped_ = 0;
    }
    bool push(const NotifyEvent& e) {
        if (count_ >= events_.size()) {
            ++dropped_;
            return false;
        }
        events_[count_++] = e;
        return true;
    }
    cysokl::u32 size() const { return count_; }
    cysokl::u32 dropped() const { return dropped_; }
    const NotifyEvent& operator[](cysokl::u32 i) const { return events_[i]; }
    std::span<const NotifyEvent> events() const { return {events_.data(), count_}; }

private:
    AlignedArray<NotifyEvent> events_;
    cysokl::u32 count_ = 0;
    cysokl::u32 dropped_ = 0;
};

/// Emits every notify edge crossed when playback moves from `prevTime` to
/// `currTime` (seconds, both already wrapped into [0, duration]). Interval
/// semantics: (prev, curr]; when `wrapped`, (prev, duration] then [0, curr].
/// Returns the number of events pushed.
cysokl::u32 collectNotifies(const AnimClip& clip, float prevTime, float currTime, bool wrapped, float weight,
                         NotifyQueue& out);

/// True when a windowed notify `id` covers `time`.
bool isNotifyWindowActive(const AnimClip& clip, NotifyId id, float time);

}  // namespace cykine
