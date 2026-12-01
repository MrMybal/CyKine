// CyKine — Notify edge detection.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/clip/AnimNotifies.h"

namespace cykine {
namespace {

inline bool inInterval(float t, float lo, float hi, bool includeLo) {
    return (includeLo ? t >= lo : t > lo) && t <= hi;
}

cysokl::u32 scan(const AnimClip& clip, float lo, float hi, bool includeLo, float weight, NotifyQueue& out) {
    cysokl::u32 pushed = 0;
    for (const AnimNotifyDesc& n : clip.notifies()) {
        NotifyEvent e;
        e.id = n.id;
        e.clip = clip.id();
        e.payload = n.payload;
        e.weight = weight;
        if (n.duration <= 0.0f) {
            if (inInterval(n.time, lo, hi, includeLo)) {
                e.phase = NotifyPhase::Instant;
                e.time = n.time;
                pushed += out.push(e) ? 1u : 0u;
            }
            continue;
        }
        if (inInterval(n.time, lo, hi, includeLo)) {
            e.phase = NotifyPhase::Begin;
            e.time = n.time;
            pushed += out.push(e) ? 1u : 0u;
        }
        float end = n.time + n.duration;
        const float d = clip.duration();
        if (clip.looping() && end > d) {
            end -= d;
        }
        if (inInterval(end, lo, hi, includeLo)) {
            e.phase = NotifyPhase::End;
            e.time = end;
            pushed += out.push(e) ? 1u : 0u;
        }
    }
    return pushed;
}

}  // namespace

cysokl::u32 collectNotifies(const AnimClip& clip, float prevTime, float currTime, bool wrapped, float weight,
                         NotifyQueue& out) {
    if (!wrapped) {
        if (currTime <= prevTime) {
            return 0;
        }
        return scan(clip, prevTime, currTime, false, weight, out);
    }
    return scan(clip, prevTime, clip.duration(), false, weight, out) + scan(clip, 0.0f, currTime, true, weight, out);
}

bool isNotifyWindowActive(const AnimClip& clip, NotifyId id, float time) {
    for (const AnimNotifyDesc& n : clip.notifies()) {
        if (n.id != id || n.duration <= 0.0f) {
            continue;
        }
        const float end = n.time + n.duration;
        if (time >= n.time && time <= end) {
            return true;
        }
        if (clip.looping() && end > clip.duration() && time <= end - clip.duration()) {
            return true;
        }
    }
    return false;
}

}  // namespace cykine
