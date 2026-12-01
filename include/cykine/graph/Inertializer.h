// CyKine — Pose inertialization (Bollo-style quintic / cubic offset decay).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Instead of evaluating source and target during a crossfade (double
// evaluation), the transition records the offset between the last output pose
// and the new target (and its velocity) once, then decays it with a per-channel
// polynomial: x(0)=x0, x'(0)=v0, x(T)=x'(T)=0 (and x''(T)=0 for quintic).
// Channels: translation xyz + rotation scaled-axis xyz per bone, so velocity is
// preserved in every direction (C1 continuity).
#pragma once

#include <cysokl/types/Primitives.h>

#include "cykine/core/Memory.h"
#include "cykine/core/Status.h"
#include "cykine/skeleton/Pose.h"

namespace cykine {

enum class InertialCurve : cysokl::u8 { Quintic = 0, Cubic = 1 };

class Inertializer {
public:
    Status create(cysokl::u32 boneCount);

    /// Starts a transition at the current frame.
    ///  prevOutput / prevPrevOutput: the two last *output* poses (frames n-1, n-2).
    ///  target: new target pose at frame n. targetPrev (optional): new target
    ///  evaluated at frame n-1 (exact C1); without it the target velocity is
    ///  assumed zero at the transition.
    /// The first apply() returns the source extrapolated at its own velocity.
    void start(const LocalPose& prevOutput, const LocalPose& prevPrevOutput, const LocalPose& target,
               const LocalPose* targetPrev, float dt, float blendTime, InertialCurve curve = InertialCurve::Quintic);

    /// Starts from an explicitly displayed pose with zero offset velocity: the
    /// first apply() returns exactly `displayed` (zero-pop promotion seeds).
    void startFromPose(const LocalPose& displayed, const LocalPose& target, float blendTime,
                       InertialCurve curve = InertialCurve::Quintic);

    /// out = target + offset(elapsed); then elapsed += dt. `out` may alias `target`.
    void apply(const LocalPose& target, float dt, LocalPose& out);

    void cancel() { active_ = false; }
    bool active() const { return active_; }
    float elapsed() const { return elapsed_; }
    float duration() const { return duration_; }

private:
    void setupChannels(InertialCurve curve, float blendTime);
    void computeOffsets(const LocalPose& from, const LocalPose& to, cysokl::u32 bone, float out[6]) const;

    static constexpr cysokl::u32 kChannels = 6;  // tx ty tz rx ry rz
    cysokl::u32 boneCount_ = 0;
    // Per channel/bone polynomial: x0, v0, a0/2, C, B, A, T  (7 * kChannels * boneCount)
    AlignedArray<float> coeffs_;
    float elapsed_ = 0.0f;
    float duration_ = 0.0f;
    bool active_ = false;
};

}  // namespace cykine
