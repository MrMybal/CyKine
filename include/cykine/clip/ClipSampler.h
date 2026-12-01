// CyKine — Fast clip sampling (key decode + SIMD interpolation) and root motion.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>

#include "cykine/clip/AnimClip.h"
#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

/// Clamps (non looping) or wraps (looping) a time in seconds into [0, duration].
float wrapClipTime(const AnimClip& clip, float timeSeconds);

/// Root reference frame (XZ translation + optional yaw) of a root transform.
Transform rootMotionReference(const Transform& root, RootMotionMode mode);

class ClipSampler {
public:
    Status create(const Skeleton& skeleton);

    /// Samples `clip` at `timeSeconds` into `out`. When the clip carries root
    /// motion and `removeRootMotion` is true, the root reference frame is
    /// removed from the root bone (in-place character).
    void sample(const AnimClip& clip, float timeSeconds, LocalPose& out, bool removeRootMotion = true);
    void sampleNormalized(const AnimClip& clip, float normalizedTime, LocalPose& out, bool removeRootMotion = true) {
        sample(clip, normalizedTime * clip.duration(), out, removeRootMotion);
    }

    /// Writes interpolated curve values (clip curve order) into `out[0..min(count, curveCount))`.
    void sampleCurves(const AnimClip& clip, float timeSeconds, float* out, uint32_t count) const;

    /// Root bone transform (with root motion) at a time clamped to [0, duration] (no wrap).
    Transform sampleRoot(const AnimClip& clip, float timeSeconds) const;

    /// Root motion delta between two times, expressed in the reference frame at
    /// `fromTime`. When `wrapped` the playback looped once from `fromTime` to `toTime`.
    Transform rootMotionDelta(const AnimClip& clip, float fromTime, float toTime, bool wrapped) const;

    const Skeleton* skeleton() const { return skeleton_; }

private:
    void decodeCached(const AnimClip& clip, uint32_t frame, LocalPose& dst, uint64_t& cacheUid, uint32_t& cacheFrame);

    const Skeleton* skeleton_ = nullptr;
    LocalPose keyA_;
    LocalPose keyB_;
    uint64_t cacheUidA_ = 0;
    uint64_t cacheUidB_ = 0;
    uint32_t cacheFrameA_ = 0xFFFFFFFFu;
    uint32_t cacheFrameB_ = 0xFFFFFFFFu;
};

}  // namespace cykine
