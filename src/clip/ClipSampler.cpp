// CyKine — Clip sampling and root motion extraction.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/clip/ClipSampler.h"

#include <cmath>
#include <utility>

#include "simd/SimdKernels.h"

namespace cykine {

float wrapClipTime(const AnimClip& clip, float timeSeconds) {
    const float d = clip.duration();
    if (d <= 0.0f) {
        return 0.0f;
    }
    if (clip.looping()) {
        float t = std::fmod(timeSeconds, d);
        if (t < 0.0f) {
            t += d;
        }
        return t;
    }
    return clamp(timeSeconds, 0.0f, d);
}

Transform rootMotionReference(const Transform& root, RootMotionMode mode) {
    Transform ref;
    if (mode == RootMotionMode::None) {
        return ref;
    }
    ref.translation = Vec3{root.translation.x, 0.0f, root.translation.z};
    if (mode == RootMotionMode::TranslationAndYaw) {
        const Vec3 fwd = rotate(root.rotation, Vec3{0.0f, 0.0f, 1.0f});
        const float yaw = std::atan2(fwd.x, fwd.z);
        ref.rotation = quatFromAxisAngle(Vec3{0.0f, 1.0f, 0.0f}, yaw);
    }
    return ref;
}

Status ClipSampler::create(const Skeleton& skeleton) {
    skeleton_ = &skeleton;
    Status s = keyA_.create(skeleton);
    if (failed(s)) {
        return s;
    }
    s = keyB_.create(skeleton);
    if (failed(s)) {
        return s;
    }
    keyA_.setBind(skeleton);
    keyB_.setBind(skeleton);
    cacheUidA_ = cacheUidB_ = 0;
    return Status::Ok;
}

void ClipSampler::decodeCached(const AnimClip& clip, cysokl::u32 frame, LocalPose& dst, cysokl::u64& cacheUid,
                               cysokl::u32& cacheFrame) {
    if (cacheUid == clip.uid() && cacheFrame == frame) {
        return;
    }
    clip.decodeFrame(*skeleton_, frame, dst);
    cacheUid = clip.uid();
    cacheFrame = frame;
}

void ClipSampler::sample(const AnimClip& clip, float timeSeconds, LocalPose& out, bool removeRootMotion) {
    const float t = wrapClipTime(clip, timeSeconds);
    const float f = t * clip.sampleRate();
    cysokl::u32 k = static_cast<cysokl::u32>(f);
    if (k > clip.frameCount() - 2) {
        k = clip.frameCount() - 2;
    }
    float alpha = f - static_cast<float>(k);
    alpha = clamp(alpha, 0.0f, 1.0f);
    // Keep the two decoded keys in A/B; swap roles when advancing by one frame.
    if (cacheUidB_ == clip.uid() && cacheFrameB_ == k && !(cacheUidA_ == clip.uid() && cacheFrameA_ == k)) {
        keyA_.swapStorage(keyB_);
        std::swap(cacheUidA_, cacheUidB_);
        std::swap(cacheFrameA_, cacheFrameB_);
    }
    decodeCached(clip, k, keyA_, cacheUidA_, cacheFrameA_);
    decodeCached(clip, k + 1, keyB_, cacheUidB_, cacheFrameB_);
    simd::activeKernels().blendPose(keyA_.data(), keyB_.data(), out.data(), out.stride(), alpha);

    if (removeRootMotion && clip.rootMotion() != RootMotionMode::None && clip.rootBone() < out.boneCount()) {
        const cysokl::u32 r = clip.rootBone();
        const Transform root = out.get(r);
        const Transform ref = rootMotionReference(root, clip.rootMotion());
        out.set(r, compose(inverse(ref), root));
    }
}

void ClipSampler::sampleCurves(const AnimClip& clip, float timeSeconds, float* out, cysokl::u32 count) const {
    const float t = wrapClipTime(clip, timeSeconds);
    const float f = t * clip.sampleRate();
    cysokl::u32 k = static_cast<cysokl::u32>(f);
    if (k > clip.frameCount() - 2) {
        k = clip.frameCount() - 2;
    }
    const float alpha = clamp(f - static_cast<float>(k), 0.0f, 1.0f);
    const cysokl::u32 n = count < clip.curveCount() ? count : clip.curveCount();
    for (cysokl::u32 c = 0; c < n; ++c) {
        const float a = clip.decodeCurve(c, k);
        const float b = clip.decodeCurve(c, k + 1);
        out[c] = a + (b - a) * alpha;
    }
}

Transform ClipSampler::sampleRoot(const AnimClip& clip, float timeSeconds) const {
    const float t = clamp(timeSeconds, 0.0f, clip.duration());
    const float f = t * clip.sampleRate();
    cysokl::u32 k = static_cast<cysokl::u32>(f);
    if (k > clip.frameCount() - 2) {
        k = clip.frameCount() - 2;
    }
    const float alpha = clamp(f - static_cast<float>(k), 0.0f, 1.0f);
    const cysokl::u32 r = clip.rootBone();
    return lerpTransform(clip.decodeBone(*skeleton_, r, k), clip.decodeBone(*skeleton_, r, k + 1), alpha);
}

Transform ClipSampler::rootMotionDelta(const AnimClip& clip, float fromTime, float toTime, bool wrapped) const {
    const RootMotionMode mode = clip.rootMotion();
    if (mode == RootMotionMode::None) {
        return {};
    }
    const Transform from = rootMotionReference(sampleRoot(clip, fromTime), mode);
    const Transform to = rootMotionReference(sampleRoot(clip, toTime), mode);
    if (!wrapped) {
        return compose(inverse(from), to);
    }
    const Transform end = rootMotionReference(sampleRoot(clip, clip.duration()), mode);
    const Transform start = rootMotionReference(sampleRoot(clip, 0.0f), mode);
    const Transform firstLeg = compose(inverse(from), end);
    const Transform secondLeg = compose(inverse(start), to);
    return compose(firstLeg, secondLeg);
}

}  // namespace cykine
