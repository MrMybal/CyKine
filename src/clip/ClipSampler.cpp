// CyKine — Clip sampling and root motion extraction.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/clip/ClipSampler.h"
#include "core/Trace.h"

#include <cyskalyr/core/Math.h>
#include <utility>

#include "simd/SimdKernels.h"

namespace cykine {
namespace {
CYKINE_TRACE_VALUE(kSampleBones, "CyKine.SampleBones", "bones", UInt64);
}  // namespace

float wrapClipTime(const AnimClip& clip, float timeSeconds) {
    const float d = clip.duration();
    if (d <= 0.0f) {
        return 0.0f;
    }
    if (clip.looping()) {
        float t = cyskalyr::fmod(timeSeconds, d);
        if (t < 0.0f) {
            t += d;
        }
        return t;
    }
    return cyskalyr::clamp(timeSeconds, 0.0f, d);
}

cyskalyr::Transform rootMotionReference(const cyskalyr::Transform& root, RootMotionMode mode) {
    cyskalyr::Transform ref;
    if (mode == RootMotionMode::None) {
        return ref;
    }
    ref.translation = cyskalyr::Vec3{root.translation.x, root.translation.y, 0.0f};  // on the ground (XY)
    if (mode == RootMotionMode::TranslationAndYaw) {
        const cyskalyr::Vec3 fwd = rotate(root.rotation, cyskalyr::Vec3::forward());
        const float yaw = cyskalyr::atan2(fwd.y, fwd.x);  // about +Z, positive to the right
        ref.rotation = cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3::up(), yaw);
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
    CYKINE_TRACE_SCOPE("CyKine.ClipSampler::sample");
    CYKINE_TRACE_SET(kSampleBones, out.boneCount());
    const float t = wrapClipTime(clip, timeSeconds);
    const float f = t * clip.sampleRate();
    cysokl::u32 k = static_cast<cysokl::u32>(f);
    if (k > clip.frameCount() - 2) {
        k = clip.frameCount() - 2;
    }
    float alpha = f - static_cast<float>(k);
    alpha = cyskalyr::clamp(alpha, 0.0f, 1.0f);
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
        const cyskalyr::Transform root = out.get(r);
        const cyskalyr::Transform ref = rootMotionReference(root, clip.rootMotion());
        out.set(r, (cyskalyr::inverse(ref) * root));
    }
}

void ClipSampler::sampleCurves(const AnimClip& clip, float timeSeconds, float* out, cysokl::u32 count) const {
    CYKINE_TRACE_SCOPE("CyKine.ClipSampler::sampleCurves");
    const float t = wrapClipTime(clip, timeSeconds);
    const float f = t * clip.sampleRate();
    cysokl::u32 k = static_cast<cysokl::u32>(f);
    if (k > clip.frameCount() - 2) {
        k = clip.frameCount() - 2;
    }
    const float alpha = cyskalyr::clamp(f - static_cast<float>(k), 0.0f, 1.0f);
    const cysokl::u32 n = count < clip.curveCount() ? count : clip.curveCount();
    for (cysokl::u32 c = 0; c < n; ++c) {
        const float a = clip.decodeCurve(c, k);
        const float b = clip.decodeCurve(c, k + 1);
        out[c] = a + (b - a) * alpha;
    }
}

cyskalyr::Transform ClipSampler::sampleRoot(const AnimClip& clip, float timeSeconds) const {
    const float t = cyskalyr::clamp(timeSeconds, 0.0f, clip.duration());
    const float f = t * clip.sampleRate();
    cysokl::u32 k = static_cast<cysokl::u32>(f);
    if (k > clip.frameCount() - 2) {
        k = clip.frameCount() - 2;
    }
    const float alpha = cyskalyr::clamp(f - static_cast<float>(k), 0.0f, 1.0f);
    const cysokl::u32 r = clip.rootBone();
    return cyskalyr::lerp(clip.decodeBone(*skeleton_, r, k), clip.decodeBone(*skeleton_, r, k + 1), alpha);
}

cyskalyr::Transform ClipSampler::rootMotionDelta(const AnimClip& clip, float fromTime, float toTime, bool wrapped) const {
    CYKINE_TRACE_SCOPE("CyKine.ClipSampler::rootMotionDelta");
    const RootMotionMode mode = clip.rootMotion();
    if (mode == RootMotionMode::None) {
        return {};
    }
    const cyskalyr::Transform from = rootMotionReference(sampleRoot(clip, fromTime), mode);
    const cyskalyr::Transform to = rootMotionReference(sampleRoot(clip, toTime), mode);
    if (!wrapped) {
        return (cyskalyr::inverse(from) * to);
    }
    const cyskalyr::Transform end = rootMotionReference(sampleRoot(clip, clip.duration()), mode);
    const cyskalyr::Transform start = rootMotionReference(sampleRoot(clip, 0.0f), mode);
    const cyskalyr::Transform firstLeg = (cyskalyr::inverse(from) * end);
    const cyskalyr::Transform secondLeg = (cyskalyr::inverse(start) * to);
    return (firstLeg * secondLeg);
}

}  // namespace cykine
