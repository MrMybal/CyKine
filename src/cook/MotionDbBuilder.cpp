// CyKine — Motion matching database builder.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/cook/MotionDbBuilder.h"
#include "core/Trace.h"

#include <cyskalyr/core/Math.h>
#include <vector>

#include "cykine/clip/ClipSampler.h"
#include "cykine/skeleton/Pose.h"

namespace cykine {
namespace {

/// Root reference delta from `t0` to `t0 + dt` (dt may exceed the clip length on loops).
cyskalyr::Transform rootDelta(const ClipSampler& sampler, const AnimClip& clip, float t0, float dt) {
    const float d = clip.duration();
    if (clip.rootMotion() == RootMotionMode::None || d <= 0.0f) {
        return {};
    }
    if (dt < 0.0f) {
        float from = t0 + dt;
        bool wrapped = false;
        if (from < 0.0f) {
            if (clip.looping()) {
                from += d;
                wrapped = true;
            } else {
                from = 0.0f;
            }
        }
        return cyskalyr::inverse(sampler.rootMotionDelta(clip, from, t0, wrapped));
    }
    cyskalyr::Transform acc{};
    float t = t0;
    float rem = dt;
    for (int guard = 0; rem > 1.0e-6f && guard < 64; ++guard) {
        const float toEnd = d - t;
        if (!clip.looping()) {
            acc = (acc * (sampler.rootMotionDelta(clip, t, cyskalyr::min(d, t + rem), false)));
            break;
        }
        if (rem < toEnd) {
            acc = (acc * (sampler.rootMotionDelta(clip, t, t + rem, false)));
            rem = 0.0f;
        } else {
            acc = (acc * (sampler.rootMotionDelta(clip, t, d, false)));
            rem -= toEnd;
            t = 0.0f;
        }
    }
    return acc;
}

float wrapForward(const AnimClip& clip, float t) {
    const float d = clip.duration();
    if (clip.looping()) {
        t = cyskalyr::fmod(t, d);
        return t < 0.0f ? t + d : t;
    }
    return cyskalyr::clamp(t, 0.0f, d);
}

struct FeatureContext {
    ClipSampler sampler;
    LocalPose pose;
    ModelPose model;
};

void features(FeatureContext& ctx, const Skeleton& skeleton, const AnimClip& clip, float time,
              const MotionDbSettings& s, float out[kMotionFeatureDims]) {
    auto positions = [&](float t, cyskalyr::Vec3 p[3]) {
        ctx.sampler.sample(clip, wrapForward(clip, t), ctx.pose, true);
        localToModel(skeleton, ctx.pose, ctx.model);
        p[0] = ctx.model.position(s.leftFoot);
        p[1] = ctx.model.position(s.rightFoot);
        p[2] = ctx.model.position(s.hip);
    };
    cyskalyr::Vec3 now[3], fwd[3], back[3];
    positions(time, now);
    positions(time + s.velocityDt, fwd);
    positions(time - s.velocityDt, back);
    const cyskalyr::Transform dF = rootDelta(ctx.sampler, clip, time, s.velocityDt);
    const cyskalyr::Transform dB = rootDelta(ctx.sampler, clip, time, -s.velocityDt);
    cyskalyr::Vec3 vel[3];
    for (int i = 0; i < 3; ++i) {
        const cyskalyr::Vec3 pf = transformPoint(dF, fwd[i]);
        const cyskalyr::Vec3 pb = transformPoint(dB, back[i]);
        vel[i] = (pf - pb) / (2.0f * s.velocityDt);
    }
    cysokl::u32 k = 0;
    for (int i = 0; i < 2; ++i) {
        out[k++] = now[i].x;
        out[k++] = now[i].y;
        out[k++] = now[i].z;
    }
    for (int i = 0; i < 2; ++i) {
        out[k++] = vel[i].x;
        out[k++] = vel[i].y;
        out[k++] = vel[i].z;
    }
    out[k++] = vel[2].x;
    out[k++] = vel[2].y;
    out[k++] = vel[2].z;
    cyskalyr::Transform traj[kMotionTrajectoryPoints];
    for (cysokl::u32 i = 0; i < kMotionTrajectoryPoints; ++i) {
        traj[i] = rootDelta(ctx.sampler, clip, time, s.trajectoryTimes[i]);
        out[k++] = traj[i].translation.x;
        out[k++] = traj[i].translation.y;
    }
    for (cysokl::u32 i = 0; i < kMotionTrajectoryPoints; ++i) {
        const cyskalyr::Vec3 dir = rotate(traj[i].rotation, cyskalyr::Vec3::forward());
        out[k++] = dir.x;
        out[k++] = dir.y;
    }
}

Status makeContext(const Skeleton& skeleton, FeatureContext& ctx) {
    Status st = ctx.sampler.create(skeleton);
    if (failed(st) || failed(st = ctx.pose.create(skeleton))) {
        return st;
    }
    return ctx.model.create(skeleton);
}

}  // namespace

void computeMotionFeatures(const Skeleton& skeleton, const AnimClip& clip, float time, const MotionDbSettings& settings,
                           float out[kMotionFeatureDims]) {
    FeatureContext ctx;
    if (failed(makeContext(skeleton, ctx))) {
        return;
    }
    features(ctx, skeleton, clip, time, settings, out);
}

Status buildMotionDatabase(const Skeleton& skeleton, std::span<const AnimClip* const> clips,
                           const MotionDbSettings& settings, MotionDatabase& out) {
    CYKINE_TRACE_SCOPE("CyKine.buildMotionDatabase");
    if (clips.empty() || settings.leftFoot >= skeleton.boneCount() || settings.rightFoot >= skeleton.boneCount() ||
        settings.hip >= skeleton.boneCount()) {
        return Status::InvalidArgument;
    }
    FeatureContext ctx;
    Status st = makeContext(skeleton, ctx);
    if (failed(st)) {
        return st;
    }
    std::vector<MotionDatabaseEntry> entries;
    std::vector<cysokl::u32> first, count;
    std::vector<float> raw;
    const float horizon = settings.trajectoryTimes[kMotionTrajectoryPoints - 1];
    float rate = clips[0]->sampleRate();
    for (cysokl::u32 c = 0; c < clips.size(); ++c) {
        const AnimClip& clip = *clips[c];
        first.push_back(static_cast<cysokl::u32>(entries.size()));
        cysokl::u32 added = 0;
        // Looping clips: skip the duplicated last key (same as the first).
        const cysokl::u32 frames = clip.looping() ? clip.frameCount() - 1 : clip.frameCount();
        for (cysokl::u32 f = 0; f < frames; f += settings.frameStep) {
            const float t = static_cast<float>(f) / clip.sampleRate();
            MotionDatabaseEntry e;
            e.clip = c;
            e.frame = f;
            e.time = t;
            e.valid = (clip.looping() || t + horizon <= clip.duration()) ? 1u : 0u;
            float fv[kMotionFeatureDims];
            features(ctx, skeleton, clip, t, settings, fv);
            raw.insert(raw.end(), fv, fv + kMotionFeatureDims);
            entries.push_back(e);
            ++added;
        }
        count.push_back(added);
        rate = clip.sampleRate();
    }
    return out.assign(rate, settings.trajectoryTimes, std::move(entries), std::move(first), std::move(count),
                      raw.data(), settings.weights);
}

}  // namespace cykine
