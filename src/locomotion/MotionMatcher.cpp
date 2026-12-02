// CyKine — Motion matching search and controller.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/locomotion/MotionMatcher.h"
#include "core/Trace.h"

#include <cyskalyr/core/Math.h>

#include "simd/SimdKernels.h"

namespace cykine {
namespace {
CYKINE_TRACE_VALUE(kSearchEntries, "CyKine.MotionSearchEntries", "entries", UInt64);
}  // namespace

Status MotionMatcher::create(const MotionDatabase& database, const MotionMatchSettings& settings) {
    if (database.entryCount() == 0) {
        return Status::InvalidArgument;
    }
    database_ = &database;
    settings_ = settings;
    const MotionFeatureWeights& w = settings.useDatabaseWeights ? database.defaultWeights() : settings.weights;
    for (cysokl::u32 g = 0; g < kMotionFeatureGroupCount; ++g) {
        for (cysokl::u32 d = kMotionFeatureGroups[g].begin; d < kMotionFeatureGroups[g].begin + kMotionFeatureGroups[g].count; ++d) {
            weights_[d] = w.group[g];
        }
    }
    return Status::Ok;
}

float MotionMatcher::cost(cysokl::u32 entry, const float* q) const {
    float acc = 0.0f;
    for (cysokl::u32 d = 0; d < kMotionFeatureDims; ++d) {
        const float diff = database_->feature(entry, d) - q[d];
        acc = acc + weights_[d] * (diff * diff);
    }
    return acc;
}

MotionMatchResult MotionMatcher::search(const float* q, cysokl::i32 exclude) const {
    CYKINE_TRACE_SCOPE("CyKine.MotionMatcher::search");
    CYKINE_TRACE_SET(kSearchEntries, database_->entryCount());
    MotionMatchResult best;
    best.cost = 1.0e30f;
    const simd::SimdKernels& k = simd::activeKernels();
    constexpr cysokl::u32 kChunk = 256;
    alignas(64) float dist[kChunk];
    const cysokl::u32 n = database_->entryCount();
    const MotionDatabaseEntry* ex = exclude >= 0 ? &database_->entry(static_cast<cysokl::u32>(exclude)) : nullptr;
    for (cysokl::u32 begin = 0; begin < n; begin += kChunk) {
        const cysokl::u32 count = (n - begin) < kChunk ? (n - begin) : kChunk;
        k.weightedSquaredDistances(database_->featuresDimMajor(), database_->rowStride(), kMotionFeatureDims, q,
                                   weights_, begin, count, dist);
        for (cysokl::u32 i = 0; i < count; ++i) {
            const cysokl::u32 r = begin + i;
            const MotionDatabaseEntry& e = database_->entry(r);
            if (e.valid == 0 || dist[i] >= best.cost) {
                continue;
            }
            if (ex != nullptr && e.clip == ex->clip &&
                (e.frame > ex->frame ? e.frame - ex->frame : ex->frame - e.frame) < settings_.minJumpFrames) {
                continue;
            }
            best.cost = dist[i];
            best.entry = r;
            best.found = true;
        }
    }
    return best;
}

TrajectoryPrediction predictTrajectory(cyskalyr::Vec2 v, cyskalyr::Vec2 vd, cyskalyr::Vec2 facing, cyskalyr::Vec2 desiredFacing, float halflife,
                                       const float times[kMotionTrajectoryPoints]) {
    TrajectoryPrediction p;
    const float y = (4.0f * 0.69314718056f / cyskalyr::max(halflife, 1.0e-3f)) * 0.5f;
    const cyskalyr::Vec2 j0 = v - vd;
    const float a0 = cyskalyr::atan2(facing.y, facing.x);  // yaw on the ground (x forward, y right)
    const float ad = cyskalyr::atan2(desiredFacing.y, desiredFacing.x);
    float da = a0 - ad;
    while (da > kPi) {
        da -= kTwoPi;
    }
    while (da < -kPi) {
        da += kTwoPi;
    }
    const float speedD = length(desiredFacing);
    for (cysokl::u32 i = 0; i < kMotionTrajectoryPoints; ++i) {
        const float t = times[i];
        const float e = cyskalyr::exp(-y * t);
        p.positions[i] = j0 * (e * (-2.0f / y - t) + 2.0f / y) + vd * t;
        const float a = speedD > 1.0e-4f ? ad + da * e * (1.0f + y * t) : a0;
        p.directions[i] = {cyskalyr::cos(a), cyskalyr::sin(a)};
    }
    return p;
}

// --- Controller ---------------------------------------------------------------------------
Status MotionMatchingController::create(const Skeleton& skeleton, const MotionDatabase& database,
                                        std::span<const AnimClip* const> clips, const MotionMatchSettings& settings,
                                        cysokl::u32 startEntry) {
    if (clips.size() != database.clipCount() || startEntry >= database.entryCount()) {
        return Status::InvalidArgument;
    }
    skeleton_ = &skeleton;
    database_ = &database;
    clips_.assign(clips.begin(), clips.end());
    settings_ = settings;
    Status s = matcher_.create(database, settings);
    if (failed(s) || failed(s = sampler_.create(skeleton)) || failed(s = inertializer_.create(skeleton.boneCount())) ||
        failed(s = history_[0].create(skeleton)) || failed(s = history_[1].create(skeleton))) {
        return s;
    }
    entry_ = startEntry;
    clip_ = database.entry(startEntry).clip;
    time_ = database.entry(startEntry).time;
    sinceSearch_ = settings.searchInterval;  // search on the first update
    historyValid_ = false;
    return Status::Ok;
}

void MotionMatchingController::buildQuery(cyskalyr::Vec2 desiredVelocity, cyskalyr::Vec2 desiredFacing, float* q) const {
    database_->row(entry_, q);
    const TrajectoryPrediction tp = predictTrajectory(velocity_, desiredVelocity, cyskalyr::Vec2{1, 0}, desiredFacing, settings_.trajectoryHalflife,
                                                      database_->trajectoryTimes());
    float raw[kMotionFeatureDims] = {};
    for (cysokl::u32 i = 0; i < kMotionTrajectoryPoints; ++i) {
        raw[15 + 2 * i] = tp.positions[i].x;
        raw[16 + 2 * i] = tp.positions[i].y;
        raw[21 + 2 * i] = tp.directions[i].x;
        raw[22 + 2 * i] = tp.directions[i].y;
    }
    for (cysokl::u32 d = 15; d < kMotionFeatureDims; ++d) {
        q[d] = (raw[d] - database_->mean()[d]) / database_->scale()[d];
    }
}

void MotionMatchingController::update(float dt, cyskalyr::Vec2 desiredVelocity, cyskalyr::Vec2 desiredFacing) {
    CYKINE_TRACE_SCOPE("CyKine.MotionMatchingController::update");
    jumped_ = false;
    lastDt_ = dt > 0.0f ? dt : lastDt_;
    const AnimClip& clip = *clips_[clip_];
    const float prev = time_;
    float t = time_ + dt;
    bool wrapped = false;
    bool atEnd = false;
    if (clip.looping()) {
        if (t >= clip.duration()) {
            t = cyskalyr::fmod(t, clip.duration());
            wrapped = true;
        }
    } else if (t >= clip.duration()) {
        t = clip.duration();
        atEnd = true;
    }
    time_ = t;
    rootDelta_ = sampler_.rootMotionDelta(clip, prev, time_, wrapped);
    if (dt > 0.0f) {
        velocity_ = cyskalyr::Vec2{rootDelta_.translation.x / dt, rootDelta_.translation.y / dt};
    }
    entry_ = database_->findEntry(clip_, time_);
    sinceSearch_ += dt;
    if (sinceSearch_ < settings_.searchInterval && !atEnd) {
        return;
    }
    sinceSearch_ = 0.0f;
    alignas(64) float q[kMotionFeatureDims];
    buildQuery(desiredVelocity, desiredFacing, q);
    const MotionMatchResult best = matcher_.search(q, static_cast<cysokl::i32>(entry_));
    const float current = database_->entry(entry_).valid != 0 && !atEnd ? matcher_.cost(entry_, q) : 1.0e30f;
    lastCost_ = current;
    if (best.found && best.cost < current - settings_.continuationBias) {
        const MotionDatabaseEntry& e = database_->entry(best.entry);
        clip_ = e.clip;
        time_ = e.time;
        entry_ = best.entry;
        lastCost_ = best.cost;
        pendingJump_ = true;
        jumped_ = true;
        ++jumps_;
    }
}

void MotionMatchingController::evaluate(LocalPose& out) {
    CYKINE_TRACE_SCOPE("CyKine.MotionMatchingController::evaluate");
    sampler_.sample(*clips_[clip_], time_, out);
    if (!historyValid_) {
        history_[0].copyFrom(out);
        history_[1].copyFrom(out);
        historyValid_ = true;
    }
    if (pendingJump_) {
        inertializer_.start(history_[0], history_[1], out, nullptr, lastDt_, settings_.blendTime);
        pendingJump_ = false;
    }
    if (inertializer_.active()) {
        inertializer_.apply(out, lastDt_, out);
    }
    history_[1].swapStorage(history_[0]);
    history_[0].copyFrom(out);
}

}  // namespace cykine
