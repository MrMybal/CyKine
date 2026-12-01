// CyKine — Motion database storage, normalization and codec.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/locomotion/MotionDatabase.h"

#include <cyskalyr/core/Math.h>

#include "cykine/cook/BinaryCodec.h"

namespace cykine {

void MotionDatabase::normalize(const float* raw, float* out) const {
    for (cysokl::u32 d = 0; d < kMotionFeatureDims; ++d) {
        out[d] = (raw[d] - mean_[d]) / scale_[d];
    }
}

void MotionDatabase::row(cysokl::u32 entry, float* outNormalized) const {
    for (cysokl::u32 d = 0; d < kMotionFeatureDims; ++d) {
        outNormalized[d] = feature(entry, d);
    }
}

cysokl::u32 MotionDatabase::findEntry(cysokl::u32 clip, float time) const {
    if (clip >= clipFirst_.size() || clipCount_[clip] == 0) {
        return 0;
    }
    const cysokl::u32 first = clipFirst_[clip];
    cysokl::u32 best = first;
    float bestDt = 1.0e30f;
    for (cysokl::u32 i = first; i < first + clipCount_[clip]; ++i) {
        const float dt = cyskalyr::abs(entries_[i].time - time);
        if (dt < bestDt) {
            bestDt = dt;
            best = i;
        }
    }
    return best;
}

Status MotionDatabase::assign(float sampleRate, const float trajectoryTimes[3], std::vector<MotionDatabaseEntry> entries,
                              std::vector<cysokl::u32> clipFirst, std::vector<cysokl::u32> clipCount,
                              const float* raw, const MotionFeatureWeights& weights) {
    const cysokl::u32 n = static_cast<cysokl::u32>(entries.size());
    if (n == 0) {
        return Status::InvalidArgument;
    }
    // Per-dimension mean, per-group scale (average std of the group's dims).
    double sum[kMotionFeatureDims] = {}, sq[kMotionFeatureDims] = {};
    for (cysokl::u32 r = 0; r < n; ++r) {
        for (cysokl::u32 d = 0; d < kMotionFeatureDims; ++d) {
            const double v = raw[static_cast<cysokl::usize>(r) * kMotionFeatureDims + d];
            sum[d] += v;
            sq[d] += v * v;
        }
    }
    float mean[kMotionFeatureDims], scale[kMotionFeatureDims];
    float stdv[kMotionFeatureDims];
    for (cysokl::u32 d = 0; d < kMotionFeatureDims; ++d) {
        const double m = sum[d] / n;
        mean[d] = static_cast<float>(m);
        const double var = sq[d] / n - m * m;
        stdv[d] = static_cast<float>(cyskalyr::sqrt(var > 0.0 ? var : 0.0));
    }
    for (cysokl::u32 group = 0; group < kMotionFeatureGroupCount; ++group) {
        const MotionFeatureGroupRange& g = kMotionFeatureGroups[group];
        float s = 0.0f;
        for (cysokl::u32 d = g.begin; d < g.begin + g.count; ++d) {
            s += stdv[d];
        }
        s /= static_cast<float>(g.count);
        // Floor of the spread of a group: lengths and speeds in cm (groups 0 to 3), unit
        // directions (group 4). One floor for both would standardise centimetre noise.
        const float floor = group + 1 == kMotionFeatureGroupCount ? 1.0e-4f : 1.0e-2f;
        s = s > floor ? s : 1.0f;
        for (cysokl::u32 d = g.begin; d < g.begin + g.count; ++d) {
            scale[d] = s;
        }
    }
    const cysokl::u32 stride = roundUp(n, 16);
    std::vector<float> norm(static_cast<cysokl::usize>(stride) * kMotionFeatureDims, 0.0f);
    for (cysokl::u32 r = 0; r < n; ++r) {
        for (cysokl::u32 d = 0; d < kMotionFeatureDims; ++d) {
            norm[static_cast<cysokl::usize>(d) * stride + r] = (raw[static_cast<cysokl::usize>(r) * kMotionFeatureDims + d] - mean[d]) / scale[d];
        }
    }
    return assignNormalized(sampleRate, trajectoryTimes, std::move(entries), std::move(clipFirst), std::move(clipCount),
                            norm.data(), stride, mean, scale, weights);
}

Status MotionDatabase::assignNormalized(float sampleRate, const float trajectoryTimes[3],
                                        std::vector<MotionDatabaseEntry> entries, std::vector<cysokl::u32> clipFirst,
                                        std::vector<cysokl::u32> clipCount, const float* normalizedDimMajor,
                                        cysokl::u32 rowStride, const float* mean, const float* scale,
                                        const MotionFeatureWeights& weights) {
    if (entries.empty() || rowStride < entries.size() || rowStride % 16 != 0 || clipFirst.size() != clipCount.size()) {
        return Status::InvalidArgument;
    }
    if (!features_.resize(static_cast<cysokl::usize>(rowStride) * kMotionFeatureDims)) {
        return Status::OutOfMemory;
    }
    for (cysokl::usize i = 0; i < features_.size(); ++i) {
        features_[i] = normalizedDimMajor[i];
    }
    entries_ = std::move(entries);
    clipFirst_ = std::move(clipFirst);
    clipCount_ = std::move(clipCount);
    rowStride_ = rowStride;
    sampleRate_ = sampleRate;
    for (cysokl::u32 i = 0; i < kMotionTrajectoryPoints; ++i) {
        trajectoryTimes_[i] = trajectoryTimes[i];
    }
    for (cysokl::u32 d = 0; d < kMotionFeatureDims; ++d) {
        mean_[d] = mean[d];
        scale_[d] = scale[d];
    }
    weights_ = weights;
    return Status::Ok;
}

Status MotionDatabase::encode(std::vector<cysokl::u8>& out) const {
    BinaryWriter w;
    w.u32(kMotionFeatureDims);
    w.f32(sampleRate_);
    w.f32s(trajectoryTimes_);
    w.f32s(mean_);
    w.f32s(scale_);
    w.f32s(weights_.group);
    w.count(entries_.size());
    for (const MotionDatabaseEntry& e : entries_) {
        w.u32(e.clip);
        w.u32(e.frame);
        w.f32(e.time);
        w.u32(e.valid);
    }
    w.u32Array(clipFirst_);
    w.u32Array(clipCount_);
    w.u32(rowStride_);
    w.f32s(std::span<const float>(features_.data(), features_.size()));
    out = std::move(w.bytes());
    return Status::Ok;
}

Status MotionDatabase::decode(std::span<const cysokl::u8> bytes) {
    BinaryReader r(bytes);
    if (r.u32() != kMotionFeatureDims) {
        return Status::VersionMismatch;
    }
    const float rate = r.f32();
    float times[kMotionTrajectoryPoints], mean[kMotionFeatureDims], scale[kMotionFeatureDims];
    r.f32s(times);
    r.f32s(mean);
    r.f32s(scale);
    MotionFeatureWeights weights;
    r.f32s(weights.group);
    std::vector<MotionDatabaseEntry> entries(r.count(16));
    for (MotionDatabaseEntry& e : entries) {
        e.clip = r.u32();
        e.frame = r.u32();
        e.time = r.f32();
        e.valid = r.u32();
    }
    std::vector<cysokl::u32> first, count;
    r.u32Array(first);
    r.u32Array(count);
    const cysokl::u32 stride = r.u32();
    if (!r.ok() || stride < entries.size() || static_cast<cysokl::u64>(stride) * kMotionFeatureDims * 4 > r.remaining()) {
        return Status::CorruptData;
    }
    std::vector<float> feats(static_cast<cysokl::usize>(stride) * kMotionFeatureDims);
    r.f32s(feats);
    if (!r.ok()) {
        return Status::CorruptData;
    }
    return assignNormalized(rate, times, std::move(entries), std::move(first), std::move(count), feats.data(), stride,
                            mean, scale, weights);
}

}  // namespace cykine
