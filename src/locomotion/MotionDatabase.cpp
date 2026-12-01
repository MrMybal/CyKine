// CyKine — Motion database storage, normalization and codec.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/locomotion/MotionDatabase.h"

#include <cmath>

#include "cykine/cook/BinaryCodec.h"

namespace cykine {

void MotionDatabase::normalize(const float* raw, float* out) const {
    for (uint32_t d = 0; d < kMotionFeatureDims; ++d) {
        out[d] = (raw[d] - mean_[d]) / scale_[d];
    }
}

void MotionDatabase::row(uint32_t entry, float* outNormalized) const {
    for (uint32_t d = 0; d < kMotionFeatureDims; ++d) {
        outNormalized[d] = feature(entry, d);
    }
}

uint32_t MotionDatabase::findEntry(uint32_t clip, float time) const {
    if (clip >= clipFirst_.size() || clipCount_[clip] == 0) {
        return 0;
    }
    const uint32_t first = clipFirst_[clip];
    uint32_t best = first;
    float bestDt = 1.0e30f;
    for (uint32_t i = first; i < first + clipCount_[clip]; ++i) {
        const float dt = std::fabs(entries_[i].time - time);
        if (dt < bestDt) {
            bestDt = dt;
            best = i;
        }
    }
    return best;
}

Status MotionDatabase::assign(float sampleRate, const float trajectoryTimes[3], std::vector<MotionDatabaseEntry> entries,
                              std::vector<uint32_t> clipFirst, std::vector<uint32_t> clipCount,
                              const float* raw, const MotionFeatureWeights& weights) {
    const uint32_t n = static_cast<uint32_t>(entries.size());
    if (n == 0) {
        return Status::InvalidArgument;
    }
    // Per-dimension mean, per-group scale (average std of the group's dims).
    double sum[kMotionFeatureDims] = {}, sq[kMotionFeatureDims] = {};
    for (uint32_t r = 0; r < n; ++r) {
        for (uint32_t d = 0; d < kMotionFeatureDims; ++d) {
            const double v = raw[static_cast<size_t>(r) * kMotionFeatureDims + d];
            sum[d] += v;
            sq[d] += v * v;
        }
    }
    float mean[kMotionFeatureDims], scale[kMotionFeatureDims];
    float stdv[kMotionFeatureDims];
    for (uint32_t d = 0; d < kMotionFeatureDims; ++d) {
        const double m = sum[d] / n;
        mean[d] = static_cast<float>(m);
        const double var = sq[d] / n - m * m;
        stdv[d] = static_cast<float>(std::sqrt(var > 0.0 ? var : 0.0));
    }
    for (const MotionFeatureGroupRange& g : kMotionFeatureGroups) {
        float s = 0.0f;
        for (uint32_t d = g.begin; d < g.begin + g.count; ++d) {
            s += stdv[d];
        }
        s /= static_cast<float>(g.count);
        s = s > 1.0e-4f ? s : 1.0f;
        for (uint32_t d = g.begin; d < g.begin + g.count; ++d) {
            scale[d] = s;
        }
    }
    const uint32_t stride = roundUp(n, 16);
    std::vector<float> norm(static_cast<size_t>(stride) * kMotionFeatureDims, 0.0f);
    for (uint32_t r = 0; r < n; ++r) {
        for (uint32_t d = 0; d < kMotionFeatureDims; ++d) {
            norm[static_cast<size_t>(d) * stride + r] = (raw[static_cast<size_t>(r) * kMotionFeatureDims + d] - mean[d]) / scale[d];
        }
    }
    return assignNormalized(sampleRate, trajectoryTimes, std::move(entries), std::move(clipFirst), std::move(clipCount),
                            norm.data(), stride, mean, scale, weights);
}

Status MotionDatabase::assignNormalized(float sampleRate, const float trajectoryTimes[3],
                                        std::vector<MotionDatabaseEntry> entries, std::vector<uint32_t> clipFirst,
                                        std::vector<uint32_t> clipCount, const float* normalizedDimMajor,
                                        uint32_t rowStride, const float* mean, const float* scale,
                                        const MotionFeatureWeights& weights) {
    if (entries.empty() || rowStride < entries.size() || rowStride % 16 != 0 || clipFirst.size() != clipCount.size()) {
        return Status::InvalidArgument;
    }
    if (!features_.resize(static_cast<size_t>(rowStride) * kMotionFeatureDims)) {
        return Status::OutOfMemory;
    }
    for (size_t i = 0; i < features_.size(); ++i) {
        features_[i] = normalizedDimMajor[i];
    }
    entries_ = std::move(entries);
    clipFirst_ = std::move(clipFirst);
    clipCount_ = std::move(clipCount);
    rowStride_ = rowStride;
    sampleRate_ = sampleRate;
    for (uint32_t i = 0; i < kMotionTrajectoryPoints; ++i) {
        trajectoryTimes_[i] = trajectoryTimes[i];
    }
    for (uint32_t d = 0; d < kMotionFeatureDims; ++d) {
        mean_[d] = mean[d];
        scale_[d] = scale[d];
    }
    weights_ = weights;
    return Status::Ok;
}

Status MotionDatabase::encode(std::vector<uint8_t>& out) const {
    BinaryWriter w;
    w.u32(kMotionFeatureDims);
    w.f32(sampleRate_);
    w.raw(trajectoryTimes_, sizeof(trajectoryTimes_));
    w.raw(mean_, sizeof(mean_));
    w.raw(scale_, sizeof(scale_));
    w.pod(weights_);
    w.podArray(entries_);
    w.podArray(clipFirst_);
    w.podArray(clipCount_);
    w.u32(rowStride_);
    w.raw(features_.data(), features_.size() * sizeof(float));
    out = std::move(w.bytes());
    return Status::Ok;
}

Status MotionDatabase::decode(std::span<const uint8_t> bytes) {
    BinaryReader r(bytes);
    if (r.u32() != kMotionFeatureDims) {
        return Status::VersionMismatch;
    }
    const float rate = r.f32();
    float times[kMotionTrajectoryPoints], mean[kMotionFeatureDims], scale[kMotionFeatureDims];
    r.raw(times, sizeof(times));
    r.raw(mean, sizeof(mean));
    r.raw(scale, sizeof(scale));
    const MotionFeatureWeights weights = r.pod<MotionFeatureWeights>();
    std::vector<MotionDatabaseEntry> entries;
    std::vector<uint32_t> first, count;
    r.podArray(entries);
    r.podArray(first);
    r.podArray(count);
    const uint32_t stride = r.u32();
    if (!r.ok() || stride < entries.size() || static_cast<uint64_t>(stride) * kMotionFeatureDims * 4 > r.remaining()) {
        return Status::CorruptData;
    }
    std::vector<float> feats(static_cast<size_t>(stride) * kMotionFeatureDims);
    r.raw(feats.data(), feats.size() * sizeof(float));
    if (!r.ok()) {
        return Status::CorruptData;
    }
    return assignNormalized(rate, times, std::move(entries), std::move(first), std::move(count), feats.data(), stride,
                            mean, scale, weights);
}

}  // namespace cykine
