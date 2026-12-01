// CyKine — ACL-style clip compression with model-space error verification.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/cook/ClipCompressor.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace cykine {
namespace {

struct TrackWork {
    TrackMode rotMode = TrackMode::Bind;
    TrackMode transMode = TrackMode::Bind;
    TrackMode scaleMode = TrackMode::Bind;
    uint8_t rotBits = 0;
    uint8_t transBits = 0;
    uint8_t scaleBits = 0;
    Vec3 transMin{}, transExt{};
    Vec3 scaleMin{}, scaleExt{};
};

float rotationErrorForBits(uint32_t bits) {
    const float step = 2.0f * bitpack::kSmallestThreeRange / static_cast<float>((1u << bits) - 1u);
    return 2.0f * step;  // conservative angle error (radians)
}

float rangedErrorForBits(float extent, uint32_t bits) {
    return 0.5f * extent / static_cast<float>((1u << bits) - 1u) * 1.7320508f;
}

uint8_t initialBits(float lever, float tolerance, uint8_t minBits, uint8_t maxBits, bool rotation, float extent) {
    for (uint8_t b = minBits; b < maxBits; ++b) {
        const float err = rotation ? rotationErrorForBits(b) * lever : rangedErrorForBits(extent, b) * lever;
        if (err <= tolerance) {
            return b;
        }
    }
    return maxBits;
}

void encodeRotation(std::vector<uint32_t>& bits, uint64_t base, uint32_t b, Quat q) {
    float c[4] = {q.x, q.y, q.z, q.w};
    uint32_t largest = 0;
    for (uint32_t i = 1; i < 4; ++i) {
        if (std::fabs(c[i]) > std::fabs(c[largest])) {
            largest = i;
        }
    }
    if (c[largest] < 0.0f) {
        for (float& v : c) {
            v = -v;
        }
    }
    bitpack::write(bits, base, 2, largest);
    uint32_t k = 0;
    for (uint32_t i = 0; i < 4; ++i) {
        if (i == largest) {
            continue;
        }
        const float u = (c[i] / bitpack::kSmallestThreeRange + 1.0f) * 0.5f;
        bitpack::write(bits, base + 2 + static_cast<uint64_t>(k) * b, b, bitpack::quantizeUnit(u, b));
        ++k;
    }
}

void encodeRanged(std::vector<uint32_t>& bits, uint64_t base, uint32_t b, Vec3 v, Vec3 mn, Vec3 ext) {
    const float vv[3] = {v.x, v.y, v.z};
    const float mm[3] = {mn.x, mn.y, mn.z};
    const float ee[3] = {ext.x, ext.y, ext.z};
    for (uint32_t k = 0; k < 3; ++k) {
        const float u = ee[k] > 0.0f ? (vv[k] - mm[k]) / ee[k] : 0.0f;
        bitpack::write(bits, base + static_cast<uint64_t>(k) * b, b, bitpack::quantizeUnit(u, b));
    }
}

struct Dense {
    uint32_t bones = 0;
    uint32_t frames = 0;
    std::vector<Transform> local;  // frame-major
    const Transform& at(uint32_t f, uint32_t b) const { return local[static_cast<size_t>(f) * bones + b]; }
};

Dense buildDense(const Skeleton& skeleton, const RawAnimClip& raw) {
    Dense d;
    d.bones = skeleton.boneCount();
    d.frames = raw.frameCount;
    d.local.resize(static_cast<size_t>(d.bones) * d.frames);
    for (uint32_t b = 0; b < d.bones; ++b) {
        Quat prev = skeleton.bindLocal(b).rotation;
        for (uint32_t f = 0; f < d.frames; ++f) {
            Transform t = raw.sampleBone(skeleton, b, f);
            t.rotation = alignHemisphere(t.rotation, prev);
            prev = t.rotation;
            d.local[static_cast<size_t>(f) * d.bones + b] = t;
        }
    }
    return d;
}

AnimClipData encode(const Skeleton& skeleton, const RawAnimClip& raw, const Dense& dense,
                    const std::vector<TrackWork>& work, const std::vector<CurveFormat>& curveFormats,
                    const std::vector<std::vector<float>>& curveValues) {
    (void)skeleton;
    AnimClipData d;
    d.name = raw.name;
    d.id = ClipId(std::string_view(raw.name));
    d.sampleRate = raw.sampleRate;
    d.frameCount = raw.frameCount;
    d.boneCount = dense.bones;
    d.loop = raw.loop;
    d.rootMotion = raw.rootMotion;
    d.rootBone = raw.rootBone;
    d.tracks.resize(dense.bones);
    uint32_t bitCursor = 0;
    for (uint32_t b = 0; b < dense.bones; ++b) {
        const TrackWork& w = work[b];
        BoneTrackFormat& t = d.tracks[b];
        t.rotationMode = w.rotMode;
        t.translationMode = w.transMode;
        t.scaleMode = w.scaleMode;
        t.constantOffset = static_cast<uint32_t>(d.constants.size());
        t.rangeOffset = static_cast<uint32_t>(d.ranges.size());
        const Transform& first = dense.at(0, b);
        if (w.rotMode == TrackMode::Constant) {
            const Quat q = normalize(first.rotation);
            d.constants.insert(d.constants.end(), {q.x, q.y, q.z, q.w});
        }
        if (w.transMode == TrackMode::Constant) {
            d.constants.insert(d.constants.end(), {first.translation.x, first.translation.y, first.translation.z});
        }
        if (w.scaleMode == TrackMode::Constant) {
            d.constants.insert(d.constants.end(), {first.scale.x, first.scale.y, first.scale.z});
        }
        if (w.transMode == TrackMode::Animated) {
            d.ranges.insert(d.ranges.end(), {w.transMin.x, w.transMin.y, w.transMin.z, w.transExt.x, w.transExt.y,
                                             w.transExt.z});
        }
        if (w.scaleMode == TrackMode::Animated) {
            d.ranges.insert(d.ranges.end(), {w.scaleMin.x, w.scaleMin.y, w.scaleMin.z, w.scaleExt.x, w.scaleExt.y,
                                             w.scaleExt.z});
        }
        if (w.rotMode == TrackMode::Animated) {
            t.rotationBits = w.rotBits;
            t.rotationBitOffset = bitCursor;
            bitCursor += 2u + 3u * w.rotBits;
        }
        if (w.transMode == TrackMode::Animated) {
            t.translationBits = w.transBits;
            t.translationBitOffset = bitCursor;
            bitCursor += 3u * w.transBits;
        }
        if (w.scaleMode == TrackMode::Animated) {
            t.scaleBits = w.scaleBits;
            t.scaleBitOffset = bitCursor;
            bitCursor += 3u * w.scaleBits;
        }
    }
    d.curves = curveFormats;
    for (CurveFormat& c : d.curves) {
        if (c.mode == TrackMode::Animated) {
            c.bitOffset = bitCursor;
            bitCursor += c.bits;
        }
    }
    d.frameStrideBits = bitCursor;
    const uint64_t totalBits = static_cast<uint64_t>(d.frameStrideBits) * d.frameCount;
    d.bits.assign(static_cast<size_t>((totalBits + 31) / 32) + 1, 0u);
    for (uint32_t f = 0; f < d.frameCount; ++f) {
        const uint64_t frameBase = static_cast<uint64_t>(f) * d.frameStrideBits;
        for (uint32_t b = 0; b < dense.bones; ++b) {
            const TrackWork& w = work[b];
            const BoneTrackFormat& t = d.tracks[b];
            const Transform& x = dense.at(f, b);
            if (w.rotMode == TrackMode::Animated) {
                encodeRotation(d.bits, frameBase + t.rotationBitOffset, w.rotBits, x.rotation);
            }
            if (w.transMode == TrackMode::Animated) {
                encodeRanged(d.bits, frameBase + t.translationBitOffset, w.transBits, x.translation, w.transMin,
                             w.transExt);
            }
            if (w.scaleMode == TrackMode::Animated) {
                encodeRanged(d.bits, frameBase + t.scaleBitOffset, w.scaleBits, x.scale, w.scaleMin, w.scaleExt);
            }
        }
        for (size_t c = 0; c < d.curves.size(); ++c) {
            const CurveFormat& cf = d.curves[c];
            if (cf.mode != TrackMode::Animated) {
                continue;
            }
            const float v = curveValues[c][curveValues[c].size() == 1 ? 0 : f];
            const float u = cf.extent > 0.0f ? (v - cf.minValue) / cf.extent : 0.0f;
            bitpack::write(d.bits, frameBase + cf.bitOffset, cf.bits, bitpack::quantizeUnit(u, cf.bits));
        }
    }
    d.notifies = raw.notifies;
    std::sort(d.notifies.begin(), d.notifies.end(),
              [](const AnimNotifyDesc& a, const AnimNotifyDesc& b) { return a.time < b.time; });
    d.syncMarkers = raw.syncMarkers;
    std::sort(d.syncMarkers.begin(), d.syncMarkers.end(),
              [](const SyncMarkerDesc& a, const SyncMarkerDesc& b) { return a.time < b.time; });
    return d;
}

/// Model-space error per bone at virtual vertices, max over frames.
void boneErrors(const Skeleton& skeleton, const Dense& dense, const AnimClip& clip, float vvd,
                std::vector<float>& outBoneError, std::vector<float>& outLocalRot, std::vector<float>& outLocalTrans,
                std::vector<float>& outLocalScale) {
    const uint32_t n = dense.bones;
    outBoneError.assign(n, 0.0f);
    outLocalRot.assign(n, 0.0f);
    outLocalTrans.assign(n, 0.0f);
    outLocalScale.assign(n, 0.0f);
    std::vector<Transform> rawModel(n), decModel(n);
    for (uint32_t f = 0; f < dense.frames; ++f) {
        for (uint32_t b = 0; b < n; ++b) {
            const Transform r = dense.at(f, b);
            const Transform d = clip.decodeBone(skeleton, b, f);
            outLocalRot[b] = std::max(outLocalRot[b], quatAngleBetween(r.rotation, d.rotation));
            outLocalTrans[b] = std::max(outLocalTrans[b], distance(r.translation, d.translation));
            outLocalScale[b] = std::max(outLocalScale[b], distance(r.scale, d.scale));
            const int16_t p = skeleton.parent(b);
            rawModel[b] = p < 0 ? r : compose(rawModel[static_cast<uint32_t>(p)], r);
            decModel[b] = p < 0 ? d : compose(decModel[static_cast<uint32_t>(p)], d);
            const float reach = std::max(skeleton.descendantExtent(b), vvd);
            const Vec3 verts[4] = {{0, 0, 0}, {reach, 0, 0}, {0, reach, 0}, {0, 0, reach}};
            for (const Vec3& v : verts) {
                const float e = distance(transformPoint(rawModel[b], v), transformPoint(decModel[b], v));
                outBoneError[b] = std::max(outBoneError[b], e);
            }
        }
    }
}

}  // namespace

float measureClipError(const Skeleton& skeleton, const RawAnimClip& raw, const AnimClip& clip,
                       float virtualVertexDistance, uint32_t* worstBone) {
    if (worstBone != nullptr) {
        *worstBone = 0;
    }
    // A clip that does not describe this skeleton and these frames (empty, failed compression,
    // other rig) has no measurable error: decoding it would read outside its tracks.
    if (clip.boneCount() != skeleton.boneCount() || clip.frameCount() != raw.frameCount ||
        clip.data().tracks.size() != skeleton.boneCount()) {
        return std::numeric_limits<float>::infinity();
    }
    const Dense dense = buildDense(skeleton, raw);
    std::vector<float> e, lr, lt, ls;
    boneErrors(skeleton, dense, clip, virtualVertexDistance, e, lr, lt, ls);
    float m = 0.0f;
    uint32_t w = 0;
    for (uint32_t b = 0; b < e.size(); ++b) {
        if (e[b] > m) {
            m = e[b];
            w = b;
        }
    }
    if (worstBone != nullptr) {
        *worstBone = w;
    }
    return m;
}

Status compressClip(const Skeleton& skeleton, const RawAnimClip& raw, const CompressionSettings& settings,
                    AnimClip& out, CompressionReport* report) {
    const uint32_t n = skeleton.boneCount();
    if (raw.frameCount < 2 || raw.sampleRate <= 0.0f || raw.tracks.size() > n || settings.toleranceMeters <= 0.0f) {
        return Status::InvalidArgument;
    }
    for (const RawBoneTrack& t : raw.tracks) {
        if ((t.rotations.size() > 1 && t.rotations.size() != raw.frameCount) ||
            (t.translations.size() > 1 && t.translations.size() != raw.frameCount) ||
            (t.scales.size() > 1 && t.scales.size() != raw.frameCount)) {
            return Status::InvalidArgument;
        }
    }
    const Dense dense = buildDense(skeleton, raw);
    const float tol = settings.toleranceMeters;
    const float staticTol = tol * settings.staticThresholdFraction;
    const float vvd = settings.virtualVertexDistance;

    std::vector<TrackWork> work(n);
    CompressionReport rep;
    for (uint32_t b = 0; b < n; ++b) {
        TrackWork& w = work[b];
        const Transform bind = skeleton.bindLocal(b);
        const Transform first = dense.at(0, b);
        const float lever = skeleton.descendantExtent(b) + vvd;
        float maxAngle = 0.0f, maxTrans = 0.0f, maxScale = 0.0f;
        Vec3 tMin = first.translation, tMax = first.translation, sMin = first.scale, sMax = first.scale;
        for (uint32_t f = 1; f < dense.frames; ++f) {
            const Transform& x = dense.at(f, b);
            maxAngle = std::max(maxAngle, quatAngleBetween(x.rotation, first.rotation));
            maxTrans = std::max(maxTrans, distance(x.translation, first.translation));
            maxScale = std::max(maxScale, distance(x.scale, first.scale));
            tMin = vmin(tMin, x.translation);
            tMax = vmax(tMax, x.translation);
            sMin = vmin(sMin, x.scale);
            sMax = vmax(sMax, x.scale);
        }
        // Rotation
        if (maxAngle * lever <= staticTol) {
            w.rotMode = quatAngleBetween(first.rotation, bind.rotation) * lever <= staticTol ? TrackMode::Bind
                                                                                             : TrackMode::Constant;
        } else {
            w.rotMode = TrackMode::Animated;
            w.rotBits = initialBits(lever, tol, settings.minBits, settings.maxRotationBits, true, 0.0f);
        }
        // Translation
        if (maxTrans <= staticTol) {
            w.transMode = distance(first.translation, bind.translation) <= staticTol ? TrackMode::Bind
                                                                                    : TrackMode::Constant;
        } else {
            w.transMode = TrackMode::Animated;
            w.transMin = tMin;
            w.transExt = tMax - tMin;
            const float ext = std::max(w.transExt.x, std::max(w.transExt.y, w.transExt.z));
            w.transBits = initialBits(1.0f, tol, settings.minBits, settings.maxTranslationBits, false, ext);
        }
        // Scale
        if (maxScale * lever <= staticTol) {
            w.scaleMode = distance(first.scale, bind.scale) * lever <= staticTol ? TrackMode::Bind : TrackMode::Constant;
        } else {
            w.scaleMode = TrackMode::Animated;
            w.scaleMin = sMin;
            w.scaleExt = sMax - sMin;
            const float ext = std::max(w.scaleExt.x, std::max(w.scaleExt.y, w.scaleExt.z));
            w.scaleBits = initialBits(lever, tol, settings.minBits, settings.maxTranslationBits, false, ext);
        }
    }

    // Curves (16-bit range reduction, constant removal).
    std::vector<CurveFormat> curveFormats(raw.curves.size());
    std::vector<std::vector<float>> curveValues(raw.curves.size());
    for (size_t c = 0; c < raw.curves.size(); ++c) {
        const RawCurveTrack& rc = raw.curves[c];
        if (rc.values.empty() || (rc.values.size() != 1 && rc.values.size() != raw.frameCount)) {
            return Status::InvalidArgument;
        }
        curveValues[c] = rc.values;
        CurveFormat& cf = curveFormats[c];
        cf.id = rc.id.valid() ? rc.id : CurveId(std::string_view(rc.name));
        const auto [mn, mx] = std::minmax_element(rc.values.begin(), rc.values.end());
        if (*mx - *mn <= 1.0e-5f) {
            cf.mode = TrackMode::Constant;
            cf.minValue = rc.values[0];
        } else {
            cf.mode = TrackMode::Animated;
            cf.bits = settings.curveBits;
            cf.minValue = *mn;
            cf.extent = *mx - *mn;
        }
    }

    AnimClip clip;
    std::vector<float> boneErr, localRot, localTrans, localScale;
    uint32_t iteration = 0;
    for (;; ++iteration) {
        Status s = AnimClip::fromData(encode(skeleton, raw, dense, work, curveFormats, curveValues), clip);
        if (failed(s)) {
            return s;
        }
        boneErrors(skeleton, dense, clip, vvd, boneErr, localRot, localTrans, localScale);
        uint32_t worst = 0;
        for (uint32_t b = 1; b < n; ++b) {
            worst = boneErr[b] > boneErr[worst] ? b : worst;
        }
        rep.maxErrorMeters = boneErr[worst];
        rep.worstBone = worst;
        if (boneErr[worst] <= tol) {
            break;
        }
        if (iteration >= settings.maxIterations) {
            return Status::NotConverged;
        }
        // Bump the track with the largest contribution along the worst chain.
        const Vec3 worstPos = translationOf(skeleton.bindModel(worst));
        const float worstReach = std::max(skeleton.descendantExtent(worst), vvd);
        float bestContribution = -1.0f;
        int32_t bestBone = -1;
        int bestKind = -1;  // 0 rot, 1 trans, 2 scale
        for (int32_t c = static_cast<int32_t>(worst); c >= 0; c = skeleton.parent(static_cast<uint32_t>(c))) {
            const uint32_t cb = static_cast<uint32_t>(c);
            const float lever = distance(translationOf(skeleton.bindModel(cb)), worstPos) + worstReach;
            const TrackWork& w = work[cb];
            if (w.rotMode == TrackMode::Animated && w.rotBits < settings.maxRotationBits &&
                localRot[cb] * lever > bestContribution) {
                bestContribution = localRot[cb] * lever;
                bestBone = c;
                bestKind = 0;
            }
            if (w.transMode == TrackMode::Animated && w.transBits < settings.maxTranslationBits &&
                localTrans[cb] > bestContribution) {
                bestContribution = localTrans[cb];
                bestBone = c;
                bestKind = 1;
            }
            if (w.scaleMode == TrackMode::Animated && w.scaleBits < settings.maxTranslationBits &&
                localScale[cb] * lever > bestContribution) {
                bestContribution = localScale[cb] * lever;
                bestBone = c;
                bestKind = 2;
            }
        }
        if (bestBone < 0) {
            return Status::NotConverged;
        }
        TrackWork& w = work[static_cast<uint32_t>(bestBone)];
        const uint8_t step = bestContribution > 4.0f * tol ? 2 : 1;
        if (bestKind == 0) {
            w.rotBits = static_cast<uint8_t>(std::min<uint32_t>(w.rotBits + step, settings.maxRotationBits));
        } else if (bestKind == 1) {
            w.transBits = static_cast<uint8_t>(std::min<uint32_t>(w.transBits + step, settings.maxTranslationBits));
        } else {
            w.scaleBits = static_cast<uint8_t>(std::min<uint32_t>(w.scaleBits + step, settings.maxTranslationBits));
        }
    }

    uint32_t rotBitsSum = 0, rotAnimated = 0;
    for (const TrackWork& w : work) {
        for (const TrackMode m : {w.rotMode, w.transMode, w.scaleMode}) {
            rep.bindTracks += m == TrackMode::Bind ? 1u : 0u;
            rep.constantTracks += m == TrackMode::Constant ? 1u : 0u;
            rep.animatedTracks += m == TrackMode::Animated ? 1u : 0u;
        }
        if (w.rotMode == TrackMode::Animated) {
            rotBitsSum += w.rotBits;
            ++rotAnimated;
        }
    }
    rep.averageRotationBits = rotAnimated > 0 ? static_cast<float>(rotBitsSum) / static_cast<float>(rotAnimated) : 0.0f;
    rep.iterations = iteration;
    rep.rawBytes = raw.rawSizeBytes();
    rep.compressedBytes = clip.compressedSizeBytes();
    rep.ratio = rep.compressedBytes > 0 ? static_cast<float>(rep.rawBytes) / static_cast<float>(rep.compressedBytes) : 0.0f;
    out = std::move(clip);
    if (report != nullptr) {
        *report = rep;
    }
    return Status::Ok;
}

}  // namespace cykine
