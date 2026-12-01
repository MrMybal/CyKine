// CyKine — Compressed clip decoding.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/clip/AnimClip.h"

#include <atomic>
#include <cyskalyr/core/Math.h>

#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {
namespace {

std::atomic<cysokl::u64> gClipUid{1};

inline cyskalyr::Quat decodeRotation(const AnimClipData& d, const BoneTrackFormat& t, cysokl::u32 frame) {
    const cysokl::u64 base = static_cast<cysokl::u64>(frame) * d.frameStrideBits + t.rotationBitOffset;
    const cysokl::u32 largest = bitpack::read(d.bits.data(), base, 2);
    const cysokl::u32 b = t.rotationBits;
    float c[3];
    float sum = 0.0f;
    for (cysokl::u32 k = 0; k < 3; ++k) {
        const cysokl::u32 q = bitpack::read(d.bits.data(), base + 2 + static_cast<cysokl::u64>(k) * b, b);
        c[k] = (bitpack::dequantizeUnit(q, b) * 2.0f - 1.0f) * bitpack::kSmallestThreeRange;
        sum += c[k] * c[k];
    }
    const float l = cyskalyr::sqrt(sum < 1.0f ? 1.0f - sum : 0.0f);
    float comps[4];
    cysokl::u32 j = 0;
    for (cysokl::u32 i = 0; i < 4; ++i) {
        comps[i] = (i == largest) ? l : c[j++];
    }
    return cyskalyr::normalizeOr(cyskalyr::Quat{comps[0], comps[1], comps[2], comps[3]}, cyskalyr::Quat::identity(), kUnitEpsilon);
}

inline cyskalyr::Vec3 decodeRanged(const AnimClipData& d, cysokl::u32 bitOffset, cysokl::u32 bits, const float* range, cysokl::u32 frame) {
    const cysokl::u64 base = static_cast<cysokl::u64>(frame) * d.frameStrideBits + bitOffset;
    float v[3];
    for (cysokl::u32 k = 0; k < 3; ++k) {
        const cysokl::u32 q = bitpack::read(d.bits.data(), base + static_cast<cysokl::u64>(k) * bits, bits);
        v[k] = range[k] + bitpack::dequantizeUnit(q, bits) * range[3 + k];
    }
    return {v[0], v[1], v[2]};
}

}  // namespace

cyskalyr::Transform RawAnimClip::sampleBone(const Skeleton& skeleton, cysokl::u32 bone, cysokl::u32 frame) const {
    cyskalyr::Transform t = skeleton.bindLocal(bone);
    if (bone >= tracks.size()) {
        return t;
    }
    const RawBoneTrack& tr = tracks[bone];
    if (!tr.rotations.empty()) {
        t.rotation = cyskalyr::normalizeOr(tr.rotations[tr.rotations.size() == 1 ? 0 : frame], cyskalyr::Quat::identity(), kUnitEpsilon);
    }
    if (!tr.translations.empty()) {
        t.translation = tr.translations[tr.translations.size() == 1 ? 0 : frame];
    }
    if (!tr.scales.empty()) {
        t.scale = tr.scales[tr.scales.size() == 1 ? 0 : frame];
    }
    return t;
}

cysokl::usize RawAnimClip::rawSizeBytes() const {
    return static_cast<cysokl::usize>(frameCount) * (tracks.size() * 10u + curves.size()) * sizeof(float);
}

Status AnimClip::fromData(AnimClipData data, AnimClip& out) {
    if (data.frameCount < 2 || data.boneCount == 0 || data.tracks.size() != data.boneCount || data.sampleRate <= 0.0f) {
        return Status::InvalidArgument;
    }
    const cysokl::u64 totalBits = static_cast<cysokl::u64>(data.frameCount) * data.frameStrideBits;
    if (data.bits.size() < ((totalBits + 31) / 32) + 1) {
        return Status::CorruptData;
    }
    for (const BoneTrackFormat& t : data.tracks) {
        if ((t.rotationMode == TrackMode::Animated && (t.rotationBits == 0 || t.rotationBits > 16)) ||
            (t.translationMode == TrackMode::Animated && (t.translationBits == 0 || t.translationBits > 24)) ||
            (t.scaleMode == TrackMode::Animated && (t.scaleBits == 0 || t.scaleBits > 24))) {
            return Status::CorruptData;
        }
        if (t.constantOffset > data.constants.size() || t.rangeOffset > data.ranges.size()) {
            return Status::CorruptData;
        }
    }
    if (!data.id.valid()) {
        data.id = ClipId(std::string_view(data.name));
    }
    out.data_ = std::move(data);
    out.uid_ = gClipUid.fetch_add(1);
    return Status::Ok;
}

cysokl::i32 AnimClip::findCurve(CurveId id) const {
    for (cysokl::u32 i = 0; i < curveCount(); ++i) {
        if (data_.curves[i].id == id) {
            return static_cast<cysokl::i32>(i);
        }
    }
    return -1;
}

cysokl::usize AnimClip::compressedSizeBytes() const {
    // The CLIP section of `.cykine` format 2 (BinaryCodec.cpp), field by field: fixed fields
    // (id 8, sample rate 4, frame count 4, bone count 4, loop 1, root motion 1, root bone 4,
    // stride 4) and the seven u64 array counts, then the records. The same on every platform.
    constexpr cysokl::usize kFixed = 30 + 7 * 8;
    return kFixed + data_.tracks.size() * 28 + data_.curves.size() * 24 + data_.constants.size() * 4 +
           data_.ranges.size() * 4 + data_.bits.size() * 4 + data_.notifies.size() * 20 + data_.syncMarkers.size() * 12;
}

cyskalyr::Transform AnimClip::decodeBone(const Skeleton& skeleton, cysokl::u32 bone, cysokl::u32 frame) const {
    const BoneTrackFormat& t = data_.tracks[bone];
    cyskalyr::Transform r = skeleton.bindLocal(bone);
    const float* c = data_.constants.data() + t.constantOffset;
    cysokl::u32 ci = 0;
    switch (t.rotationMode) {
        case TrackMode::Bind: break;
        case TrackMode::Constant:
            r.rotation = {c[0], c[1], c[2], c[3]};
            ci = 4;
            break;
        case TrackMode::Animated: r.rotation = decodeRotation(data_, t, frame); break;
    }
    const float* range = data_.ranges.data() + t.rangeOffset;
    cysokl::u32 ri = 0;
    switch (t.translationMode) {
        case TrackMode::Bind: break;
        case TrackMode::Constant:
            r.translation = {c[ci], c[ci + 1], c[ci + 2]};
            ci += 3;
            break;
        case TrackMode::Animated:
            r.translation = decodeRanged(data_, t.translationBitOffset, t.translationBits, range, frame);
            ri = 6;
            break;
    }
    switch (t.scaleMode) {
        case TrackMode::Bind: break;
        case TrackMode::Constant: r.scale = {c[ci], c[ci + 1], c[ci + 2]}; break;
        case TrackMode::Animated: r.scale = decodeRanged(data_, t.scaleBitOffset, t.scaleBits, range + ri, frame); break;
    }
    return r;
}

void AnimClip::decodeFrame(const Skeleton& skeleton, cysokl::u32 frame, LocalPose& out) const {
    const cysokl::u32 n = data_.boneCount < out.boneCount() ? data_.boneCount : out.boneCount();
    for (cysokl::u32 b = 0; b < n; ++b) {
        out.set(b, decodeBone(skeleton, b, frame));
    }
}

float AnimClip::decodeCurve(cysokl::u32 curve, cysokl::u32 frame) const {
    const CurveFormat& c = data_.curves[curve];
    if (c.mode != TrackMode::Animated) {
        return c.minValue;
    }
    const cysokl::u64 base = static_cast<cysokl::u64>(frame) * data_.frameStrideBits + c.bitOffset;
    const cysokl::u32 q = bitpack::read(data_.bits.data(), base, c.bits);
    return c.minValue + bitpack::dequantizeUnit(q, c.bits) * c.extent;
}

}  // namespace cykine
