// CyKine — Animation clips: raw (cook input) and compressed runtime clips.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Compressed layout (ACL-style):
//  * static track removal (Bind = identical to the skeleton bind pose, Constant),
//  * rotations: Smallest-Three (2-bit index + 3 components, adaptive bit width per track),
//  * translations / scales: per-track range reduction + adaptive bit width,
//  * float curves (morph / FACS weights): range reduction, 16 bits,
//  * frame-major bitstream: sampling time t touches two contiguous records.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <string>
#include <vector>

#include "cykine/core/Hash.h"
#include "cykine/core/Status.h"
#include "cykine/core/Types.h"

namespace cykine {

class Skeleton;
class LocalPose;

enum class RootMotionMode : cysokl::u8 {
    None = 0,
    Translation = 1,        // horizontal (XY) root translation extracted
    TranslationAndYaw = 2,  // XY translation + yaw around +Z extracted
};

/// Timed event. duration == 0 -> instant event, > 0 -> window (begin/end).
struct AnimNotifyDesc {
    NotifyId id{};
    float time = 0.0f;      // seconds
    float duration = 0.0f;  // seconds
    cysokl::u32 payload = 0;   // user data (e.g. foot index for CyPhonyr footsteps)
};

/// Sync marker used by SyncGroups (e.g. "LeftFootDown").
struct SyncMarkerDesc {
    SyncMarkerId id{};
    float time = 0.0f;
};

// ---------------------------------------------------------------------------
// Raw clip (cook input)
// ---------------------------------------------------------------------------
/// Per-bone samples. Each array is either empty (bind pose), of size 1
/// (constant) or of size `frameCount`.
struct RawBoneTrack {
    std::vector<cyskalyr::Quat> rotations;
    std::vector<cyskalyr::Vec3> translations;
    std::vector<cyskalyr::Vec3> scales;
};

struct RawCurveTrack {
    CurveId id{};
    std::string name;
    std::vector<float> values;  // size 1 or frameCount
};

struct RawAnimClip {
    std::string name;
    float sampleRate = 30.0f;
    cysokl::u32 frameCount = 0;  // >= 2 (first and last inclusive)
    bool loop = true;
    RootMotionMode rootMotion = RootMotionMode::None;
    cysokl::u32 rootBone = 0;
    std::vector<RawBoneTrack> tracks;  // one per skeleton bone (sorted order)
    std::vector<RawCurveTrack> curves;
    std::vector<AnimNotifyDesc> notifies;
    std::vector<SyncMarkerDesc> syncMarkers;

    float duration() const { return frameCount > 1 ? static_cast<float>(frameCount - 1) / sampleRate : 0.0f; }
    /// Raw sample at a key frame (fills bind values for empty tracks).
    cyskalyr::Transform sampleBone(const Skeleton& skeleton, cysokl::u32 bone, cysokl::u32 frame) const;
    /// Uncompressed footprint (10 floats per bone per frame + curves).
    cysokl::usize rawSizeBytes() const;
};

// ---------------------------------------------------------------------------
// Compressed clip
// ---------------------------------------------------------------------------
enum class TrackMode : cysokl::u8 { Bind = 0, Constant = 1, Animated = 2 };

struct BoneTrackFormat {
    TrackMode rotationMode = TrackMode::Bind;
    TrackMode translationMode = TrackMode::Bind;
    TrackMode scaleMode = TrackMode::Bind;
    cysokl::u8 rotationBits = 0;     // bits per Smallest-Three component
    cysokl::u8 translationBits = 0;  // bits per component
    cysokl::u8 scaleBits = 0;        // bits per component
    cysokl::u16 reserved = 0;
    cysokl::u32 rotationBitOffset = 0;     // inside a frame record
    cysokl::u32 translationBitOffset = 0;
    cysokl::u32 scaleBitOffset = 0;
    cysokl::u32 constantOffset = 0;  // floats in constants: [rot4][trans3][scale3] (only Constant modes)
    cysokl::u32 rangeOffset = 0;     // floats in ranges: [transMin3 transExt3][scaleMin3 scaleExt3]
};

struct CurveFormat {
    CurveId id{};
    TrackMode mode = TrackMode::Constant;
    cysokl::u8 bits = 16;
    cysokl::u16 reserved = 0;
    cysokl::u32 bitOffset = 0;
    float minValue = 0.0f;
    float extent = 0.0f;  // Constant: minValue holds the value
};

struct AnimClipData {
    std::string name;
    ClipId id{};
    float sampleRate = 30.0f;
    cysokl::u32 frameCount = 0;
    cysokl::u32 boneCount = 0;
    bool loop = true;
    RootMotionMode rootMotion = RootMotionMode::None;
    cysokl::u32 rootBone = 0;
    cysokl::u32 frameStrideBits = 0;
    std::vector<BoneTrackFormat> tracks;
    std::vector<CurveFormat> curves;
    std::vector<float> constants;
    std::vector<float> ranges;
    std::vector<cysokl::u32> bits;  // frame-major bitstream (+1 guard word)
    std::vector<AnimNotifyDesc> notifies;
    std::vector<SyncMarkerDesc> syncMarkers;
};

class AnimClip {
public:
    AnimClip() = default;
    /// Validates and adopts compressed data.
    static Status fromData(AnimClipData data, AnimClip& out);

    const AnimClipData& data() const { return data_; }
    const std::string& name() const { return data_.name; }
    ClipId id() const { return data_.id; }
    /// Unique runtime instance id (sampler caches).
    cysokl::u64 uid() const { return uid_; }

    float sampleRate() const { return data_.sampleRate; }
    cysokl::u32 frameCount() const { return data_.frameCount; }
    cysokl::u32 boneCount() const { return data_.boneCount; }
    float duration() const {
        return data_.frameCount > 1 ? static_cast<float>(data_.frameCount - 1) / data_.sampleRate : 0.0f;
    }
    bool looping() const { return data_.loop; }
    RootMotionMode rootMotion() const { return data_.rootMotion; }
    cysokl::u32 rootBone() const { return data_.rootBone; }

    cysokl::u32 curveCount() const { return static_cast<cysokl::u32>(data_.curves.size()); }
    CurveId curveId(cysokl::u32 i) const { return data_.curves[i].id; }
    cysokl::i32 findCurve(CurveId id) const;
    std::span<const AnimNotifyDesc> notifies() const { return data_.notifies; }
    std::span<const SyncMarkerDesc> syncMarkers() const { return data_.syncMarkers; }

    /// Bytes of the clip in a `.cykine` file (its CLIP section, the name excluded): the same on
    /// every platform and standard library.
    cysokl::usize compressedSizeBytes() const;

    /// Decodes a key frame for every bone into `out` (no allocation).
    void decodeFrame(const Skeleton& skeleton, cysokl::u32 frame, LocalPose& out) const;
    cyskalyr::Transform decodeBone(const Skeleton& skeleton, cysokl::u32 bone, cysokl::u32 frame) const;
    float decodeCurve(cysokl::u32 curve, cysokl::u32 frame) const;

private:
    AnimClipData data_;
    cysokl::u64 uid_ = 0;
};

// --- Bit packing helpers shared by the compressor / decoder ------------------
namespace bitpack {

inline cysokl::u32 read(const cysokl::u32* words, cysokl::u64 bitOffset, cysokl::u32 bitCount) {
    const cysokl::u64 word = bitOffset >> 5;
    const cysokl::u32 shift = static_cast<cysokl::u32>(bitOffset & 31u);
    const cysokl::u64 v = static_cast<cysokl::u64>(words[word]) | (static_cast<cysokl::u64>(words[word + 1]) << 32);
    const cysokl::u64 mask = bitCount >= 32 ? 0xFFFFFFFFull : ((1ull << bitCount) - 1ull);
    return static_cast<cysokl::u32>((v >> shift) & mask);
}

inline void write(std::vector<cysokl::u32>& words, cysokl::u64 bitOffset, cysokl::u32 bitCount, cysokl::u32 value) {
    for (cysokl::u32 i = 0; i < bitCount; ++i) {
        const cysokl::u64 bit = bitOffset + i;
        const cysokl::u64 w = bit >> 5;
        const cysokl::u32 mask = 1u << static_cast<cysokl::u32>(bit & 31u);
        if ((value >> i) & 1u) {
            words[w] |= mask;
        } else {
            words[w] &= ~mask;
        }
    }
}

/// Smallest-Three quantization range: components lie in [-1/sqrt(2), 1/sqrt(2)].
inline constexpr float kSmallestThreeRange = 0.70710678118654752f;

inline cysokl::u32 quantizeUnit(float u, cysokl::u32 bits) {
    const float maxV = static_cast<float>((1u << bits) - 1u);
    float q = u * maxV + 0.5f;
    q = q < 0.0f ? 0.0f : (q > maxV ? maxV : q);
    return static_cast<cysokl::u32>(q);
}

inline float dequantizeUnit(cysokl::u32 q, cysokl::u32 bits) {
    return static_cast<float>(q) / static_cast<float>((1u << bits) - 1u);
}

}  // namespace bitpack

}  // namespace cykine
