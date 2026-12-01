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

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cykine/core/Hash.h"
#include "cykine/core/Status.h"
#include "cykine/core/Types.h"

namespace cykine {

class Skeleton;
class LocalPose;

enum class RootMotionMode : uint8_t {
    None = 0,
    Translation = 1,        // horizontal (XZ) root translation extracted
    TranslationAndYaw = 2,  // XZ translation + yaw around +Y extracted
};

/// Timed event. duration == 0 -> instant event, > 0 -> window (begin/end).
struct AnimNotifyDesc {
    NotifyId id{};
    float time = 0.0f;      // seconds
    float duration = 0.0f;  // seconds
    uint32_t payload = 0;   // user data (e.g. foot index for CyPhonyr footsteps)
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
    std::vector<Quat> rotations;
    std::vector<Vec3> translations;
    std::vector<Vec3> scales;
};

struct RawCurveTrack {
    CurveId id{};
    std::string name;
    std::vector<float> values;  // size 1 or frameCount
};

struct RawAnimClip {
    std::string name;
    float sampleRate = 30.0f;
    uint32_t frameCount = 0;  // >= 2 (first and last inclusive)
    bool loop = true;
    RootMotionMode rootMotion = RootMotionMode::None;
    uint32_t rootBone = 0;
    std::vector<RawBoneTrack> tracks;  // one per skeleton bone (sorted order)
    std::vector<RawCurveTrack> curves;
    std::vector<AnimNotifyDesc> notifies;
    std::vector<SyncMarkerDesc> syncMarkers;

    float duration() const { return frameCount > 1 ? static_cast<float>(frameCount - 1) / sampleRate : 0.0f; }
    /// Raw sample at a key frame (fills bind values for empty tracks).
    Transform sampleBone(const Skeleton& skeleton, uint32_t bone, uint32_t frame) const;
    /// Uncompressed footprint (10 floats per bone per frame + curves).
    size_t rawSizeBytes() const;
};

// ---------------------------------------------------------------------------
// Compressed clip
// ---------------------------------------------------------------------------
enum class TrackMode : uint8_t { Bind = 0, Constant = 1, Animated = 2 };

struct BoneTrackFormat {
    TrackMode rotationMode = TrackMode::Bind;
    TrackMode translationMode = TrackMode::Bind;
    TrackMode scaleMode = TrackMode::Bind;
    uint8_t rotationBits = 0;     // bits per Smallest-Three component
    uint8_t translationBits = 0;  // bits per component
    uint8_t scaleBits = 0;        // bits per component
    uint16_t reserved = 0;
    uint32_t rotationBitOffset = 0;     // inside a frame record
    uint32_t translationBitOffset = 0;
    uint32_t scaleBitOffset = 0;
    uint32_t constantOffset = 0;  // floats in constants: [rot4][trans3][scale3] (only Constant modes)
    uint32_t rangeOffset = 0;     // floats in ranges: [transMin3 transExt3][scaleMin3 scaleExt3]
};

struct CurveFormat {
    CurveId id{};
    TrackMode mode = TrackMode::Constant;
    uint8_t bits = 16;
    uint16_t reserved = 0;
    uint32_t bitOffset = 0;
    float minValue = 0.0f;
    float extent = 0.0f;  // Constant: minValue holds the value
};

struct AnimClipData {
    std::string name;
    ClipId id{};
    float sampleRate = 30.0f;
    uint32_t frameCount = 0;
    uint32_t boneCount = 0;
    bool loop = true;
    RootMotionMode rootMotion = RootMotionMode::None;
    uint32_t rootBone = 0;
    uint32_t frameStrideBits = 0;
    std::vector<BoneTrackFormat> tracks;
    std::vector<CurveFormat> curves;
    std::vector<float> constants;
    std::vector<float> ranges;
    std::vector<uint32_t> bits;  // frame-major bitstream (+1 guard word)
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
    uint64_t uid() const { return uid_; }

    float sampleRate() const { return data_.sampleRate; }
    uint32_t frameCount() const { return data_.frameCount; }
    uint32_t boneCount() const { return data_.boneCount; }
    float duration() const {
        return data_.frameCount > 1 ? static_cast<float>(data_.frameCount - 1) / data_.sampleRate : 0.0f;
    }
    bool looping() const { return data_.loop; }
    RootMotionMode rootMotion() const { return data_.rootMotion; }
    uint32_t rootBone() const { return data_.rootBone; }

    uint32_t curveCount() const { return static_cast<uint32_t>(data_.curves.size()); }
    CurveId curveId(uint32_t i) const { return data_.curves[i].id; }
    int32_t findCurve(CurveId id) const;
    std::span<const AnimNotifyDesc> notifies() const { return data_.notifies; }
    std::span<const SyncMarkerDesc> syncMarkers() const { return data_.syncMarkers; }

    size_t compressedSizeBytes() const;

    /// Decodes a key frame for every bone into `out` (no allocation).
    void decodeFrame(const Skeleton& skeleton, uint32_t frame, LocalPose& out) const;
    Transform decodeBone(const Skeleton& skeleton, uint32_t bone, uint32_t frame) const;
    float decodeCurve(uint32_t curve, uint32_t frame) const;

private:
    AnimClipData data_;
    uint64_t uid_ = 0;
};

// --- Bit packing helpers shared by the compressor / decoder ------------------
namespace bitpack {

inline uint32_t read(const uint32_t* words, uint64_t bitOffset, uint32_t bitCount) {
    const uint64_t word = bitOffset >> 5;
    const uint32_t shift = static_cast<uint32_t>(bitOffset & 31u);
    const uint64_t v = static_cast<uint64_t>(words[word]) | (static_cast<uint64_t>(words[word + 1]) << 32);
    const uint64_t mask = bitCount >= 32 ? 0xFFFFFFFFull : ((1ull << bitCount) - 1ull);
    return static_cast<uint32_t>((v >> shift) & mask);
}

inline void write(std::vector<uint32_t>& words, uint64_t bitOffset, uint32_t bitCount, uint32_t value) {
    for (uint32_t i = 0; i < bitCount; ++i) {
        const uint64_t bit = bitOffset + i;
        const uint64_t w = bit >> 5;
        const uint32_t mask = 1u << static_cast<uint32_t>(bit & 31u);
        if ((value >> i) & 1u) {
            words[w] |= mask;
        } else {
            words[w] &= ~mask;
        }
    }
}

/// Smallest-Three quantization range: components lie in [-1/sqrt(2), 1/sqrt(2)].
inline constexpr float kSmallestThreeRange = 0.70710678118654752f;

inline uint32_t quantizeUnit(float u, uint32_t bits) {
    const float maxV = static_cast<float>((1u << bits) - 1u);
    float q = u * maxV + 0.5f;
    q = q < 0.0f ? 0.0f : (q > maxV ? maxV : q);
    return static_cast<uint32_t>(q);
}

inline float dequantizeUnit(uint32_t q, uint32_t bits) {
    return static_cast<float>(q) / static_cast<float>((1u << bits) - 1u);
}

}  // namespace bitpack

}  // namespace cykine
