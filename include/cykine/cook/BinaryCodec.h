// CyKine — `.cykine` binary container (little-endian, sectioned, checksummed).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Layout (see docs/BinaryFormat.md):
//   FileHeader { 'CYKN', u16 major, u16 minor, u32 sectionCount, u32 flags, u64 payloadFnv1a }
//   Section    { u32 tag, u32 version, u64 byteSize, u8 bytes[byteSize] } * sectionCount
// Unknown sections are preserved verbatim (forward compatibility). Format 2 (CyKine 0.2) holds
// centimetres in the Cyngine frame (+X forward, +Y right, +Z up) and writes every structure field
// by field; format 1 files (CyKine 0.1, metres, +Y up) are refused, never converted.
// Reading lives in CyKine::Core (runtime loading); writing is cheap and shared.
#pragma once

#include <bit>
#include <cysokl/types/Primitives.h>
#include <cstring>
#include <span>
#include <string>
#include <type_traits>
#include <vector>

#include <cyskalyr/linear/Vec3.h>

#include "cykine/clip/AnimClip.h"
#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

static_assert(std::endian::native == std::endian::little, "CyKine binary codec assumes a little-endian host");

constexpr cysokl::u32 makeTag(char a, char b, char c, char d) {
    return static_cast<cysokl::u32>(static_cast<cysokl::u8>(a)) | (static_cast<cysokl::u32>(static_cast<cysokl::u8>(b)) << 8) |
           (static_cast<cysokl::u32>(static_cast<cysokl::u8>(c)) << 16) | (static_cast<cysokl::u32>(static_cast<cysokl::u8>(d)) << 24);
}

inline constexpr cysokl::u32 kTagSkeleton = makeTag('S', 'K', 'E', 'L');
inline constexpr cysokl::u32 kTagClip = makeTag('C', 'L', 'I', 'P');
inline constexpr cysokl::u32 kTagMotionDb = makeTag('M', 'D', 'B', '0');
inline constexpr cysokl::u32 kTagBatAtlas = makeTag('B', 'A', 'T', '0');
inline constexpr cysokl::u32 kTagVatAtlas = makeTag('V', 'A', 'T', '0');
inline constexpr cysokl::u32 kTagMorphSet = makeTag('M', 'R', 'P', 'H');

/// Writes the format's values one by one: scalars in little-endian order, arrays of scalars, and
/// nothing else. A structure is written field by field by its encoder, never as its memory image
/// (no padding byte, no layout of the compiler or of the standard library ever reaches a file).
class BinaryWriter {
public:
    std::vector<cysokl::u8>& bytes() { return bytes_; }
    const std::vector<cysokl::u8>& bytes() const { return bytes_; }
    /// Opaque bytes (a nested section).
    void raw(const void* data, cysokl::usize size) {
        const auto* p = static_cast<const cysokl::u8*>(data);
        bytes_.insert(bytes_.end(), p, p + size);
    }
    void u8(cysokl::u8 v) { scalar(v); }
    void u16(cysokl::u16 v) { scalar(v); }
    void u32(cysokl::u32 v) { scalar(v); }
    void u64(cysokl::u64 v) { scalar(v); }
    void f32(float v) { scalar(v); }
    void str(const std::string& s) {
        u32(static_cast<cysokl::u32>(s.size()));
        raw(s.data(), s.size());
    }
    void vec3(const cyskalyr::Vec3& v) {
        f32(v.x);
        f32(v.y);
        f32(v.z);
    }
    /// Element count of an array (u64), before its elements.
    void count(cysokl::usize n) { u64(static_cast<cysokl::u64>(n)); }
    /// Floats without a count (the reader knows how many).
    void f32s(std::span<const float> v) {
        for (const float x : v) {
            f32(x);
        }
    }
    void f32Array(std::span<const float> v) {
        count(v.size());
        f32s(v);
    }
    void u32Array(std::span<const cysokl::u32> v) {
        count(v.size());
        for (const cysokl::u32 x : v) {
            u32(x);
        }
    }
    void vec3Array(std::span<const cyskalyr::Vec3> v) {
        count(v.size());
        for (const cyskalyr::Vec3& x : v) {
            vec3(x);
        }
    }

private:
    template <typename T>
    void scalar(T v) {
        static_assert(std::is_arithmetic_v<T>);
        cysokl::u8 b[sizeof(T)];
        std::memcpy(b, &v, sizeof(T));
        bytes_.insert(bytes_.end(), b, b + sizeof(T));
    }

    std::vector<cysokl::u8> bytes_;
};

/// Reads what BinaryWriter writes. Any read past the end (or a count that cannot fit in what
/// remains) clears ok() and returns zeros; check ok() once after a group of reads.
class BinaryReader {
public:
    explicit BinaryReader(std::span<const cysokl::u8> bytes) : bytes_(bytes) {}
    bool ok() const { return ok_; }
    cysokl::usize remaining() const { return bytes_.size() - offset_; }
    cysokl::usize offset() const { return offset_; }
    cysokl::u8 u8() { return scalar<cysokl::u8>(); }
    cysokl::u16 u16() { return scalar<cysokl::u16>(); }
    cysokl::u32 u32() { return scalar<cysokl::u32>(); }
    cysokl::u64 u64() { return scalar<cysokl::u64>(); }
    float f32() { return scalar<float>(); }
    std::string str() {
        const cysokl::u32 n = u32();
        if (!ok_ || n > remaining()) {
            ok_ = false;
            return {};
        }
        std::string s(reinterpret_cast<const char*>(bytes_.data() + offset_), n);
        offset_ += n;
        return s;
    }
    cyskalyr::Vec3 vec3() {
        cyskalyr::Vec3 v;
        v.x = f32();
        v.y = f32();
        v.z = f32();
        return v;
    }
    /// Element count of an array whose elements take `elementBytes` each in the file: 0 (and
    /// ok() false) when it exceeds `maxCount` or what remains.
    cysokl::usize count(cysokl::usize elementBytes, cysokl::u64 maxCount = (1ull << 32)) {
        const cysokl::u64 n = u64();
        if (!ok_ || n > maxCount || n > remaining() / elementBytes) {
            ok_ = false;
            return 0;
        }
        return static_cast<cysokl::usize>(n);
    }
    void f32s(std::span<float> out) {
        for (float& x : out) {
            x = f32();
        }
    }
    bool f32Array(std::vector<float>& out, cysokl::u64 maxCount = (1ull << 32)) {
        out.resize(count(4, maxCount));
        f32s(out);
        return ok_;
    }
    bool u32Array(std::vector<cysokl::u32>& out, cysokl::u64 maxCount = (1ull << 32)) {
        out.resize(count(4, maxCount));
        for (cysokl::u32& x : out) {
            x = u32();
        }
        return ok_;
    }
    bool vec3Array(std::vector<cyskalyr::Vec3>& out, cysokl::u64 maxCount = (1ull << 32)) {
        out.resize(count(12, maxCount));
        for (cyskalyr::Vec3& x : out) {
            x = vec3();
        }
        return ok_;
    }
    std::span<const cysokl::u8> sub(cysokl::usize size) {
        if (!ok_ || size > remaining()) {
            ok_ = false;
            return {};
        }
        const auto s = bytes_.subspan(offset_, size);
        offset_ += size;
        return s;
    }

private:
    template <typename T>
    T scalar() {
        static_assert(std::is_arithmetic_v<T>);
        T v{};
        if (!ok_ || sizeof(T) > remaining()) {
            ok_ = false;
            return v;
        }
        std::memcpy(&v, bytes_.data() + offset_, sizeof(T));
        offset_ += sizeof(T);
        return v;
    }

    std::span<const cysokl::u8> bytes_;
    cysokl::usize offset_ = 0;
    bool ok_ = true;
};

struct CykineSection {
    cysokl::u32 tag = 0;
    cysokl::u32 version = 1;
    std::vector<cysokl::u8> bytes;
};

/// In-memory `.cykine` asset. Skeleton/clips are decoded; any other section
/// (motion databases, BAT/VAT atlases, morph sets) is kept in `sections`.
struct CykineAsset {
    bool hasSkeleton = false;
    Skeleton skeleton;
    std::vector<AnimClip> clips;
    std::vector<CykineSection> sections;
    const CykineSection* findSection(cysokl::u32 tag, cysokl::u32 index = 0) const;
};

Status encodeSkeleton(const Skeleton& skeleton, std::vector<cysokl::u8>& out);
Status decodeSkeleton(std::span<const cysokl::u8> bytes, Skeleton& out);
Status encodeClip(const AnimClip& clip, std::vector<cysokl::u8>& out);
Status decodeClip(std::span<const cysokl::u8> bytes, AnimClip& out);

/// Format version of a `.cykine` file, read from its header alone ({0, 0} when `bytes` do not start
/// with one).
struct CykineFormat {
    cysokl::u16 major = 0;
    cysokl::u16 minor = 0;
};
CykineFormat peekCykineFormat(std::span<const cysokl::u8> bytes);

Status writeCykine(const CykineAsset& asset, std::vector<cysokl::u8>& out);
/// On failure, `message` (when given) receives one sentence for a person: for a file of another
/// format (Status::VersionMismatch), which format it is and what to do with it.
Status readCykine(std::span<const cysokl::u8> bytes, CykineAsset& out, std::string* message = nullptr);
Status saveCykineFile(const std::string& path, const CykineAsset& asset);
/// The same, the message prefixed with the path.
Status loadCykineFile(const std::string& path, CykineAsset& out, std::string* message = nullptr);

}  // namespace cykine
