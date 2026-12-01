// CyKine — `.cykine` binary container (little-endian, sectioned, checksummed).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Layout (see docs/BinaryFormat.md):
//   FileHeader { 'CYKN', u16 major, u16 minor, u32 sectionCount, u32 flags, u64 payloadFnv1a }
//   Section    { u32 tag, u32 version, u64 byteSize, u8 bytes[byteSize] } * sectionCount
// Unknown sections are preserved verbatim (forward compatibility).
// Reading lives in CyKine::Core (runtime loading); writing is cheap and shared.
#pragma once

#include <bit>
#include <cysokl/types/Primitives.h>
#include <cstring>
#include <span>
#include <string>
#include <type_traits>
#include <vector>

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

class BinaryWriter {
public:
    std::vector<cysokl::u8>& bytes() { return bytes_; }
    const std::vector<cysokl::u8>& bytes() const { return bytes_; }
    void raw(const void* data, cysokl::usize size) {
        const auto* p = static_cast<const cysokl::u8*>(data);
        bytes_.insert(bytes_.end(), p, p + size);
    }
    template <typename T>
    void pod(const T& v) {
        static_assert(std::is_trivially_copyable_v<T>);
        raw(&v, sizeof(T));
    }
    void u8(cysokl::u8 v) { pod(v); }
    void u16(cysokl::u16 v) { pod(v); }
    void u32(cysokl::u32 v) { pod(v); }
    void u64(cysokl::u64 v) { pod(v); }
    void f32(float v) { pod(v); }
    void str(const std::string& s) {
        u32(static_cast<cysokl::u32>(s.size()));
        raw(s.data(), s.size());
    }
    template <typename T>
    void podArray(const std::vector<T>& v) {
        static_assert(std::is_trivially_copyable_v<T>);
        u64(static_cast<cysokl::u64>(v.size()));
        if (!v.empty()) {
            raw(v.data(), v.size() * sizeof(T));
        }
    }

private:
    std::vector<cysokl::u8> bytes_;
};

class BinaryReader {
public:
    explicit BinaryReader(std::span<const cysokl::u8> bytes) : bytes_(bytes) {}
    bool ok() const { return ok_; }
    cysokl::usize remaining() const { return bytes_.size() - offset_; }
    cysokl::usize offset() const { return offset_; }
    bool raw(void* out, cysokl::usize size) {
        if (!ok_ || size > remaining()) {
            ok_ = false;
            return false;
        }
        if (size > 0) {
            std::memcpy(out, bytes_.data() + offset_, size);
        }
        offset_ += size;
        return true;
    }
    template <typename T>
    T pod() {
        static_assert(std::is_trivially_copyable_v<T>);
        T v{};
        raw(&v, sizeof(T));
        return v;
    }
    cysokl::u8 u8() { return pod<cysokl::u8>(); }
    cysokl::u16 u16() { return pod<cysokl::u16>(); }
    cysokl::u32 u32() { return pod<cysokl::u32>(); }
    cysokl::u64 u64() { return pod<cysokl::u64>(); }
    float f32() { return pod<float>(); }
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
    template <typename T>
    bool podArray(std::vector<T>& out, cysokl::u64 maxCount = (1ull << 32)) {
        const cysokl::u64 n = u64();
        if (!ok_ || n > maxCount || n * sizeof(T) > remaining()) {
            ok_ = false;
            return false;
        }
        out.resize(static_cast<cysokl::usize>(n));
        return raw(out.data(), static_cast<cysokl::usize>(n) * sizeof(T));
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

Status writeCykine(const CykineAsset& asset, std::vector<cysokl::u8>& out);
Status readCykine(std::span<const cysokl::u8> bytes, CykineAsset& out);
Status saveCykineFile(const std::string& path, const CykineAsset& asset);
Status loadCykineFile(const std::string& path, CykineAsset& out);

}  // namespace cykine
