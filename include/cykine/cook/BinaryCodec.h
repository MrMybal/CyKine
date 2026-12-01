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
#include <cstdint>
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

constexpr uint32_t makeTag(char a, char b, char c, char d) {
    return static_cast<uint32_t>(static_cast<uint8_t>(a)) | (static_cast<uint32_t>(static_cast<uint8_t>(b)) << 8) |
           (static_cast<uint32_t>(static_cast<uint8_t>(c)) << 16) | (static_cast<uint32_t>(static_cast<uint8_t>(d)) << 24);
}

inline constexpr uint32_t kTagSkeleton = makeTag('S', 'K', 'E', 'L');
inline constexpr uint32_t kTagClip = makeTag('C', 'L', 'I', 'P');
inline constexpr uint32_t kTagMotionDb = makeTag('M', 'D', 'B', '0');
inline constexpr uint32_t kTagBatAtlas = makeTag('B', 'A', 'T', '0');
inline constexpr uint32_t kTagVatAtlas = makeTag('V', 'A', 'T', '0');
inline constexpr uint32_t kTagMorphSet = makeTag('M', 'R', 'P', 'H');

class BinaryWriter {
public:
    std::vector<uint8_t>& bytes() { return bytes_; }
    const std::vector<uint8_t>& bytes() const { return bytes_; }
    void raw(const void* data, size_t size) {
        const auto* p = static_cast<const uint8_t*>(data);
        bytes_.insert(bytes_.end(), p, p + size);
    }
    template <typename T>
    void pod(const T& v) {
        static_assert(std::is_trivially_copyable_v<T>);
        raw(&v, sizeof(T));
    }
    void u8(uint8_t v) { pod(v); }
    void u16(uint16_t v) { pod(v); }
    void u32(uint32_t v) { pod(v); }
    void u64(uint64_t v) { pod(v); }
    void f32(float v) { pod(v); }
    void str(const std::string& s) {
        u32(static_cast<uint32_t>(s.size()));
        raw(s.data(), s.size());
    }
    template <typename T>
    void podArray(const std::vector<T>& v) {
        static_assert(std::is_trivially_copyable_v<T>);
        u64(static_cast<uint64_t>(v.size()));
        if (!v.empty()) {
            raw(v.data(), v.size() * sizeof(T));
        }
    }

private:
    std::vector<uint8_t> bytes_;
};

class BinaryReader {
public:
    explicit BinaryReader(std::span<const uint8_t> bytes) : bytes_(bytes) {}
    bool ok() const { return ok_; }
    size_t remaining() const { return bytes_.size() - offset_; }
    size_t offset() const { return offset_; }
    bool raw(void* out, size_t size) {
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
    uint8_t u8() { return pod<uint8_t>(); }
    uint16_t u16() { return pod<uint16_t>(); }
    uint32_t u32() { return pod<uint32_t>(); }
    uint64_t u64() { return pod<uint64_t>(); }
    float f32() { return pod<float>(); }
    std::string str() {
        const uint32_t n = u32();
        if (!ok_ || n > remaining()) {
            ok_ = false;
            return {};
        }
        std::string s(reinterpret_cast<const char*>(bytes_.data() + offset_), n);
        offset_ += n;
        return s;
    }
    template <typename T>
    bool podArray(std::vector<T>& out, uint64_t maxCount = (1ull << 32)) {
        const uint64_t n = u64();
        if (!ok_ || n > maxCount || n * sizeof(T) > remaining()) {
            ok_ = false;
            return false;
        }
        out.resize(static_cast<size_t>(n));
        return raw(out.data(), static_cast<size_t>(n) * sizeof(T));
    }
    std::span<const uint8_t> sub(size_t size) {
        if (!ok_ || size > remaining()) {
            ok_ = false;
            return {};
        }
        const auto s = bytes_.subspan(offset_, size);
        offset_ += size;
        return s;
    }

private:
    std::span<const uint8_t> bytes_;
    size_t offset_ = 0;
    bool ok_ = true;
};

struct CykineSection {
    uint32_t tag = 0;
    uint32_t version = 1;
    std::vector<uint8_t> bytes;
};

/// In-memory `.cykine` asset. Skeleton/clips are decoded; any other section
/// (motion databases, BAT/VAT atlases, morph sets) is kept in `sections`.
struct CykineAsset {
    bool hasSkeleton = false;
    Skeleton skeleton;
    std::vector<AnimClip> clips;
    std::vector<CykineSection> sections;
    const CykineSection* findSection(uint32_t tag, uint32_t index = 0) const;
};

Status encodeSkeleton(const Skeleton& skeleton, std::vector<uint8_t>& out);
Status decodeSkeleton(std::span<const uint8_t> bytes, Skeleton& out);
Status encodeClip(const AnimClip& clip, std::vector<uint8_t>& out);
Status decodeClip(std::span<const uint8_t> bytes, AnimClip& out);

Status writeCykine(const CykineAsset& asset, std::vector<uint8_t>& out);
Status readCykine(std::span<const uint8_t> bytes, CykineAsset& out);
Status saveCykineFile(const std::string& path, const CykineAsset& asset);
Status loadCykineFile(const std::string& path, CykineAsset& out);

}  // namespace cykine
