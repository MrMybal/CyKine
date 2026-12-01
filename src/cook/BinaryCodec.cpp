// CyKine — `.cykine` container encoding / decoding.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/cook/BinaryCodec.h"

#include <cstdio>

#include "cykine/core/Hash.h"
#include "cykine/core/Version.h"

namespace cykine {
namespace {

constexpr cysokl::u32 kMagic = makeTag('C', 'Y', 'K', 'N');
constexpr cysokl::usize kHeaderSize = 4 + 2 + 2 + 4 + 4 + 8;

}  // namespace

const CykineSection* CykineAsset::findSection(cysokl::u32 tag, cysokl::u32 index) const {
    cysokl::u32 seen = 0;
    for (const CykineSection& s : sections) {
        if (s.tag == tag) {
            if (seen == index) {
                return &s;
            }
            ++seen;
        }
    }
    return nullptr;
}

namespace {

/// A bind transform as ten floats: rotation (x, y, z, w), translation, scale. Written field by
/// field: cyskalyr::Transform is 48 bytes with 8 bytes of padding, the format stores 40.
void writeTransform(BinaryWriter& w, const cyskalyr::Transform& t) {
    w.f32(t.rotation.x);
    w.f32(t.rotation.y);
    w.f32(t.rotation.z);
    w.f32(t.rotation.w);
    w.f32(t.translation.x);
    w.f32(t.translation.y);
    w.f32(t.translation.z);
    w.f32(t.scale.x);
    w.f32(t.scale.y);
    w.f32(t.scale.z);
}

cyskalyr::Transform readTransform(BinaryReader& r) {
    cyskalyr::Transform t;
    t.rotation.x = r.f32();
    t.rotation.y = r.f32();
    t.rotation.z = r.f32();
    t.rotation.w = r.f32();
    t.translation.x = r.f32();
    t.translation.y = r.f32();
    t.translation.z = r.f32();
    t.scale.x = r.f32();
    t.scale.y = r.f32();
    t.scale.z = r.f32();
    return t;
}

}  // namespace

Status encodeSkeleton(const Skeleton& skeleton, std::vector<cysokl::u8>& out) {
    BinaryWriter w;
    w.u32(skeleton.boneCount());
    for (cysokl::u32 i = 0; i < skeleton.boneCount(); ++i) {
        w.str(skeleton.boneName(i));
        w.u16(static_cast<cysokl::u16>(skeleton.parent(i)));
        w.u8(skeleton.boneMaxLod(i));
        writeTransform(w, skeleton.bindLocal(i));
        w.pod(skeleton.inverseBindModel(i));
    }
    out = std::move(w.bytes());
    return Status::Ok;
}

Status decodeSkeleton(std::span<const cysokl::u8> bytes, Skeleton& out) {
    BinaryReader r(bytes);
    const cysokl::u32 n = r.u32();
    if (!r.ok() || n == 0 || n > kMaxBones) {
        return Status::CorruptData;
    }
    std::vector<BoneDesc> bones(n);
    std::vector<cyskalyr::Mat3x4> invBind(n);
    for (cysokl::u32 i = 0; i < n; ++i) {
        bones[i].name = r.str();
        bones[i].parent = static_cast<cysokl::i16>(r.u16());
        bones[i].maxLod = r.u8();
        bones[i].bindLocal = readTransform(r);
        invBind[i] = r.pod<cyskalyr::Mat3x4>();
        if (bones[i].parent >= static_cast<cysokl::i32>(i)) {
            return Status::CorruptData;  // stored skeletons are topologically sorted
        }
    }
    if (!r.ok()) {
        return Status::CorruptData;
    }
    Skeleton s;
    Status st = Skeleton::build(bones, s);
    if (failed(st)) {
        return Status::CorruptData;
    }
    st = s.setInverseBindModels(invBind);
    if (failed(st)) {
        return st;
    }
    out = std::move(s);
    return Status::Ok;
}

Status encodeClip(const AnimClip& clip, std::vector<cysokl::u8>& out) {
    const AnimClipData& d = clip.data();
    BinaryWriter w;
    w.str(d.name);
    w.u64(d.id.value);
    w.f32(d.sampleRate);
    w.u32(d.frameCount);
    w.u32(d.boneCount);
    w.u8(d.loop ? 1 : 0);
    w.u8(static_cast<cysokl::u8>(d.rootMotion));
    w.u32(d.rootBone);
    w.u32(d.frameStrideBits);
    w.podArray(d.tracks);
    w.podArray(d.curves);
    w.podArray(d.constants);
    w.podArray(d.ranges);
    w.podArray(d.bits);
    w.podArray(d.notifies);
    w.podArray(d.syncMarkers);
    out = std::move(w.bytes());
    return Status::Ok;
}

Status decodeClip(std::span<const cysokl::u8> bytes, AnimClip& out) {
    BinaryReader r(bytes);
    AnimClipData d;
    d.name = r.str();
    d.id = ClipId(r.u64());
    d.sampleRate = r.f32();
    d.frameCount = r.u32();
    d.boneCount = r.u32();
    d.loop = r.u8() != 0;
    const cysokl::u8 rm = r.u8();
    if (rm > static_cast<cysokl::u8>(RootMotionMode::TranslationAndYaw)) {
        return Status::CorruptData;
    }
    d.rootMotion = static_cast<RootMotionMode>(rm);
    d.rootBone = r.u32();
    d.frameStrideBits = r.u32();
    r.podArray(d.tracks, kMaxBones);
    r.podArray(d.curves);
    r.podArray(d.constants);
    r.podArray(d.ranges);
    r.podArray(d.bits);
    r.podArray(d.notifies);
    r.podArray(d.syncMarkers);
    if (!r.ok()) {
        return Status::CorruptData;
    }
    for (const BoneTrackFormat& t : d.tracks) {
        if (static_cast<cysokl::u8>(t.rotationMode) > 2 || static_cast<cysokl::u8>(t.translationMode) > 2 ||
            static_cast<cysokl::u8>(t.scaleMode) > 2) {
            return Status::CorruptData;
        }
        const cysokl::u64 endBit = static_cast<cysokl::u64>(t.rotationBitOffset) + 2 + 3ull * t.rotationBits;
        if (t.rotationMode == TrackMode::Animated && endBit > d.frameStrideBits) {
            return Status::CorruptData;
        }
        if ((t.translationMode == TrackMode::Animated && t.rangeOffset + 6 > d.ranges.size()) ||
            (t.scaleMode == TrackMode::Animated && t.rangeOffset + 6 > d.ranges.size())) {
            return Status::CorruptData;
        }
        const cysokl::u32 constantCount = (t.rotationMode == TrackMode::Constant ? 4u : 0u) +
                                       (t.translationMode == TrackMode::Constant ? 3u : 0u) +
                                       (t.scaleMode == TrackMode::Constant ? 3u : 0u);
        if (static_cast<cysokl::u64>(t.constantOffset) + constantCount > d.constants.size()) {
            return Status::CorruptData;
        }
    }
    return AnimClip::fromData(std::move(d), out) == Status::Ok ? Status::Ok : Status::CorruptData;
}

Status writeCykine(const CykineAsset& asset, std::vector<cysokl::u8>& out) {
    std::vector<CykineSection> sections;
    if (asset.hasSkeleton) {
        CykineSection s;
        s.tag = kTagSkeleton;
        const Status st = encodeSkeleton(asset.skeleton, s.bytes);
        if (failed(st)) {
            return st;
        }
        sections.push_back(std::move(s));
    }
    for (const AnimClip& clip : asset.clips) {
        CykineSection s;
        s.tag = kTagClip;
        const Status st = encodeClip(clip, s.bytes);
        if (failed(st)) {
            return st;
        }
        sections.push_back(std::move(s));
    }
    for (const CykineSection& extra : asset.sections) {
        sections.push_back(extra);
    }
    BinaryWriter payload;
    for (const CykineSection& s : sections) {
        payload.u32(s.tag);
        payload.u32(s.version);
        payload.u64(static_cast<cysokl::u64>(s.bytes.size()));
        payload.raw(s.bytes.data(), s.bytes.size());
    }
    BinaryWriter file;
    file.u32(kMagic);
    file.u16(kBinaryFormatMajor);
    file.u16(kBinaryFormatMinor);
    file.u32(static_cast<cysokl::u32>(sections.size()));
    file.u32(0);
    file.u64(fnv1a64Bytes(payload.bytes().data(), payload.bytes().size()));
    file.raw(payload.bytes().data(), payload.bytes().size());
    out = std::move(file.bytes());
    return Status::Ok;
}

Status readCykine(std::span<const cysokl::u8> bytes, CykineAsset& out) {
    if (bytes.size() < kHeaderSize) {
        return Status::CorruptData;
    }
    BinaryReader r(bytes);
    if (r.u32() != kMagic) {
        return Status::CorruptData;
    }
    const cysokl::u16 major = r.u16();
    (void)r.u16();
    if (major != kBinaryFormatMajor) {
        return Status::VersionMismatch;
    }
    const cysokl::u32 sectionCount = r.u32();
    (void)r.u32();
    const cysokl::u64 hash = r.u64();
    const auto payload = bytes.subspan(kHeaderSize);
    if (fnv1a64Bytes(payload.data(), payload.size()) != hash) {
        return Status::CorruptData;
    }
    CykineAsset asset;
    for (cysokl::u32 i = 0; i < sectionCount; ++i) {
        const cysokl::u32 tag = r.u32();
        const cysokl::u32 version = r.u32();
        const cysokl::u64 size = r.u64();
        if (!r.ok() || size > r.remaining()) {
            return Status::CorruptData;
        }
        const auto body = r.sub(static_cast<cysokl::usize>(size));
        if (tag == kTagSkeleton) {
            const Status st = decodeSkeleton(body, asset.skeleton);
            if (failed(st)) {
                return st;
            }
            asset.hasSkeleton = true;
        } else if (tag == kTagClip) {
            AnimClip clip;
            const Status st = decodeClip(body, clip);
            if (failed(st)) {
                return st;
            }
            asset.clips.push_back(std::move(clip));
        } else {
            CykineSection s;
            s.tag = tag;
            s.version = version;
            s.bytes.assign(body.begin(), body.end());
            asset.sections.push_back(std::move(s));
        }
    }
    if (!r.ok()) {
        return Status::CorruptData;
    }
    out = std::move(asset);
    return Status::Ok;
}

Status saveCykineFile(const std::string& path, const CykineAsset& asset) {
    std::vector<cysokl::u8> bytes;
    const Status st = writeCykine(asset, bytes);
    if (failed(st)) {
        return st;
    }
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (f == nullptr) {
        return Status::IoError;
    }
    const cysokl::usize written = std::fwrite(bytes.data(), 1, bytes.size(), f);
    std::fclose(f);
    return written == bytes.size() ? Status::Ok : Status::IoError;
}

Status loadCykineFile(const std::string& path, CykineAsset& out) {
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (f == nullptr) {
        return Status::IoError;
    }
    std::vector<cysokl::u8> bytes;
    cysokl::u8 buffer[64 * 1024];
    for (;;) {
        const cysokl::usize n = std::fread(buffer, 1, sizeof(buffer), f);
        bytes.insert(bytes.end(), buffer, buffer + n);
        if (n < sizeof(buffer)) {
            break;
        }
    }
    std::fclose(f);
    return readCykine(bytes, out);
}

}  // namespace cykine
