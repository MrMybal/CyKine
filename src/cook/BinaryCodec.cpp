// CyKine — `.cykine` container encoding / decoding.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/cook/BinaryCodec.h"
#include "core/Trace.h"

#include <cstdio>
#include <string>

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

/// A matrix as twelve floats, row by row (r0, r1, r2; each m_i0, m_i1, m_i2, translation_i).
void writeMat3x4(BinaryWriter& w, const cyskalyr::Mat3x4& m) {
    for (const cyskalyr::Vec4* row : {&m.r0, &m.r1, &m.r2}) {
        w.f32(row->x);
        w.f32(row->y);
        w.f32(row->z);
        w.f32(row->w);
    }
}

cyskalyr::Mat3x4 readMat3x4(BinaryReader& r) {
    cyskalyr::Mat3x4 m;
    for (cyskalyr::Vec4* row : {&m.r0, &m.r1, &m.r2}) {
        row->x = r.f32();
        row->y = r.f32();
        row->z = r.f32();
        row->w = r.f32();
    }
    return m;
}

// Records of a clip, in the file (field by field, no padding).
constexpr cysokl::usize kTrackBytes = 6 + 2 + 5 * 4;  // BoneTrackFormat: 28
constexpr cysokl::usize kCurveBytes = 8 + 1 + 1 + 2 + 4 + 4 + 4;  // CurveFormat: 24
constexpr cysokl::usize kNotifyBytes = 8 + 4 + 4 + 4;  // AnimNotifyDesc: 20
constexpr cysokl::usize kSyncMarkerBytes = 8 + 4;  // SyncMarkerDesc: 12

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
        writeMat3x4(w, skeleton.inverseBindModel(i));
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
        invBind[i] = readMat3x4(r);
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
    w.count(d.tracks.size());
    for (const BoneTrackFormat& t : d.tracks) {
        w.u8(static_cast<cysokl::u8>(t.rotationMode));
        w.u8(static_cast<cysokl::u8>(t.translationMode));
        w.u8(static_cast<cysokl::u8>(t.scaleMode));
        w.u8(t.rotationBits);
        w.u8(t.translationBits);
        w.u8(t.scaleBits);
        w.u16(t.reserved);
        w.u32(t.rotationBitOffset);
        w.u32(t.translationBitOffset);
        w.u32(t.scaleBitOffset);
        w.u32(t.constantOffset);
        w.u32(t.rangeOffset);
    }
    w.count(d.curves.size());
    for (const CurveFormat& c : d.curves) {
        w.u64(c.id.value);
        w.u8(static_cast<cysokl::u8>(c.mode));
        w.u8(c.bits);
        w.u16(c.reserved);
        w.u32(c.bitOffset);
        w.f32(c.minValue);
        w.f32(c.extent);
    }
    w.f32Array(d.constants);
    w.f32Array(d.ranges);
    w.u32Array(d.bits);
    w.count(d.notifies.size());
    for (const AnimNotifyDesc& n : d.notifies) {
        w.u64(n.id.value);
        w.f32(n.time);
        w.f32(n.duration);
        w.u32(n.payload);
    }
    w.count(d.syncMarkers.size());
    for (const SyncMarkerDesc& m : d.syncMarkers) {
        w.u64(m.id.value);
        w.f32(m.time);
    }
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
    d.tracks.resize(r.count(kTrackBytes, kMaxBones));
    for (BoneTrackFormat& t : d.tracks) {
        t.rotationMode = static_cast<TrackMode>(r.u8());
        t.translationMode = static_cast<TrackMode>(r.u8());
        t.scaleMode = static_cast<TrackMode>(r.u8());
        t.rotationBits = r.u8();
        t.translationBits = r.u8();
        t.scaleBits = r.u8();
        t.reserved = r.u16();
        t.rotationBitOffset = r.u32();
        t.translationBitOffset = r.u32();
        t.scaleBitOffset = r.u32();
        t.constantOffset = r.u32();
        t.rangeOffset = r.u32();
    }
    d.curves.resize(r.count(kCurveBytes));
    for (CurveFormat& c : d.curves) {
        c.id = CurveId(r.u64());
        c.mode = static_cast<TrackMode>(r.u8());
        c.bits = r.u8();
        c.reserved = r.u16();
        c.bitOffset = r.u32();
        c.minValue = r.f32();
        c.extent = r.f32();
    }
    r.f32Array(d.constants);
    r.f32Array(d.ranges);
    r.u32Array(d.bits);
    d.notifies.resize(r.count(kNotifyBytes));
    for (AnimNotifyDesc& n : d.notifies) {
        n.id = NotifyId(r.u64());
        n.time = r.f32();
        n.duration = r.f32();
        n.payload = r.u32();
    }
    d.syncMarkers.resize(r.count(kSyncMarkerBytes));
    for (SyncMarkerDesc& m : d.syncMarkers) {
        m.id = SyncMarkerId(r.u64());
        m.time = r.f32();
    }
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
    CYKINE_TRACE_SCOPE("CyKine.writeCykine");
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

CykineFormat peekCykineFormat(std::span<const cysokl::u8> bytes) {
    BinaryReader r(bytes);
    if (bytes.size() < kHeaderSize || r.u32() != kMagic) {
        return {};
    }
    CykineFormat f;
    f.major = r.u16();
    f.minor = r.u16();
    return f;
}

namespace {

std::string versionMessage(CykineFormat f) {
    const std::string current = std::to_string(kBinaryFormatMajor);
    if (f.major == 1) {
        return "'.cykine' format 1 (CyKine 0.1: metres, +Y up) is no longer read: this CyKine reads format " + current +
               " only (centimetres, +X forward, +Z up). Cook the asset again from its source (glTF) with this version.";
    }
    if (f.major < kBinaryFormatMajor) {
        return "'.cykine' format " + std::to_string(f.major) + " is no longer read: this CyKine reads format " + current +
               " only. Cook the asset again from its source with this version.";
    }
    return "'.cykine' format " + std::to_string(f.major) + " is newer than this CyKine, which reads format " + current +
           " only: use the CyKine version that wrote the file, or a newer one.";
}

Status fail(Status s, std::string* message, const char* what) {
    CYKINE_TRACE_LOG(Warning, what);
    if (message != nullptr) {
        *message = what;
    }
    return s;
}

}  // namespace

Status readCykine(std::span<const cysokl::u8> bytes, CykineAsset& out, std::string* message) {
    CYKINE_TRACE_SCOPE("CyKine.readCykine");
    if (bytes.size() < kHeaderSize) {
        return fail(Status::CorruptData, message, "not a '.cykine' file: shorter than its header");
    }
    BinaryReader r(bytes);
    if (r.u32() != kMagic) {
        return fail(Status::CorruptData, message, "not a '.cykine' file: no 'CYKN' signature");
    }
    const cysokl::u16 major = r.u16();
    const cysokl::u16 minor = r.u16();
    if (major != kBinaryFormatMajor) {
        if (message != nullptr) {
            *message = versionMessage({major, minor});
        }
        return Status::VersionMismatch;
    }
    const cysokl::u32 sectionCount = r.u32();
    (void)r.u32();
    const cysokl::u64 hash = r.u64();
    const auto payload = bytes.subspan(kHeaderSize);
    if (fnv1a64Bytes(payload.data(), payload.size()) != hash) {
        return fail(Status::CorruptData, message, "damaged '.cykine' file: the checksum of its content does not match");
    }
    CykineAsset asset;
    for (cysokl::u32 i = 0; i < sectionCount; ++i) {
        const cysokl::u32 tag = r.u32();
        const cysokl::u32 version = r.u32();
        const cysokl::u64 size = r.u64();
        if (!r.ok() || size > r.remaining()) {
            return fail(Status::CorruptData, message, "damaged '.cykine' file: a section runs past the end");
        }
        const auto body = r.sub(static_cast<cysokl::usize>(size));
        if (tag == kTagSkeleton) {
            const Status st = decodeSkeleton(body, asset.skeleton);
            if (failed(st)) {
                return fail(st, message, "damaged '.cykine' file: invalid skeleton section");
            }
            asset.hasSkeleton = true;
        } else if (tag == kTagClip) {
            AnimClip clip;
            const Status st = decodeClip(body, clip);
            if (failed(st)) {
                return fail(st, message, "damaged '.cykine' file: invalid clip section");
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
        return fail(Status::CorruptData, message, "damaged '.cykine' file: truncated");
    }
    out = std::move(asset);
    return Status::Ok;
}

Status saveCykineFile(const std::string& path, const CykineAsset& asset) {
    CYKINE_TRACE_SCOPE("CyKine.saveCykineFile");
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

Status loadCykineFile(const std::string& path, CykineAsset& out, std::string* message) {
    CYKINE_TRACE_SCOPE("CyKine.loadCykineFile");
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (f == nullptr) {
        if (message != nullptr) {
            *message = path + ": cannot be opened";
        }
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
    const Status st = readCykine(bytes, out, message);
    if (failed(st) && message != nullptr) {
        *message = path + ": " + *message;
    }
    return st;
}

}  // namespace cykine
