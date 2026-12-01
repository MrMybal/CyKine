// CyKine — Jalon 0 regression: clip compression error / ratio, `.cykine` codec,
// SIMD vs scalar parity on every compiled ISA, root motion, zero allocation.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include <algorithm>
#include <cyskalyr/core/Math.h>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "TestCommon.h"
#include "TestRig.h"
#include "cykine/clip/ClipSampler.h"
#include "cykine/cook/BinaryCodec.h"
#include "cykine/cook/ClipCompressor.h"
#include "cykine/core/Cpu.h"
#include "cykine/core/Version.h"
#include "cykine/skeleton/Pose.h"
#include "simd/SimdKernels.h"

using namespace cykine;
using cyktest::Rng;

namespace {

float modelPoseError(const Skeleton& skel, const LocalPose& a, const std::vector<cyskalyr::Transform>& bLocal, float vvd) {
    std::vector<cyskalyr::Transform> ma(skel.boneCount()), mb(skel.boneCount());
    float worst = 0.0f;
    for (cysokl::u32 i = 0; i < skel.boneCount(); ++i) {
        const cysokl::i16 p = skel.parent(i);
        ma[i] = p < 0 ? a.get(i) : ((ma[static_cast<cysokl::u32>(p)]) * a.get(i));
        mb[i] = p < 0 ? bLocal[i] : ((mb[static_cast<cysokl::u32>(p)]) * bLocal[i]);
        const float reach = std::max(skel.descendantExtent(i), vvd);
        const cyskalyr::Vec3 verts[4] = {{0, 0, 0}, {reach, 0, 0}, {0, reach, 0}, {0, 0, reach}};
        for (const cyskalyr::Vec3& v : verts) {
            worst = std::max(worst, distance(transformPoint(ma[i], v), transformPoint(mb[i], v)));
        }
    }
    return worst;
}

void testCompression(const Skeleton& skel, const RawAnimClip& raw, const char* label, AnimClip& outClip) {
    CompressionSettings settings;  // 0.05 cm (0.5 mm)
    CompressionReport report;
    const Status s = compressClip(skel, raw, settings, outClip, &report);
    CYK_CHECK(s == Status::Ok);
    std::printf("  %-10s raw=%zu B compressed=%zu B ratio=%.2fx maxErr=%.4f mm iters=%u avgRotBits=%.1f "
                "tracks(bind/const/anim)=%u/%u/%u\n",
                label, report.rawBytes, report.compressedBytes, report.ratio, report.maxError * 10.0f,
                report.iterations, report.averageRotationBits, report.bindTracks, report.constantTracks,
                report.animatedTracks);
    CYK_CHECK(report.maxError < 0.1f);  // cm
    CYK_CHECK(report.ratio > 5.0f);
    CYK_CHECK(report.bindTracks > 0);
    CYK_CHECK(report.constantTracks > 0);
    // Independent verification at every key frame.
    const float keyErr = measureClipError(skel, raw, outClip, settings.virtualVertexDistance);
    CYK_CHECK(keyErr < 0.1f);
    // Between key frames (sampler interpolation vs raw interpolation).
    ClipSampler sampler;
    CYK_CHECK(sampler.create(skel) == Status::Ok);
    LocalPose pose;
    CYK_CHECK(pose.create(skel) == Status::Ok);
    float midErr = 0.0f;
    std::vector<cyskalyr::Transform> ref(skel.boneCount());
    for (cysokl::u32 k = 0; k + 1 < raw.frameCount; ++k) {
        const float t = (static_cast<float>(k) + 0.37f) / raw.sampleRate;
        sampler.sample(outClip, t, pose, false);
        for (cysokl::u32 b = 0; b < skel.boneCount(); ++b) {
            ref[b] = cyktest::sampleRawInterpolated(skel, raw, b, t);
        }
        midErr = std::max(midErr, modelPoseError(skel, pose, ref, settings.virtualVertexDistance));
    }
    std::printf("  %-10s mid-frame max error = %.4f mm\n", label, midErr * 10.0f);
    CYK_CHECK(midErr < 0.1f);
}

void testCurves(const Skeleton& skel, const RawAnimClip& raw, const AnimClip& clip) {
    CYK_SECTION("float curves (FACS weights)");
    CYK_CHECK(clip.curveCount() == 3);
    CYK_CHECK(clip.findCurve(CurveId("eyeBlinkLeft")) == 1);
    ClipSampler sampler;
    CYK_CHECK(sampler.create(skel) == Status::Ok);
    float maxErr = 0.0f;
    float out[4] = {};
    for (cysokl::u32 f = 0; f < raw.frameCount; ++f) {
        sampler.sampleCurves(clip, static_cast<float>(f) / raw.sampleRate, out, 4);
        maxErr = std::max(maxErr, cyskalyr::abs(out[0] - raw.curves[0].values[f]));
        maxErr = std::max(maxErr, cyskalyr::abs(out[1] - raw.curves[1].values[f]));
        maxErr = std::max(maxErr, cyskalyr::abs(out[2] - 0.25f));
    }
    CYK_CHECK(maxErr < 1.0e-4f);
    CYK_CHECK(clip.data().curves[2].mode == TrackMode::Constant);
}

void testCodec(const Skeleton& skel, const AnimClip& clip) {
    CYK_SECTION(".cykine codec");
    CykineAsset asset;
    asset.hasSkeleton = true;
    asset.skeleton = skel;
    asset.clips.push_back(clip);
    CykineSection extra;
    extra.tag = makeTag('T', 'E', 'S', 'T');
    extra.bytes = {1, 2, 3, 4};
    asset.sections.push_back(extra);
    std::vector<cysokl::u8> bytes;
    CYK_CHECK(writeCykine(asset, bytes) == Status::Ok);
    CykineAsset loaded;
    CYK_CHECK(readCykine(bytes, loaded) == Status::Ok);
    CYK_CHECK(loaded.hasSkeleton && loaded.skeleton.boneCount() == skel.boneCount());
    CYK_CHECK(loaded.clips.size() == 1);
    CYK_CHECK(loaded.findSection(makeTag('T', 'E', 'S', 'T')) != nullptr);
    CYK_CHECK(loaded.clips[0].data().bits == clip.data().bits);
    CYK_CHECK(loaded.clips[0].id() == clip.id());
    CYK_CHECK(loaded.clips[0].notifies().size() == clip.notifies().size());
    // Sampling identical after round trip.
    ClipSampler sa, sb;
    LocalPose pa, pb;
    CYK_CHECK(sa.create(skel) == Status::Ok && sb.create(loaded.skeleton) == Status::Ok);
    CYK_CHECK(pa.create(skel) == Status::Ok && pb.create(skel) == Status::Ok);
    sa.sample(clip, 0.77f, pa);
    sb.sample(loaded.clips[0], 0.77f, pb);
    CYK_CHECK(std::memcmp(pa.data(), pb.data(), sizeof(float) * pa.stride() * kSoaStreamCount) == 0);
    // Corruption / version detection.
    std::vector<cysokl::u8> corrupt = bytes;
    corrupt[corrupt.size() / 2] ^= 0x5A;
    CYK_CHECK(readCykine(corrupt, loaded) == Status::CorruptData);
    std::vector<cysokl::u8> version = bytes;
    version[4] = 99;
    CYK_CHECK(readCykine(version, loaded) == Status::VersionMismatch);
    // Format 2 (cm, Z up, field by field). A format 1 file (CyKine 0.1, metres, Y up) is refused,
    // whatever its content, with a message that says what to do; nothing converts it.
    CYK_CHECK(kBinaryFormatMajor == 2);
    CYK_CHECK(peekCykineFormat(bytes).major == 2 && peekCykineFormat(bytes).minor == 0);
    std::vector<cysokl::u8> formatOne = bytes;
    formatOne[4] = 1;
    formatOne[5] = 0;
    std::string why;
    CYK_CHECK(peekCykineFormat(formatOne).major == 1);
    CYK_CHECK(readCykine(formatOne, loaded, &why) == Status::VersionMismatch);
    std::printf("  format 1: %s\n", why.c_str());
    CYK_CHECK(why.find("format 1") != std::string::npos && why.find("metres") != std::string::npos &&
              why.find("Cook the asset again") != std::string::npos);
    why.clear();
    CYK_CHECK(readCykine(version, loaded, &why) == Status::VersionMismatch && why.find("newer") != std::string::npos);
    CYK_CHECK(peekCykineFormat(std::vector<cysokl::u8>(4, 0)).major == 0);
    // The clip's size is its CLIP section (name excluded), on every platform.
    std::vector<cysokl::u8> clipBytes;
    CYK_CHECK(encodeClip(clip, clipBytes) == Status::Ok);
    CYK_CHECK(clip.compressedSizeBytes() == clipBytes.size() - 4 - clip.data().name.size());
    std::vector<cysokl::u8> truncated(bytes.begin(), bytes.begin() + 10);
    CYK_CHECK(readCykine(truncated, loaded) == Status::CorruptData);
    // File round trip.
    const std::string path = "cykine_codec_test.cykine";
    CYK_CHECK(saveCykineFile(path, asset) == Status::Ok);
    CykineAsset fromFile;
    CYK_CHECK(loadCykineFile(path, fromFile) == Status::Ok);
    CYK_CHECK(fromFile.clips.size() == 1);
    std::remove(path.c_str());
    why.clear();
    CYK_CHECK(loadCykineFile(path, fromFile, &why) == Status::IoError && why.find(path) == 0);
}

void testEventOrder(const Skeleton& skel, RawAnimClip raw) {
    CYK_SECTION("notifies and sync markers at the same time keep their authored order");
    static const char* const kMarkerNames[12] = {"m0", "m1", "m2", "m3", "m4", "m5", "m6", "m7", "m8", "m9", "m10", "m11"};
    raw.notifies.clear();
    raw.syncMarkers.clear();
    for (cysokl::u32 i = 0; i < 12; ++i) {
        // Six events at t = 0.3 s, interleaved with six at 0.1 s; the payload records the order.
        raw.notifies.push_back({NotifyId(i % 2 == 0 ? "Late" : "Early"), i % 2 == 0 ? 0.3f : 0.1f, 0.0f, i});
        raw.syncMarkers.push_back({SyncMarkerId(kMarkerNames[i]), i < 6 ? 0.2f : 0.05f});
    }
    AnimClip clip;
    CYK_CHECK(compressClip(skel, raw, CompressionSettings{}, clip) == Status::Ok);
    const auto n = clip.notifies();
    CYK_CHECK(n.size() == 12);
    for (cysokl::u32 i = 0; i < 6; ++i) {
        CYK_CHECK(n[i].payload == 2 * i + 1 && n[6 + i].payload == 2 * i);
    }
    const auto m = clip.syncMarkers();
    CYK_CHECK(m.size() == 12);
    for (cysokl::u32 i = 0; i < 12; ++i) {
        CYK_CHECK(m[i].id == SyncMarkerId(kMarkerNames[(i + 6) % 12]));  // the 0.05 s group (authored 6..11) first
    }
}

std::vector<float> randomPose(Rng& rng, cysokl::u32 stride) {
    std::vector<float> p(static_cast<cysokl::usize>(stride) * kSoaStreamCount);
    for (cysokl::u32 i = 0; i < stride; ++i) {
        const cyskalyr::Quat q = rng.quat();
        p[i] = q.x;
        p[stride + i] = q.y;
        p[2 * stride + i] = q.z;
        p[3 * stride + i] = q.w;
        for (cysokl::u32 k = 4; k < 7; ++k) {
            p[k * stride + i] = rng.range(-2.0f, 2.0f);
        }
        for (cysokl::u32 k = 7; k < 10; ++k) {
            p[k * stride + i] = rng.range(0.5f, 1.5f);
        }
    }
    return p;
}

void testSimdParity() {
    CYK_SECTION("SIMD parity vs scalar (every compiled + supported ISA)");
    const simd::SimdKernels& ref = simd::scalarKernels();
    const cysokl::u32 stride = 48;
    Rng rng;
    const std::vector<float> a = randomPose(rng, stride);
    const std::vector<float> b = randomPose(rng, stride);
    std::vector<float> weights(stride);
    for (float& w : weights) {
        w = rng.next01();
    }
    std::vector<cyskalyr::Mat3x4> ma(37), mb(37);
    for (cysokl::usize i = 0; i < ma.size(); ++i) {
        ma[i] = (cyskalyr::Transform{{rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)}, rng.quat(), {1, 1, 1}}).toMat3x4();
        mb[i] = (cyskalyr::Transform{{rng.range(-1, 1), rng.range(-1, 1), rng.range(-1, 1)}, rng.quat(), {1.1f, 0.9f, 1}}).toMat3x4();
    }
    const cysokl::u32 rows = 333, rowStride = 336, dims = 27;
    std::vector<float> feats(static_cast<cysokl::usize>(rowStride) * dims), query(dims), fw(dims);
    for (float& f : feats) {
        f = rng.range(-3, 3);
    }
    for (cysokl::u32 d = 0; d < dims; ++d) {
        query[d] = rng.range(-3, 3);
        fw[d] = rng.range(0.1f, 2.0f);
    }
    std::vector<float> times(103), rates(103), loops(103);
    for (cysokl::usize i = 0; i < times.size(); ++i) {
        times[i] = rng.next01();
        rates[i] = rng.range(-1.5f, 3.0f);
        loops[i] = (i % 3) != 0 ? 1.0f : 0.0f;
    }

    auto runAll = [&](const simd::SimdKernels& k, std::vector<float>& out) {
        out.clear();
        std::vector<float> o(a.size());
        k.blendPose(a.data(), b.data(), o.data(), stride, 0.37f);
        out.insert(out.end(), o.begin(), o.end());
        k.blendPoseMasked(a.data(), b.data(), o.data(), stride, weights.data());
        out.insert(out.end(), o.begin(), o.end());
        k.addPose(a.data(), b.data(), o.data(), stride, 0.61f);
        out.insert(out.end(), o.begin(), o.end());
        std::vector<float> acc(a.size(), 0.0f);
        k.accumulatePose(a.data(), a.data(), acc.data(), stride, 0.3f);
        k.accumulatePose(b.data(), a.data(), acc.data(), stride, 0.7f);
        k.normalizeRotations(acc.data(), stride);
        out.insert(out.end(), acc.begin(), acc.end());
        std::vector<cyskalyr::Mat3x4> m(stride);
        k.poseToMatrices(a.data(), stride, 45, simd::matrixFloats(m.data()));
        for (cysokl::u32 i = 0; i < 45; ++i) {
            out.insert(out.end(), &m[i].at(0, 0), &m[i].at(0, 0) + 12);
        }
        std::vector<cyskalyr::Mat3x4> mm(ma.size());
        k.multiplyMatrices(simd::matrixFloats(ma.data()), simd::matrixFloats(mb.data()), simd::matrixFloats(mm.data()),
                           static_cast<cysokl::u32>(ma.size()));
        for (const cyskalyr::Mat3x4& x : mm) {
            out.insert(out.end(), &x.at(0, 0), &x.at(0, 0) + 12);
        }
        std::vector<float> dist(rows);
        k.weightedSquaredDistances(feats.data(), rowStride, dims, query.data(), fw.data(), 3, rows - 3, dist.data());
        out.insert(out.end(), dist.begin(), dist.end() - 3);
        std::vector<float> t = times;
        for (int step = 0; step < 20; ++step) {
            k.advanceNormalizedTimes(t.data(), rates.data(), loops.data(), static_cast<cysokl::u32>(t.size()), 0.05f);
        }
        out.insert(out.end(), t.begin(), t.end());
    };

    std::vector<float> expected;
    runAll(ref, expected);
    for (cysokl::u32 i = 2; i < kSimdLevelCount; ++i) {
        const auto level = static_cast<SimdLevel>(i);
        const simd::SimdKernels* k = simd::kernelsFor(level);
        if (k == nullptr || !isSimdLevelSupported(level)) {
            continue;
        }
        std::vector<float> got;
        runAll(*k, got);
        CYK_CHECK(got.size() == expected.size());
        cysokl::usize exact = 0;
        float worst = 0.0f;
        for (cysokl::usize e = 0; e < got.size() && e < expected.size(); ++e) {
            exact += (got[e] == expected[e]) ? 1u : 0u;
            worst = std::max(worst, cyskalyr::abs(got[e] - expected[e]));
        }
        std::printf("  %-7s values=%zu bit-exact=%zu maxDiff=%.3g\n", simdLevelName(level), got.size(), exact, worst);
        CYK_CHECK(worst <= 1.0e-6f);
        CYK_CHECK(exact == got.size());
    }
}

void testPublicApiParity(const Skeleton& skel, const AnimClip& clip) {
    CYK_SECTION("sampling + FK + skin palette parity across dispatch levels");
    ClipSampler sampler;
    LocalPose pose;
    ModelPose model;
    SkinPalette palette;
    CYK_CHECK(sampler.create(skel) == Status::Ok && pose.create(skel) == Status::Ok);
    CYK_CHECK(model.create(skel) == Status::Ok && palette.create(skel) == Status::Ok);
    auto evalAt = [&](SimdLevel level) {
        (void)setSimdLevel(level);
        std::vector<float> r;
        for (float t = 0.0f; t < clip.duration(); t += 0.173f) {
            sampler.sample(clip, t, pose);
            localToModel(skel, pose, model);
            buildSkinPalette(skel, model, palette);
            for (cysokl::u32 i = 0; i < skel.boneCount(); ++i) {
                r.insert(r.end(), &palette[i].at(0, 0), &palette[i].at(0, 0) + 12);
            }
        }
        return r;
    };
    const std::vector<float> scalar = evalAt(SimdLevel::Scalar);
    for (cysokl::u32 i = 2; i < kSimdLevelCount; ++i) {
        const auto level = static_cast<SimdLevel>(i);
        if (!isSimdLevelSupported(level)) {
            continue;
        }
        const std::vector<float> got = evalAt(level);
        float worst = 0.0f;
        for (cysokl::usize e = 0; e < got.size(); ++e) {
            worst = std::max(worst, cyskalyr::abs(got[e] - scalar[e]));
        }
        std::printf("  %-7s palette maxDiff=%.3g\n", simdLevelName(level), worst);
        CYK_CHECK(worst <= 1.0e-6f);
    }
    (void)setSimdLevel(SimdLevel::Automatic);
}

void testRootMotion(const Skeleton& skel, const AnimClip& clip, const cyktest::LocomotionParams& p) {
    CYK_SECTION("root motion extraction");
    ClipSampler sampler;
    CYK_CHECK(sampler.create(skel) == Status::Ok);
    const cyskalyr::Transform d = sampler.rootMotionDelta(clip, 0.2f, 0.7f, false);
    // Forward root motion: the authored +Z velocity (m/s) is +X in cm/s once converted.
    const cyskalyr::Vec3 velocity = cyktest::fromAuthoredPoint(p.velocity);
    CYK_CHECK_NEAR(d.translation.x, velocity.x * 0.5f, 0.2f);
    CYK_CHECK_NEAR(d.translation.z, 0.0f, 1e-4f);
    const cyskalyr::Transform w = sampler.rootMotionDelta(clip, 1.8f, 0.3f, true);
    CYK_CHECK_NEAR(w.translation.x, velocity.x * 0.5f, 0.2f);
    LocalPose pose;
    CYK_CHECK(pose.create(skel) == Status::Ok);
    sampler.sample(clip, 1.3f, pose, true);
    CYK_CHECK_NEAR(pose.translation(cyktest::kRoot).x, 0.0f, 1e-2f);
    sampler.sample(clip, 1.3f, pose, false);
    CYK_CHECK_NEAR(pose.translation(cyktest::kRoot).x, velocity.x * 1.3f, 0.2f);
}

void testZeroAllocation(const Skeleton& skel, const AnimClip& clip) {
    CYK_SECTION("zero allocation: sample + blend + FK + palette");
    ClipSampler sampler;
    LocalPose a, b, out;
    ModelPose model;
    SkinPalette palette;
    CYK_CHECK(sampler.create(skel) == Status::Ok);
    CYK_CHECK(a.create(skel) == Status::Ok && b.create(skel) == Status::Ok && out.create(skel) == Status::Ok);
    CYK_CHECK(model.create(skel) == Status::Ok && palette.create(skel) == Status::Ok);
    sampler.sample(clip, 0.0f, a);  // warm up
    cyktest::AllocationProbe probe;
    for (int i = 0; i < 1000; ++i) {
        const float t = static_cast<float>(i) * 0.016f;
        sampler.sample(clip, t, a);
        sampler.sample(clip, t + 0.5f, b);
        blendPoses(a, b, 0.3f, out);
        localToModel(skel, out, model);
        buildSkinPalette(skel, model, palette);
    }
    std::printf("  allocations during 1000 evaluations: %llu\n", static_cast<unsigned long long>(probe.count()));
    CYK_CHECK(probe.count() == 0);
}

}  // namespace

/// measureClipError on a clip that does not match the skeleton and the raw frames must not
/// read outside the clip: it reports an infinite error instead (it used to crash).
void testMeasureErrorOnMismatchedClip(const Skeleton& skel, const RawAnimClip& walk, const RawAnimClip& run,
                                      const AnimClip& runClip) {
    cysokl::u32 worst = 123;
    const AnimClip empty;
    CYK_CHECK(std::isinf(measureClipError(skel, walk, empty, 0.1f, &worst)));
    CYK_CHECK(worst == 0);
    // A clip of another length.
    CYK_CHECK(run.frameCount != walk.frameCount);
    CYK_CHECK(std::isinf(measureClipError(skel, walk, runClip)));
    // What a failed compression leaves behind.
    CompressionSettings impossible;
    impossible.tolerance = 1.0e-9f;
    AnimClip failed;
    CYK_CHECK(compressClip(skel, walk, impossible, failed) == Status::NotConverged);
    CYK_CHECK(std::isinf(measureClipError(skel, walk, failed)));
    // The matching clip still gives a finite error.
    CYK_CHECK(cyskalyr::isFinite(measureClipError(skel, run, runClip)));
}

int main() {
    const Skeleton skel = cyktest::makeHumanoid();
    cyktest::LocomotionParams walkParams;
    walkParams.withCurves = true;
    walkParams.jitter = 0.002f;
    const RawAnimClip walk = cyktest::makeLocomotionClip(skel, walkParams);
    cyktest::LocomotionParams runParams;
    runParams.name = "run";
    runParams.duration = 0.8f;
    runParams.velocity = {0, 0, 4.0f};
    runParams.stride = 0.8f;
    runParams.bounce = 0.06f;
    runParams.animateScale = true;
    runParams.turnRate = 0.5f;
    const RawAnimClip run = cyktest::makeLocomotionClip(skel, runParams);

    CYK_SECTION("compression (tolerance 0.05 cm, ratio > 5x)");
    AnimClip walkClip, runClip;
    testCompression(skel, walk, "walk", walkClip);
    testCompression(skel, run, "run+scale", runClip);
    testMeasureErrorOnMismatchedClip(skel, walk, run, runClip);
    testCurves(skel, walk, walkClip);
    testCodec(skel, walkClip);
    testEventOrder(skel, walk);
    testSimdParity();
    testPublicApiParity(skel, runClip);
    testRootMotion(skel, walkClip, walkParams);
    testZeroAllocation(skel, walkClip);
    return cyktest::finish("cykine_compression_simd_regression");
}
