// CyKine — Jalon 4 regression: unified 4-tier workflow.
//  * BatVatBaker: GpuBatAtlas (skinning dual quaternions, snorm16) + GpuVatAtlas
//    (vertex deltas snorm16 + octahedral normals) from the CyKine clips,
//  * parity CPU skeleton pose == BAT reference decode (same math as CyKineBatEval.slang),
//  * parity BAT skinning == VAT decode (same math as CyKineVatEval.slang),
//  * on-demand promotion GpuVat -> GpuBat -> FullPhysicalRig and demotion back,
//    measured discontinuity < 1 mm (0.1 cm), no pop afterwards,
//  * AnimTierManager timers / crossfades / hysteresis, 50k drivers, zero allocation.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include <algorithm>
#include <cyskalyr/core/Math.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "TestCommon.h"
#include "TestRig.h"
#include "cykine/CyKine.h"
#include "cykine/cook/BatVatBaker.h"
#include "cykine/cook/ClipCompressor.h"
#include "cykine/tiers/AnimTierManager.h"
#include "cykine/tiers/BatAtlas.h"
#include "cykine/tiers/OnDemandPromoter.h"
#include "cykine/tiers/Skinning.h"
#include "cykine/tiers/VatAtlas.h"

using namespace cykine;
using namespace cyktest;

namespace {

constexpr float kDt = 1.0f / 60.0f;

/// Capsule rings around every bone segment, smooth weights across joints.
SkinnedMesh makeMesh(const Skeleton& skel) {
    SkinnedMesh m;
    for (cysokl::u32 b = 1; b < skel.boneCount(); ++b) {
        const cysokl::i16 parent = skel.parent(b);
        if (parent <= 0) {
            continue;
        }
        const cysokl::u32 P = static_cast<cysokl::u32>(parent);
        const cysokl::i16 gp = skel.parent(P);
        const cyskalyr::Vec3 p0 = skel.bindModel(P).translation();
        const cyskalyr::Vec3 p1 = skel.bindModel(b).translation();
        const cyskalyr::Vec3 axis = cyskalyr::normalizeOr(p1 - p0, kNormalizeFallback, kLengthEpsilon);
        const cyskalyr::Vec3 u = cyskalyr::normalizeOr(cyskalyr::anyPerpendicular(axis), cyskalyr::Vec3{1.0f, 0.0f, 0.0f}, kUnitEpsilon);
        const cyskalyr::Vec3 v = cross(axis, u);
        for (const float t : {0.15f, 0.5f, 0.85f}) {
            for (int k = 0; k < 8; ++k) {
                const float a = kTwoPi * static_cast<float>(k) / 8.0f;
                const cyskalyr::Vec3 n = u * cyskalyr::cos(a) + v * cyskalyr::sin(a);
                m.positions.push_back(cyskalyr::lerp(p0, p1, t) + n * 5.0f);  // 5 cm around the bone
                m.normals.push_back(n);
                float wP = 1.0f, wC = 0.0f, wG = 0.0f;
                if (t > 0.5f) {
                    wC = (t - 0.5f);
                    wP = 1.0f - wC;
                } else if (t < 0.5f && gp > 0) {
                    wG = (0.5f - t) * 0.6f;
                    wP = 1.0f - wG;
                }
                m.joints.push_back({static_cast<cysokl::u16>(P), static_cast<cysokl::u16>(b),
                                    static_cast<cysokl::u16>(gp > 0 ? gp : 0), 0});
                m.weights.push_back({wP, wC, wG, 0.0f});
            }
        }
    }
    return m;
}

struct World {
    Skeleton skel = makeHumanoid();
    std::vector<AnimClip> clips;
    std::vector<const AnimClip*> ptrs;
    SkinnedMesh mesh;
    BatAtlas bat;
    VatAtlas vat;
    ClipSampler sampler;
    LocalPose a, b;
    ModelPose model;
    std::vector<cyskalyr::DualQuat> dq;
    std::vector<cyskalyr::Vec3> pos, nrm;

    void init() {
        LocomotionParams idle;
        idle.name = "idle";
        idle.velocity = {0, 0, 0};
        idle.stride = 0.05f;
        idle.bounce = 0.005f;
        LocomotionParams walk;
        walk.duration = 1.0f;
        LocomotionParams run;
        run.name = "run";
        run.duration = 0.7f;
        run.velocity = {0, 0, 4.0f};
        run.stride = 0.8f;
        run.bounce = 0.06f;
        for (const LocomotionParams* p : {&idle, &walk, &run}) {
            AnimClip c;
            CYK_CHECK(compressClip(skel, makeLocomotionClip(skel, *p), CompressionSettings{}, c) == Status::Ok);
            clips.push_back(std::move(c));
        }
        for (const AnimClip& c : clips) {
            ptrs.push_back(&c);
        }
        mesh = makeMesh(skel);
        CYK_CHECK(mesh.validate(skel.boneCount()) == Status::Ok);
        CYK_CHECK(sampler.create(skel) == Status::Ok && a.create(skel) == Status::Ok && b.create(skel) == Status::Ok);
        CYK_CHECK(model.create(skel) == Status::Ok);
        dq.resize(skel.boneCount());
        pos.resize(mesh.vertexCount());
        nrm.resize(mesh.vertexCount());
    }

    /// CPU skeleton evaluation of a driver (local-space blend, FK, skinning DQs).
    void cpuPalette(const gpu::GpuAnimDriver& d, std::vector<cyskalyr::DualQuat>& out) {
        sampler.sample(clips[d.clipA], d.timeA * clips[d.clipA].duration(), a, true);
        if (d.blendAlpha > 0.0f) {
            sampler.sample(clips[d.clipB], d.timeB * clips[d.clipB].duration(), b, true);
            blendPoses(a, b, d.blendAlpha, a);
        }
        localToModel(skel, a, model);
        out.resize(skel.boneCount());
        buildDualQuatPalette(model.span(), skel.inverseBindModels(), out);
    }
    std::vector<cyskalyr::Vec3> skinWith(const std::vector<cyskalyr::DualQuat>& palette) {
        std::vector<cyskalyr::Vec3> p(mesh.vertexCount()), n(mesh.vertexCount());
        skinDualQuat(mesh, palette, p, n);
        return p;
    }
    std::vector<cyskalyr::Vec3> batVertices(const gpu::GpuAnimDriver& d) {
        std::vector<cyskalyr::DualQuat> palette(skel.boneCount());
        bat.evaluatePalette(d, palette);
        return skinWith(palette);
    }
    std::vector<cyskalyr::Vec3> vatVertices(const gpu::GpuAnimDriver& d) {
        std::vector<cyskalyr::Vec3> p(mesh.vertexCount()), n(mesh.vertexCount());
        vat.evaluateVertices(d, mesh.positions, p, n);
        return p;
    }
    std::vector<cyskalyr::Vec3> jointsOf(const std::vector<cyskalyr::DualQuat>& palette) {
        std::vector<cyskalyr::Vec3> j(skel.boneCount());
        for (cysokl::u32 i = 0; i < skel.boneCount(); ++i) {
            cyskalyr::Quat r;
            cyskalyr::Vec3 t;
            fromDualQuat(palette[i], r, t);
            j[i] = rotate(r, skel.bindModel(i).translation()) + t;
        }
        return j;
    }
};

float maxDistance(const std::vector<cyskalyr::Vec3>& x, const std::vector<cyskalyr::Vec3>& y) {
    float m = 0.0f;
    for (cysokl::usize i = 0; i < x.size() && i < y.size(); ++i) {
        m = std::max(m, distance(x[i], y[i]));
    }
    return m;
}

gpu::GpuAnimDriver driverOf(cysokl::u32 clipA, float tA, cysokl::u32 clipB, float tB, float alpha) {
    return gpu::GpuAnimDriver{clipA, tA, clipB, tB, alpha, 0, gpu::kDriverTierGpuBat | gpu::kDriverFlagActive, 0};
}

void testBake(World& w) {
    CYK_SECTION("BatVatBaker: GpuBatAtlas + GpuVatAtlas from CyKine clips");
    BakeReport br;
    CYK_CHECK(bakeBatAtlas(w.skel, w.ptrs, BatVatBakeSettings{}, w.bat, &br, &w.mesh) == Status::Ok);
    const gpu::GpuBatAtlasDesc& d = w.bat.desc();
    CYK_CHECK(d.boneCount == w.skel.boneCount());
    CYK_CHECK(d.clipCount == 3);
    CYK_CHECK(d.encoding == gpu::kBatEncodingDualQuatSnorm16);
    CYK_CHECK(w.bat.recordBytes() == static_cast<cysokl::usize>(d.totalFrames) * d.boneCount * 16u);
    CYK_CHECK(w.bat.gpuBuffer().size() == w.bat.recordBytes() + 16u * d.clipCount);
    CYK_CHECK(d.poseDataByteOffset == 16u * d.clipCount);
    std::printf("  BAT: %u frames x %u bones = %zu bytes, joint quantization error %.4f mm, adaptive rate up to "
                "%.0f Hz (VAT/BAT interpolation divergence %.3f mm)\n",
                d.totalFrames, d.boneCount, br.gpuBytes, br.maxQuantizationError * 10.0f, br.maxSampleRate,
                br.maxInterpolationError * 10.0f);
    CYK_CHECK(br.maxInterpolationError <= 0.05f);  // cm
    for (cysokl::u32 c = 0; c < d.clipCount; ++c) {
        std::printf("    clip %u (%s): %u frames @ %.0f Hz\n", c, w.clips[c].name().c_str(), w.bat.clip(c).frameCount,
                    w.bat.clip(c).sampleRate);
    }
    CYK_CHECK(br.maxQuantizationError < 0.03f);
    // ~100 clips of 1 s at 30 Hz on 40 bones ~= 1.9 MB (plan budget): bytes per bone-frame == 16.
    CYK_CHECK(w.bat.recordBytes() / (static_cast<cysokl::usize>(d.totalFrames) * d.boneCount) == 16u);
    BakeReport vr;
    CYK_CHECK(bakeVatAtlas(w.mesh, w.bat, w.vat, &vr) == Status::Ok);
    std::printf("  VAT: %u frames x %u vertices = %zu bytes, delta quantization error %.4f mm (scale %.3f cm)\n",
                w.vat.desc().totalFrames, w.vat.vertexCount(), vr.gpuBytes, vr.maxQuantizationError * 10.0f,
                w.vat.desc().positionScale);
    CYK_CHECK(w.vat.desc().totalFrames == d.totalFrames);
    CYK_CHECK(vr.maxQuantizationError < 0.01f);
    // Codec round trips.
    std::vector<cysokl::u8> bytes;
    CYK_CHECK(w.bat.encode(bytes) == Status::Ok);
    BatAtlas bat2;
    CYK_CHECK(bat2.decode(bytes) == Status::Ok);
    CYK_CHECK(bat2.gpuBuffer().size() == w.bat.gpuBuffer().size() &&
              std::memcmp(bat2.gpuBuffer().data(), w.bat.gpuBuffer().data(), bat2.gpuBuffer().size()) == 0);
    CYK_CHECK(w.vat.encode(bytes) == Status::Ok);
    VatAtlas vat2;
    CYK_CHECK(vat2.decode(bytes) == Status::Ok && vat2.gpuBuffer().size() == w.vat.gpuBuffer().size());
    // Packed in a .cykine container section.
    CykineAsset asset;
    CykineSection s;
    s.tag = kTagBatAtlas;
    CYK_CHECK(w.bat.encode(s.bytes) == Status::Ok);
    asset.sections.push_back(s);
    std::vector<cysokl::u8> file;
    CYK_CHECK(writeCykine(asset, file) == Status::Ok);
    CykineAsset loaded;
    CYK_CHECK(readCykine(file, loaded) == Status::Ok && loaded.findSection(kTagBatAtlas) != nullptr);
}

void testCpuBatParity(World& w) {
    CYK_SECTION("parity: CPU skeleton pose == GPU BAT reference decode");
    float keyErr = 0.0f, midErr = 0.0f, fadeErr = 0.0f, keyVert = 0.0f;
    std::vector<cyskalyr::DualQuat> cpu, gpuPal(w.skel.boneCount());
    for (cysokl::u32 c = 0; c < 3; ++c) {
        const gpu::GpuAtlasClip& ac = w.bat.clip(c);
        for (cysokl::u32 f = 0; f < ac.frameCount; ++f) {
            const float t = static_cast<float>(f) / static_cast<float>(ac.frameCount - 1);
            const gpu::GpuAnimDriver d = driverOf(c, t, c, t, 0.0f);
            w.cpuPalette(d, cpu);
            w.bat.evaluatePalette(d, gpuPal);
            keyErr = std::max(keyErr, maxDistance(w.jointsOf(cpu), w.jointsOf(gpuPal)));
            keyVert = std::max(keyVert, maxDistance(w.skinWith(cpu), w.skinWith(gpuPal)));
            const float tm = std::min(1.0f, (static_cast<float>(f) + 0.5f) / static_cast<float>(ac.frameCount - 1));
            const gpu::GpuAnimDriver dm = driverOf(c, tm, c, tm, 0.0f);
            w.cpuPalette(dm, cpu);
            w.bat.evaluatePalette(dm, gpuPal);
            const float e = maxDistance(w.jointsOf(cpu), w.jointsOf(gpuPal));
            midErr = std::max(midErr, e);
        }
    }
    for (int i = 0; i <= 20; ++i) {
        const float al = static_cast<float>(i) / 20.0f;
        const gpu::GpuAnimDriver d = driverOf(1, 0.3f, 2, 0.3f, al);
        w.cpuPalette(d, cpu);
        w.bat.evaluatePalette(d, gpuPal);
        fadeErr = std::max(fadeErr, maxDistance(w.jointsOf(cpu), w.jointsOf(gpuPal)));
    }
    std::printf("  joints: baked frames %.4f mm (vertices %.4f mm), between frames %.3f mm, crossfade A/B %.3f mm\n",
                keyErr * 10.0f, keyVert * 10.0f, midErr * 10.0f, fadeErr * 10.0f);
    CYK_CHECK(keyErr < 0.05f);     // cm: quantization tolerance (snorm16)
    CYK_CHECK(keyVert < 0.05f);
    CYK_CHECK(midErr < 0.1f);      // frame interpolation in skinning space vs local space (< 1 mm)
    CYK_CHECK(fadeErr < 3.0f);     // GPU crossfade blends skinning transforms (documented)
}

void testVatBatParity(World& w) {
    CYK_SECTION("parity: GPU VAT decode == GPU BAT skinning (same driver, single clip)");
    Rng rng;
    float worst = 0.0f, fade = 0.0f;
    for (int i = 0; i < 300; ++i) {
        const cysokl::u32 ca = static_cast<cysokl::u32>(rng.next01() * 2.99f);
        const gpu::GpuAnimDriver d = driverOf(ca, rng.next01(), ca, 0.0f, 0.0f);
        worst = std::max(worst, maxDistance(w.vatVertices(d), w.batVertices(d)));
        const gpu::GpuAnimDriver f = driverOf(1, 0.3f, 2, 0.3f, rng.next01());
        fade = std::max(fade, maxDistance(w.vatVertices(f), w.batVertices(f)));
    }
    std::printf("  300 random drivers: max vertex difference %.4f mm (a vertex-space crossfade would differ by "
                "%.1f mm from the transform-space one -> crossfading VAT agents use the BAT path)\n",
                worst * 10.0f, fade * 10.0f);
    CYK_CHECK(worst < 0.1f);
    // A crossfading VAT agent is flagged onto the BAT path by the tier manager.
    std::vector<float> durations = {w.clips[0].duration(), w.clips[1].duration(), w.clips[2].duration()};
    AnimTierManager mgr;
    CYK_CHECK(mgr.create(4, durations) == Status::Ok);
    AgentDesc ad;
    ad.tier = AnimTier::GpuVat;
    const cysokl::u32 a = static_cast<cysokl::u32>(mgr.addAgent(ad));
    mgr.updateTiers(kDt, {0, 0, 0});
    CYK_CHECK((mgr.driver(a).flags & gpu::kDriverTierMask) == gpu::kDriverTierGpuVat);
    mgr.play(a, 2, 0.2f);
    mgr.updateTiers(kDt, {0, 0, 0});
    const cysokl::u32 flags = mgr.driver(a).flags;
    CYK_CHECK((flags & gpu::kDriverTierMask) == gpu::kDriverTierGpuBat && (flags & gpu::kDriverFlagVatViaBat) != 0);
    CYK_CHECK(mgr.tier(a) == AnimTier::GpuVat);
    for (int i = 0; i < 20; ++i) {
        mgr.updateTiers(kDt, {0, 0, 0});
    }
    CYK_CHECK((mgr.driver(a).flags & gpu::kDriverTierMask) == gpu::kDriverTierGpuVat);
}

/// What the renderer shows: GPU tiers follow the *driver* tier bits (a VAT agent
/// crossfading is rendered by the BAT path), CPU tiers the promoter slot palette.
std::vector<cyskalyr::Vec3> displayed(World& w, const AnimTierManager& mgr, const OnDemandPromoter& prom, cysokl::u32 agent) {
    const AnimTier t = mgr.tier(agent);
    const gpu::GpuAnimDriver& d = mgr.driver(agent);
    const cysokl::u32 gpuTier = d.flags & gpu::kDriverTierMask;
    if (t == AnimTier::GpuVat || t == AnimTier::GpuBat) {
        return gpuTier == gpu::kDriverTierGpuVat ? w.vatVertices(d) : w.batVertices(d);
    }
    const cysokl::i32 slot = prom.slotOf(agent);
    const auto dqs = prom.slotDualQuats(static_cast<cysokl::u32>(slot));
    return w.skinWith(std::vector<cyskalyr::DualQuat>(dqs.begin(), dqs.end()));
}

void testPromotion(World& w) {
    CYK_SECTION("on-demand promotion GpuVat -> GpuBat -> FullPhysicalRig (zero pop) and demotion back");
    std::vector<float> durations;
    for (const AnimClip& c : w.clips) {
        durations.push_back(c.duration());
    }
    AnimTierManager mgr;
    CYK_CHECK(mgr.create(1024, durations) == Status::Ok);
    OnDemandPromoter prom;
    CYK_CHECK(prom.create(mgr, w.skel, w.ptrs, w.bat, 8) == Status::Ok);
    AgentDesc ad;
    ad.clip = 1;
    ad.tier = AnimTier::GpuVat;
    ad.position = {20000.0f, 0, 0};  // 200 m ahead
    const cysokl::i32 hero = mgr.addAgent(ad);
    CYK_CHECK(hero >= 0);
    for (int i = 0; i < 500; ++i) {
        AgentDesc crowd = ad;
        crowd.clip = static_cast<cysokl::u32>(i % 3);
        crowd.startTime = static_cast<float>(i) / 500.0f;
        CYK_CHECK(mgr.addAgent(crowd) >= 0);
    }
    const cysokl::u32 agent = static_cast<cysokl::u32>(hero);
    const cyskalyr::Vec3 cam{0, 0, 0};
    auto frame = [&]() {
        mgr.updateTiers(kDt, cam);
        prom.update(kDt);
    };
    for (int i = 0; i < 20; ++i) {
        frame();
    }
    mgr.play(agent, 2, 0.5f);  // crossfade walk -> run on the GPU
    for (int i = 0; i < 10; ++i) {
        frame();
    }
    CYK_CHECK(mgr.driver(agent).blendAlpha > 0.0f && mgr.driver(agent).blendAlpha < 1.0f);

    // 1) GpuVat -> GpuBat (same frame, same driver).
    mgr.updateTiers(kDt, cam);
    std::vector<cyskalyr::Vec3> before = displayed(w, mgr, prom, agent);
    CYK_CHECK(prom.requestPromote(agent, AnimTier::GpuBat));
    prom.update(kDt);
    CYK_CHECK(mgr.tier(agent) == AnimTier::GpuBat);
    const float jumpVatBat = maxDistance(before, displayed(w, mgr, prom, agent));
    for (int i = 0; i < 5; ++i) {
        frame();
    }
    // 2) GpuBat -> FullPhysicalRig (CPU skeleton seeded with the exact BAT pose).
    mgr.updateTiers(kDt, cam);
    before = displayed(w, mgr, prom, agent);
    CYK_CHECK(prom.requestPromote(agent, AnimTier::FullPhysicalRig));
    prom.update(kDt);
    CYK_CHECK(mgr.tier(agent) == AnimTier::FullPhysicalRig && prom.slotOf(agent) >= 0);
    std::vector<cyskalyr::Vec3> prev = displayed(w, mgr, prom, agent);
    const float jumpBatCpu = maxDistance(before, prev);
    // 3) Smooth convergence toward the CPU evaluation (no pop): per-frame motion stays bounded.
    float maxStep = 0.0f, maxNatural = 0.0f;
    std::vector<cyskalyr::Vec3> prevBat = w.batVertices(mgr.driver(agent));
    for (int i = 0; i < 40; ++i) {
        frame();
        const std::vector<cyskalyr::Vec3> cur = displayed(w, mgr, prom, agent);
        const std::vector<cyskalyr::Vec3> bat = w.batVertices(mgr.driver(agent));
        maxStep = std::max(maxStep, maxDistance(cur, prev));
        maxNatural = std::max(maxNatural, maxDistance(bat, prevBat));
        prev = cur;
        prevBat = bat;
    }
    std::vector<cyskalyr::DualQuat> cpu;
    w.cpuPalette(mgr.driver(agent), cpu);
    const float converged = maxDistance(prev, w.skinWith(cpu));
    // 4) Demotion FullPhysicalRig -> GpuBat -> GpuVat.
    CYK_CHECK(prom.requestDemote(agent, AnimTier::GpuBat));
    float jumpCpuBat = -1.0f;
    for (int i = 0; i < 60 && mgr.tier(agent) != AnimTier::GpuBat; ++i) {
        mgr.updateTiers(kDt, cam);
        prom.update(kDt);
        const std::vector<cyskalyr::Vec3> cur = displayed(w, mgr, prom, agent);
        if (mgr.tier(agent) == AnimTier::GpuBat) {
            // Frame of the switch: the GPU now displays; compare with the converged CPU pose.
            jumpCpuBat = maxDistance(prev, cur) - maxNatural;
        }
        prev = cur;
    }
    CYK_CHECK(mgr.tier(agent) == AnimTier::GpuBat && prom.slotOf(agent) < 0 && prom.activeRigCount() == 0);
    mgr.updateTiers(kDt, cam);
    before = displayed(w, mgr, prom, agent);
    CYK_CHECK(prom.requestDemote(agent, AnimTier::GpuVat));
    prom.update(kDt);
    const float jumpBatVat = maxDistance(before, displayed(w, mgr, prom, agent));
    std::printf("  discontinuity VAT->BAT %.4f mm, BAT->CPU %.5f mm, CPU->BAT %.4f mm (beyond natural motion), "
                "BAT->VAT %.4f mm\n",
                jumpVatBat * 10.0f, jumpBatCpu * 10.0f, std::max(jumpCpuBat, 0.0f) * 10.0f, jumpBatVat * 10.0f);
    std::printf("  after promotion: max per-frame motion %.2f mm (GPU natural %.2f mm), converged to CPU eval %.4f mm\n",
                maxStep * 10.0f, maxNatural * 10.0f, converged * 10.0f);
    CYK_CHECK(jumpVatBat < 0.1f);  // cm
    CYK_CHECK(jumpBatCpu < 0.1f);
    CYK_CHECK(jumpCpuBat < 0.1f);
    CYK_CHECK(jumpBatVat < 0.1f);
    CYK_CHECK(maxStep < maxNatural * 1.5f + 0.2f);
    CYK_CHECK(converged < 1.0e-2f);

    CYK_SECTION("zero allocation: updateTiers() + promoter update() with transitions");
    cyktest::AllocationProbe probe;
    for (int i = 0; i < 300; ++i) {
        if (i == 10) {
            (void)prom.requestPromote(agent, AnimTier::GpuBat);
        }
        if (i == 20) {
            (void)prom.requestPromote(agent, AnimTier::CpuSkeletonLod);
        }
        if (i == 120) {
            (void)prom.requestDemote(agent, AnimTier::GpuVat);
        }
        if (i == 150) {
            mgr.play(agent, 0, 0.3f);
        }
        frame();
    }
    std::printf("  allocations: %llu\n", static_cast<unsigned long long>(probe.count()));
    CYK_CHECK(probe.count() == 0);
}

void testTierManager(const World& w) {
    CYK_SECTION("AnimTierManager: 50k drivers, timers, crossfade, hysteresis");
    std::vector<float> durations;
    for (const AnimClip& c : w.clips) {
        durations.push_back(c.duration());
    }
    AnimTierManager mgr;
    CYK_CHECK(mgr.create(50000, durations) == Status::Ok);
    for (cysokl::u32 i = 0; i < 50000; ++i) {
        AgentDesc d;
        d.clip = i % 3;
        d.speed = 1.0f;
        d.position = {100.0f * static_cast<float>(i / 500), 100.0f * static_cast<float>(i % 500), 0.0f};  // a 1 m grid
        d.tier = AnimTier::GpuVat;
        CYK_CHECK_NEAR(static_cast<float>(mgr.addAgent(d) >= 0), 1.0f, 0.0f);
    }
    CYK_CHECK(mgr.agentCount() == 50000 && mgr.addAgent(AgentDesc{}) == -1);
    static_assert(sizeof(gpu::GpuAnimDriver) == 32);
    CYK_CHECK(mgr.drivers().size_bytes() == 50000u * 32u);
    cyktest::AllocationProbe probe;
    for (int i = 0; i < 60; ++i) {
        mgr.updateTiers(kDt, {0, 0, 0});
    }
    CYK_CHECK(probe.count() == 0);
    // Agent 1 plays walk (1 s): after 60 frames of 1/60 s it wrapped back to ~0.
    const float t1 = mgr.driver(1).timeA;
    CYK_CHECK(t1 < 1.0e-3f || t1 > 1.0f - 1.0e-3f);
    CYK_CHECK((mgr.driver(1).flags & gpu::kDriverFlagLoopA) != 0 && (mgr.driver(1).flags & gpu::kDriverFlagActive) != 0);
    // Crossfade.
    mgr.play(3, 2, 0.5f);
    mgr.updateTiers(0.25f, {0, 0, 0});
    CYK_CHECK_NEAR(mgr.driver(3).blendAlpha, 0.5f, 1e-5f);
    CYK_CHECK(mgr.driver(3).clipB == 2);
    mgr.updateTiers(0.3f, {0, 0, 0});
    CYK_CHECK(mgr.driver(3).clipA == 2 && mgr.driver(3).blendAlpha == 0.0f);
    // Hysteresis: 0 (hero) moves away from the camera.
    TierSettings ts;
    const cysokl::u32 hero = 0;
    auto at = [&](float z) {
        mgr.setPosition(hero, {z, 0, 0});  // z cm ahead of the camera
        mgr.refreshDesiredTiers({0, 0, 0});
        return mgr.desiredTier(hero);
    };
    CYK_CHECK(at(100.0f) == AnimTier::FullPhysicalRig);
    CYK_CHECK(at(ts.fullRigDistance + 100.0f) == AnimTier::FullPhysicalRig);  // inside the hysteresis band (200 cm)
    CYK_CHECK(at(ts.fullRigDistance + 300.0f) == AnimTier::CpuSkeletonLod);
    CYK_CHECK(at(ts.fullRigDistance - 100.0f) == AnimTier::CpuSkeletonLod);
    CYK_CHECK(at(ts.fullRigDistance - 300.0f) == AnimTier::FullPhysicalRig);
    CYK_CHECK(at(ts.batDistance + 5000.0f) == AnimTier::GpuVat);
    CYK_CHECK(at(ts.cpuLodDistance + 500.0f) == AnimTier::GpuBat);
    mgr.removeAgent(5);
    CYK_CHECK(!mgr.alive(5) && (mgr.driver(5).flags & gpu::kDriverFlagActive) == 0);
}

}  // namespace

int main() {
    World w;
    w.init();
    testBake(w);
    testCpuBatParity(w);
    testVatBatParity(w);
    testPromotion(w);
    testTierManager(w);
    return finish("cykine_unified_tier_batvat_regression");
}
