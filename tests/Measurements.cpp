// CyKine — Measurements: 1 000 CPU SIMD rigs, 50 000 GPU BAT/VAT drivers,
// motion matching search, BAT reference decode, per dispatch level, plus a
// zero-allocation proof of evaluate() (rig evaluation) and updateTiers().
//   cykine_measurements [--quick] [--json <file>]
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "TestCommon.h"
#include "TestRig.h"
#include "cykine/CyKine.h"
#include "cykine/cook/BatVatBaker.h"
#include "cykine/cook/ClipCompressor.h"
#include "cykine/cook/MotionDbBuilder.h"
#include "cykine/tiers/AnimTierManager.h"
#include "cykine/tiers/BatAtlas.h"

using namespace cykine;
using namespace cyktest;
using Clock = std::chrono::steady_clock;

namespace {

double msSince(Clock::time_point t0, int iterations) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count() / iterations;
}

struct Rig {
    LocalPose a, b, out;
    ModelPose model;
    SkinPalette palette;
    ClipSampler sampler;
    float time = 0.0f;
};

struct Results {
    std::vector<std::pair<std::string, double>> rows;
    void add(const std::string& k, double v) {
        rows.emplace_back(k, v);
        std::printf("  %-52s %10.4f\n", k.c_str(), v);
    }
};

struct RigJob {
    std::vector<Rig>* rigs;
    const Skeleton* skel;
    const AnimClip* walk;
    const AnimClip* run;
    float dt;
};

void evaluateRigs(void* ctx, cysokl::u32 begin, cysokl::u32 end) {
    auto* job = static_cast<RigJob*>(ctx);
    for (cysokl::u32 i = begin; i < end; ++i) {
        Rig& r = (*job->rigs)[i];
        r.time += job->dt;
        r.sampler.sample(*job->walk, r.time, r.a);
        r.sampler.sample(*job->run, r.time * 0.7f, r.b);
        blendPoses(r.a, r.b, 0.35f, r.out);
        localToModel(*job->skel, r.out, r.model);
        buildSkinPalette(*job->skel, r.model, r.palette);
    }
}

}  // namespace

int main(int argc, char** argv) {
    bool quick = false;
    const char* jsonPath = nullptr;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--quick") == 0) {
            quick = true;
        } else if (std::strcmp(argv[i], "--json") == 0 && i + 1 < argc) {
            jsonPath = argv[++i];
        }
    }
    const int iterations = quick ? 5 : 60;
    const cysokl::u32 rigCount = quick ? 100 : 1000;
    const cysokl::u32 driverCount = 50000;
    Results res;
    std::printf("CyKine measurements (%s, active SIMD = %s)\n", quick ? "quick" : "full", simdLevelName(activeSimdLevel()));

    const Skeleton skel = makeHumanoid();
    LocomotionParams wp;
    LocomotionParams rp;
    rp.name = "run";
    rp.duration = 0.7f;
    rp.velocity = {0, 0, 4.0f};
    rp.stride = 0.8f;
    AnimClip walk, run;
    CompressionReport cr;
    (void)compressClip(skel, makeLocomotionClip(skel, wp), CompressionSettings{}, walk, &cr);
    (void)compressClip(skel, makeLocomotionClip(skel, rp), CompressionSettings{}, run);
    res.add("clip compression ratio (walk)", cr.ratio);

    // --- 1 000 CPU rigs per dispatch level ---------------------------------------------
    std::vector<Rig> rigs(rigCount);
    for (Rig& r : rigs) {
        (void)r.a.create(skel);
        (void)r.b.create(skel);
        (void)r.out.create(skel);
        (void)r.model.create(skel);
        (void)r.palette.create(skel);
        (void)r.sampler.create(skel);
    }
    RigJob job{&rigs, &skel, &walk, &run, 1.0f / 60.0f};
    cysokl::u64 rigAllocs = 0;
    for (cysokl::u32 l = 1; l < kSimdLevelCount; ++l) {
        const auto level = static_cast<SimdLevel>(l);
        if (!isSimdLevelSupported(level)) {
            continue;
        }
        (void)setSimdLevel(level);
        evaluateRigs(&job, 0, rigCount);  // warm-up
        AllocationProbe probe;
        const auto t0 = Clock::now();
        for (int it = 0; it < iterations; ++it) {
            evaluateRigs(&job, 0, rigCount);
        }
        const double ms = msSince(t0, iterations);
        rigAllocs += probe.count();
        res.add(std::to_string(rigCount) + " CPU rigs (2 clips + blend + FK + palette) ms/frame [" +
                    simdLevelName(level) + "]",
                ms);
    }
    (void)setSimdLevel(SimdLevel::Automatic);
    {
        ThreadPoolJobSystem pool;
        AllocationProbe probe;
        const auto t0 = Clock::now();
        for (int it = 0; it < iterations; ++it) {
            pool.parallelFor(rigCount, 16, &evaluateRigs, &job);
        }
        const double ms = msSince(t0, iterations);
        rigAllocs += probe.count();
        res.add(std::to_string(rigCount) + " CPU rigs ms/frame [thread pool x" + std::to_string(pool.workerCount()) + "]", ms);
    }

    // --- 50 000 GPU drivers ----------------------------------------------------------------
    const float durations[] = {walk.duration(), run.duration()};
    AnimTierManager mgr;
    (void)mgr.create(driverCount, durations);
    for (cysokl::u32 i = 0; i < driverCount; ++i) {
        AgentDesc d;
        d.clip = i % 2;
        d.position = authoredPoint(static_cast<float>(i % 250), 0, static_cast<float>(i / 250));  // a 1 m grid
        d.tier = i % 3 == 0 ? AnimTier::GpuBat : AnimTier::GpuVat;
        d.startTime = static_cast<float>(i % 97) / 97.0f;
        (void)mgr.addAgent(d);
    }
    mgr.updateTiers(1.0f / 60.0f, {0, 0, 0});
    cysokl::u64 tierAllocs = 0;
    {
        AllocationProbe probe;
        const auto t0 = Clock::now();
        for (int it = 0; it < iterations * 4; ++it) {
            if (it % 10 == 0) {
                mgr.play(static_cast<cysokl::u32>(it) % driverCount, static_cast<cysokl::u32>(it / 10) % 2, 0.25f);
            }
            mgr.updateTiers(1.0f / 60.0f, authoredPoint(static_cast<float>(it), 0, 0));  // the camera moves 1 m per frame
        }
        const double ms = msSince(t0, iterations * 4);
        tierAllocs = probe.count();
        res.add("50000 GpuAnimDriver updateTiers() ms/frame", ms);
    }
    res.add("GpuAnimDriver SSBO upload bytes (50000 agents)", static_cast<double>(mgr.drivers().size_bytes()));

    // --- BAT atlas: size + CPU reference decode (what CyKineBatEval.slang computes) -------
    BatAtlas bat;
    const AnimClip* clips[] = {&walk, &run};
    BakeReport br;
    (void)bakeBatAtlas(skel, clips, BatVatBakeSettings{}, bat, &br);
    res.add("BAT atlas bytes (2 clips, 26 bones)", static_cast<double>(br.gpuBytes));
    res.add("BAT bytes per bone-frame", static_cast<double>(bat.recordBytes()) /
                                            (static_cast<double>(bat.desc().totalFrames) * bat.boneCount()));
    res.add("100 clips x 1 s @30 Hz x 40 bones BAT estimate (MB)", 100.0 * 31.0 * 40.0 * 16.0 / (1024.0 * 1024.0));
    {
        std::vector<cyskalyr::DualQuat> palette(skel.boneCount());
        const cysokl::u32 agents = quick ? 500 : 5000;
        const auto t0 = Clock::now();
        for (cysokl::u32 a = 0; a < agents; ++a) {
            bat.evaluatePalette(mgr.driver(a), palette);
        }
        res.add(std::to_string(agents) + " BAT palettes CPU reference decode (ms)", msSince(t0, 1));
    }

    // --- Motion matching search --------------------------------------------------------
    {
        MotionDbSettings ms;
        ms.leftFoot = kLFoot;
        ms.rightFoot = kRFoot;
        ms.hip = kPelvis;
        MotionDatabase db;
        (void)buildMotionDatabase(skel, clips, ms, db);
        MotionMatcher matcher;
        (void)matcher.create(db, MotionMatchSettings{});
        float q[kMotionFeatureDims];
        db.row(3, q);
        const int searches = quick ? 200 : 5000;
        const auto t0 = Clock::now();
        MotionMatchResult r;
        for (int i = 0; i < searches; ++i) {
            q[0] += 1.0e-6f;
            r = matcher.search(q);
        }
        res.add("motion matching search (" + std::to_string(db.entryCount()) + " entries) us", msSince(t0, searches) * 1000.0);
        (void)r;
    }

    res.add("heap allocations during rig evaluate()", static_cast<double>(rigAllocs));
    res.add("heap allocations during updateTiers()", static_cast<double>(tierAllocs));
    CYK_CHECK(rigAllocs == 0);
    CYK_CHECK(tierAllocs == 0);

    if (jsonPath != nullptr) {
        if (std::FILE* f = std::fopen(jsonPath, "wb")) {
            std::fprintf(f, "{\n");
            for (cysokl::usize i = 0; i < res.rows.size(); ++i) {
                std::fprintf(f, "  \"%s\": %.6f%s\n", res.rows[i].first.c_str(), res.rows[i].second,
                             i + 1 < res.rows.size() ? "," : "");
            }
            std::fprintf(f, "}\n");
            std::fclose(f);
        }
    }
    return finish("cykine_measurements");
}
