// CyKine — Stress test of the job system, written for ThreadSanitizer (preset portable-tsan):
// pools created and destroyed, tiny and empty ranges, many generations in a row, the default
// job system, and the real per-character evaluation run in parallel and compared bit for bit
// with the serial one. ThreadPoolJobSystem has one caller at a time (the thread that owns it).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <vector>

#include "TestCommon.h"
#include "TestRig.h"
#include "cykine/CyKine.h"
#include "cykine/cook/ClipCompressor.h"

using namespace cykine;

namespace {

struct Counts {
    std::vector<std::atomic<cysokl::u32>>* hits;
    std::atomic<cysokl::u64>* sum;
};

void countRange(void* context, cysokl::u32 begin, cysokl::u32 end) {
    auto* c = static_cast<Counts*>(context);
    cysokl::u64 local = 0;
    for (cysokl::u32 i = begin; i < end; ++i) {
        (*c->hits)[i].fetch_add(1, std::memory_order_relaxed);
        local += i;
    }
    c->sum->fetch_add(local, std::memory_order_relaxed);
}

/// Every item visited exactly once per pass, for several pool sizes and grains.
void testCoverage() {
    CYK_SECTION("every item once: pools of 0 (automatic), 2, 4, 6 threads, grains 1..300, 40 passes each");
    bool ok = true;
    for (cysokl::u32 threads = 0; threads <= 6; threads += 2) {
        ThreadPoolJobSystem pool(threads);
        for (cysokl::u32 grain : {1u, 7u, 64u, 300u}) {
            const cysokl::u32 count = 2000;
            std::vector<std::atomic<cysokl::u32>> hits(count);
            std::atomic<cysokl::u64> sum{0};
            Counts c{&hits, &sum};
            for (int pass = 0; pass < 40; ++pass) {
                pool.parallelFor(count, grain, &countRange, &c);
            }
            for (cysokl::u32 i = 0; i < count; ++i) {
                ok &= hits[i].load() == 40u;
            }
            ok &= sum.load() == 40ull * (static_cast<cysokl::u64>(count) * (count - 1) / 2);
        }
        // 0 asks for one thread per remaining hardware thread.
        ok &= threads == 0 ? pool.workerCount() >= 1 : pool.workerCount() == threads + 1;
    }
    CYK_CHECK(ok);
}

/// Edge cases: nothing to do, fewer items than one grain, no function.
void testEdges() {
    CYK_SECTION("empty ranges, ranges smaller than one grain, null function");
    ThreadPoolJobSystem pool(3);
    std::vector<std::atomic<cysokl::u32>> hits(10);
    std::atomic<cysokl::u64> sum{0};
    Counts c{&hits, &sum};
    pool.parallelFor(0, 1, &countRange, &c);
    pool.parallelFor(10, 0, nullptr, &c);
    CYK_CHECK(sum.load() == 0);
    pool.parallelFor(10, 64, &countRange, &c);  // runs inline
    pool.parallelFor(10, 0, &countRange, &c);   // grain 0 behaves as 1
    bool ok = true;
    for (auto& h : hits) {
        ok &= h.load() == 2u;
    }
    CYK_CHECK(ok);
}

/// Pools created and destroyed in a loop, some never used, some destroyed right after a job.
void testLifetime() {
    CYK_SECTION("create / destroy 50 pools");
    std::vector<std::atomic<cysokl::u32>> hits(500);
    std::atomic<cysokl::u64> sum{0};
    Counts c{&hits, &sum};
    for (int i = 0; i < 50; ++i) {
        ThreadPoolJobSystem pool(static_cast<cysokl::u32>(i % 5));
        if (i % 3 != 0) {
            pool.parallelFor(500, 3, &countRange, &c);
        }
    }
    bool ok = true;
    for (auto& h : hits) {
        ok &= h.load() == 33u;  // 50 pools, 17 of them unused
    }
    CYK_CHECK(ok);
}

struct Rig {
    LocalPose a, b, out;
    ModelPose model;
    SkinPalette palette;
    ClipSampler sampler;
};

struct RigJob {
    std::vector<Rig>* rigs;
    const Skeleton* skeleton;
    const AnimClip* walk;
    const AnimClip* run;
    float time;
};

void evaluateRigs(void* context, cysokl::u32 begin, cysokl::u32 end) {
    auto* job = static_cast<RigJob*>(context);
    for (cysokl::u32 i = begin; i < end; ++i) {
        Rig& r = (*job->rigs)[i];
        const float t = job->time + 0.013f * static_cast<float>(i);
        r.sampler.sample(*job->walk, t, r.a);
        r.sampler.sample(*job->run, t * 0.7f, r.b);
        blendPoses(r.a, r.b, 0.35f, r.out);
        localToModel(*job->skeleton, r.out, r.model);
        buildSkinPalette(*job->skeleton, r.model, r.palette);
    }
}

/// The real workload: the palettes computed by the pool equal the serial ones, bit for bit.
void testRigEvaluation() {
    CYK_SECTION("64 rigs: pool == serial, bit for bit, 30 frames (also through defaultJobSystem)");
    const Skeleton skeleton = cyktest::makeHumanoid();
    cyktest::LocomotionParams walkParams;
    cyktest::LocomotionParams runParams;
    runParams.name = "run";
    runParams.duration = 0.7f;
    runParams.velocity = {0, 0, 4.0f};
    runParams.stride = 0.8f;
    AnimClip walk, run;
    CYK_CHECK(compressClip(skeleton, cyktest::makeLocomotionClip(skeleton, walkParams), CompressionSettings{}, walk) ==
              Status::Ok);
    CYK_CHECK(compressClip(skeleton, cyktest::makeLocomotionClip(skeleton, runParams), CompressionSettings{}, run) ==
              Status::Ok);
    const cysokl::u32 rigCount = 64;
    std::vector<Rig> serial(rigCount), parallel(rigCount);
    for (std::vector<Rig>* rigs : {&serial, &parallel}) {
        for (Rig& r : *rigs) {
            CYK_CHECK(r.a.create(skeleton) == Status::Ok && r.b.create(skeleton) == Status::Ok &&
                      r.out.create(skeleton) == Status::Ok && r.model.create(skeleton) == Status::Ok &&
                      r.palette.create(skeleton) == Status::Ok && r.sampler.create(skeleton) == Status::Ok);
        }
    }
    ThreadPoolJobSystem pool(5);
    InlineJobSystem inlineJobs;
    bool same = true;
    for (int frame = 0; frame < 30; ++frame) {
        const float time = static_cast<float>(frame) / 30.0f;
        RigJob serialJob{&serial, &skeleton, &walk, &run, time};
        RigJob parallelJob{&parallel, &skeleton, &walk, &run, time};
        inlineJobs.parallelFor(rigCount, 4, &evaluateRigs, &serialJob);
        if (frame % 2 == 0) {
            pool.parallelFor(rigCount, 4, &evaluateRigs, &parallelJob);
        } else {
            setDefaultJobSystem(&pool);
            defaultJobSystem().parallelFor(rigCount, 1, &evaluateRigs, &parallelJob);
            setDefaultJobSystem(nullptr);
        }
        for (cysokl::u32 i = 0; i < rigCount; ++i) {
            same &= std::memcmp(serial[i].palette.data(), parallel[i].palette.data(),
                                sizeof(cyskalyr::Mat3x4) * skeleton.boneCount()) == 0;
        }
    }
    CYK_CHECK(same);
    CYK_CHECK(&defaultJobSystem() != static_cast<IJobSystem*>(&pool));
}

}  // namespace

int main() {
    testCoverage();
    testEdges();
    testLifetime();
    testRigEvaluation();
    return cyktest::finish("cykine_job_system_stress");
}
