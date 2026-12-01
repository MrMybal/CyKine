// CyKine example — Unified 4-tier workflow: 10 000 agents share 32-byte
// GpuAnimDriver records; tiers follow the camera distance; one agent is "shot"
// and promoted on demand GpuVat -> FullPhysicalRig without a visual pop.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include <cmath>
#include <cstdio>
#include <vector>

#include "TestRig.h"
#include "cykine/CyKine.h"
#include "cykine/cook/BatVatBaker.h"
#include "cykine/cook/ClipCompressor.h"
#include "cykine/tiers/AnimTierManager.h"
#include "cykine/tiers/OnDemandPromoter.h"

using namespace cykine;
using namespace cyktest;

int main() {
    const Skeleton skel = makeHumanoid();
    LocomotionParams walk, run;
    run.name = "run";
    run.duration = 0.7f;
    run.velocity = {0, 0, 4.0f};
    run.stride = 0.8f;
    AnimClip clips[2];
    (void)compressClip(skel, makeLocomotionClip(skel, walk), CompressionSettings{}, clips[0]);
    (void)compressClip(skel, makeLocomotionClip(skel, run), CompressionSettings{}, clips[1]);
    const AnimClip* ptrs[] = {&clips[0], &clips[1]};

    BatAtlas bat;
    BakeReport report;
    (void)bakeBatAtlas(skel, ptrs, BatVatBakeSettings{}, bat, &report);
    std::printf("GpuBatAtlas: %zu bytes (%u frames, adaptive up to %.0f Hz) -> upload bat.gpuBuffer() to Cyveyl\n",
                report.gpuBytes, report.totalFrames, report.maxSampleRate);

    const float durations[] = {clips[0].duration(), clips[1].duration()};
    AnimTierManager tiers;
    (void)tiers.create(10000, durations);
    for (cysokl::u32 i = 0; i < 10000; ++i) {
        AgentDesc d;
        d.clip = i % 2;
        d.position = authoredPoint(static_cast<float>(i % 100) * 2.0f, 0.0f, static_cast<float>(i / 100) * 2.0f);  // a 2 m grid
        d.tier = AnimTier::GpuVat;
        d.startTime = static_cast<float>(i % 31) / 31.0f;
        (void)tiers.addAgent(d);
    }
    PromoterSettings ps;
    ps.followDesiredTiers = true;
    ps.maxTransitionsPerFrame = 16;
    OnDemandPromoter promoter;
    (void)promoter.create(tiers, skel, ptrs, bat, 32, ps);

    const float dt = 1.0f / 60.0f;
    const cysokl::u32 victim = 5050;
    for (int frame = 0; frame <= 300; ++frame) {
        const cyskalyr::Vec3 camera = authoredPoint(100.0f, 1.7f, static_cast<float>(frame) * 0.5f);
        tiers.updateTiers(dt, camera);
        if (frame == 120) {
            // A bullet hits a far crowd agent: promote it right now (it may be in a crossfade).
            tiers.play(victim, 1, 0.3f);
            (void)promoter.requestPromote(victim, AnimTier::FullPhysicalRig);
        }
        promoter.update(dt);
        if (frame % 60 == 0) {
            std::printf("frame %3d  Full=%4u CpuLod=%4u Bat=%5u Vat=%5u  CPU rigs=%u  victim tier=%s\n", frame,
                        tiers.tierCount(AnimTier::FullPhysicalRig), tiers.tierCount(AnimTier::CpuSkeletonLod),
                        tiers.tierCount(AnimTier::GpuBat), tiers.tierCount(AnimTier::GpuVat), promoter.activeRigCount(),
                        toString(tiers.tier(victim)));
        }
    }
    std::printf("Upload each frame: %zu bytes of GpuAnimDriver (32 B/agent) for 10000 agents.\n",
                tiers.drivers().size_bytes());
    return 0;
}
