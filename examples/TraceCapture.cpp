// CyKine — Application-owned CyInsightLib capture of cooking and animation.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cstdio>
#include <vector>

#include "core/Trace.h"
#include "cykine/CyKine.h"
#include "cykine/cook/ClipCompressor.h"
#if CYKINE_TRACE_ENABLED
#include <CyInsightLib/CyInsight.hpp>
#endif

int main(int argc, char** argv) {
#if CYKINE_TRACE_ENABLED
    cyi::Session session;
    cyi::Config config;
    config.file = argc > 1 ? argv[1] : "cykine.cytrace";
    config.events_per_thread = 8192;
    config.background_thread = false;
    std::string error;
    const bool tracing = session.Start(config, error);
    if (!tracing) {
        std::fprintf(stderr, "CyInsightLib: %s\n", error.c_str());
    }
#else
    (void)argc;
    (void)argv;
#endif
    CYKINE_TRACE_THREAD("CyKine.Capture");
    // The sample owns all objects and closes every scope before stopping its session.
    const int result = [&] {
        using namespace cykine;
        std::vector<BoneDesc> bones(2);
        bones[0].name = "root";
        bones[1].name = "child";
        bones[1].parent = 0;
        bones[1].bindLocal.translation = {0, 0, 100.0f};
        Skeleton skeleton;
        if (failed(Skeleton::build(bones, skeleton)))
            return 1;
        RawAnimClip raw;
        raw.name = "spin";
        raw.frameCount = 31;
        raw.tracks.resize(2);
        for (cysokl::u32 f = 0; f < raw.frameCount; ++f) {
            raw.tracks[1].rotations.push_back(
                cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3::up(), 0.1f * static_cast<float>(f)));
        }
        AnimClip clip;
        if (failed(compressClip(skeleton, raw, CompressionSettings{}, clip)))
            return 2;
        ClipSampler sampler;
        LocalPose local;
        ModelPose model;
        SkinPalette palette;
        if (failed(sampler.create(skeleton)) || failed(local.create(skeleton)) ||
            failed(model.create(skeleton)) || failed(palette.create(skeleton)))
            return 3;
        const float durations[] = {clip.duration()};
        AnimTierManager tiers;
        if (failed(tiers.create(128, durations)))
            return 4;
        for (cysokl::u32 i = 0; i < 128; ++i) {
            AgentDesc agent;
            agent.position = {static_cast<float>(i) * 100.0f, 0, 0};
            if (tiers.addAgent(agent) < 0)
                return 5;
        }
        for (cysokl::u64 frame = 0; frame < 120; ++frame) {
#if CYKINE_TRACE_ENABLED
            CYI_FRAME_BEGIN(frame);
#endif
            {
                CYKINE_TRACE_SCOPE("CyKine.CaptureFrame");
                sampler.sample(clip, static_cast<float>(frame) / 60.0f, local);
                localToModel(skeleton, local, model);
                buildSkinPalette(skeleton, model, palette);
                tiers.updateTiers(1.0f / 60.0f, {});
            }
#if CYKINE_TRACE_ENABLED
            CYI_FRAME_END();
            if (tracing)
                session.Pump();
#endif
        }
        std::printf("CyKine %s: evaluated 120 frames and 128 agents\n", versionString());
        return 0;
    }();
#if CYKINE_TRACE_ENABLED
    if (tracing) {
        session.Pump();
        const auto snapshot = session.Read();
        std::printf("CyInsightLib: %llu events, %llu dropped -> %s\n",
                    static_cast<unsigned long long>(snapshot.events),
                    static_cast<unsigned long long>(snapshot.dropped), config.file.c_str());
    }
    session.Stop();
#endif
    return result;
}
