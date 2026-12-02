// CyKine — End-to-end shared session, capture, metrics and hot-path allocation checks.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <CyInsightLib/CyInsight.hpp>
#include <CyInsightLib/Trace.hpp>
#include <algorithm>
#include <map>
#include <set>
#include <string>

#include "TestCommon.h"
#include "TestRig.h"
#include "core/Trace.h"
#include "cykine/CyKine.h"
#include "cykine/cook/ClipCompressor.h"
#if CYKINE_TRACE_TEST_GLTF
#include "cykine/io/GltfAnimImporter.h"
#endif

namespace {
struct Capture : cyi::TraceVisitor {
    std::map<cysokl::u64, std::string> sites;
    std::set<std::string> scopes;
    std::set<std::string> metrics;
    cysokl::u32 frames = 0;
    bool warning = false;
    void Site(const cyi::SiteInfo& site) override {
        sites[site.id] = site.name;
    }
    void Event(const cyi::TraceEvent& event) override {
        if (event.kind == cyi::Kind::Scope)
            scopes.insert(sites[event.site]);
        if (event.kind == cyi::Kind::Value)
            metrics.insert(sites[event.site]);
        if (event.kind == cyi::Kind::FrameEnd)
            ++frames;
        if (event.kind == cyi::Kind::Log && event.level == cyi::Level::Warning)
            warning = true;
    }
};
void work(void* context, cysokl::u32 begin, cysokl::u32 end) {
    auto* out = static_cast<cysokl::u32*>(context);
    for (auto i = begin; i < end; ++i)
        out[i] = i * i;
}
} // namespace

int main() {
    using namespace cykine;
    using namespace cyktest;
    cyi::Session session;
    cyi::Config config;
    config.file = "cykine-regression.cytrace";
    config.background_thread = false;
    config.events_per_thread = 8192;
    config.max_threads = 8;
    std::string error;
    if (!session.Start(config, error)) {
        std::fprintf(stderr, "CyInsightLib: %s\n", error.c_str());
        return 1;
    }
    CYI_THREAD_NAME("CyKine.Test");
    {
        const Skeleton skeleton = makeHumanoid();
        AnimClip clip;
        CompressionReport report;
        CYK_CHECK(
            succeeded(compressClip(skeleton, makeLocomotionClip(skeleton, {}), {}, clip, &report)));
        ClipSampler sampler;
        LocalPose local;
        ModelPose model;
        SkinPalette palette;
        CYK_CHECK(succeeded(sampler.create(skeleton)));
        CYK_CHECK(succeeded(local.create(skeleton)));
        CYK_CHECK(succeeded(model.create(skeleton)));
        CYK_CHECK(succeeded(palette.create(skeleton)));
        AnimTierManager tiers;
        const float durations[] = {clip.duration()};
        CYK_CHECK(succeeded(tiers.create(16, durations)));
        CYK_CHECK(tiers.addAgent({}) >= 0);
        // Warm the sampling cache and worker registrations before measuring steady-state work.
        sampler.sample(clip, 0.25f, local);
        localToModel(skeleton, local, model);
        const cyskalyr::Vec3 expected = model.position(kHead);
        ThreadPoolJobSystem jobs(2);
        cysokl::u32 values[16]{};
        jobs.parallelFor(16, 1, work, values);
        session.Pump();
        for (cysokl::u64 frame = 0; frame < 8; ++frame) {
            CYI_FRAME_BEGIN(frame);
            cysokl::u64 allocations;
            {
                AllocationProbe probe;
                sampler.sample(clip, 0.25f, local);
                localToModel(skeleton, local, model);
                buildSkinPalette(skeleton, model, palette);
                tiers.updateTiers(1.0f / 60.0f, {});
                jobs.parallelFor(16, 1, work, values);
                allocations = probe.count();
            }
            CYI_FRAME_END();
            CYK_CHECK(allocations == 0);
            CYK_CHECK(model.position(kHead).x == expected.x);
            CYK_CHECK(model.position(kHead).y == expected.y);
            CYK_CHECK(model.position(kHead).z == expected.z);
            for (cysokl::u32 i = 0; i < 16; ++i)
                CYK_CHECK(values[i] == i * i);
            session.Pump();
        }
        CykineAsset asset;
        CYK_CHECK(readCykine({}, asset) == Status::CorruptData);
#if CYKINE_TRACE_TEST_GLTF
        GltfImportResult imported;
        CYK_CHECK(importGltfMemory({}, {}, imported) == Status::CorruptData);
#endif
    } // Jobs are joined and all producers/scopes are gone before Stop.
    session.Pump();
    const auto snapshot = session.Read();
    CYK_CHECK(snapshot.events > 0);
    CYK_CHECK(snapshot.dropped == 0);
    CYK_CHECK(snapshot.error.empty());
    session.Stop();
    Capture capture;
    cyi::TraceSummary summary;
    CYK_CHECK(cyi::ReadTrace(config.file, capture, summary, error, false));
    CYK_CHECK(summary.complete);
    CYK_CHECK(summary.dropped == 0);
    CYK_CHECK(capture.frames == 8);
    for (const char* name :
         {"CyKine.compressClip", "CyKine.ClipSampler::sample", "CyKine.localToModel",
          "CyKine.buildSkinPalette", "CyKine.AnimTierManager::updateTiers",
          "CyKine.ThreadPoolJobSystem::parallelFor", "CyKine.runRange"}) {
        CYK_CHECK(capture.scopes.count(name) != 0);
    }
    for (const char* name : {"CyKine.SampleBones", "CyKine.TierAgents", "CyKine.CompressionRatio",
                             "CyKine.CompressionError"}) {
        CYK_CHECK(capture.metrics.count(name) != 0);
    }
#if CYKINE_TRACE_TEST_GLTF
    CYK_CHECK(capture.scopes.count("CyKine.importGltfMemory") != 0);
#endif
    CYK_CHECK(capture.warning);
    return finish("CyInsightLib integration");
}
