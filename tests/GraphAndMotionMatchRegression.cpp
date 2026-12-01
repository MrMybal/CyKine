// CyKine — Jalon 1 regression: notifies, blend spaces, SyncGroups (no drift),
// inertialization C1 continuity, state machines + animation graph, layered /
// additive blends, motion matching (synthetic locomotion database), zero alloc.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include <algorithm>
#include <cyskalyr/core/Math.h>
#include <cstdio>
#include <vector>

#include "TestCommon.h"
#include "TestRig.h"
#include "cykine/CyKine.h"
#include "cykine/cook/ClipCompressor.h"
#include "cykine/cook/MotionDbBuilder.h"
#include "simd/SimdKernels.h"

using namespace cykine;
using namespace cyktest;

namespace {

constexpr float kDt = 1.0f / 60.0f;

struct ClipSet {
    std::vector<AnimClip> clips;
    std::vector<const AnimClip*> ptrs;
    enum { Idle = 0, Walk, StrafePosX, StrafeNegX, Run, Jump, Count };
};

AnimClip compress(const Skeleton& skel, const RawAnimClip& raw) {
    AnimClip c;
    CompressionSettings s;
    const Status st = compressClip(skel, raw, s, c);
    CYK_CHECK(st == Status::Ok);
    return c;
}

ClipSet makeClips(const Skeleton& skel) {
    ClipSet set;
    LocomotionParams idle;
    idle.name = "idle";
    idle.duration = 2.0f;
    idle.velocity = {0, 0, 0};
    idle.stride = 0.04f;
    idle.bounce = 0.004f;
    idle.armSwing = 0.04f;
    LocomotionParams walk;
    walk.name = "walk";
    walk.duration = 1.0f;
    walk.velocity = {0, 0, 1.4f};
    LocomotionParams spx = walk;
    spx.name = "strafe_pos_x";
    spx.velocity = {1.4f, 0, 0};
    spx.stride = 0.3f;
    LocomotionParams snx = spx;
    snx.name = "strafe_neg_x";
    snx.velocity = {-1.4f, 0, 0};
    LocomotionParams run;
    run.name = "run";
    run.duration = 0.7f;
    run.velocity = {0, 0, 4.0f};
    run.stride = 0.8f;
    run.bounce = 0.06f;
    LocomotionParams jump;
    jump.name = "jump";
    jump.duration = 1.0f;
    jump.velocity = {0, 0, 0.5f};
    jump.stride = 0.2f;
    jump.bounce = 0.2f;
    RawAnimClip jumpRaw = makeLocomotionClip(skel, jump);
    jumpRaw.loop = false;
    for (const LocomotionParams* p : {&idle, &walk, &spx, &snx, &run}) {
        set.clips.push_back(compress(skel, makeLocomotionClip(skel, *p)));
    }
    set.clips.push_back(compress(skel, jumpRaw));
    for (const AnimClip& c : set.clips) {
        set.ptrs.push_back(&c);
    }
    return set;
}

void testNotifies(const ClipSet& set) {
    CYK_SECTION("notifies (instant + windows + loop wrap)");
    const AnimClip& walk = set.clips[ClipSet::Walk];  // footsteps 0.25 / 0.75, HitWindow [0.4, 0.6]
    NotifyQueue q;
    CYK_CHECK(q.create(16) == Status::Ok);
    CYK_CHECK(collectNotifies(walk, 0.2f, 0.3f, false, 1.0f, q) == 1);
    CYK_CHECK(q[0].id == NotifyId("Footstep") && q[0].payload == 0 && q[0].phase == NotifyPhase::Instant);
    q.clear();
    CYK_CHECK(collectNotifies(walk, 0.3f, 0.5f, false, 1.0f, q) == 1);
    CYK_CHECK(q[0].id == NotifyId("HitWindow") && q[0].phase == NotifyPhase::Begin);
    q.clear();
    CYK_CHECK(collectNotifies(walk, 0.5f, 0.65f, false, 1.0f, q) == 1);
    CYK_CHECK(q[0].phase == NotifyPhase::End && q[0].payload == 7);
    q.clear();
    CYK_CHECK(collectNotifies(walk, 0.9f, 0.3f, true, 0.5f, q) == 1);
    CYK_CHECK(q[0].payload == 0 && q[0].weight == 0.5f);
    q.clear();
    // Exact edge: event exactly at the interval end is emitted once.
    CYK_CHECK(collectNotifies(walk, 0.2f, 0.25f, false, 1.0f, q) == 1);
    CYK_CHECK(collectNotifies(walk, 0.25f, 0.3f, false, 1.0f, q) == 0);
    CYK_CHECK(isNotifyWindowActive(walk, NotifyId("HitWindow"), 0.5f));
    CYK_CHECK(!isNotifyWindowActive(walk, NotifyId("HitWindow"), 0.7f));
}

void testBlendSpaces() {
    CYK_SECTION("blend spaces 1D / 2D");
    BlendSpace1D bs1;
    const BlendSample s1[] = {{{4.0f, 0}, 2}, {{0.0f, 0}, 0}, {{1.4f, 0}, 1}};
    CYK_CHECK(bs1.build(s1) == Status::Ok);
    BlendWeight w[3];
    CYK_CHECK(bs1.evaluate(0.7f, w) == 2);
    CYK_CHECK(bs1.sample(w[0].sample).clip == 0 && cyskalyr::abs(w[0].weight - 0.5f) < 1e-5f);
    CYK_CHECK(bs1.evaluate(5.0f, w) == 1 && bs1.sample(w[0].sample).clip == 2 && w[0].weight == 1.0f);
    CYK_CHECK(bs1.evaluate(2.7f, w) == 2 && cyskalyr::abs(w[0].weight + w[1].weight - 1.0f) < 1e-6f);

    BlendSpace2D bs2;
    const BlendSample s2[] = {{{0, 0}, 0}, {{0, 1.4f}, 1}, {{0, 4.0f}, 4}, {{1.4f, 0}, 2}, {{-1.4f, 0}, 3}};
    CYK_CHECK(bs2.build(s2) == Status::Ok);
    CYK_CHECK(bs2.triangles().size() >= 3);
    const cyskalyr::Vec2 queries[] = {{0.7f, 0.7f}, {-0.3f, 2.0f}, {0.1f, 0.1f}, {0.0f, 1.4f}};
    for (const cyskalyr::Vec2 q : queries) {
        const cysokl::u32 n = bs2.evaluate(q, w);
        float sum = 0.0f;
        cyskalyr::Vec2 rec{0, 0};
        for (cysokl::u32 i = 0; i < n; ++i) {
            sum += w[i].weight;
            rec = rec + bs2.sample(w[i].sample).position * w[i].weight;
            CYK_CHECK(w[i].weight >= 0.0f);
        }
        CYK_CHECK_NEAR(sum, 1.0f, 1e-5f);
        CYK_CHECK_NEAR(rec.x, q.x, 1e-4f);
        CYK_CHECK_NEAR(rec.y, q.y, 1e-4f);
    }
    const cysokl::u32 n = bs2.evaluate({3.0f, 3.0f}, w);  // outside the hull
    CYK_CHECK(n == 2 && cyskalyr::abs(w[0].weight + w[1].weight - 1.0f) < 1e-5f);
}

void testSyncGroups() {
    CYK_SECTION("sync groups: 100k steps without drift");
    SyncGroup g;
    float worst = 0.0f;
    for (int step = 0; step < 100000; ++step) {
        const float wa = 0.5f + 0.5f * cyskalyr::sin(static_cast<float>(step) * 0.001f);
        g.begin();
        g.addMember(1.0f, wa);
        g.addMember(0.7f, 1.0f - wa);
        g.advance(kDt);
        const float pa = g.member(0).time / 1.0f;
        const float pb = g.member(1).time / 0.7f;
        worst = std::max(worst, cyskalyr::abs(pa - pb));
    }
    std::printf("  normalized phase drift after 100000 steps: %.3g\n", worst);
    CYK_CHECK(worst < 1.0e-5f);

    // Marker based: A markers L 0.25 / R 0.75 (1.0 s), B markers L 0.1 / R 0.45 (0.7 s).
    const SyncMarkerDesc ma[] = {{SyncMarkerId("L"), 0.25f}, {SyncMarkerId("R"), 0.75f}};
    const SyncMarkerDesc mb[] = {{SyncMarkerId("L"), 0.10f}, {SyncMarkerId("R"), 0.45f}};
    SyncGroup gm;
    gm.setMode(SyncMode::Markers);
    float worstFrac = 0.0f;
    bool segmentsMatch = true;
    for (int step = 0; step < 20000; ++step) {
        gm.begin();
        gm.addMember(1.0f, 0.8f, ma);
        gm.addMember(0.7f, 0.2f, mb);
        gm.advance(kDt);
        cysokl::u32 sa = 0, sb = 0;
        float fa = 0, fb = 0;
        markerPhase(ma, 1.0f, gm.member(0).time, sa, fa);
        markerPhase(mb, 0.7f, gm.member(1).time, sb, fb);
        segmentsMatch &= (sa == sb) || cyskalyr::abs(fa - fb) > 0.99f;  // boundary tolerance
        worstFrac = std::max(worstFrac, std::min(cyskalyr::abs(fa - fb), 1.0f - cyskalyr::abs(fa - fb)));
    }
    std::printf("  marker sync worst segment fraction mismatch: %.3g\n", worstFrac);
    CYK_CHECK(segmentsMatch);
    CYK_CHECK(worstFrac < 1.0e-4f);
}

void modelPositions(const Skeleton& skel, const LocalPose& pose, ModelPose& model, std::vector<cyskalyr::Vec3>& out) {
    localToModel(skel, pose, model);
    out.resize(skel.boneCount());
    for (cysokl::u32 i = 0; i < skel.boneCount(); ++i) {
        out[i] = model.position(i);
    }
}

void testInertializationC1(const Skeleton& skel, const ClipSet& set, InertialCurve curve, const char* label) {
    CYK_SECTION(label);
    const AnimClip& walk = set.clips[ClipSet::Walk];
    const AnimClip& run = set.clips[ClipSet::Run];
    ClipSampler sampler;
    CYK_CHECK(sampler.create(skel) == Status::Ok);
    Inertializer inert;
    CYK_CHECK(inert.create(skel.boneCount()) == Status::Ok);
    LocalPose out, h0, h1, target, targetPrev;
    ModelPose model;
    for (LocalPose* p : {&out, &h0, &h1, &target, &targetPrev}) {
        CYK_CHECK(p->create(skel) == Status::Ok);
    }
    CYK_CHECK(model.create(skel) == Status::Ok);
    const cysokl::u32 switchFrame = 30;
    const float blendTime = 0.3f;
    const float runStart = 0.35f;
    std::vector<std::vector<cyskalyr::Vec3>> pos;
    std::vector<cyskalyr::Vec3> hardSwitch;
    for (cysokl::u32 n = 0; n < 90; ++n) {
        const float t = static_cast<float>(n) * kDt;
        if (n < switchFrame) {
            sampler.sample(walk, t, out);
        } else {
            const float tau = runStart + static_cast<float>(n - switchFrame) * kDt;
            sampler.sample(run, tau, target);
            if (n == switchFrame) {
                modelPositions(skel, target, model, hardSwitch);
                sampler.sample(run, tau - kDt, targetPrev);
                inert.start(h0, h1, target, &targetPrev, kDt, blendTime, curve);
            }
            inert.apply(target, kDt, out);
            if (n > switchFrame + static_cast<cysokl::u32>(blendTime / kDt) + 1) {
                float off = 0.0f;
                for (cysokl::u32 b = 0; b < skel.boneCount(); ++b) {
                    off = std::max(off, distance(out.translation(b), target.translation(b)));
                    off = std::max(off, cyskalyr::rotationAngle(out.rotation(b) * cyskalyr::conjugate(target.rotation(b))));
                }
                CYK_CHECK(off < 1.0e-5f);
                CYK_CHECK(!inert.active());
            }
        }
        h1.copyFrom(h0);
        h0.copyFrom(out);
        std::vector<cyskalyr::Vec3> p;
        modelPositions(skel, out, model, p);
        pos.push_back(p);
    }
    float dvTransition = 0.0f, dvNormal = 0.0f, dvHard = 0.0f, dpTransition = 0.0f, vMax = 0.0f, dvWindow = 0.0f;
    const cysokl::u32 N = switchFrame;
    const cysokl::u32 blendFrames = static_cast<cysokl::u32>(blendTime / kDt) + 2;
    for (cysokl::u32 b = 0; b < skel.boneCount(); ++b) {
        const cyskalyr::Vec3 vBefore = (pos[N - 1][b] - pos[N - 2][b]) / kDt;
        const cyskalyr::Vec3 vAfter = (pos[N][b] - pos[N - 1][b]) / kDt;
        const cyskalyr::Vec3 vPrev = (pos[N - 2][b] - pos[N - 3][b]) / kDt;
        const cyskalyr::Vec3 vHard = (hardSwitch[b] - pos[N - 1][b]) / kDt;
        dvTransition = std::max(dvTransition, length(vAfter - vBefore));
        dvNormal = std::max(dvNormal, length(vBefore - vPrev));
        dvHard = std::max(dvHard, length(vHard - vBefore));
        dpTransition = std::max(dpTransition, distance(pos[N][b], pos[N - 1][b]));
        vMax = std::max(vMax, length(vBefore));
        for (cysokl::u32 n = N; n < N + blendFrames; ++n) {
            const cyskalyr::Vec3 v1 = (pos[n + 1][b] - pos[n][b]) / kDt;
            const cyskalyr::Vec3 v0 = (pos[n][b] - pos[n - 1][b]) / kDt;
            dvWindow = std::max(dvWindow, length(v1 - v0));
        }
    }
    std::printf("  max |dv| at switch frame: inertialized=%.3f m/s (normal frame %.3f), hard switch=%.3f m/s, "
                "max |dv| over blend=%.3f m/s\n",
                dvTransition, dvNormal, dvHard, dvWindow);
    CYK_CHECK(dvTransition < 3.0f * dvNormal + 0.05f);  // C1 at the switch frame
    CYK_CHECK(dvWindow < 0.5f * dvHard);                 // bounded acceleration while decaying
    CYK_CHECK(dpTransition <= vMax * kDt * 1.5f + 1e-4f);  // C0: no pop
}

struct GraphRig {
    AnimGraphDesc desc;
    cysokl::u32 speed = 0, jump = 0;
    cysokl::u32 smNode = 0;
};

GraphRig makeLocomotionGraph() {
    GraphRig r;
    AnimGraphBuilder b;
    r.speed = b.addParam("speed", ParamType::Float, 0.0f);
    r.jump = b.addParam("jump", ParamType::Trigger);
    const cysokl::u32 sync = b.addSyncGroup(SyncMode::NormalizedPhase);
    const cysokl::u32 idle = b.addClip(ClipSet::Idle);
    const BlendSample loco[] = {{{1.4f, 0}, ClipSet::Walk}, {{4.0f, 0}, ClipSet::Run}};
    const cysokl::u32 locoNode = b.addBlendSpace1D(loco, r.speed, static_cast<cysokl::i32>(sync));
    const cysokl::u32 jumpNode = b.addClip(ClipSet::Jump, false);
    StateMachineDesc sm;
    sm.states = {{"Idle", StateId("Idle"), idle}, {"Locomotion", StateId("Locomotion"), locoNode},
                 {"Jump", StateId("Jump"), jumpNode}};
    sm.entryState = 0;
    TransitionDesc toLoco;
    toLoco.from = 0;
    toLoco.to = 1;
    toLoco.duration = 0.2f;
    toLoco.conditions = {{r.speed, CompareOp::Greater, 0.1f}};
    TransitionDesc toIdle;
    toIdle.from = 1;
    toIdle.to = 0;
    toIdle.duration = 0.3f;
    toIdle.blend = TransitionBlend::Inertialize;
    toIdle.conditions = {{r.speed, CompareOp::Less, 0.05f}};
    TransitionDesc toJump;
    toJump.from = -1;
    toJump.to = 2;
    toJump.duration = 0.15f;
    toJump.blend = TransitionBlend::Inertialize;
    toJump.priority = 10;
    toJump.interruptible = true;
    toJump.conditions = {{r.jump, CompareOp::Triggered, 0.0f}};
    TransitionDesc jumpEnd;
    jumpEnd.from = 2;
    jumpEnd.to = 1;
    jumpEnd.duration = 0.1f;
    jumpEnd.exitTime = 0.95f;
    sm.transitions = {toLoco, toIdle, toJump, jumpEnd};
    r.smNode = b.addStateMachine(sm);
    b.setRoot(r.smNode);
    r.desc = b.build();
    return r;
}

bool poseValid(const LocalPose& p) {
    for (cysokl::u32 i = 0; i < p.boneCount(); ++i) {
        const cyskalyr::Quat q = p.rotation(i);
        const float l = cyskalyr::sqrt(dot(q, q));
        const cyskalyr::Vec3 t = p.translation(i);
        if (!(cyskalyr::abs(l - 1.0f) < 1e-3f) || !cyskalyr::isFinite(t.x + t.y + t.z)) {
            return false;
        }
    }
    return true;
}

void testStateMachineGraph(const Skeleton& skel, const ClipSet& set) {
    CYK_SECTION("animation graph + state machine (crossfade / inertialize / trigger / exit time)");
    GraphRig rig = makeLocomotionGraph();
    AnimGraphInstance g;
    CYK_CHECK(g.create(rig.desc, skel, set.ptrs) == Status::Ok);
    LocalPose pose;
    CYK_CHECK(pose.create(skel) == Status::Ok);
    auto run = [&](float seconds, cysokl::u32* footsteps = nullptr, float* forward = nullptr, bool* valid = nullptr) {
        const int frames = static_cast<int>(seconds / kDt + 0.5f);
        for (int i = 0; i < frames; ++i) {
            g.update(kDt);
            g.evaluate(pose);
            if (footsteps != nullptr) {
                for (const NotifyEvent& e : g.notifies()) {
                    *footsteps += (e.id == NotifyId("Footstep") && e.weight > 0.5f) ? 1u : 0u;
                }
            }
            if (forward != nullptr) {
                *forward += g.rootMotionDelta().translation.x;  // +X forward, cm
            }
            if (valid != nullptr) {
                *valid = *valid && poseValid(pose);
            }
        }
    };
    bool valid = true;
    run(0.5f, nullptr, nullptr, &valid);
    CYK_CHECK(g.currentState(0) == 0);
    g.setFloat(rig.speed, 1.4f);
    run(0.1f, nullptr, nullptr, &valid);
    CYK_CHECK(g.currentState(0) == 1);
    CYK_CHECK(g.stateMachine(0).crossfading());
    run(0.2f, nullptr, nullptr, &valid);
    CYK_CHECK(!g.stateMachine(0).crossfading());
    cysokl::u32 steps = 0;
    float forward = 0.0f;
    run(2.0f, &steps, &forward, &valid);
    std::printf("  locomotion 2 s @1.4 m/s: footsteps=%u forward=%.1f cm\n", steps, forward);
    CYK_CHECK(steps >= 3 && steps <= 5);
    CYK_CHECK_NEAR(forward, 280.0f, 10.0f);
    g.fireTrigger(rig.jump);
    run(kDt, nullptr, nullptr, &valid);
    CYK_CHECK(g.currentState(0) == 2);
    CYK_CHECK(g.inertializing());
    CYK_CHECK(g.params().get(rig.jump) == 0.0f);  // trigger consumed
    run(1.1f, nullptr, nullptr, &valid);
    CYK_CHECK(g.currentState(0) == 1);  // exit time back to locomotion
    g.setFloat(rig.speed, 0.0f);
    run(kDt, nullptr, nullptr, &valid);
    CYK_CHECK(g.currentState(0) == 0);
    CYK_CHECK(g.inertializing());
    run(0.5f, nullptr, nullptr, &valid);
    CYK_CHECK(!g.inertializing());
    CYK_CHECK(valid);

    CYK_SECTION("zero allocation: graph update + evaluate (600 frames)");
    cyktest::AllocationProbe probe;
    for (int i = 0; i < 600; ++i) {
        g.setFloat(rig.speed, 2.0f + 2.0f * cyskalyr::sin(static_cast<float>(i) * 0.02f));
        if (i == 300) {
            g.fireTrigger(rig.jump);
        }
        g.update(kDt);
        g.evaluate(pose);
    }
    std::printf("  allocations: %llu\n", static_cast<unsigned long long>(probe.count()));
    CYK_CHECK(probe.count() == 0);
}

void testLayeredAdditive(const Skeleton& skel, const ClipSet& set) {
    CYK_SECTION("layered (bone mask) + additive nodes");
    ClipSampler sampler;
    CYK_CHECK(sampler.create(skel) == Status::Ok);
    LocalPose pose, ref;
    CYK_CHECK(pose.create(skel) == Status::Ok && ref.create(skel) == Status::Ok);
    {
        AnimGraphBuilder b;
        const cysokl::u32 w = b.addParam("upper", ParamType::Float, 1.0f);
        const cysokl::u32 base = b.addClip(ClipSet::Idle);
        const cysokl::u32 layer = b.addClip(ClipSet::Walk);
        BoneMask mask;
        CYK_CHECK(mask.create(skel, 0.0f) == Status::Ok);
        mask.setWeight(skel, kChest, 1.0f, true);
        b.setRoot(b.addLayered(base, layer, std::move(mask), w));
        AnimGraphDesc desc = b.build();
        AnimGraphInstance g;
        CYK_CHECK(g.create(desc, skel, set.ptrs) == Status::Ok);
        for (int i = 0; i < 30; ++i) {
            g.update(kDt);
        }
        g.evaluate(pose);
        const float t = 30.0f * kDt;
        sampler.sample(set.clips[ClipSet::Idle], t, ref);
        CYK_CHECK(cyskalyr::rotationAngle(pose.rotation(kLThigh) * cyskalyr::conjugate(ref.rotation(kLThigh))) < 1e-4f);
        sampler.sample(set.clips[ClipSet::Walk], t, ref);
        CYK_CHECK(cyskalyr::rotationAngle(pose.rotation(kLUpperArm) * cyskalyr::conjugate(ref.rotation(kLUpperArm))) < 1e-4f);
        CYK_CHECK(cyskalyr::rotationAngle(pose.rotation(kHead) * cyskalyr::conjugate(ref.rotation(kHead))) < 1e-4f);
    }
    {
        AnimGraphBuilder b;
        const cysokl::u32 w = b.addParam("add", ParamType::Float, 1.0f);
        const cysokl::u32 base = b.addClip(ClipSet::Walk);
        const cysokl::u32 add = b.addClip(ClipSet::Idle);
        b.setRoot(b.addAdditive(base, add, ClipSet::Idle, w));
        AnimGraphDesc desc = b.build();
        AnimGraphInstance g;
        CYK_CHECK(g.create(desc, skel, set.ptrs) == Status::Ok);
        g.update(0.0f);
        g.evaluate(pose);  // delta(idle@0, idle@0) = identity -> walk@0
        sampler.sample(set.clips[ClipSet::Walk], 0.0f, ref);
        float worst = 0.0f;
        for (cysokl::u32 i = 0; i < skel.boneCount(); ++i) {
            worst = std::max(worst, cyskalyr::rotationAngle(pose.rotation(i) * cyskalyr::conjugate(ref.rotation(i))));
            worst = std::max(worst, distance(pose.translation(i), ref.translation(i)));
        }
        CYK_CHECK(worst < 1e-4f);
        for (int i = 0; i < 20; ++i) {
            g.update(kDt);
        }
        g.evaluate(pose);
        CYK_CHECK(poseValid(pose));
    }
}

void testMotionMatching(const Skeleton& skel, const ClipSet& set) {
    CYK_SECTION("motion matching: synthetic locomotion database");
    const std::vector<const AnimClip*> locoClips = {set.ptrs[ClipSet::Idle], set.ptrs[ClipSet::Walk],
                                                    set.ptrs[ClipSet::StrafePosX], set.ptrs[ClipSet::StrafeNegX],
                                                    set.ptrs[ClipSet::Run]};
    MotionDbSettings settings;
    settings.leftFoot = kLFoot;
    settings.rightFoot = kRFoot;
    settings.hip = kPelvis;
    MotionDatabase db;
    CYK_CHECK(buildMotionDatabase(skel, locoClips, settings, db) == Status::Ok);
    std::printf("  database: %u entries, %u dims, stride %u\n", db.entryCount(), db.dims(), db.rowStride());
    CYK_CHECK(db.entryCount() > 150);

    // Codec round trip.
    std::vector<cysokl::u8> bytes;
    CYK_CHECK(db.encode(bytes) == Status::Ok);
    MotionDatabase db2;
    CYK_CHECK(db2.decode(bytes) == Status::Ok);
    CYK_CHECK(db2.entryCount() == db.entryCount());
    bool same = true;
    for (cysokl::u32 e = 0; e < db.entryCount(); e += 7) {
        for (cysokl::u32 d = 0; d < kMotionFeatureDims; ++d) {
            same &= db.feature(e, d) == db2.feature(e, d);
        }
    }
    CYK_CHECK(same);

    // Trajectory features: walk entries predict ~140 cm forward (+X, dimension 19) at +1 s.
    const cysokl::u32 we = db.clipFirstEntry(1) + 5;
    const float rawForward = db.feature(we, 19) * db.scale()[19] + db.mean()[19];
    CYK_CHECK_NEAR(rawForward, 140.0f, 5.0f);

    struct Case {
        cyskalyr::Vec2 velocity;
        cysokl::u32 expected;
        const char* name;
    };
    // Desired velocities in character space (x forward, y right, cm/s). The strafe clips are
    // authored along glTF's +X (the character's left), i.e. -Y here.
    const Case cases[] = {{{140.0f, 0}, 1, "walk forward"},
                          {{400.0f, 0}, 4, "run forward"},
                          {{0, -140.0f}, 2, "strafe left"},
                          {{0, 140.0f}, 3, "strafe right"},
                          {{0, 0}, 0, "idle"}};
    MotionMatchSettings mms;
    mms.useDatabaseWeights = false;
    mms.weights = MotionFeatureWeights{{0.5f, 0.5f, 0.5f, 2.0f, 1.5f}};
    LocalPose pose;
    CYK_CHECK(pose.create(skel) == Status::Ok);
    for (const Case& c : cases) {
        MotionMatchingController ctl;
        CYK_CHECK(ctl.create(skel, db, locoClips, mms, 0) == Status::Ok);
        for (int i = 0; i < 180; ++i) {
            ctl.update(kDt, c.velocity, cyskalyr::Vec2{1, 0});
            ctl.evaluate(pose);
        }
        const cysokl::u32 jumpsBefore = ctl.jumpCount();
        for (int i = 0; i < 120; ++i) {
            ctl.update(kDt, c.velocity, cyskalyr::Vec2{1, 0});
            ctl.evaluate(pose);
        }
        std::printf("  %-13s -> clip %u (%s) jumps(last 2s)=%u\n", c.name, ctl.currentClip(),
                    locoClips[ctl.currentClip()]->name().c_str(), ctl.jumpCount() - jumpsBefore);
        CYK_CHECK(ctl.currentClip() == c.expected);
        CYK_CHECK(ctl.jumpCount() - jumpsBefore <= 4);
        CYK_CHECK(poseValid(pose));
    }

    CYK_SECTION("motion matching: SIMD search parity + zero allocation");
    MotionMatcher matcher;
    CYK_CHECK(matcher.create(db, mms) == Status::Ok);
    Rng rng;
    bool parity = true;
    for (int qi = 0; qi < 50; ++qi) {
        float q[kMotionFeatureDims];
        db.row(static_cast<cysokl::u32>(rng.next01() * static_cast<float>(db.entryCount() - 1)), q);
        for (float& v : q) {
            v += rng.range(-0.5f, 0.5f);
        }
        (void)setSimdLevel(SimdLevel::Scalar);
        const MotionMatchResult ref = matcher.search(q);
        for (cysokl::u32 l = 2; l < kSimdLevelCount; ++l) {
            if (!isSimdLevelSupported(static_cast<SimdLevel>(l))) {
                continue;
            }
            (void)setSimdLevel(static_cast<SimdLevel>(l));
            const MotionMatchResult got = matcher.search(q);
            parity &= got.entry == ref.entry && got.cost == ref.cost;
        }
    }
    (void)setSimdLevel(SimdLevel::Automatic);
    CYK_CHECK(parity);
    MotionMatchingController ctl;
    CYK_CHECK(ctl.create(skel, db, locoClips, mms, 0) == Status::Ok);
    ctl.update(kDt, {0, 1.4f}, {0, 1});
    ctl.evaluate(pose);
    cyktest::AllocationProbe probe;
    for (int i = 0; i < 600; ++i) {
        const float a = static_cast<float>(i) * 0.01f;
        ctl.update(kDt, {cyskalyr::sin(a) * 2.0f, cyskalyr::cos(a) * 2.0f}, {0, 1});
        ctl.evaluate(pose);
    }
    std::printf("  allocations during 600 controller frames: %llu (jumps=%u)\n",
                static_cast<unsigned long long>(probe.count()), ctl.jumpCount());
    CYK_CHECK(probe.count() == 0);
}

}  // namespace

int main() {
    const Skeleton skel = makeHumanoid();
    const ClipSet set = makeClips(skel);
    testNotifies(set);
    testBlendSpaces();
    testSyncGroups();
    testInertializationC1(skel, set, InertialCurve::Quintic, "inertialization C1 continuity (quintic)");
    testInertializationC1(skel, set, InertialCurve::Cubic, "inertialization C1 continuity (cubic)");
    testStateMachineGraph(skel, set);
    testLayeredAdditive(skel, set);
    testMotionMatching(skel, set);
    return finish("cykine_graph_motionmatch_regression");
}
