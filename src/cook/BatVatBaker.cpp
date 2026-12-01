// CyKine — BAT / VAT baking.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/cook/BatVatBaker.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "cykine/clip/ClipSampler.h"
#include "cykine/skeleton/Pose.h"

namespace cykine {

namespace {

struct ClipBake {
    cysokl::u32 frames = 0;
    float rate = 0.0f;
    std::vector<DualQuat> dqs;  // frames * bones, real.w >= 0
    std::vector<Vec3> joints;   // frames * bones (reference joint positions)
};

void bakeClip(const Skeleton& skeleton, const AnimClip& clip, float rate, ClipSampler& sampler, LocalPose& pose,
              ModelPose& model, ClipBake& out) {
    const cysokl::u32 n = skeleton.boneCount();
    const float d = clip.duration();
    out.rate = rate;
    out.frames = std::max<cysokl::u32>(2u, static_cast<cysokl::u32>(std::lround(d * rate)) + 1u);
    out.dqs.clear();
    out.joints.clear();
    for (cysokl::u32 f = 0; f < out.frames; ++f) {
        const float t = d * static_cast<float>(f) / static_cast<float>(out.frames - 1);
        sampler.sample(clip, t, pose, true);
        localToModel(skeleton, pose, model);
        for (cysokl::u32 b = 0; b < n; ++b) {
            const Mat3x4 skin = mul(model[b], skeleton.inverseBindModel(b));
            DualQuat q = toDualQuat(quatFromMat3x4(skin), translationOf(skin));
            if (q.real.w < 0.0f) {
                q.real = negate(q.real);
                q.dual = negate(q.dual);
            }
            out.dqs.push_back(q);
            out.joints.push_back(model.position(b));
        }
    }
}

/// Max distance, at mid-frames, between DQ interpolation (BAT) and point interpolation (VAT).
float interpolationDivergence(const Skeleton& skeleton, const ClipBake& c, const SkinnedMesh* mesh,
                              std::span<const Vec3> virtualPoints, std::span<const cysokl::u32> virtualBones) {
    const cysokl::u32 n = skeleton.boneCount();
    float worst = 0.0f;
    std::vector<DualQuat> p0(n), p1(n), pm(n);
    std::vector<Vec3> v0, v1, vm, nrm;
    if (mesh != nullptr) {
        v0.resize(mesh->vertexCount());
        v1.resize(mesh->vertexCount());
        vm.resize(mesh->vertexCount());
        nrm.resize(mesh->vertexCount());
    }
    for (cysokl::u32 f = 0; f + 1 < c.frames; ++f) {
        for (cysokl::u32 b = 0; b < n; ++b) {
            p0[b] = c.dqs[static_cast<cysokl::usize>(f) * n + b];
            p1[b] = c.dqs[static_cast<cysokl::usize>(f + 1) * n + b];
            DualQuat8 a = toDualQuat8(p0[b]);
            const DualQuat8 e = toDualQuat8(p1[b]);
            const float dt = a.r[0] * e.r[0] + a.r[1] * e.r[1] + a.r[2] * e.r[2] + a.r[3] * e.r[3];
            const float sgn = dt < 0.0f ? -1.0f : 1.0f;
            for (int k = 0; k < 4; ++k) {
                a.r[k] = a.r[k] + (e.r[k] * sgn - a.r[k]) * 0.5f;
                a.d[k] = a.d[k] + (e.d[k] * sgn - a.d[k]) * 0.5f;
            }
            normalizeDualQuat(a);
            pm[b] = toDualQuat(a);
        }
        if (mesh != nullptr) {
            skinDualQuat(*mesh, p0, v0, nrm);
            skinDualQuat(*mesh, p1, v1, nrm);
            skinDualQuat(*mesh, pm, vm, nrm);
            for (cysokl::usize v = 0; v < vm.size(); ++v) {
                worst = std::max(worst, distance(vm[v], (v0[v] + v1[v]) * 0.5f));
            }
        } else {
            for (cysokl::usize k = 0; k < virtualPoints.size(); ++k) {
                const cysokl::u32 b = virtualBones[k];
                Quat r;
                Vec3 t;
                fromDualQuat(p0[b], r, t);
                const Vec3 a0 = rotate(r, virtualPoints[k]) + t;
                fromDualQuat(p1[b], r, t);
                const Vec3 a1 = rotate(r, virtualPoints[k]) + t;
                fromDualQuat(pm[b], r, t);
                const Vec3 am = rotate(r, virtualPoints[k]) + t;
                worst = std::max(worst, distance(am, (a0 + a1) * 0.5f));
            }
        }
    }
    return worst;
}

}  // namespace

Status bakeBatAtlas(const Skeleton& skeleton, std::span<const AnimClip* const> clips, const BatVatBakeSettings& settings,
                    BatAtlas& out, BakeReport* report, const SkinnedMesh* mesh) {
    if (clips.empty() || settings.sampleRate <= 0.0f) {
        return Status::InvalidArgument;
    }
    const cysokl::u32 n = skeleton.boneCount();
    if (mesh != nullptr && failed(mesh->validate(n))) {
        return Status::InvalidArgument;
    }
    ClipSampler sampler;
    LocalPose pose;
    ModelPose model;
    Status s = sampler.create(skeleton);
    if (failed(s) || failed(s = pose.create(skeleton)) || failed(s = model.create(skeleton))) {
        return s;
    }
    // Virtual vertices (bind space) when no mesh is given: one point per bone at its descendant extent.
    std::vector<Vec3> virtualPoints;
    std::vector<cysokl::u32> virtualBones;
    for (cysokl::u32 b = 0; b < n; ++b) {
        const Vec3 origin = translationOf(skeleton.bindModel(b));
        const float reach = std::max(skeleton.descendantExtent(b), 0.1f);
        for (const Vec3 axis : {Vec3{reach, 0, 0}, Vec3{0, reach, 0}, Vec3{0, 0, reach}}) {
            virtualPoints.push_back(origin + axis);
            virtualBones.push_back(b);
        }
    }
    std::vector<gpu::GpuAtlasClip> table;
    std::vector<DualQuat> dqs;
    std::vector<Vec3> joints;
    cysokl::u32 offset = 0;
    float worstInterp = 0.0f, maxRate = 0.0f;
    ClipBake bake;
    for (const AnimClip* clip : clips) {
        if (clip == nullptr || clip->boneCount() != n) {
            return Status::InvalidArgument;
        }
        // Rates are integer multiples of the clip key rate: every CPU key is a baked frame, so the
        // BAT interpolation never cuts the corners of the piecewise-linear CPU curves.
        const float keyRate = clip->sampleRate();
        cysokl::u32 multiple = std::max<cysokl::u32>(1u, static_cast<cysokl::u32>(std::ceil(settings.sampleRate / keyRate - 1.0e-4f)));
        float rate = keyRate * static_cast<float>(multiple);
        float divergence = 0.0f;
        for (;;) {
            bakeClip(skeleton, *clip, rate, sampler, pose, model, bake);
            divergence = interpolationDivergence(skeleton, bake, mesh, virtualPoints, virtualBones);
            if (!settings.adaptiveRate || divergence <= settings.interpolationTolerance ||
                keyRate * static_cast<float>(multiple + 1) > settings.maxSampleRate) {
                break;
            }
            // Divergence ~ 1 / rate^2: jump close to the target multiple, then refine.
            const float factor = std::sqrt(divergence / settings.interpolationTolerance);
            const cysokl::u32 next = static_cast<cysokl::u32>(std::ceil(static_cast<float>(multiple) * factor));
            multiple = std::max(multiple + 1, std::min(next, static_cast<cysokl::u32>(settings.maxSampleRate / keyRate)));
            rate = keyRate * static_cast<float>(multiple);
        }
        worstInterp = std::max(worstInterp, divergence);
        maxRate = std::max(maxRate, rate);
        table.push_back({offset, bake.frames, rate, clip->duration()});
        dqs.insert(dqs.end(), bake.dqs.begin(), bake.dqs.end());
        joints.insert(joints.end(), bake.joints.begin(), bake.joints.end());
        offset += bake.frames;
    }
    float dualScale = 1.0e-6f;
    for (const DualQuat& q : dqs) {
        dualScale = std::max({dualScale, std::fabs(q.dual.x), std::fabs(q.dual.y), std::fabs(q.dual.z), std::fabs(q.dual.w)});
    }
    std::vector<cysokl::u32> records;
    records.reserve(dqs.size() * 4);
    for (const DualQuat& q : dqs) {
        records.push_back(gpupack::packSnorm16x2(q.real.x, q.real.y));
        records.push_back(gpupack::packSnorm16x2(q.real.z, q.real.w));
        records.push_back(gpupack::packSnorm16x2(q.dual.x / dualScale, q.dual.y / dualScale));
        records.push_back(gpupack::packSnorm16x2(q.dual.z / dualScale, q.dual.w / dualScale));
    }
    s = out.assign(n, dualScale, std::move(table), std::move(records));
    if (failed(s)) {
        return s;
    }
    if (report != nullptr) {
        report->gpuBytes = out.gpuBuffer().size();
        report->totalFrames = out.desc().totalFrames;
        report->maxInterpolationError = worstInterp;
        report->maxSampleRate = maxRate;
        float worst = 0.0f;
        for (cysokl::u32 f = 0; f < out.desc().totalFrames; ++f) {
            for (cysokl::u32 b = 0; b < n; ++b) {
                Quat r;
                Vec3 t;
                DualQuat8 nq = out.record(f, b);
                normalizeDualQuat(nq);
                fromDualQuat(toDualQuat(nq), r, t);
                const Mat3x4 skin = toMat3x4(Transform{r, t, {1, 1, 1}});
                const Vec3 joint = transformPoint(skin, translationOf(skeleton.bindModel(b)));
                worst = std::max(worst, distance(joint, joints[static_cast<cysokl::usize>(f) * n + b]));
            }
        }
        report->maxQuantizationError = worst;
    }
    return Status::Ok;
}

Status bakeVatAtlas(const SkinnedMesh& mesh, const BatAtlas& bat, VatAtlas& out, BakeReport* report) {
    Status s = mesh.validate(bat.boneCount());
    if (failed(s)) {
        return s;
    }
    const cysokl::u32 vc = mesh.vertexCount();
    const cysokl::u32 total = bat.desc().totalFrames;
    std::vector<DualQuat> palette(bat.boneCount());
    std::vector<Vec3> pos(vc), nrm(vc);
    std::vector<Vec3> deltas(static_cast<cysokl::usize>(total) * vc);
    std::vector<Vec3> normals(static_cast<cysokl::usize>(total) * vc);
    for (cysokl::u32 f = 0; f < total; ++f) {
        for (cysokl::u32 b = 0; b < bat.boneCount(); ++b) {
            DualQuat8 q = bat.record(f, b);
            normalizeDualQuat(q);
            palette[b] = toDualQuat(q);
        }
        skinDualQuat(mesh, palette, pos, nrm);
        for (cysokl::u32 v = 0; v < vc; ++v) {
            deltas[static_cast<cysokl::usize>(f) * vc + v] = pos[v] - mesh.positions[v];
            normals[static_cast<cysokl::usize>(f) * vc + v] = normalize(nrm[v], {0, 1, 0});
        }
    }
    float scale = 1.0e-6f;
    for (const Vec3& d : deltas) {
        scale = std::max({scale, std::fabs(d.x), std::fabs(d.y), std::fabs(d.z)});
    }
    std::vector<cysokl::u32> records;
    records.reserve(deltas.size() * 2);
    float worst = 0.0f;
    for (cysokl::usize i = 0; i < deltas.size(); ++i) {
        const Vec3 d = deltas[i] / scale;
        const Vec2 oct = gpupack::octEncode(normals[i]);
        records.push_back(gpupack::packSnorm16x2(d.x, d.y));
        records.push_back((gpupack::packSnorm16x2(d.z, 0.0f) & 0xFFFFu) | (gpupack::packSnorm8(oct.x) << 16) |
                          (gpupack::packSnorm8(oct.y) << 24));
        const Vec3 q{gpupack::unpackSnorm16(records[records.size() - 2]) * scale,
                     gpupack::unpackSnorm16(records[records.size() - 2] >> 16) * scale,
                     gpupack::unpackSnorm16(records.back()) * scale};
        worst = std::max(worst, distance(q, deltas[i]));
    }
    std::vector<gpu::GpuAtlasClip> clips(bat.clipCount());
    for (cysokl::u32 c = 0; c < bat.clipCount(); ++c) {
        clips[c] = bat.clip(c);
    }
    s = out.assign(vc, scale, std::move(clips), std::move(records));
    if (failed(s)) {
        return s;
    }
    if (report != nullptr) {
        report->gpuBytes = out.gpuBuffer().size();
        report->totalFrames = total;
        report->maxQuantizationError = worst;
    }
    return Status::Ok;
}

}  // namespace cykine
