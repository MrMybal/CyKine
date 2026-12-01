// CyKine — IK solvers.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/rigging/IkSolvers.h"

#include <algorithm>
#include <cmath>

namespace cykine {
namespace {

constexpr cysokl::u32 kMaxChain = 64;

inline float safeAcos(float v) { return std::acos(clamp(v, -1.0f, 1.0f)); }

inline Vec3 pos(const ModelPose& m, cysokl::u32 b) { return m.position(b); }

/// Rotates `v` from `from` toward `to` by at most `maxAngle`.
inline Vec3 limitDirection(Vec3 from, Vec3 to, float maxAngle) {
    const float a = safeAcos(dot(from, to));
    if (a <= maxAngle) {
        return to;
    }
    Vec3 axis = cross(from, to);
    if (lengthSq(axis) < 1.0e-12f) {
        axis = anyOrthogonal(from);
    }
    return rotate(quatFromAxisAngle(axis, maxAngle), from);
}

struct SavedRotations {
    Quat q[kMaxChain];
    cysokl::u32 n = 0;
};

void blendBack(const Skeleton& s, LocalPose& local, ModelPose& model, std::span<const cysokl::u32> bones,
               const SavedRotations& saved, float weight) {
    if (weight >= 1.0f) {
        return;
    }
    for (cysokl::u32 i = 0; i < saved.n; ++i) {
        local.setRotation(bones[i], nlerp(saved.q[i], local.rotation(bones[i]), weight));
    }
    updateModelSubtree(s, local, model, bones[0]);
}

}  // namespace

void updateModelSubtree(const Skeleton& skeleton, const LocalPose& local, ModelPose& model, cysokl::u32 bone) {
    const cysokl::u32 n = skeleton.boneCount();
    cysokl::u8 dirty[kMaxBones];
    for (cysokl::u32 i = bone; i < n; ++i) {
        const cysokl::i16 p = skeleton.parent(i);
        const bool d = (i == bone) || (p >= static_cast<cysokl::i16>(bone) && dirty[static_cast<cysokl::u32>(p)] != 0);
        dirty[i] = d ? 1 : 0;
        if (d) {
            const Mat3x4 l = toMat3x4(local.get(i));
            model[i] = p < 0 ? l : mul(model[static_cast<cysokl::u32>(p)], l);
        }
    }
}

void setModelRotation(const Skeleton& skeleton, LocalPose& local, ModelPose& model, cysokl::u32 bone, Quat modelRot) {
    const cysokl::i16 p = skeleton.parent(bone);
    const Quat parentRot = p < 0 ? quatIdentity() : modelRotation(model, static_cast<cysokl::u32>(p));
    local.setRotation(bone, normalize(conjugate(parentRot) * modelRot));
    updateModelSubtree(skeleton, local, model, bone);
}

void setModelPosition(const Skeleton& skeleton, LocalPose& local, ModelPose& model, cysokl::u32 bone, Vec3 modelPos) {
    const cysokl::i16 p = skeleton.parent(bone);
    const Vec3 t = p < 0 ? modelPos : transformPoint(inverseAffine(model[static_cast<cysokl::u32>(p)]), modelPos);
    local.setTranslation(bone, t);
    updateModelSubtree(skeleton, local, model, bone);
}

// --- Two-Bone ------------------------------------------------------------------------
IkResult solveTwoBoneIk(const Skeleton& skeleton, LocalPose& local, ModelPose& model, cysokl::u32 rootBone,
                        cysokl::u32 midBone, cysokl::u32 endBone, const TwoBoneIkSettings& s) {
    IkResult r;
    const Vec3 a = pos(model, rootBone);
    const Vec3 b = pos(model, midBone);
    const Vec3 c = pos(model, endBone);
    Vec3 t = lerp(c, s.target, saturate(s.weight));
    const float lab = length(b - a);
    const float lcb = length(c - b);
    const float full = lab + lcb;
    float lat = length(t - a);
    r.reachable = lat <= full;
    if (s.softness > 0.0f) {
        const float ds = full - s.softness;
        if (lat > ds) {
            const float soft = ds + s.softness * (1.0f - std::exp(-(lat - ds) / s.softness));
            t = a + (t - a) * (soft / lat);
            lat = soft;
        }
    }
    lat = clamp(lat, 1.0e-5f, full - 1.0e-5f);
    const Vec3 u = normalize(c - a, {0, -1, 0});
    float midAngle = safeAcos((lat * lat - lab * lab - lcb * lcb) / (-2.0f * lab * lcb));
    midAngle = clamp(midAngle, s.minMidAngle, s.maxMidAngle);
    const float latEff = std::sqrt(std::max(lab * lab + lcb * lcb - 2.0f * lab * lcb * std::cos(midAngle), 1.0e-10f));
    const float ac_ab_0 = safeAcos(dot(u, normalize(b - a)));
    const float ba_bc_0 = safeAcos(dot(normalize(a - b), normalize(c - b)));
    const float ac_ab_1 = safeAcos((lcb * lcb - lab * lab - latEff * latEff) / (-2.0f * lab * latEff));
    Vec3 axis0 = cross(c - a, b - a);
    if (lengthSq(axis0) < 1.0e-10f) {
        axis0 = s.usePole ? cross(c - a, s.pole - a) : cross(c - a, anyOrthogonal(u));
    }
    axis0 = normalize(axis0, {1, 0, 0});
    // 1. bend at the root, 2. set the middle interior angle (both about axis0).
    setModelRotation(skeleton, local, model, rootBone,
                     quatFromAxisAngle(axis0, ac_ab_1 - ac_ab_0) * modelRotation(model, rootBone));
    setModelRotation(skeleton, local, model, midBone,
                     quatFromAxisAngle(axis0, midAngle - ba_bc_0) * modelRotation(model, midBone));
    // 3. swing the whole chain so that the end lies on the target line.
    const Vec3 cNow = pos(model, endBone);
    setModelRotation(skeleton, local, model, rootBone,
                     quatFromTo(normalize(cNow - a), normalize(t - a, u)) * modelRotation(model, rootBone));
    // 4. pole: twist the chain plane around the root->target axis.
    if (s.usePole) {
        const Vec3 n = normalize(t - a, u);
        const Vec3 knee = projectOnPlane(pos(model, midBone) - a, n);
        const Vec3 pole = projectOnPlane(s.pole - a, n);
        if (lengthSq(knee) > 1.0e-10f && lengthSq(pole) > 1.0e-10f) {
            setModelRotation(skeleton, local, model, rootBone,
                             quatFromTo(normalize(knee), normalize(pole)) * modelRotation(model, rootBone));
        }
    }
    if (s.alignEnd) {
        setModelRotation(skeleton, local, model, endBone, nlerp(modelRotation(model, endBone), s.endRotation, s.weight));
    }
    r.error = distance(pos(model, endBone), lerp(c, s.target, saturate(s.weight)));
    r.iterations = 1;
    return r;
}

// --- Aim ---------------------------------------------------------------------------
IkResult solveAimIk(const Skeleton& skeleton, LocalPose& local, ModelPose& model, std::span<const cysokl::u32> chain,
                    std::span<const float> distribution, const AimIkSettings& s) {
    IkResult r;
    const cysokl::u32 n = static_cast<cysokl::u32>(std::min<cysokl::usize>(chain.size(), kMaxChain));
    if (n == 0) {
        return r;
    }
    SavedRotations saved;
    saved.n = n;
    for (cysokl::u32 i = 0; i < n; ++i) {
        saved.q[i] = local.rotation(chain[i]);
    }
    const cysokl::u32 tip = chain[n - 1];
    const Vec3 fwd0 = normalize(rotate(modelRotation(model, tip), s.forwardAxis));
    float total = 0.0f;
    float share[kMaxChain];
    for (cysokl::u32 i = 0; i < n; ++i) {
        share[i] = distribution.size() == chain.size() ? std::max(distribution[i], 0.0f) : 1.0f;
        total += share[i];
    }
    for (cysokl::u32 it = 0; it < std::max(s.iterations, 1u); ++it) {
        float remaining = total;
        for (cysokl::u32 k = 0; k < n; ++k) {
            const Quat tipRot = modelRotation(model, tip);
            const Vec3 eye = pos(model, tip) + rotate(tipRot, s.eyeOffset);
            const Vec3 fwd = normalize(rotate(tipRot, s.forwardAxis));
            Vec3 desired = normalize(s.target - eye, fwd);
            desired = limitDirection(fwd0, desired, s.maxAngle);
            const float f = remaining > 0.0f ? share[k] / remaining : 1.0f;
            remaining -= share[k];
            const Quat q = slerp(quatIdentity(), quatFromTo(fwd, desired), f);
            setModelRotation(skeleton, local, model, chain[k], q * modelRotation(model, chain[k]));
            ++r.iterations;
        }
    }
    blendBack(skeleton, local, model, chain, saved, s.weight);
    const Quat tipRot = modelRotation(model, tip);
    const Vec3 eye = pos(model, tip) + rotate(tipRot, s.eyeOffset);
    r.error = safeAcos(dot(normalize(rotate(tipRot, s.forwardAxis)), normalize(s.target - eye)));
    return r;
}

// --- FABRIK ------------------------------------------------------------------------
IkResult solveFabrik(const Skeleton& skeleton, LocalPose& local, ModelPose& model, std::span<const cysokl::u32> chain,
                     const FabrikSettings& s) {
    IkResult r;
    const cysokl::u32 n = static_cast<cysokl::u32>(std::min<cysokl::usize>(chain.size(), kMaxChain));
    if (n < 2) {
        return r;
    }
    SavedRotations saved;
    saved.n = n;
    Vec3 p[kMaxChain];
    float len[kMaxChain];
    float total = 0.0f;
    for (cysokl::u32 i = 0; i < n; ++i) {
        saved.q[i] = local.rotation(chain[i]);
        p[i] = pos(model, chain[i]);
    }
    for (cysokl::u32 i = 0; i + 1 < n; ++i) {
        len[i] = length(p[i + 1] - p[i]);
        total += len[i];
    }
    const Vec3 root = p[0];
    const Vec3 t = s.target;
    // Reference direction for the first segment's cone limit (its animated direction).
    const Vec3 baseDir = normalize(p[1] - p[0]);
    const bool hasLimits = s.coneLimits.size() >= n;
    auto constrainForward = [&]() {
        p[0] = root;
        for (cysokl::u32 i = 0; i + 1 < n; ++i) {
            Vec3 dir = normalize(p[i + 1] - p[i], baseDir);
            if (hasLimits) {
                const Vec3 prev = i == 0 ? baseDir : normalize(p[i] - p[i - 1], baseDir);
                dir = limitDirection(prev, dir, s.coneLimits[i]);
            }
            p[i + 1] = p[i] + dir * len[i];
        }
    };
    if (length(t - root) >= total) {
        r.reachable = false;
        for (cysokl::u32 i = 0; i + 1 < n; ++i) {
            p[i + 1] = p[i] + normalize(t - p[i], baseDir) * len[i];
        }
        if (hasLimits) {
            constrainForward();
        }
    } else {
        for (cysokl::u32 it = 0; it < s.maxIterations; ++it) {
            p[n - 1] = t;
            for (cysokl::i32 i = static_cast<cysokl::i32>(n) - 2; i >= 0; --i) {
                const cysokl::u32 k = static_cast<cysokl::u32>(i);
                p[k] = p[k + 1] + normalize(p[k] - p[k + 1], baseDir) * len[k];
            }
            constrainForward();
            ++r.iterations;
            if (distance(p[n - 1], t) < s.tolerance) {
                break;
            }
        }
    }
    for (cysokl::u32 i = 0; i + 1 < n; ++i) {
        const Vec3 cur = pos(model, chain[i + 1]) - pos(model, chain[i]);
        const Vec3 want = p[i + 1] - p[i];
        if (lengthSq(cur) < 1.0e-12f || lengthSq(want) < 1.0e-12f) {
            continue;
        }
        setModelRotation(skeleton, local, model, chain[i],
                         quatFromTo(normalize(cur), normalize(want)) * modelRotation(model, chain[i]));
    }
    blendBack(skeleton, local, model, chain, saved, s.weight);
    r.error = distance(pos(model, chain[n - 1]), t);
    return r;
}

// --- Full-Body IK ------------------------------------------------------------------
IkResult solveFullBodyIk(const Skeleton& skeleton, LocalPose& local, ModelPose& model,
                         std::span<const FbikEffector> effectors, const FullBodyIkSettings& s) {
    IkResult r;
    if (effectors.empty()) {
        return r;
    }
    const bool hasChest = s.chest < skeleton.boneCount();
    for (cysokl::u32 it = 0; it < std::max(s.iterations, 1u); ++it) {
        ++r.iterations;
        // 1. Pelvis translation from the reach excess of every effector.
        Vec3 pull{};
        for (const FbikEffector& e : effectors) {
            const Vec3 a = pos(model, e.rootBone);
            const float reach = (distance(pos(model, e.midBone), a) + distance(pos(model, e.endBone), pos(model, e.midBone))) * 0.995f;
            const Vec3 d = e.target - a;
            const float dist = length(d);
            if (dist > reach && dist > 1.0e-6f) {
                pull += d * ((dist - reach) / dist * e.pull * e.weight);
            }
        }
        if (lengthSq(pull) > 1.0e-12f) {
            const Vec3 pelvisPos = pos(model, s.pelvis);
            setModelPosition(skeleton, local, model, s.pelvis, pelvisPos + pull * (0.5f * (1.0f - s.bodyStiffness)));
        }
        // 2. Chest rotation toward effectors attached below it.
        if (hasChest && s.chestWeight > 0.0f) {
            const Vec3 chestPos = pos(model, s.chest);
            Quat acc{0, 0, 0, 0};
            float wsum = 0.0f;
            for (const FbikEffector& e : effectors) {
                if (!skeleton.isAncestorOrSelf(s.chest, e.rootBone) || e.rootBone == s.chest) {
                    continue;
                }
                const Vec3 a = pos(model, e.rootBone);
                const float reach = (distance(pos(model, e.midBone), a) + distance(pos(model, e.endBone), pos(model, e.midBone))) * 0.995f;
                const Vec3 d = e.target - a;
                const float dist = length(d);
                if (dist <= reach) {
                    continue;
                }
                const Vec3 desiredRoot = a + d * ((dist - reach) / dist);
                const Quat q = quatFromTo(normalize(a - chestPos), normalize(desiredRoot - chestPos));
                const float w = e.weight * e.pull;
                acc = {acc.x + q.x * w, acc.y + q.y * w, acc.z + q.z * w, acc.w + q.w * w};
                wsum += w;
            }
            if (wsum > 0.0f) {
                const Quat q = slerp(quatIdentity(), normalize(acc), s.chestWeight * 0.5f);
                setModelRotation(skeleton, local, model, s.chest, q * modelRotation(model, s.chest));
            }
        }
        // 3. Limbs.
        float worst = 0.0f;
        for (const FbikEffector& e : effectors) {
            TwoBoneIkSettings ts;
            ts.target = e.target;
            ts.weight = e.weight;
            ts.usePole = e.usePole;
            ts.pole = e.pole;
            const IkResult lr = solveTwoBoneIk(skeleton, local, model, e.rootBone, e.midBone, e.endBone, ts);
            (void)lr;
        }
        for (const FbikEffector& e : effectors) {
            worst = std::max(worst, distance(pos(model, e.endBone), lerp(pos(model, e.endBone), e.target, e.weight)));
        }
        r.error = worst;
        if (worst < s.tolerance) {
            break;
        }
    }
    r.reachable = r.error < s.tolerance;
    return r;
}

}  // namespace cykine
