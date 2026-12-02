// CyKine — IK solvers.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/rigging/IkSolvers.h"
#include "core/Trace.h"

#include <algorithm>
#include <cyskalyr/core/Math.h>

namespace cykine {
namespace {

constexpr cysokl::u32 kMaxChain = 64;
/// Tolerance on the magnitude of a cross product of two lengths (an area).
constexpr float kAreaEpsilon = 1.0e-2f;  // cm^2 (1e-6 m^2)

inline float safeAcos(float v) { return cyskalyr::acos(cyskalyr::clamp(v, -1.0f, 1.0f)); }

inline cyskalyr::Vec3 pos(const ModelPose& m, cysokl::u32 b) { return m.position(b); }

/// Rotates `v` from `from` toward `to` by at most `maxAngle`.
inline cyskalyr::Vec3 limitDirection(cyskalyr::Vec3 from, cyskalyr::Vec3 to, float maxAngle) {
    const float a = safeAcos(dot(from, to));
    if (a <= maxAngle) {
        return to;
    }
    cyskalyr::Vec3 axis = cross(from, to);
    if (cyskalyr::lengthSquared(axis) < 1.0e-12f) {
        axis = cyskalyr::normalizeOr(cyskalyr::anyPerpendicular(from), cyskalyr::Vec3{1.0f, 0.0f, 0.0f}, kUnitEpsilon);
    }
    return rotate(cyskalyr::Quat::fromAxisAngle(cyskalyr::normalizeOr(axis, kNormalizeFallback, kUnitEpsilon), maxAngle), from);
}

struct SavedRotations {
    cyskalyr::Quat q[kMaxChain];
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
            const cyskalyr::Mat3x4 l = local.get(i).toMat3x4();
            model[i] = p < 0 ? l : ((model[static_cast<cysokl::u32>(p)]) * l);
        }
    }
}

void setModelRotation(const Skeleton& skeleton, LocalPose& local, ModelPose& model, cysokl::u32 bone, cyskalyr::Quat modelRot) {
    const cysokl::i16 p = skeleton.parent(bone);
    const cyskalyr::Quat parentRot = p < 0 ? cyskalyr::Quat::identity() : modelRotation(model, static_cast<cysokl::u32>(p));
    local.setRotation(bone, cyskalyr::normalizeOr(conjugate(parentRot) * modelRot, cyskalyr::Quat::identity(), kUnitEpsilon));
    updateModelSubtree(skeleton, local, model, bone);
}

void setModelPosition(const Skeleton& skeleton, LocalPose& local, ModelPose& model, cysokl::u32 bone, cyskalyr::Vec3 modelPos) {
    const cysokl::i16 p = skeleton.parent(bone);
    const cyskalyr::Vec3 t = p < 0 ? modelPos : transformPoint(affineInverseOrZero(model[static_cast<cysokl::u32>(p)]), modelPos);
    local.setTranslation(bone, t);
    updateModelSubtree(skeleton, local, model, bone);
}

// --- Two-Bone ------------------------------------------------------------------------
IkResult solveTwoBoneIk(const Skeleton& skeleton, LocalPose& local, ModelPose& model, cysokl::u32 rootBone,
                        cysokl::u32 midBone, cysokl::u32 endBone, const TwoBoneIkSettings& s) {
    CYKINE_TRACE_SCOPE("CyKine.solveTwoBoneIk");
    IkResult r;
    const cyskalyr::Vec3 a = pos(model, rootBone);
    const cyskalyr::Vec3 b = pos(model, midBone);
    const cyskalyr::Vec3 c = pos(model, endBone);
    cyskalyr::Vec3 t = cyskalyr::lerp(c, s.target, cyskalyr::saturate(s.weight));
    const float lab = length(b - a);
    const float lcb = length(c - b);
    const float full = lab + lcb;
    float lat = length(t - a);
    r.reachable = lat <= full;
    if (s.softness > 0.0f) {
        const float ds = full - s.softness;
        if (lat > ds) {
            const float soft = ds + s.softness * (1.0f - cyskalyr::exp(-(lat - ds) / s.softness));
            t = a + (t - a) * (soft / lat);
            lat = soft;
        }
    }
    lat = cyskalyr::clamp(lat, 1.0e-3f, full - 1.0e-3f);
    const cyskalyr::Vec3 u = cyskalyr::normalizeOr(c - a, cyskalyr::Vec3::down(), kLengthEpsilon);
    float midAngle = safeAcos((lat * lat - lab * lab - lcb * lcb) / (-2.0f * lab * lcb));
    midAngle = cyskalyr::clamp(midAngle, s.minMidAngle, s.maxMidAngle);
    const float latEff = cyskalyr::sqrt(std::max(lab * lab + lcb * lcb - 2.0f * lab * lcb * cyskalyr::cos(midAngle), 1.0e-6f));  // cm^2
    const float ac_ab_0 = safeAcos(dot(u, cyskalyr::normalizeOr(b - a, kNormalizeFallback, kLengthEpsilon)));
    const float ba_bc_0 = safeAcos(dot(cyskalyr::normalizeOr(a - b, kNormalizeFallback, kLengthEpsilon), cyskalyr::normalizeOr(c - b, kNormalizeFallback, kLengthEpsilon)));
    const float ac_ab_1 = safeAcos((lcb * lcb - lab * lab - latEff * latEff) / (-2.0f * lab * latEff));
    // axis0 is the cross product of two lengths (an area), except on the last fallback, where one
    // factor is a unit vector (a length): each has its own tolerance.
    cyskalyr::Vec3 axis0 = cross(c - a, b - a);
    float axis0Epsilon = kAreaEpsilon;
    if (cyskalyr::lengthSquared(axis0) < 1.0e-2f) {  // squared area: cm^4 (1e-10 m^4)
        if (s.usePole) {
            axis0 = cross(c - a, s.pole - a);
        } else {
            axis0 = cross(c - a, cyskalyr::normalizeOr(cyskalyr::anyPerpendicular(u), cyskalyr::Vec3{1.0f, 0.0f, 0.0f}, kUnitEpsilon));
            axis0Epsilon = kLengthEpsilon;
        }
    }
    axis0 = cyskalyr::normalizeOr(axis0, cyskalyr::Vec3::right(), axis0Epsilon);
    // 1. bend at the root, 2. set the middle interior angle (both about axis0).
    setModelRotation(skeleton, local, model, rootBone,
                     cyskalyr::Quat::fromAxisAngle(cyskalyr::normalizeOr(axis0, kNormalizeFallback, kUnitEpsilon), ac_ab_1 - ac_ab_0) * modelRotation(model, rootBone));
    setModelRotation(skeleton, local, model, midBone,
                     cyskalyr::Quat::fromAxisAngle(cyskalyr::normalizeOr(axis0, kNormalizeFallback, kUnitEpsilon), midAngle - ba_bc_0) * modelRotation(model, midBone));
    // 3. swing the whole chain so that the end lies on the target line.
    const cyskalyr::Vec3 cNow = pos(model, endBone);
    setModelRotation(skeleton, local, model, rootBone,
                     cyskalyr::Quat::fromTo(cyskalyr::normalizeOr(cNow - a, kNormalizeFallback, kLengthEpsilon), cyskalyr::normalizeOr(t - a, u, kLengthEpsilon)) * modelRotation(model, rootBone));
    // 4. pole: twist the chain plane around the root->target axis.
    if (s.usePole) {
        const cyskalyr::Vec3 n = cyskalyr::normalizeOr(t - a, u, kLengthEpsilon);
        const cyskalyr::Vec3 knee = projectOnPlane(pos(model, midBone) - a, n);
        const cyskalyr::Vec3 pole = projectOnPlane(s.pole - a, n);
        if (cyskalyr::lengthSquared(knee) > 1.0e-6f && cyskalyr::lengthSquared(pole) > 1.0e-6f) {
            setModelRotation(skeleton, local, model, rootBone,
                             cyskalyr::Quat::fromTo(cyskalyr::normalizeOr(knee, kNormalizeFallback, kLengthEpsilon), cyskalyr::normalizeOr(pole, kNormalizeFallback, kLengthEpsilon)) * modelRotation(model, rootBone));
        }
    }
    if (s.alignEnd) {
        setModelRotation(skeleton, local, model, endBone, nlerp(modelRotation(model, endBone), s.endRotation, s.weight));
    }
    r.distanceError = distance(pos(model, endBone), cyskalyr::lerp(c, s.target, cyskalyr::saturate(s.weight)));
    r.iterations = 1;
    return r;
}

// --- Aim ---------------------------------------------------------------------------
IkResult solveAimIk(const Skeleton& skeleton, LocalPose& local, ModelPose& model, std::span<const cysokl::u32> chain,
                    std::span<const float> distribution, const AimIkSettings& s) {
    CYKINE_TRACE_SCOPE("CyKine.solveAimIk");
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
    const cyskalyr::Vec3 fwd0 = cyskalyr::normalizeOr(rotate(modelRotation(model, tip), s.forwardAxis), kNormalizeFallback, kUnitEpsilon);
    float total = 0.0f;
    float share[kMaxChain];
    for (cysokl::u32 i = 0; i < n; ++i) {
        share[i] = distribution.size() == chain.size() ? std::max(distribution[i], 0.0f) : 1.0f;
        total += share[i];
    }
    for (cysokl::u32 it = 0; it < std::max(s.iterations, 1u); ++it) {
        float remaining = total;
        for (cysokl::u32 k = 0; k < n; ++k) {
            const cyskalyr::Quat tipRot = modelRotation(model, tip);
            const cyskalyr::Vec3 eye = pos(model, tip) + rotate(tipRot, s.eyeOffset);
            const cyskalyr::Vec3 fwd = cyskalyr::normalizeOr(rotate(tipRot, s.forwardAxis), kNormalizeFallback, kUnitEpsilon);
            cyskalyr::Vec3 desired = cyskalyr::normalizeOr(s.target - eye, fwd, kLengthEpsilon);
            desired = limitDirection(fwd0, desired, s.maxAngle);
            const float f = remaining > 0.0f ? share[k] / remaining : 1.0f;
            remaining -= share[k];
            const cyskalyr::Quat q = slerp(cyskalyr::Quat::identity(), cyskalyr::Quat::fromTo(fwd, desired), f);
            setModelRotation(skeleton, local, model, chain[k], q * modelRotation(model, chain[k]));
            ++r.iterations;
        }
    }
    blendBack(skeleton, local, model, chain, saved, s.weight);
    const cyskalyr::Quat tipRot = modelRotation(model, tip);
    const cyskalyr::Vec3 eye = pos(model, tip) + rotate(tipRot, s.eyeOffset);
    r.angleError = safeAcos(dot(cyskalyr::normalizeOr(rotate(tipRot, s.forwardAxis), kNormalizeFallback, kUnitEpsilon), cyskalyr::normalizeOr(s.target - eye, kNormalizeFallback, kLengthEpsilon)));
    return r;
}

// --- FABRIK ------------------------------------------------------------------------
IkResult solveFabrik(const Skeleton& skeleton, LocalPose& local, ModelPose& model, std::span<const cysokl::u32> chain,
                     const FabrikSettings& s) {
    CYKINE_TRACE_SCOPE("CyKine.solveFabrik");
    IkResult r;
    const cysokl::u32 n = static_cast<cysokl::u32>(std::min<cysokl::usize>(chain.size(), kMaxChain));
    if (n < 2) {
        return r;
    }
    SavedRotations saved;
    saved.n = n;
    cyskalyr::Vec3 p[kMaxChain];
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
    const cyskalyr::Vec3 root = p[0];
    const cyskalyr::Vec3 t = s.target;
    // Reference direction for the first segment's cone limit (its animated direction).
    const cyskalyr::Vec3 baseDir = cyskalyr::normalizeOr(p[1] - p[0], kNormalizeFallback, kLengthEpsilon);
    const bool hasLimits = s.coneLimits.size() >= n;
    auto constrainForward = [&]() {
        p[0] = root;
        for (cysokl::u32 i = 0; i + 1 < n; ++i) {
            cyskalyr::Vec3 dir = cyskalyr::normalizeOr(p[i + 1] - p[i], baseDir, kLengthEpsilon);
            if (hasLimits) {
                const cyskalyr::Vec3 prev = i == 0 ? baseDir : cyskalyr::normalizeOr(p[i] - p[i - 1], baseDir, kLengthEpsilon);
                dir = limitDirection(prev, dir, s.coneLimits[i]);
            }
            p[i + 1] = p[i] + dir * len[i];
        }
    };
    if (length(t - root) >= total) {
        r.reachable = false;
        for (cysokl::u32 i = 0; i + 1 < n; ++i) {
            p[i + 1] = p[i] + cyskalyr::normalizeOr(t - p[i], baseDir, kLengthEpsilon) * len[i];
        }
        if (hasLimits) {
            constrainForward();
        }
    } else {
        for (cysokl::u32 it = 0; it < s.maxIterations; ++it) {
            p[n - 1] = t;
            for (cysokl::i32 i = static_cast<cysokl::i32>(n) - 2; i >= 0; --i) {
                const cysokl::u32 k = static_cast<cysokl::u32>(i);
                p[k] = p[k + 1] + cyskalyr::normalizeOr(p[k] - p[k + 1], baseDir, kLengthEpsilon) * len[k];
            }
            constrainForward();
            ++r.iterations;
            if (distance(p[n - 1], t) < s.tolerance) {
                break;
            }
        }
    }
    for (cysokl::u32 i = 0; i + 1 < n; ++i) {
        const cyskalyr::Vec3 cur = pos(model, chain[i + 1]) - pos(model, chain[i]);
        const cyskalyr::Vec3 want = p[i + 1] - p[i];
        if (cyskalyr::lengthSquared(cur) < 1.0e-8f || cyskalyr::lengthSquared(want) < 1.0e-8f) {
            continue;
        }
        setModelRotation(skeleton, local, model, chain[i],
                         cyskalyr::Quat::fromTo(cyskalyr::normalizeOr(cur, kNormalizeFallback, kLengthEpsilon), cyskalyr::normalizeOr(want, kNormalizeFallback, kLengthEpsilon)) * modelRotation(model, chain[i]));
    }
    blendBack(skeleton, local, model, chain, saved, s.weight);
    r.distanceError = distance(pos(model, chain[n - 1]), t);
    return r;
}

// --- Full-Body IK ------------------------------------------------------------------
IkResult solveFullBodyIk(const Skeleton& skeleton, LocalPose& local, ModelPose& model,
                         std::span<const FbikEffector> effectors, const FullBodyIkSettings& s) {
    CYKINE_TRACE_SCOPE("CyKine.solveFullBodyIk");
    IkResult r;
    if (effectors.empty()) {
        return r;
    }
    const bool hasChest = s.chest < skeleton.boneCount();
    for (cysokl::u32 it = 0; it < std::max(s.iterations, 1u); ++it) {
        ++r.iterations;
        // 1. Pelvis translation from the reach excess of every effector.
        cyskalyr::Vec3 pull{};
        for (const FbikEffector& e : effectors) {
            const cyskalyr::Vec3 a = pos(model, e.rootBone);
            const float reach = (distance(pos(model, e.midBone), a) + distance(pos(model, e.endBone), pos(model, e.midBone))) * 0.995f;
            const cyskalyr::Vec3 d = e.target - a;
            const float dist = length(d);
            if (dist > reach && dist > 1.0e-4f) {
                pull += d * ((dist - reach) / dist * e.pull * e.weight);
            }
        }
        if (cyskalyr::lengthSquared(pull) > 1.0e-8f) {
            const cyskalyr::Vec3 pelvisPos = pos(model, s.pelvis);
            setModelPosition(skeleton, local, model, s.pelvis, pelvisPos + pull * (0.5f * (1.0f - s.bodyStiffness)));
        }
        // 2. Chest rotation toward effectors attached below it.
        if (hasChest && s.chestWeight > 0.0f) {
            const cyskalyr::Vec3 chestPos = pos(model, s.chest);
            cyskalyr::Quat acc{0, 0, 0, 0};
            float wsum = 0.0f;
            for (const FbikEffector& e : effectors) {
                if (!skeleton.isAncestorOrSelf(s.chest, e.rootBone) || e.rootBone == s.chest) {
                    continue;
                }
                const cyskalyr::Vec3 a = pos(model, e.rootBone);
                const float reach = (distance(pos(model, e.midBone), a) + distance(pos(model, e.endBone), pos(model, e.midBone))) * 0.995f;
                const cyskalyr::Vec3 d = e.target - a;
                const float dist = length(d);
                if (dist <= reach) {
                    continue;
                }
                const cyskalyr::Vec3 desiredRoot = a + d * ((dist - reach) / dist);
                const cyskalyr::Quat q = cyskalyr::Quat::fromTo(cyskalyr::normalizeOr(a - chestPos, kNormalizeFallback, kLengthEpsilon), cyskalyr::normalizeOr(desiredRoot - chestPos, kNormalizeFallback, kLengthEpsilon));
                const float w = e.weight * e.pull;
                acc = {acc.x + q.x * w, acc.y + q.y * w, acc.z + q.z * w, acc.w + q.w * w};
                wsum += w;
            }
            if (wsum > 0.0f) {
                const cyskalyr::Quat q = slerp(cyskalyr::Quat::identity(), cyskalyr::normalizeOr(acc, cyskalyr::Quat::identity(), kUnitEpsilon), s.chestWeight * 0.5f);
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
            worst = std::max(worst, distance(pos(model, e.endBone), cyskalyr::lerp(pos(model, e.endBone), e.target, e.weight)));
        }
        r.distanceError = worst;
        if (worst < s.tolerance) {
            break;
        }
    }
    r.reachable = r.distanceError < s.tolerance;
    return r;
}

}  // namespace cykine
