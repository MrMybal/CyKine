// CyKine — IK solvers operating on (LocalPose, ModelPose) pairs in character
// (model) space: analytic Two-Bone (pole, soft IK, hinge limits), Aim / Look-At
// (distributed chain, cone limit), FABRIK (cone joint limits) and multi-effector
// Full-Body IK (pelvis + chest compensation + limb solves). Zero allocation.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>

#include "cykine/core/Types.h"
#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

/// Recomputes model matrices of `bone` and all its descendants from `local`.
void updateModelSubtree(const Skeleton& skeleton, const LocalPose& local, ModelPose& model, cysokl::u32 bone);
/// Rotation part (unit quaternion) of a model matrix.
inline cyskalyr::Quat modelRotation(const ModelPose& model, cysokl::u32 bone) { return cyskalyr::decompose(model[bone]).transform.rotation; }
/// Sets the model-space rotation of `bone` (converted to local), then updates the subtree.
void setModelRotation(const Skeleton& skeleton, LocalPose& local, ModelPose& model, cysokl::u32 bone, cyskalyr::Quat modelRot);
/// Sets the model-space position of `bone` (converted to local translation), then updates the subtree.
void setModelPosition(const Skeleton& skeleton, LocalPose& local, ModelPose& model, cysokl::u32 bone, cyskalyr::Vec3 modelPos);

// --- Two-Bone IK -----------------------------------------------------------------
struct TwoBoneIkSettings {
    cyskalyr::Quat endRotation{};  // model-space rotation of the end bone when alignEnd (first: 16-byte aligned)
    cyskalyr::Vec3 target{};
    cyskalyr::Vec3 pole{};         // model-space point the middle joint should face
    float weight = 1.0f;
    float softness = 0.0f;         // soft IK distance (cm) near full extension
    float minMidAngle = 0.02f;     // interior angle limits at the middle joint (radians)
    float maxMidAngle = kPi - 0.002f;
    bool usePole = false;
    bool alignEnd = false;
};

/// Each solver fills the error of its own kind and leaves the other at zero.
struct IkResult {
    float distanceError = 0.0f;  // cm: end effector -> target after the solve (two-bone, FABRIK, full body)
    float angleError = 0.0f;     // rad: aim direction -> target direction after the solve (aim)
    cysokl::u32 iterations = 0;
    bool reachable = true;
};

IkResult solveTwoBoneIk(const Skeleton& skeleton, LocalPose& local, ModelPose& model, cysokl::u32 rootBone,
                        cysokl::u32 midBone, cysokl::u32 endBone, const TwoBoneIkSettings& settings);

// --- Aim / Look-At -----------------------------------------------------------------
struct AimIkSettings {
    cyskalyr::Vec3 target{};
    cyskalyr::Vec3 forwardAxis{1, 0, 0};  // aiming axis in the tip bone's local frame
    cyskalyr::Vec3 eyeOffset{};           // aim origin offset in the tip bone's local frame
    float weight = 1.0f;
    float maxAngle = kPi;       // cone limit around the animated aim direction
    cysokl::u32 iterations = 3;
};

/// `chain` lists bones from the root-most to the aiming tip (e.g. spine, chest,
/// neck, head); `distribution` (same size, optional) gives each bone's share.
IkResult solveAimIk(const Skeleton& skeleton, LocalPose& local, ModelPose& model, std::span<const cysokl::u32> chain,
                    std::span<const float> distribution, const AimIkSettings& settings);

// --- FABRIK ------------------------------------------------------------------------
struct FabrikSettings {
    cyskalyr::Vec3 target{};
    float weight = 1.0f;
    cysokl::u32 maxIterations = 32;
    float tolerance = 1.0e-2f;  // cm
    /// Optional cone limit per joint (radians between consecutive segments); size = chain.size().
    std::span<const float> coneLimits{};
};

/// `chain` = bones from root to tip (>= 2). The tip bone origin is the effector.
IkResult solveFabrik(const Skeleton& skeleton, LocalPose& local, ModelPose& model, std::span<const cysokl::u32> chain,
                     const FabrikSettings& settings);

// --- Full-Body IK ------------------------------------------------------------------
struct FbikEffector {
    cysokl::u32 rootBone = 0;  // shoulder / thigh
    cysokl::u32 midBone = 0;   // elbow / knee
    cysokl::u32 endBone = 0;   // hand / foot
    cyskalyr::Vec3 target{};
    float weight = 1.0f;
    float pull = 1.0f;      // how strongly this effector drags the body
    bool usePole = false;
    cyskalyr::Vec3 pole{};
};

struct FullBodyIkSettings {
    cysokl::u32 pelvis = 0;
    cysokl::u32 chest = 0;          // rotated toward upper-body effectors (kInvalid = none)
    float bodyStiffness = 0.2f;  // 0 = pelvis follows pulls freely, 1 = pelvis fixed
    float chestWeight = 0.5f;
    cysokl::u32 iterations = 16;
    float tolerance = 0.1f;     // cm
};

IkResult solveFullBodyIk(const Skeleton& skeleton, LocalPose& local, ModelPose& model,
                         std::span<const FbikEffector> effectors, const FullBodyIkSettings& settings);

}  // namespace cykine
