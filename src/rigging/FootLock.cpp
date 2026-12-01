// CyKine — Foot locking and ground adaptation.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/rigging/FootLock.h"

#include <algorithm>
#include <cmath>

#include "cykine/rigging/IkSolvers.h"

namespace cykine {

Status FootLock::create(const Skeleton& skeleton, std::span<const FootDesc> feet, cysokl::u32 pelvis,
                        const FootLockSettings& settings) {
    if (feet.empty() || feet.size() > kMaxFootLockFeet || pelvis >= skeleton.boneCount()) {
        return Status::InvalidArgument;
    }
    for (const FootDesc& f : feet) {
        if (f.hip >= skeleton.boneCount() || f.knee >= skeleton.boneCount() || f.ankle >= skeleton.boneCount()) {
            return Status::InvalidArgument;
        }
    }
    skeleton_ = &skeleton;
    footCount_ = static_cast<cysokl::u32>(feet.size());
    for (cysokl::u32 i = 0; i < footCount_; ++i) {
        feet_[i] = feet[i];
        states_[i] = FootState{};
    }
    pelvis_ = pelvis;
    settings_ = settings;
    pelvisOffset_ = 0.0f;
    initialized_ = false;
    return Status::Ok;
}

void FootLock::update(float dt, const Transform& world, const ITerrainRaycastProvider* terrain, LocalPose& local,
                      ModelPose& model) {
    const Vec3 up = normalize(rotate(world.rotation, Vec3{0, 1, 0}));
    const Transform toModel = inverse(world);
    float minDelta = 0.0f;
    Vec3 animatedWorld[kMaxFootLockFeet];
    for (cysokl::u32 i = 0; i < footCount_; ++i) {
        FootState& st = states_[i];
        const FootDesc& f = feet_[i];
        const Vec3 animated = transformPoint(world, model.position(f.ankle));
        animatedWorld[i] = animated;
        const float speed = (initialized_ && dt > 0.0f) ? distance(animated, st.previousAnimated) / dt : 0.0f;
        st.previousAnimated = animated;
        // Ground projection along -up. A planted foot is snapped onto the surface; a swing foot
        // keeps its animated clearance and only follows the terrain height relative to the
        // ground plane under the character root (the animation assumes flat ground there).
        Vec3 target = animated;
        Vec3 snapped = animated;
        st.grounded = false;
        if (terrain != nullptr) {
            RaycastHit hit;
            const Vec3 origin = animated + up * settings_.raycastHeight;
            if (terrain->raycast(origin, -up, settings_.raycastHeight + settings_.raycastDepth, hit)) {
                st.grounded = true;
                st.surfaceNormal = normalize(hit.normal, up);
                snapped = hit.position + st.surfaceNormal * f.ankleHeight;
                target = animated + up * dot(hit.position - world.translation, up);
            }
        }
        // Lock while planted; release when drifting too far from the animation.
        const bool planted = st.grounded && speed < settings_.lockVelocity;
        if (planted) {
            target = snapped;
        }
        if (planted && !st.locked) {
            st.locked = true;
            st.lockWorld = target;
        } else if (!planted) {
            st.locked = false;
        }
        if (st.locked && distance(st.lockWorld, target) > settings_.unlockDistance) {
            st.lockWorld = target;
        }
        st.targetWorld = st.locked ? st.lockWorld : target;
        minDelta = std::min(minDelta, dot(st.targetWorld - animated, up));
    }
    initialized_ = true;

    // Pelvis: lower by the deepest foot so the lowest target stays reachable.
    const float desiredOffset = std::max(minDelta, -settings_.pelvisMaxDrop);
    pelvisOffset_ += (desiredOffset - pelvisOffset_) * saturate(settings_.pelvisResponse);
    if (std::fabs(pelvisOffset_) > 1.0e-6f) {
        const Vec3 upModel = rotate(toModel.rotation, up);
        setModelPosition(*skeleton_, local, model, pelvis_, model.position(pelvis_) + upModel * pelvisOffset_);
    }

    // Legs.
    for (cysokl::u32 i = 0; i < footCount_; ++i) {
        const FootState& st = states_[i];
        const FootDesc& f = feet_[i];
        const Quat footRotBefore = modelRotation(model, f.ankle);
        TwoBoneIkSettings ik;
        ik.target = transformPoint(toModel, st.targetWorld);
        // Keep the knee in its animated bending plane (pole in front of the knee).
        const Vec3 hip = model.position(f.hip);
        const Vec3 knee = model.position(f.knee);
        const Vec3 ankle = model.position(f.ankle);
        const Vec3 axis = normalize(ankle - hip);
        const Vec3 bend = projectOnPlane(knee - hip, axis);
        if (lengthSq(bend) > 1.0e-8f) {
            ik.usePole = true;
            ik.pole = knee + normalize(bend) * 0.5f;
        }
        (void)solveTwoBoneIk(*skeleton_, local, model, f.hip, f.knee, f.ankle, ik);
        // Foot orientation: keep the animated rotation, tilted onto the surface normal.
        if (st.grounded && settings_.alignToNormal > 0.0f) {
            const Vec3 nModel = rotate(toModel.rotation, st.surfaceNormal);
            const Vec3 upModel = rotate(toModel.rotation, up);
            const Quat tilt = slerp(quatIdentity(), quatFromTo(upModel, nModel), settings_.alignToNormal);
            setModelRotation(*skeleton_, local, model, f.ankle, tilt * footRotBefore);
        } else {
            setModelRotation(*skeleton_, local, model, f.ankle, footRotBefore);
        }
        (void)animatedWorld[i];
    }
}

}  // namespace cykine
