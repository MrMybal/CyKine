// CyKine — Foot locking + ground adaptation through an injectable terrain
// raycast provider (flat ground, stairs, and walls / ceilings at 90° / 180° for
// CyVekyr surface navigation: the character up axis is arbitrary).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

struct RaycastHit {
    cyskalyr::Vec3 position{};
    cyskalyr::Vec3 normal{0, 1, 0};
    float distance = 0.0f;
};

/// World-space ray queries (implemented by Cyphys, CyVekyr navmeshes, heightfields...).
class ITerrainRaycastProvider {
public:
    virtual ~ITerrainRaycastProvider() = default;
    /// `direction` is unit length. Returns true and fills `hit` on the first hit within maxDistance.
    virtual bool raycast(cyskalyr::Vec3 origin, cyskalyr::Vec3 direction, float maxDistance, RaycastHit& hit) const = 0;
};

inline constexpr cysokl::u32 kMaxFootLockFeet = 4;

struct FootDesc {
    cysokl::u32 hip = 0;     // thigh
    cysokl::u32 knee = 0;    // calf
    cysokl::u32 ankle = 0;   // foot
    float ankleHeight = 0.05f;  // ankle height above the sole (meters)
};

struct FootLockSettings {
    float raycastHeight = 0.5f;          // ray start above the animated ankle (along up)
    float raycastDepth = 0.6f;           // search depth below the animated ankle
    float lockVelocity = 0.25f;          // ankle speed (m/s) under which the foot locks
    float unlockDistance = 0.25f;        // released when the lock drifts farther than this
    float pelvisMaxDrop = 0.45f;         // maximal pelvis lowering (meters)
    float pelvisResponse = 1.0f;         // 1 = immediate, < 1 = exponential smoothing per update
    float alignToNormal = 1.0f;          // foot orientation blend toward the surface normal
};

struct FootState {
    bool grounded = false;   // a surface was found under the foot
    bool locked = false;
    cyskalyr::Vec3 lockWorld{};        // locked ankle position (world)
    cyskalyr::Vec3 targetWorld{};      // final ankle target (world)
    cyskalyr::Vec3 surfaceNormal{0, 1, 0};
    cyskalyr::Vec3 previousAnimated{}; // previous animated ankle position (world)
};

class FootLock {
public:
    Status create(const Skeleton& skeleton, std::span<const FootDesc> feet, cysokl::u32 pelvis,
                  const FootLockSettings& settings);
    void reset() { initialized_ = false; }

    /// Adapts `local`/`model` (model already computed from `local`). The
    /// character's model space maps to world through `characterWorld` (its
    /// rotation defines the up axis: +Y in model space). Zero allocation.
    void update(float dt, const cyskalyr::Transform& characterWorld, const ITerrainRaycastProvider* terrain, LocalPose& local,
                ModelPose& model);

    cysokl::u32 footCount() const { return footCount_; }
    const FootState& foot(cysokl::u32 i) const { return states_[i]; }
    float pelvisOffset() const { return pelvisOffset_; }

private:
    const Skeleton* skeleton_ = nullptr;
    FootDesc feet_[kMaxFootLockFeet];
    FootState states_[kMaxFootLockFeet];
    cysokl::u32 footCount_ = 0;
    cysokl::u32 pelvis_ = 0;
    FootLockSettings settings_{};
    float pelvisOffset_ = 0.0f;
    bool initialized_ = false;
};

}  // namespace cykine
