// CyKine — Optional bridge to Cyphys::Runtime (target CyKine::CyphysBridge,
// CYKINE_ENABLE_CYPHYS=ON). Implements IPhysicsRigBridge on Cyphys rigid bodies
// + ConeTwist joints, and ITerrainRaycastProvider on Cyphys scene queries.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Joint motors: Cyphys angular drives have creation-time gains, so the bridge
// applies the CyKine PD torques itself (computePdTorque) before each
// PhysicsWorld::step(); stiffness / damping / max torque can change every frame
// (localized hit reactions, limp blends, catch-fall...).
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <vector>

#include <cyphys/collision/SceneQueries.h>
#include <cyphys/constraints/Joints.h>
#include <cyphys/world/PhysicsWorld.h>

#include "cykine/core/Status.h"
#include "cykine/physical/PhysicsRigBridge.h"
#include "cykine/rigging/FootLock.h"
#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine::bridge {

inline cyphys::Vec3 toCyphys(cyskalyr::Vec3 v) { return {v.x, v.y, v.z}; }
inline cyphys::Quat toCyphys(cyskalyr::Quat q) { return {q.x, q.y, q.z, q.w}; }
inline cyphys::WorldPos toCyphysPos(cyskalyr::Vec3 v) {
    return {static_cast<double>(v.x), static_cast<double>(v.y), static_cast<double>(v.z)};
}
inline cyskalyr::Vec3 fromCyphys(const cyphys::Vec3& v) { return {v.x, v.y, v.z}; }
inline cyskalyr::Vec3 fromCyphys(const cyphys::Vec3d& v) {
    return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}
inline cyskalyr::Quat fromCyphys(const cyphys::Quat& q) { return {q.x, q.y, q.z, q.w}; }

struct CyphysRigBone {
    cysokl::u32 bone = 0;     // skeleton bone simulated by this body
    float mass = 2.0f;     // kg
    float radius = 0.06f;  // capsule radius (meters)
};

struct CyphysRigSettings {
    float swingLimit = 1.4f;   // ConeTwist swing limits (radians)
    float twistLimit = 0.8f;   // twist limits (radians)
    float linearDamping = 0.05f;
    float angularDamping = 0.3f;
    float jointStiffnessHertz = 60.0f;
    bool collideConnected = false;
    cyphys::CollisionChannel channel = cyphys::CollisionChannel::Pawn;
};

class CyphysRigBridge final : public IPhysicsRigBridge {
public:
    CyphysRigBridge() = default;
    ~CyphysRigBridge() override;
    CyphysRigBridge(const CyphysRigBridge&) = delete;
    CyphysRigBridge& operator=(const CyphysRigBridge&) = delete;

    /// One capsule body per listed bone (parents before children), ConeTwist joints
    /// at child bone origins. Bodies start at `pose` placed by `characterWorld`.
    Status create(cyphys::PhysicsWorld& world, cyphys::JointManager& joints, const Skeleton& skeleton,
                  std::span<const CyphysRigBone> bones, const cyskalyr::Transform& characterWorld, const LocalPose& pose,
                  const CyphysRigSettings& settings = {});
    void destroy();

    /// Stable PD joint torques from the last drives, held constant during the next
    /// PhysicsWorld::step(dt) (Cyphys integrates the accumulated torque over all its
    /// substeps). The gains are scaled by 1 / (1 + (d*dt + k*dt^2) / I) with I the
    /// subtree inertia of the joint, so stiff motors on light bodies stay stable. Zero allocation.
    void applyDrives(float dt);
    /// Convenience: `subSteps` x { applyDrives(dt / n); world.step(dt / n); } (higher PD rate).
    void step(cyphys::PhysicsWorld& world, float dt, cysokl::u32 subSteps = 4);

    cyphys::BodyId body(cysokl::u32 i) const { return bodies_[i].id; }
    cyphys::ConstraintId joint(cysokl::u32 i) const { return bodies_[i].joint; }

    // IPhysicsRigBridge
    cysokl::u32 bodyCount() const override { return static_cast<cysokl::u32>(bodies_.size()); }
    cysokl::u32 bodyBone(cysokl::u32 body) const override { return bodies_[body].bone; }
    cysokl::i32 bodyParent(cysokl::u32 body) const override { return bodies_[body].parent; }
    void readBodies(std::span<PhysicsBodyState> out) const override;
    void setKinematicTargets(std::span<const cyskalyr::Transform> worldTransforms, float dt) override;
    void writeDrives(std::span<const JointDriveTarget> drives) override;
    void setBodyMode(cysokl::u32 body, PhysicsBodyMode mode) override;
    void setMotorsEnabled(bool enabled) override { motors_ = enabled; }
    void applyImpulse(cysokl::u32 body, cyskalyr::Vec3 impulse, cyskalyr::Vec3 worldPoint) override;
    void teleport(std::span<const PhysicsBodyState> states) override;
    cyskalyr::Vec3 gravity() const override;

private:
    struct Body {
        cysokl::u32 bone = 0;
        cysokl::i32 parent = -1;
        float mass = 1.0f;
        cyskalyr::Transform offset{};  // bone frame -> capsule frame
        cyphys::BodyId id{};
        cyphys::ConstraintId joint{};
        PhysicsBodyMode mode = PhysicsBodyMode::Dynamic;
        float invInertiaAxial = 1.0f;       // capsule inverse inertia about its long axis
        float invInertiaTransverse = 1.0f;  // inverse subtree inertia about the joint (swing)
        JointDriveTarget drive{};
    };

    cyskalyr::Transform boneFrame(const Body& b) const;
    void placeBody(Body& b, const cyskalyr::Transform& boneWorld, cyskalyr::Vec3 linear, cyskalyr::Vec3 angular);

    cyphys::PhysicsWorld* world_ = nullptr;
    cyphys::JointManager* joints_ = nullptr;
    std::vector<Body> bodies_;
    bool motors_ = true;
};

/// Terrain raycasts (foot locking, balance landings) on the Cyphys scene.
class CyphysTerrainRaycaster final : public ITerrainRaycastProvider {
public:
    explicit CyphysTerrainRaycaster(const cyphys::PhysicsWorld& world, cyphys::QueryFilter filter = {})
        : world_(&world), filter_(filter) {}
    void setIgnoredBody(cyphys::BodyId id) { filter_.ignoreBody = id; }
    bool raycast(cyskalyr::Vec3 origin, cyskalyr::Vec3 direction, float maxDistance, RaycastHit& hit) const override;

private:
    const cyphys::PhysicsWorld* world_;
    cyphys::QueryFilter filter_;
};

}  // namespace cykine::bridge
