// CyKine — Dynamic balance (Euphoria-like): center of mass, support polygon
// (convex hull of the planted soles, any gravity direction), capture point,
// stumble / recovery steps with predicted landing, fall detection.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/physical/PhysicsRigBridge.h"
#include "cykine/rigging/FootLock.h"

namespace cykine {

inline constexpr cysokl::u32 kMaxSupportPoints = 16;

struct SupportPolygon {
    cyskalyr::Vec2 points[kMaxSupportPoints]{};  // CCW convex hull in the (e1, e2) ground basis
    cysokl::u32 count = 0;
    cyskalyr::Vec3 origin{};  // plane origin (world)
    cyskalyr::Vec3 e1{1, 0, 0};
    cyskalyr::Vec3 e2{0, 0, 1};
    cyskalyr::Vec2 project(cyskalyr::Vec3 p) const { return {dot(p - origin, e1), dot(p - origin, e2)}; }
    cyskalyr::Vec3 unproject(cyskalyr::Vec2 q) const { return origin + e1 * q.x + e2 * q.y; }
    /// Signed distance (> 0 inside) from a 2D point to the polygon.
    float signedDistance(cyskalyr::Vec2 p) const;
    cyskalyr::Vec2 closestPoint(cyskalyr::Vec2 p) const;
};

/// Builds the support polygon from foot soles (rectangles) projected on the plane ⊥ up.
void buildSupportPolygon(std::span<const cyskalyr::Vec3> footPositions, std::span<const cyskalyr::Quat> footRotations,
                         std::span<const cysokl::u8> planted, float footLength, float footWidth, float heelOffset,
                         cyskalyr::Vec3 up, SupportPolygon& out);

/// Mass-weighted center of mass (and velocity) of physics bodies.
cyskalyr::Vec3 computeCenterOfMass(std::span<const PhysicsBodyState> bodies, cyskalyr::Vec3* velocity = nullptr);

enum class BalanceState : cysokl::u8 { Balanced = 0, Stumbling = 1, Falling = 2 };

struct BalanceSettings {
    float footLength = 0.24f;
    float footWidth = 0.10f;
    float heelOffset = 0.06f;       // ankle -> sole center offset (forward)
    float ankleHeight = 0.05f;      // ankle above the ground (terrain-projected landings)
    float stumbleMargin = 0.0f;     // step when the capture point leaves the polygon by more than this
    float fallMargin = 0.45f;       // falling when the capture point is this far outside
    float stepDuration = 0.25f;
    float stepHeight = 0.08f;
    float maxStepLength = 0.75f;
    float stepOvershoot = 0.06f;
    cysokl::u32 maxRecoverySteps = 4;
    float landingTolerance = 0.04f;  // touch-down detection distance to the planned landing
    float landingTimeout = 0.2f;     // max wait after the planned step end
};

struct BalanceStatus {
    BalanceState state = BalanceState::Balanced;
    cyskalyr::Vec3 com{};
    cyskalyr::Vec3 comVelocity{};
    cyskalyr::Vec3 capturePoint{};       // on the support plane (world)
    float margin = 0.0f;       // signed capture point distance to the polygon (> 0 inside)
    cysokl::i32 steppingFoot = -1; // 0 / 1 while stumbling
    cyskalyr::Vec3 swingTarget{};        // current swing foot position (world), arc included
    cyskalyr::Vec3 stepLanding{};        // predicted landing position (world)
    float stepProgress = 0.0f;
    cysokl::u32 stepsTaken = 0;
    cyskalyr::Vec3 fallDirection{};      // unit, on the support plane
    SupportPolygon polygon{};
};

class BalanceController {
public:
    Status create(const BalanceSettings& settings);
    void reset();

    /// feet: world ankle positions / rotations of the 2 feet. `terrain` (optional)
    /// projects landings on the ground. Zero allocation.
    const BalanceStatus& update(float dt, cyskalyr::Vec3 com, cyskalyr::Vec3 comVelocity, cyskalyr::Vec3 gravity, std::span<const cyskalyr::Vec3> feet,
                                std::span<const cyskalyr::Quat> footRotations, const ITerrainRaycastProvider* terrain = nullptr);
    const BalanceStatus& status() const { return status_; }
    /// Planted foot positions (the swing foot reports its landing once done).
    cyskalyr::Vec3 plantedFoot(cysokl::u32 i) const { return planted_[i]; }

private:
    cyskalyr::Vec3 predictLanding(cyskalyr::Vec3 cp, cyskalyr::Vec2 cop, float omega0, float remaining, cyskalyr::Vec3 up, cyskalyr::Vec3 stanceFoot,
                        float groundHeight, const ITerrainRaycastProvider* terrain) const;

    BalanceSettings settings_{};
    BalanceStatus status_{};
    cyskalyr::Vec3 planted_[2]{};
    cyskalyr::Vec3 stepStart_{};
    float landingWait_ = 0.0f;
    bool initialized_ = false;
};

}  // namespace cykine
