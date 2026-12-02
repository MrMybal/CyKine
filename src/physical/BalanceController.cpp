// CyKine — Balance controller.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/physical/BalanceController.h"
#include "core/Trace.h"

#include <algorithm>
#include <cyskalyr/core/Math.h>

namespace cykine {
namespace {

cyskalyr::Vec2 closestOnSegment(cyskalyr::Vec2 p, cyskalyr::Vec2 a, cyskalyr::Vec2 b) {
    const cyskalyr::Vec2 ab = b - a;
    const float l2 = dot(ab, ab);
    const float t = l2 > 0.0f ? cyskalyr::clamp(dot(p - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
    return a + ab * t;
}

}  // namespace

float SupportPolygon::signedDistance(cyskalyr::Vec2 p) const {
    if (count == 0) {
        return -1.0e9f;
    }
    if (count == 1) {
        return -length(p - points[0]);
    }
    bool inside = count >= 3;
    float best = 1.0e30f;
    for (cysokl::u32 i = 0; i < count; ++i) {
        const cyskalyr::Vec2 a = points[i];
        const cyskalyr::Vec2 b = points[(i + 1) % count];
        if (cross(b - a, p - a) < 0.0f) {
            inside = false;
        }
        best = std::min(best, length(p - closestOnSegment(p, a, b)));
    }
    return inside ? best : -best;
}

cyskalyr::Vec2 SupportPolygon::closestPoint(cyskalyr::Vec2 p) const {
    if (count == 0) {
        return p;
    }
    if (signedDistance(p) >= 0.0f) {
        return p;
    }
    if (count == 1) {
        return points[0];
    }
    float best = 1.0e30f;
    cyskalyr::Vec2 r = points[0];
    for (cysokl::u32 i = 0; i < count; ++i) {
        const cyskalyr::Vec2 q = closestOnSegment(p, points[i], points[(i + 1) % count]);
        const float d = length(p - q);
        if (d < best) {
            best = d;
            r = q;
        }
    }
    return r;
}

void buildSupportPolygon(std::span<const cyskalyr::Vec3> feet, std::span<const cyskalyr::Quat> rotations, std::span<const cysokl::u8> planted,
                         float footLength, float footWidth, float heelOffset, cyskalyr::Vec3 up, SupportPolygon& out) {
    out.count = 0;
    up = cyskalyr::normalizeOr(up, kNormalizeFallback, kUnitEpsilon);
    out.e1 = cyskalyr::normalizeOr(cyskalyr::anyPerpendicular(up), cyskalyr::Vec3{1.0f, 0.0f, 0.0f}, kUnitEpsilon);
    out.e2 = cyskalyr::normalizeOr(cross(up, out.e1), kNormalizeFallback, kUnitEpsilon);
    // Plane origin: lowest planted foot along up.
    bool any = false;
    for (cysokl::usize i = 0; i < feet.size(); ++i) {
        if (planted.empty() || planted[i] != 0) {
            if (!any || dot(feet[i], up) < dot(out.origin, up)) {
                out.origin = feet[i];
            }
            any = true;
        }
    }
    cyskalyr::Vec2 pts[kMaxSupportPoints];
    cysokl::u32 n = 0;
    for (cysokl::usize i = 0; i < feet.size() && n + 4 <= kMaxSupportPoints; ++i) {
        if (!planted.empty() && planted[i] == 0) {
            continue;
        }
        const cyskalyr::Vec3 fwd = cyskalyr::normalizeOr(projectOnPlane(rotate(rotations[i], cyskalyr::Vec3::forward()), up), out.e2, kUnitEpsilon);
        const cyskalyr::Vec3 lat = cyskalyr::normalizeOr(cross(up, fwd), kNormalizeFallback, kUnitEpsilon);
        const cyskalyr::Vec3 c = feet[i] + fwd * heelOffset;
        const float hl = footLength * 0.5f, hw = footWidth * 0.5f;
        const cyskalyr::Vec3 corners[4] = {c + fwd * hl + lat * hw, c + fwd * hl - lat * hw, c - fwd * hl + lat * hw,
                                 c - fwd * hl - lat * hw};
        for (const cyskalyr::Vec3& k : corners) {
            pts[n++] = out.project(k);
        }
    }
    if (n == 0) {
        return;
    }
    // Andrew's monotone chain (CCW).
    std::sort(pts, pts + n, [](cyskalyr::Vec2 a, cyskalyr::Vec2 b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    cyskalyr::Vec2 hull[2 * kMaxSupportPoints];
    cysokl::u32 k = 0;
    for (cysokl::u32 i = 0; i < n; ++i) {
        while (k >= 2 && cross(hull[k - 1] - hull[k - 2], pts[i] - hull[k - 2]) <= 0.0f) {
            --k;
        }
        hull[k++] = pts[i];
    }
    for (cysokl::i32 i = static_cast<cysokl::i32>(n) - 2, t = static_cast<cysokl::i32>(k) + 1; i >= 0; --i) {
        while (static_cast<cysokl::i32>(k) >= t &&
               cross(hull[k - 1] - hull[k - 2], pts[static_cast<cysokl::u32>(i)] - hull[k - 2]) <= 0.0f) {
            --k;
        }
        hull[k++] = pts[static_cast<cysokl::u32>(i)];
    }
    k = k > 1 ? k - 1 : k;
    out.count = std::min(k, kMaxSupportPoints);
    for (cysokl::u32 i = 0; i < out.count; ++i) {
        out.points[i] = hull[i];
    }
}

cyskalyr::Vec3 computeCenterOfMass(std::span<const PhysicsBodyState> bodies, cyskalyr::Vec3* velocity) {
    cyskalyr::Vec3 c{}, v{};
    float m = 0.0f;
    for (const PhysicsBodyState& b : bodies) {
        c += b.pose.translation * b.mass;
        v += b.linearVelocity * b.mass;
        m += b.mass;
    }
    if (m <= 0.0f) {
        return {};
    }
    if (velocity != nullptr) {
        *velocity = v / m;
    }
    return c / m;
}

Status BalanceController::create(const BalanceSettings& settings) {
    settings_ = settings;
    reset();
    return Status::Ok;
}

void BalanceController::reset() {
    status_ = BalanceStatus{};
    initialized_ = false;
}

cyskalyr::Vec3 BalanceController::predictLanding(cyskalyr::Vec3 cp, cyskalyr::Vec2 cop, float omega0, float remaining, cyskalyr::Vec3 up, cyskalyr::Vec3 stanceFoot,
                                       float groundHeight, const ITerrainRaycastProvider* terrain) const {
    const SupportPolygon& poly = status_.polygon;
    const cyskalyr::Vec2 cp2 = poly.project(cp);
    // Capture point divergence while standing on the stance foot: cp(t) = cop + (cp0 - cop) e^{w t}.
    const cyskalyr::Vec2 future = cop + (cp2 - cop) * cyskalyr::exp(omega0 * remaining);
    cyskalyr::Vec2 dir = future - cop;
    const float dl = length(dir);
    dir = dl > 1.0e-3f ? dir * (1.0f / dl) : cyskalyr::Vec2{0, 0};
    cyskalyr::Vec2 landing = future + dir * settings_.stepOvershoot;
    const cyskalyr::Vec2 stance2 = poly.project(stanceFoot);
    const cyskalyr::Vec2 rel = landing - stance2;
    const float rl = length(rel);
    if (rl > settings_.maxStepLength) {
        landing = stance2 + rel * (settings_.maxStepLength / rl);
    }
    cyskalyr::Vec3 p = poly.unproject(landing);
    p = projectOnPlane(p, up) + up * groundHeight;
    if (terrain != nullptr) {
        RaycastHit hit;
        if (terrain->raycast(p + up * 60.0f, -up, 150.0f, hit)) {
            p = hit.position + up * settings_.ankleHeight;
        }
    }
    return p;
}

const BalanceStatus& BalanceController::update(float dt, cyskalyr::Vec3 com, cyskalyr::Vec3 comVelocity, cyskalyr::Vec3 gravity,
                                               std::span<const cyskalyr::Vec3> feet, std::span<const cyskalyr::Quat> footRotations,
                                               const ITerrainRaycastProvider* terrain) {
    CYKINE_TRACE_SCOPE("CyKine.BalanceController::update");
    BalanceStatus& s = status_;
    const float g = length(gravity);
    const cyskalyr::Vec3 up = g > 0.0f ? gravity * (-1.0f / g) : cyskalyr::Vec3::up();
    if (!initialized_) {
        planted_[0] = feet[0];
        planted_[1] = feet.size() > 1 ? feet[1] : feet[0];
        initialized_ = true;
    }
    s.com = com;
    s.comVelocity = comVelocity;
    const cysokl::u8 plantedMask[2] = {static_cast<cysokl::u8>(s.steppingFoot == 0 ? 0 : 1),
                                    static_cast<cysokl::u8>(s.steppingFoot == 1 ? 0 : 1)};
    // Measured feet build the polygon (the physical result, not the plan).
    const cyskalyr::Vec3 support[2] = {feet[0], feet.size() > 1 ? feet[1] : feet[0]};
    for (cysokl::u32 i = 0; i < 2; ++i) {
        if (plantedMask[i] != 0 && i < feet.size()) {
            planted_[i] = feet[i];
        }
    }
    buildSupportPolygon(support, footRotations.first(2), plantedMask, settings_.footLength, settings_.footWidth,
                        settings_.heelOffset, up, s.polygon);
    const float groundHeight = dot(s.polygon.origin, up);
    const float h = std::max(dot(com, up) - groundHeight, 5.0f);
    const float omega0 = cyskalyr::sqrt(std::max(g, 0.1f) / h);  // cm/s^2 over cm
    const cyskalyr::Vec3 comGround = projectOnPlane(com, up) + up * groundHeight;
    const cyskalyr::Vec3 vh = projectOnPlane(comVelocity, up);
    s.capturePoint = comGround + vh * (1.0f / omega0);
    const cyskalyr::Vec2 cp2 = s.polygon.project(s.capturePoint);
    s.margin = s.polygon.signedDistance(cp2);
    const cyskalyr::Vec2 cop2 = s.polygon.closestPoint(cp2);
    const cyskalyr::Vec3 outward = s.polygon.unproject(cp2) - s.polygon.unproject(cop2);
    if (cyskalyr::lengthSquared(outward) > 1.0e-6f) {
        s.fallDirection = cyskalyr::normalizeOr(outward, kNormalizeFallback, kLengthEpsilon);
    } else if (cyskalyr::lengthSquared(vh) > 1.0e-4f) {  // (cm/s)^2
        s.fallDirection = cyskalyr::normalizeOr(vh, kNormalizeFallback, kLengthEpsilon);
    }

    if (s.state == BalanceState::Falling) {
        return s;
    }
    if (s.state == BalanceState::Balanced) {
        if (s.margin < -settings_.fallMargin && s.stepsTaken >= settings_.maxRecoverySteps) {
            s.state = BalanceState::Falling;
            return s;
        }
        if (s.margin < -settings_.stumbleMargin) {
            // Step with the foot closest to the capture point.
            const float d0 = distance(projectOnPlane(planted_[0], up), projectOnPlane(s.capturePoint, up));
            const float d1 = distance(projectOnPlane(planted_[1], up), projectOnPlane(s.capturePoint, up));
            s.steppingFoot = d0 <= d1 ? 0 : 1;
            s.state = BalanceState::Stumbling;
            s.stepProgress = 0.0f;
            stepStart_ = planted_[static_cast<cysokl::u32>(s.steppingFoot)];
            landingWait_ = 0.0f;
        } else {
            return s;
        }
    }
    // Stumbling: advance the swing foot along an arc toward the predicted landing.
    const cysokl::u32 swing = static_cast<cysokl::u32>(s.steppingFoot);
    const cysokl::u32 stance = 1u - swing;
    const float remaining = settings_.stepDuration * (1.0f - s.stepProgress);
    if (s.stepProgress < 0.7f) {
        s.stepLanding = predictLanding(s.capturePoint, cop2, omega0, remaining, up, planted_[stance],
                                       dot(stepStart_, up), terrain);
        // Capturability: will the capture point lie inside stance + landing at touch-down?
        const cyskalyr::Vec2 future = cop2 + (cp2 - cop2) * cyskalyr::exp(omega0 * remaining);
        const cyskalyr::Vec3 both[2] = {swing == 0 ? s.stepLanding : planted_[0], swing == 1 ? s.stepLanding : planted_[1]};
        const cysokl::u8 all[2] = {1, 1};
        SupportPolygon landingPoly;
        buildSupportPolygon(both, footRotations.first(2), all, settings_.footLength, settings_.footWidth,
                            settings_.heelOffset, up, landingPoly);
        const float captureMargin = landingPoly.signedDistance(landingPoly.project(s.polygon.unproject(future)));
        if (captureMargin < -settings_.fallMargin) {
            s.state = BalanceState::Falling;
            s.steppingFoot = -1;
            return s;
        }
    }
    s.stepProgress = std::min(1.0f, s.stepProgress + dt / settings_.stepDuration);
    const float u = s.stepProgress * s.stepProgress * (3.0f - 2.0f * s.stepProgress);
    s.swingTarget = cyskalyr::lerp(stepStart_, s.stepLanding, u) + up * (settings_.stepHeight * cyskalyr::sin(kPi * s.stepProgress));
    if (s.stepProgress >= 1.0f) {
        // Wait for the physical touch-down near the landing (or a short timeout).
        landingWait_ += dt;
        const bool touched = distance(feet[swing], s.stepLanding) < settings_.landingTolerance;
        if (!touched && landingWait_ < settings_.landingTimeout) {
            return s;
        }
        landingWait_ = 0.0f;
        planted_[swing] = feet[swing];
        ++s.stepsTaken;
        s.steppingFoot = -1;
        const cyskalyr::Vec3 both[2] = {feet[0], feet[1]};
        const cysokl::u8 all[2] = {1, 1};
        buildSupportPolygon(both, footRotations.first(2), all, settings_.footLength, settings_.footWidth,
                            settings_.heelOffset, up, s.polygon);
        s.margin = s.polygon.signedDistance(s.polygon.project(s.capturePoint));
        s.state = (s.margin < -settings_.stumbleMargin && s.stepsTaken >= settings_.maxRecoverySteps)
                      ? BalanceState::Falling
                      : BalanceState::Balanced;  // otherwise the next update may start another step
    }
    return s;
}

}  // namespace cykine
