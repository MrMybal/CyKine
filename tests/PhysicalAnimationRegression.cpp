// CyKine — Jalon 3 regression: physical animation & active ragdoll driven
// through IPhysicsRigBridge on an integrated lightweight articulated rig mock:
//  * PD drive tracking (stable implicit PD per joint, max torque),
//  * localized hit reaction (stiffness drop + recovery),
//  * lateral push -> recovery step (stumble) -> balanced again,
//  * strong push -> fall -> catch-fall + head protect -> full ragdoll -> rest ->
//    FaceDown / FaceUp detection -> seamless get-up by inertialization (no pop),
//  * zero allocation in the controller update.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include <algorithm>
#include <cyskalyr/core/Math.h>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "TestCommon.h"
#include "TestRig.h"
#include "cykine/CyKine.h"
#include "cykine/cook/ClipCompressor.h"
#include "cykine/physical/BalanceController.h"
#include "cykine/physical/PhysicalProfile.h"
#include "cykine/physical/PhysicsRigBridge.h"
#include "cykine/physical/RagdollTransition.h"
#include "cykine/physical/ReflexBehaviors.h"
#include "cykine/rigging/IkSolvers.h"

using namespace cykine;
using namespace cyktest;

namespace {

constexpr float kDt = 1.0f / 60.0f;
constexpr float kGravity = 981.0f;  // cm/s^2

void stancePose(const Skeleton& skel, LocalPose& pose) {
    pose.setBind(skel);
    for (cysokl::u32 side = 0; side < 2; ++side) {
        pose.setRotation(side == 0 ? kLThigh : kRThigh, cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, -0.15f));
        pose.setRotation(side == 0 ? kLCalf : kRCalf, cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, 0.30f));
        pose.setRotation(side == 0 ? kLFoot : kRFoot, cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, -0.15f));
    }
    pose.setRotation(kLUpperArm, cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, -1.1f));
    pose.setRotation(kRUpperArm, cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, 1.1f));
}

float boneMass(cysokl::u32 bone) {
    switch (bone) {
        case kPelvis: return 11.0f;
        case kSpine:
        case kSpine1: return 6.0f;
        case kChest: return 11.0f;
        case kNeck: return 1.5f;
        case kHead: return 5.0f;
        case kLThigh:
        case kRThigh: return 8.5f;
        case kLCalf:
        case kRCalf: return 4.0f;
        case kLFoot:
        case kRFoot: return 1.2f;
        case kLUpperArm:
        case kRUpperArm: return 2.2f;
        case kLForeArm:
        case kRForeArm: return 1.4f;
        case kLHand:
        case kRHand: return 0.5f;
        case kLClavicle:
        case kRClavicle: return 1.5f;
        default: return 0.15f;
    }
}

/// Lightweight articulated rig mock (reduced coordinates).
class MockRig final : public IPhysicsRigBridge {
public:
    enum class Regime { Standing, Toppling, Lying };

    void create(const Skeleton& skel, const LocalPose& pose) {
        skel_ = &skel;
        (void)pose_.create(skel);
        (void)model_.create(skel);
        (void)scratchPose_.create(skel);
        (void)scratchModel_.create(skel);
        pose_.copyFrom(pose);
        const cysokl::u32 n = skel.boneCount() - 1;
        drives_.assign(n, JointDriveTarget{});
        omega_.assign(n, cyskalyr::Vec3{});
        prevPos_.assign(n, cyskalyr::Vec3{});
        vel_.assign(n, cyskalyr::Vec3{});
        dynamic_.assign(n, 0);
        kinematic_.assign(n, cyskalyr::Transform{});
        inertia_.assign(n, 0.0f);
        localToModel(skel, pose_, model_);
        for (cysokl::u32 b = 0; b < n; ++b) {
            const cysokl::u32 bone = b + 1;
            const cyskalyr::Vec3 p = model_.position(bone);
            float I = 0.0f;
            for (cysokl::u32 k = bone; k < skel.boneCount(); ++k) {
                if (skel.isAncestorOrSelf(bone, k)) {
                    I += boneMass(k) * (cyskalyr::lengthSquared(model_.position(k) - p) + 100.0f);  // kg.cm^2
                }
            }
            inertia_[b] = I;
            prevPos_[b] = p;
            totalMass_ += boneMass(bone);
        }
        regime_ = Regime::Standing;
    }

    // --- IPhysicsRigBridge --------------------------------------------------
    cysokl::u32 bodyCount() const override { return skel_->boneCount() - 1; }
    cysokl::u32 bodyBone(cysokl::u32 body) const override { return body + 1; }
    cysokl::i32 bodyParent(cysokl::u32 body) const override {
        const cysokl::i16 p = skel_->parent(body + 1);
        return p <= 0 ? -1 : p - 1;
    }
    void readBodies(std::span<PhysicsBodyState> out) const override {
        for (cysokl::u32 b = 0; b < bodyCount() && b < out.size(); ++b) {
            out[b].position = model_.position(b + 1);
            out[b].rotation = cyskalyr::decompose(model_[b + 1]).transform.rotation;
            out[b].linearVelocity = vel_[b];
            out[b].angularVelocity = {};
            out[b].mass = boneMass(b + 1);
        }
    }
    void setKinematicTargets(std::span<const cyskalyr::Transform> world, float) override {
        for (cysokl::u32 b = 0; b < bodyCount() && b < world.size(); ++b) {
            kinematic_[b] = world[b];
        }
        hasKinematic_ = true;
    }
    void writeDrives(std::span<const JointDriveTarget> d) override {
        for (cysokl::u32 b = 0; b < bodyCount() && b < d.size(); ++b) {
            drives_[b] = d[b];
        }
    }
    void setBodyMode(cysokl::u32 body, PhysicsBodyMode mode) override {
        const cysokl::u8 dyn = mode == PhysicsBodyMode::Dynamic ? 1 : 0;
        if (dyn != 0 && dynamic_[body] == 0 && body == 0) {
            regime_ = Regime::Standing;
            comVel_ = {};
        }
        dynamic_[body] = dyn;
    }
    void setMotorsEnabled(bool enabled) override { motors_ = enabled; }
    void applyImpulse(cysokl::u32 body, cyskalyr::Vec3 impulse, cyskalyr::Vec3 point) override {
        const cysokl::u32 bone = body + 1;
        comVel_ += impulse / totalMass_;
        const cysokl::i16 p = skel_->parent(bone);
        if (p > 0) {
            const cyskalyr::Vec3 jointPos = model_.position(bone);
            const cyskalyr::Vec3 L = cross(point - jointPos, impulse);
            const cyskalyr::Quat parentRot = cyskalyr::decompose(model_[static_cast<cysokl::u32>(p)]).transform.rotation;
            omega_[body] += rotate(conjugate(parentRot), L) / inertia_[body];
        }
    }
    void teleport(std::span<const PhysicsBodyState> states) override {
        std::vector<cyskalyr::Transform> t(states.size());
        for (cysokl::usize i = 0; i < states.size(); ++i) {
            t[i] = cyskalyr::Transform{states[i].position, states[i].rotation, {1, 1, 1}};
        }
        setKinematicTargets(t, 0.0f);
        applyKinematic();
    }
    cyskalyr::Vec3 gravity() const override { return {0, 0, -kGravity}; }

    // --- Simulation ---------------------------------------------------------
    void step(float dt) {
        const int sub = 4;
        const float h = dt / static_cast<float>(sub);
        for (int s = 0; s < sub; ++s) {
            substep(h);
        }
    }

    Regime regime() const { return regime_; }
    const ModelPose& world() const { return model_; }
    float jointError(cysokl::u32 body) const {
        return cyskalyr::rotationAngle((pose_.rotation(body + 1)) * cyskalyr::conjugate(drives_[body].targetLocalRotation));
    }
    cyskalyr::Vec3 com() const {
        cyskalyr::Vec3 c{};
        for (cysokl::u32 b = 0; b < bodyCount(); ++b) {
            c += model_.position(b + 1) * boneMass(b + 1);
        }
        return c / totalMass_;
    }

private:
    void applyKinematic() {
        for (cysokl::u32 b = 0; b < bodyCount(); ++b) {
            const cysokl::u32 bone = b + 1;
            const cysokl::i16 p = skel_->parent(bone);
            const cyskalyr::Transform parentWorld = p <= 0 ? cyskalyr::Transform{} : cyskalyr::decompose(model_[static_cast<cysokl::u32>(p)]).transform;
            cyskalyr::Transform local = (cyskalyr::inverse(parentWorld) * kinematic_[b]);
            if (bone != kPelvis) {
                local.translation = skel_->bindLocal(bone).translation;
            }
            local.scale = {1, 1, 1};
            pose_.set(bone, local);
            omega_[b] = {};
            localToModel(*skel_, pose_, model_);
        }
        comVel_ = {};
        regime_ = Regime::Standing;
    }

    void integrateJoints(float h) {
        for (cysokl::u32 b = 0; b < bodyCount(); ++b) {
            const cysokl::u32 bone = b + 1;
            if (bone == kPelvis || dynamic_[b] == 0) {
                continue;
            }
            const JointDriveTarget& d = drives_[b];
            const cyskalyr::Quat q = pose_.rotation(bone);
            const float I = inertia_[b];
            const float k = motors_ ? d.stiffness : 0.0f;
            const float c = motors_ ? d.damping : 2.0e4f;  // passive damping, kg.cm^2/s
            const cyskalyr::Quat target = alignHemisphere(d.targetLocalRotation, q);
            const cyskalyr::Vec3 e = cyskalyr::rotationVector(cyskalyr::normalizeOr(target * conjugate(q), cyskalyr::Quat::identity(), kUnitEpsilon));
            // Stable (implicit) PD: w' = (w + h/I (k e)) / (1 + h c / I + h^2 k / I).
            cyskalyr::Vec3 w = (omega_[b] + (e * k + d.targetAngularVelocity * c) * (h / I)) / (1.0f + h * c / I + h * h * k / I);
            const cyskalyr::Vec3 tau = (w - omega_[b]) * (I / h);
            if (d.maxTorque > 0.0f && length(tau) > d.maxTorque && motors_) {
                w = omega_[b] + tau * (d.maxTorque / length(tau)) * (h / I);
            }
            omega_[b] = w;
            cyskalyr::Quat nq = cyskalyr::normalizeOr(cyskalyr::fromRotationVector(w * h) * q, cyskalyr::Quat::identity(), kUnitEpsilon);
            if (d.physicsWeight < 1.0f) {
                nq = nlerp(nq, target, 1.0f - d.physicsWeight);
            }
            pose_.setRotation(bone, nq);
        }
    }

    void pinFeet() {
        const cysokl::u32 legs[2][3] = {{kLThigh, kLCalf, kLFoot}, {kRThigh, kRCalf, kRFoot}};
        // Contacts release when the motors drive the foot up (lift-off).
        scratchPose_.copyFrom(pose_);
        for (int f = 0; f < 2; ++f) {
            for (const cysokl::u32 bone : legs[f]) {
                scratchPose_.setRotation(bone, drives_[bone - 1].targetLocalRotation);
            }
        }
        localToModel(*skel_, scratchPose_, scratchModel_);
        for (int f = 0; f < 2; ++f) {
            if (pinned_[f] && motors_ && dynamic_[legs[f][2] - 1] != 0 && scratchModel_.position(legs[f][2]).z > 7.5f) {
                pinned_[f] = false;
            }
        }
        for (int f = 0; f < 2; ++f) {
            if (!pinned_[f]) {
                continue;
            }
            TwoBoneIkSettings ik;
            ik.target = pin_[f];
            ik.usePole = true;
            ik.pole = model_.position(legs[f][1]) + cyskalyr::Vec3{50.0f, 0, 0};  // 50 cm forward
            const IkResult r = solveTwoBoneIk(*skel_, pose_, model_, legs[f][0], legs[f][1], legs[f][2], ik);
            for (const cysokl::u32 bone : legs[f]) {
                omega_[bone - 1] = {};  // the contact constraint absorbs the leg joint velocities
            }
            if (r.error > 3.0f) {
                pinned_[f] = false;  // cannot hold the contact: let the foot go
            }
        }
    }

    void substep(float h) {
        if (hasKinematic_ && dynamic_[0] == 0) {
            applyKinematic();
            for (cysokl::u32 b = 0; b < bodyCount(); ++b) {
                vel_[b] = {};
                prevPos_[b] = model_.position(b + 1);
            }
            return;
        }
        integrateJoints(h);
        localToModel(*skel_, pose_, model_);
        cyskalyr::Transform pelvis = pose_.get(kPelvis);
        if (regime_ == Regime::Standing) {
            // Feet contacts.
            const cysokl::u32 feet[2] = {kLFoot, kRFoot};
            cyskalyr::Vec3 fp[2];
            cyskalyr::Quat fr[2];
            cysokl::u8 planted[2];
            for (int f = 0; f < 2; ++f) {
                fp[f] = model_.position(feet[f]);
                fr[f] = cyskalyr::decompose(model_[feet[f]]).transform.rotation;
                const bool contact = fp[f].z < 7.0f;
                if (contact && !pinned_[f]) {
                    pinned_[f] = true;
                    pin_[f] = fp[f];
                } else if (!contact && fp[f].z > 9.0f) {
                    pinned_[f] = false;
                }
                planted[f] = pinned_[f] ? 1 : 0;
                if (pinned_[f]) {
                    fp[f] = pin_[f];
                }
            }
            SupportPolygon poly;
            buildSupportPolygon(fp, fr, planted, 24.0f, 10.0f, 6.0f, cyskalyr::Vec3::up(), poly);
            const cyskalyr::Vec3 c = com();
            const float hgt = std::max(c.z, 20.0f);
            const float w0 = cyskalyr::sqrt(kGravity / hgt);
            const cyskalyr::Vec3 ch{c.x, c.y, 5.0f};
            const cyskalyr::Vec3 cp = ch + cyskalyr::Vec3{comVel_.x, comVel_.y, 0} / w0;
            const cyskalyr::Vec2 cop2 = poly.closestPoint(poly.project(cp));
            const cyskalyr::Vec3 cop = poly.count > 0 ? poly.unproject(cop2) : ch;
            const cyskalyr::Vec3 acc = (ch - cyskalyr::Vec3{cop.x, cop.y, 5.0f}) * (w0 * w0);
            comVel_ += cyskalyr::Vec3{acc.x, acc.y, 0} * h;
            pelvis.translation += cyskalyr::Vec3{comVel_.x, comVel_.y, 0} * h;
            pose_.set(kPelvis, pelvis);
            localToModel(*skel_, pose_, model_);
            // The pelvis height is carried by the planted legs in their commanded configuration.
            scratchPose_.copyFrom(pose_);
            for (const cysokl::u32 bone : {kLThigh, kLCalf, kLFoot, kRThigh, kRCalf, kRFoot}) {
                scratchPose_.setRotation(bone, drives_[bone - 1].targetLocalRotation);
            }
            localToModel(*skel_, scratchPose_, scratchModel_);
            float desiredY = 0.0f;
            int count = 0;
            for (int f = 0; f < 2; ++f) {
                if (pinned_[f]) {
                    desiredY += pin_[f].z + (pelvis.translation.z - scratchModel_.position(feet[f]).z);
                    ++count;
                }
            }
            if (count > 0 && motors_) {
                const float dy = cyskalyr::clamp(desiredY / static_cast<float>(count) - pelvis.translation.z, -200.0f * h, 200.0f * h);
                pelvis.translation.z += dy;
                pose_.set(kPelvis, pelvis);
                localToModel(*skel_, pose_, model_);
            }
            pinFeet();
            const float outside = length(ch - cyskalyr::Vec3{cop.x, cop.y, 5.0f});
            if (outside > 30.0f || poly.count == 0) {
                regime_ = Regime::Toppling;
                pivot_ = {cop.x, cop.y, 0.0f};
                cyskalyr::Vec3 dir = cyskalyr::normalizeOr(cyskalyr::Vec3{c.x - pivot_.x, c.y - pivot_.y, 0}, cyskalyr::normalizeOr(cyskalyr::Vec3{comVel_.x, comVel_.y, 0}, kNormalizeFallback, kLengthEpsilon), kLengthEpsilon);
                axis_ = cyskalyr::normalizeOr(cross(cyskalyr::Vec3::up(), dir), kNormalizeFallback, kUnitEpsilon);
                const cyskalyr::Vec3 r = c - pivot_;
                lever_ = length(r);
                theta_ = cyskalyr::asin(cyskalyr::clamp(length(cyskalyr::Vec3{r.x, r.y, 0}) / lever_, 0.0f, 1.0f));
                thetaDot_ = length(cyskalyr::Vec3{comVel_.x, comVel_.y, 0}) / lever_;
                pinned_[0] = pinned_[1] = false;
            }
        } else if (regime_ == Regime::Toppling) {
            thetaDot_ += (kGravity / lever_) * cyskalyr::sin(theta_) * h;
            float dTheta = thetaDot_ * h;
            if (theta_ + dTheta >= 1.50f) {
                dTheta = 1.50f - theta_;
                regime_ = Regime::Lying;
                restTimer_ = 0.0f;
            }
            theta_ += dTheta;
            const cyskalyr::Quat r = cyskalyr::Quat::fromAxisAngle(cyskalyr::normalizeOr(axis_, kNormalizeFallback, kUnitEpsilon), dTheta);
            pelvis.rotation = cyskalyr::normalizeOr(r * pelvis.rotation, cyskalyr::Quat::identity(), kUnitEpsilon);
            pelvis.translation = pivot_ + rotate(r, pelvis.translation - pivot_);
            pose_.set(kPelvis, pelvis);
            localToModel(*skel_, pose_, model_);
        } else {
            restTimer_ += h;
        }
        for (cysokl::u32 b = 0; b < bodyCount(); ++b) {
            const cyskalyr::Vec3 p = model_.position(b + 1);
            vel_[b] = (p - prevPos_[b]) / h;
            prevPos_[b] = p;
        }
    }

    const Skeleton* skel_ = nullptr;
    LocalPose pose_;
    ModelPose model_;
    LocalPose scratchPose_;
    ModelPose scratchModel_;
    std::vector<JointDriveTarget> drives_;
    std::vector<cyskalyr::Vec3> omega_;
    std::vector<cyskalyr::Vec3> prevPos_;
    std::vector<cyskalyr::Vec3> vel_;
    std::vector<cysokl::u8> dynamic_;
    std::vector<cyskalyr::Transform> kinematic_;
    std::vector<float> inertia_;
    float totalMass_ = 0.0f;
    bool motors_ = true;
    bool hasKinematic_ = false;
    Regime regime_ = Regime::Standing;
    cyskalyr::Vec3 comVel_{};
    bool pinned_[2] = {false, false};
    cyskalyr::Vec3 pin_[2]{};
    cyskalyr::Vec3 pivot_{};
    cyskalyr::Vec3 axis_{1, 0, 0};
    float lever_ = 1.0f;
    float theta_ = 0.0f;
    float thetaDot_ = 0.0f;
    float restTimer_ = 0.0f;
};

RawAnimClip makeGetUpClip(const Skeleton& skel, bool faceDown) {
    RawAnimClip c;
    c.name = faceDown ? "getup_facedown" : "getup_faceup";
    c.sampleRate = 30.0f;
    c.frameCount = 37;
    c.loop = false;
    c.tracks.resize(skel.boneCount());
    const cyskalyr::Quat lying = cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, faceDown ? kHalfPi : -kHalfPi);
    for (cysokl::u32 f = 0; f < c.frameCount; ++f) {
        const float t = static_cast<float>(f) / static_cast<float>(c.frameCount - 1);
        const float u = t * t * (3.0f - 2.0f * t);
        c.tracks[kPelvis].rotations.push_back(slerp(lying, cyskalyr::Quat::identity(), u));
        c.tracks[kPelvis].translations.push_back(cyktest::authoredPoint(0.0f, cyskalyr::lerp(0.12f, 1.0f, u), 0.0f));
        const float bend = 0.6f * cyskalyr::sin(kPi * t);
        c.tracks[kLCalf].rotations.push_back(cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, 0.30f + bend));
        c.tracks[kRCalf].rotations.push_back(cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, 0.30f + bend));
        c.tracks[kLThigh].rotations.push_back(cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, -0.15f - 0.5f * bend));
        c.tracks[kRThigh].rotations.push_back(cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, -0.15f - 0.5f * bend));
        c.tracks[kLUpperArm].rotations.push_back(cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, -1.1f));
        c.tracks[kRUpperArm].rotations.push_back(cyktest::authoredRotation(cyskalyr::Vec3{0, 0, 1}, 1.1f));
        c.tracks[kLFoot].rotations.push_back(cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, -0.15f));
        c.tracks[kRFoot].rotations.push_back(cyktest::authoredRotation(cyskalyr::Vec3{1, 0, 0}, -0.15f));
    }
    return c;
}

PhysicalCharacterDesc characterDesc() {
    PhysicalCharacterDesc d;
    d.pelvis = kPelvis;
    d.chest = kChest;
    d.neck = kNeck;
    d.head = kHead;
    d.legs[0] = {kLThigh, kLCalf, kLFoot, 5.0f};
    d.legs[1] = {kRThigh, kRCalf, kRFoot, 5.0f};
    d.leftArm[0] = kLUpperArm;
    d.leftArm[1] = kLForeArm;
    d.leftArm[2] = kLHand;
    d.rightArm[0] = kRUpperArm;
    d.rightArm[1] = kRForeArm;
    d.rightArm[2] = kRHand;
    return d;
}

struct Scene {
    Skeleton skel = makeHumanoid();
    AnimClip faceUp, faceDown;
    LocalPose animated, displayed;
    MockRig rig;
    PhysicalAnimationController ctl;
    cyskalyr::Transform world{};
    void init(const PhysicalControllerSettings& settings) {
        CYK_CHECK(compressClip(skel, makeGetUpClip(skel, false), CompressionSettings{}, faceUp) == Status::Ok);
        CYK_CHECK(compressClip(skel, makeGetUpClip(skel, true), CompressionSettings{}, faceDown) == Status::Ok);
        CYK_CHECK(animated.create(skel) == Status::Ok && displayed.create(skel) == Status::Ok);
        stancePose(skel, animated);
        rig.create(skel, animated);
        CYK_CHECK(ctl.create(skel, rig, characterDesc(), settings, &faceUp, &faceDown) == Status::Ok);
        frame();  // kinematic sync
    }
    void frame() {
        ctl.update(kDt, animated, world, displayed);
        rig.step(kDt);
    }
    /// World positions of the displayed pose.
    std::vector<cyskalyr::Vec3> displayedWorld() {
        ModelPose m;
        (void)m.create(skel);
        localToModel(skel, displayed, m);
        std::vector<cyskalyr::Vec3> r(skel.boneCount());
        for (cysokl::u32 i = 0; i < skel.boneCount(); ++i) {
            r[i] = transformPoint(world, m.position(i));
        }
        return r;
    }
};

void testPdTracking() {
    CYK_SECTION("active ragdoll: PD drive tracking, balanced stance");
    Scene s;
    s.init(PhysicalControllerSettings{});
    s.ctl.transition().requestActiveRagdoll();
    for (int i = 0; i < 60; ++i) {
        s.frame();
    }
    CYK_CHECK(s.ctl.transition().state() == RagdollState::ActiveRagdoll);
    CYK_CHECK_NEAR(s.ctl.transition().physicsWeight(), 1.0f, 1e-6f);
    float worst = 0.0f;
    for (cysokl::u32 b = 0; b < s.rig.bodyCount(); ++b) {
        if (b + 1 != kPelvis) {
            worst = std::max(worst, s.rig.jointError(b));
        }
    }
    std::printf("  max joint tracking error after 1 s: %.4f rad, balance=%u margin=%.1f cm\n", worst,
                static_cast<unsigned>(s.ctl.balance().status().state), s.ctl.balance().status().margin);
    CYK_CHECK(worst < 0.05f);
    CYK_CHECK(s.ctl.balance().status().state == BalanceState::Balanced);
    // PD helper: clamped torque.
    JointDriveTarget d;
    d.targetLocalRotation = cyskalyr::Quat::fromAxisAngle(cyskalyr::Vec3::up(), 1.0f);
    d.stiffness = 1000.0f;
    d.damping = 10.0f;
    d.maxTorque = 50.0f;
    const cyskalyr::Vec3 tau = computePdTorque(cyskalyr::Quat::identity(), cyskalyr::Vec3{}, d);
    CYK_CHECK_NEAR(length(tau), 50.0f, 1e-3f);
    CYK_CHECK(tau.z > 49.0f);
}

float hitPeak(bool reflexEnabled, float* scaleChest, float* scaleNeck, float* scaleFoot, float* recovered) {
    PhysicalControllerSettings settings;
    if (!reflexEnabled) {
        settings.reflex.hitStiffnessDrop = 0.0f;
    }
    Scene s;
    s.init(settings);
    s.ctl.transition().requestActiveRagdoll();
    for (int i = 0; i < 30; ++i) {
        s.frame();
    }
    const cyskalyr::Vec3 chest = s.rig.world().position(kChest);
    s.ctl.onHit(kChest, cyktest::authoredPoint(15.0f, 0.0f, 0.0f), chest + cyktest::authoredPoint(0, 0.3f, 0));
    float peak = 0.0f;
    for (int i = 0; i < 150; ++i) {
        s.frame();
        if (i == 0 && scaleChest != nullptr) {
            *scaleChest = s.ctl.reflexes().stiffnessScale(kChest);
            *scaleNeck = s.ctl.reflexes().stiffnessScale(kNeck);
            *scaleFoot = s.ctl.reflexes().stiffnessScale(kLFoot);
        }
        peak = std::max(peak, s.rig.jointError(kChest - 1));
    }
    if (recovered != nullptr) {
        *recovered = s.ctl.reflexes().stiffnessScale(kChest);
    }
    return peak;
}

void testHitReaction() {
    CYK_SECTION("localized hit reaction: stiffness drop around the chest, recovery");
    float sc = 0, sn = 0, sf = 0, rec = 0;
    const float withReflex = hitPeak(true, &sc, &sn, &sf, &rec);
    const float without = hitPeak(false, nullptr, nullptr, nullptr, nullptr);
    std::printf("  stiffness scale chest=%.2f neck=%.2f foot=%.2f; chest deviation peak %.3f rad (reflex) vs %.3f "
                "(rigid); recovered scale %.2f\n",
                sc, sn, sf, withReflex, without, rec);
    CYK_CHECK(sc < 0.4f);
    CYK_CHECK(sn > sc && sn < 1.0f);
    CYK_CHECK(sf == 1.0f);
    CYK_CHECK(withReflex > without * 1.3f);
    CYK_CHECK_NEAR(rec, 1.0f, 1e-6f);
}

void testStumble() {
    CYK_SECTION("lateral push -> recovery step -> balanced");
    Scene s;
    PhysicalControllerSettings settings;
    settings.balance.stepDuration = 0.2f;
    s.init(settings);
    s.ctl.transition().requestActiveRagdoll();
    for (int i = 0; i < 30; ++i) {
        s.frame();
    }
    const cyskalyr::Vec3 lBefore = s.rig.world().position(kLFoot);
    const cyskalyr::Vec3 rBefore = s.rig.world().position(kRFoot);
    s.ctl.onHit(kPelvis, cyktest::authoredPoint(40.0f, 0.0f, 0.0f), s.rig.world().position(kPelvis));  // toward the left (-Y)
    bool stumbled = false;
    bool fell = false;
    for (int i = 0; i < 180; ++i) {
        s.frame();
        stumbled |= s.ctl.balance().status().state == BalanceState::Stumbling;
        if (i < 45 && std::getenv("CYK_DEBUG_STUMBLE") != nullptr) {
            const BalanceStatus& b = s.ctl.balance().status();
            const cyskalyr::Vec3 lf = s.rig.world().position(kLFoot);
            std::printf("  [dbg] i=%d st=%d sw=%d prog=%.2f land=%.3f lfoot=(%.3f %.3f) cp=%.3f margin=%.3f com=%.3f v=%.3f pelvisY=%.3f\n", i,
                        static_cast<int>(b.state), b.steppingFoot, b.stepProgress, b.stepLanding.x, lf.x, lf.y,
                        b.capturePoint.x, b.margin, b.com.x, b.comVelocity.x, s.rig.world().position(kPelvis).y);
        }
        fell |= s.ctl.balance().status().state == BalanceState::Falling;
    }
    const BalanceStatus& st = s.ctl.balance().status();
    const float spreadBefore = distance(lBefore, rBefore);
    const float spreadAfter = distance(s.rig.world().position(kLFoot), s.rig.world().position(kRFoot));
    std::printf("  steps=%u final margin=%.1f cm com speed=%.2f cm/s, feet spread %.1f -> %.1f cm, regime=%d\n",
                st.stepsTaken, st.margin, length(st.comVelocity), spreadBefore, spreadAfter,
                static_cast<int>(s.rig.regime()));
    CYK_CHECK(stumbled);
    CYK_CHECK(!fell);
    CYK_CHECK(st.stepsTaken >= 1);
    CYK_CHECK(st.state == BalanceState::Balanced);
    CYK_CHECK(st.margin >= 0.0f);
    CYK_CHECK(length(st.comVelocity) < 10.0f);  // cm/s
    CYK_CHECK(s.rig.regime() == MockRig::Regime::Standing);
    CYK_CHECK(s.rig.world().position(kLFoot).y < lBefore.y - 5.0f);  // stepped toward the push (-Y)
}

void testFallAndGetUp(bool forward) {
    CYK_SECTION(forward ? "strong forward push -> catch-fall -> ragdoll -> FaceDown get-up (no pop)"
                        : "strong backward push -> ragdoll -> FaceUp get-up (no pop)");
    Scene s;
    s.init(PhysicalControllerSettings{});
    for (int i = 0; i < 10; ++i) {
        s.frame();
    }
    const cyskalyr::Vec3 dir = cyskalyr::Vec3::forward() * (forward ? 1.0f : -1.0f);
    s.ctl.onHit(kChest, dir * 26000.0f, s.rig.world().position(kChest));  // 260 kg.m/s
    bool catchFall = false, headProtect = false, handsAhead = false, wentLimp = false, started = false;
    float popMax = 0.0f, stepMax = 0.0f;
    std::vector<cyskalyr::Vec3> prev = s.displayedWorld();
    std::vector<cyskalyr::Vec3> prev2 = prev;
    GetUpSide side = GetUpSide::FaceUp;
    int framesAfterGetUp = -1;
    cyktest::AllocationProbe probe;
    cysokl::u64 allocsInUpdate = 0;
    for (int i = 0; i < 600; ++i) {
        const cysokl::u64 before = cyktest::allocationCount();
        s.ctl.update(kDt, s.animated, s.world, s.displayed);
        allocsInUpdate += cyktest::allocationCount() - before;
        s.rig.step(kDt);
        const ReflexOutput& r = s.ctl.reflexes().output();
        if (r.catchFall) {
            catchFall = true;
            headProtect |= r.headProtect && s.ctl.reflexes().stiffnessScale(kHead) > 1.5f;
            const cyskalyr::Vec3 sh = s.rig.world().position(kLUpperArm);
            handsAhead |= dot(r.leftHandTarget - sh, dir) > 30.0f;
        }
        wentLimp |= s.ctl.transition().state() == RagdollState::FullRagdoll;
        const std::vector<cyskalyr::Vec3> cur = s.displayedWorld();
        if (s.ctl.transition().getUpStartedThisFrame()) {
            started = true;
            side = s.ctl.transition().getUpSide();
            for (cysokl::usize b = 1; b < cur.size(); ++b) {  // simulated bones (root = character reference)
                popMax = std::max(popMax, distance(cur[b], prev[b]));
            }
            framesAfterGetUp = 0;
        } else if (framesAfterGetUp >= 0) {
            ++framesAfterGetUp;
            for (cysokl::usize b = 1; b < cur.size(); ++b) {
                // Second difference: a pop shows up as an acceleration spike.
                if (framesAfterGetUp >= 1) {
                    stepMax = std::max(stepMax, length(cur[b] - prev[b] * 2.0f + prev2[b]));
                }
            }
        }
        prev2 = prev;
        prev = cur;
        if (framesAfterGetUp > 120) {
            break;
        }
    }
    (void)probe;
    std::printf("  catchFall=%d headProtect=%d handsAhead=%d limp=%d getUp=%d side=%s pop=%.4f mm max 2nd difference "
                "during get-up=%.4f cm state=%s allocs(update)=%llu\n",
                catchFall, headProtect, handsAhead, wentLimp, started,
                side == GetUpSide::FaceDown ? "FaceDown" : "FaceUp", popMax * 10.0f, stepMax,
                toString(s.ctl.transition().state()), static_cast<unsigned long long>(allocsInUpdate));
    if (forward) {
        CYK_CHECK(catchFall);
        CYK_CHECK(headProtect);
        CYK_CHECK(handsAhead);
    }
    CYK_CHECK(wentLimp);
    CYK_CHECK(started);
    CYK_CHECK(side == (forward ? GetUpSide::FaceDown : GetUpSide::FaceUp));
    CYK_CHECK(popMax < 0.1f);  // cm
    CYK_CHECK(stepMax < 4.0f);
    CYK_CHECK(s.ctl.transition().state() == RagdollState::Animated);
    CYK_CHECK(allocsInUpdate == 0);
}

void testSupportPolygon() {
    CYK_SECTION("support polygon / capture point primitives");
    const cyskalyr::Vec3 feet[2] = {cyktest::authoredPoint(0.1f, 0.05f, 0.0f), cyktest::authoredPoint(-0.1f, 0.05f, 0.0f)};
    const cyskalyr::Quat rots[2] = {cyskalyr::Quat::identity(), cyskalyr::Quat::identity()};
    const cysokl::u8 planted[2] = {1, 1};
    SupportPolygon poly;
    buildSupportPolygon(feet, rots, planted, 24.0f, 10.0f, 6.0f, cyskalyr::Vec3::up(), poly);
    CYK_CHECK(poly.count == 4);
    CYK_CHECK(poly.signedDistance(poly.project(cyktest::authoredPoint(0, 0.05f, 0.06f))) > 0.0f);
    CYK_CHECK_NEAR(poly.signedDistance(poly.project(cyktest::authoredPoint(0.35f, 0.05f, 0.06f))), -20.0f, 1e-2f);
    // Arbitrary gravity (wall walking): up = the authored +X.
    const cyskalyr::Vec3 wallFeet[2] = {cyktest::authoredPoint(0.05f, 0.0f, 0.1f), cyktest::authoredPoint(0.05f, 0.0f, -0.1f)};
    buildSupportPolygon(wallFeet, rots, planted, 24.0f, 10.0f, 0.0f, cyktest::authoredDirection(1, 0, 0), poly);
    CYK_CHECK(poly.count >= 4);
    CYK_CHECK(poly.signedDistance(poly.project(cyktest::authoredPoint(0.9f, 0.0f, 0.0f))) > 0.0f);
}

}  // namespace

int main() {
    testSupportPolygon();
    testPdTracking();
    testHitReaction();
    testStumble();
    testFallAndGetUp(true);
    testFallAndGetUp(false);
    return finish("cykine_physical_animation_regression");
}
