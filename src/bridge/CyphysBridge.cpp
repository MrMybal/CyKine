// CyKine — Cyphys bridge implementation.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/bridge/CyphysBridge.h"

#include <cmath>
#include <memory>

#include <cyphys/collision/Primitives.h>

namespace cykine::bridge {
namespace {

inline cyphys::WorldTransform toWorldTransform(const cyskalyr::Transform& t) {
    cyphys::WorldTransform w;
    w.position = toCyphysPos(t.translation);
    w.rotation = toCyphys(cyskalyr::normalizeOr(t.rotation, cyskalyr::Quat::identity(), kUnitEpsilon));
    return w;
}

inline cyskalyr::Transform fromWorldTransform(const cyphys::WorldTransform& w) {
    return cyskalyr::Transform{fromCyphys(w.position), cyskalyr::normalizeOr(fromCyphys(w.rotation), cyskalyr::Quat::identity(), kUnitEpsilon), {1, 1, 1}};
}

}  // namespace

CyphysRigBridge::~CyphysRigBridge() { destroy(); }

void CyphysRigBridge::destroy() {
    if (world_ == nullptr) {
        return;
    }
    for (Body& b : bodies_) {
        if (joints_ != nullptr && joints_->isValid(b.joint)) {
            joints_->destroyJoint(b.joint);
        }
        if (world_->isBodyValid(b.id)) {
            world_->destroyBody(b.id);
        }
    }
    bodies_.clear();
    world_ = nullptr;
    joints_ = nullptr;
}

cyskalyr::Transform CyphysRigBridge::boneFrame(const Body& b) const {
    const cyskalyr::Transform body = fromWorldTransform(world_->getBodyTransform(b.id));
    return (body * cyskalyr::inverse(b.offset));
}

void CyphysRigBridge::placeBody(Body& b, const cyskalyr::Transform& boneWorld, cyskalyr::Vec3 linear, cyskalyr::Vec3 angular) {
    const cyskalyr::Transform t = (boneWorld * b.offset);
    world_->setBodyTransform(b.id, toWorldTransform(t));
    // Linear velocity of the capsule center from the bone-origin velocity.
    const cyskalyr::Vec3 r = t.translation - boneWorld.translation;
    world_->setBodyLinearVelocity(b.id, toCyphys(linear + cross(angular, r)));
    world_->setBodyAngularVelocity(b.id, toCyphys(angular));
}

Status CyphysRigBridge::create(cyphys::PhysicsWorld& world, cyphys::JointManager& joints, const Skeleton& skeleton,
                               std::span<const CyphysRigBone> bones, const cyskalyr::Transform& characterWorld,
                               const LocalPose& pose, const CyphysRigSettings& settings) {
    destroy();
    if (bones.empty()) {
        return Status::InvalidArgument;
    }
    world_ = &world;
    joints_ = &joints;
    ModelPose model;
    Status s = model.create(skeleton);
    if (failed(s)) {
        return s;
    }
    localToModel(skeleton, pose, model);
    std::vector<cysokl::i32> bodyOfBone(skeleton.boneCount(), -1);
    bodies_.resize(bones.size());
    for (cysokl::usize i = 0; i < bones.size(); ++i) {
        const cysokl::u32 bone = bones[i].bone;
        if (bone >= skeleton.boneCount()) {
            destroy();
            return Status::InvalidArgument;
        }
        Body& b = bodies_[i];
        b.bone = bone;
        b.mass = bones[i].mass;
        // Parent body = closest simulated ancestor.
        for (cysokl::i32 a = skeleton.parent(bone); a >= 0; a = skeleton.parent(static_cast<cysokl::u32>(a))) {
            if (bodyOfBone[static_cast<cysokl::u32>(a)] >= 0) {
                b.parent = bodyOfBone[static_cast<cysokl::u32>(a)];
                break;
            }
        }
        // Segment toward the first child (bind space) defines the capsule axis (+Y).
        cyskalyr::Vec3 segment{0, 0.1f, 0};
        for (cysokl::u32 c = bone + 1; c < skeleton.boneCount(); ++c) {
            if (skeleton.parent(c) == static_cast<cysokl::i16>(bone)) {
                segment = skeleton.bindLocal(c).translation;
                break;
            }
        }
        const float len = std::max(length(segment), 0.02f);
        b.offset.translation = segment * 0.5f;
        b.offset.rotation = cyskalyr::Quat::fromTo(cyskalyr::Vec3{0, 1, 0}, cyskalyr::normalizeOr(segment, cyskalyr::Vec3{0, 1, 0}, kLengthEpsilon));
        const cyskalyr::Transform boneWorld = (characterWorld * cyskalyr::decompose(model[bone]).transform);
        cyphys::BodyDesc desc;
        desc.motionType = cyphys::MotionType::Dynamic;
        desc.transform = toWorldTransform((boneWorld * b.offset));
        const float radius = std::max(bones[i].radius, 0.01f);
        desc.shape = std::make_shared<cyphys::CapsuleShape>(radius, std::max(0.5f * len - radius, 0.0f));
        desc.massOverride = b.mass;
        desc.linearDamping = settings.linearDamping;
        desc.angularDamping = settings.angularDamping;
        desc.allowSleep = false;
        desc.filter.channel = settings.channel;
        desc.userData = bone;
        b.id = world.createBody(desc);
        bodyOfBone[bone] = static_cast<cysokl::i32>(i);
        b.drive.targetLocalRotation = pose.rotation(bone);
        if (b.parent >= 0) {
            const Body& p = bodies_[static_cast<cysokl::u32>(b.parent)];
            const cyskalyr::Transform parentBody = fromWorldTransform(world.getBodyTransform(p.id));
            const cyskalyr::Transform childBody = fromWorldTransform(desc.transform);
            cyskalyr::Transform jointWorld;
            jointWorld.translation = boneWorld.translation;
            jointWorld.rotation = cyskalyr::Quat::fromTo(cyskalyr::Vec3{1, 0, 0}, cyskalyr::normalizeOr(rotate(boneWorld.rotation, segment), cyskalyr::Vec3{1, 0, 0}, kLengthEpsilon));
            const cyskalyr::Transform fa = (cyskalyr::inverse(parentBody) * jointWorld);
            const cyskalyr::Transform fb = (cyskalyr::inverse(childBody) * jointWorld);
            cyphys::JointDesc jd;
            jd.type = cyphys::JointType::ConeTwist;
            jd.bodyA = p.id;
            jd.bodyB = b.id;
            jd.localFrameA = cyphys::Transform{toCyphys(fa.translation), toCyphys(cyskalyr::normalizeOr(fa.rotation, cyskalyr::Quat::identity(), kUnitEpsilon))};
            jd.localFrameB = cyphys::Transform{toCyphys(fb.translation), toCyphys(cyskalyr::normalizeOr(fb.rotation, cyskalyr::Quat::identity(), kUnitEpsilon))};
            jd.collideConnected = settings.collideConnected;
            jd.stiffnessHertz = settings.jointStiffnessHertz;
            jd.swingLimitY = settings.swingLimit;
            jd.swingLimitZ = settings.swingLimit;
            jd.twistLowerLimit = -settings.twistLimit;
            jd.twistUpperLimit = settings.twistLimit;
            jd.enableAngularDrive = false;  // CyKine applies its own PD torques
            b.joint = joints.createJoint(jd);
        }
    }
    // Capsule inertias (solid capsule approximated as a cylinder spanning the segment).
    for (cysokl::usize i = 0; i < bodies_.size(); ++i) {
        Body& b = bodies_[i];
        const float r = std::max(bones[i].radius, 0.01f);
        const float len = std::max(2.0f * length(b.offset.translation), 2.0f * r);
        const float axial = 0.5f * b.mass * r * r;
        const float transverse = b.mass * (3.0f * r * r + len * len) / 12.0f;
        b.invInertiaAxial = 1.0f / std::max(axial, 1.0e-6f);
        // Swing is constrained about the joint: use the subtree inertia about the joint origin.
        const cyskalyr::Vec3 joint = skeleton.bindModel(b.bone).translation();
        float swing = transverse;
        for (const Body& o : bodies_) {
            if (&o == &b || !skeleton.isAncestorOrSelf(b.bone, o.bone)) {
                continue;
            }
            const cyskalyr::Vec3 center = transformPoint(skeleton.bindModel(o.bone), o.offset.translation);
            swing += o.mass * cyskalyr::lengthSquared(center - joint);
        }
        swing += b.mass * cyskalyr::lengthSquared(b.offset.translation);
        b.invInertiaTransverse = 1.0f / std::max(swing, 1.0e-6f);
    }
    motors_ = true;
    return Status::Ok;
}

void CyphysRigBridge::readBodies(std::span<PhysicsBodyState> out) const {
    const cysokl::usize n = out.size() < bodies_.size() ? out.size() : bodies_.size();
    for (cysokl::usize i = 0; i < n; ++i) {
        const Body& b = bodies_[i];
        const cyskalyr::Transform body = fromWorldTransform(world_->getBodyTransform(b.id));
        const cyskalyr::Transform bone = (body * cyskalyr::inverse(b.offset));
        const cyskalyr::Vec3 w = fromCyphys(world_->getBodyAngularVelocity(b.id));
        const cyskalyr::Vec3 v = fromCyphys(world_->getBodyLinearVelocity(b.id));
        PhysicsBodyState& s = out[i];
        s.position = bone.translation;
        s.rotation = bone.rotation;
        s.angularVelocity = w;
        s.linearVelocity = v + cross(w, bone.translation - body.translation);
        s.mass = b.mass;
    }
}

void CyphysRigBridge::setKinematicTargets(std::span<const cyskalyr::Transform> worldTransforms, float dt) {
    const cysokl::usize n = worldTransforms.size() < bodies_.size() ? worldTransforms.size() : bodies_.size();
    const float inv = dt > 0.0f ? 1.0f / dt : 0.0f;
    for (cysokl::usize i = 0; i < n; ++i) {
        Body& b = bodies_[i];
        if (b.mode != PhysicsBodyMode::Kinematic) {
            continue;
        }
        const cyskalyr::Transform previous = boneFrame(b);
        const cyskalyr::Transform& target = worldTransforms[i];
        const cyskalyr::Vec3 linear = (target.translation - previous.translation) * inv;
        const cyskalyr::Vec3 angular = cyskalyr::rotationVector(cyskalyr::normalizeOr(target.rotation * conjugate(alignHemisphere(previous.rotation, target.rotation)), cyskalyr::Quat::identity(), kUnitEpsilon)) * inv;
        placeBody(b, target, linear, angular);
    }
}

void CyphysRigBridge::writeDrives(std::span<const JointDriveTarget> drives) {
    const cysokl::usize n = drives.size() < bodies_.size() ? drives.size() : bodies_.size();
    for (cysokl::usize i = 0; i < n; ++i) {
        bodies_[i].drive = drives[i];
    }
}

void CyphysRigBridge::setBodyMode(cysokl::u32 body, PhysicsBodyMode mode) {
    Body& b = bodies_[body];
    if (b.mode == mode) {
        return;
    }
    b.mode = mode;
    world_->setBodyMotionType(b.id, mode == PhysicsBodyMode::Dynamic ? cyphys::MotionType::Dynamic
                                                                    : cyphys::MotionType::Kinematic,
                              b.mass);
}

void CyphysRigBridge::applyImpulse(cysokl::u32 body, cyskalyr::Vec3 impulse, cyskalyr::Vec3 worldPoint) {
    world_->applyImpulseAtPoint(bodies_[body].id, toCyphys(impulse), toCyphysPos(worldPoint));
}

void CyphysRigBridge::teleport(std::span<const PhysicsBodyState> states) {
    const cysokl::usize n = states.size() < bodies_.size() ? states.size() : bodies_.size();
    for (cysokl::usize i = 0; i < n; ++i) {
        placeBody(bodies_[i], cyskalyr::Transform{states[i].position, states[i].rotation, {1, 1, 1}}, states[i].linearVelocity,
                  states[i].angularVelocity);
    }
}

cyskalyr::Vec3 CyphysRigBridge::gravity() const { return fromCyphys(world_->gravity()); }

void CyphysRigBridge::applyDrives(float dt) {
    (void)dt;
    if (!motors_) {
        return;
    }
    for (Body& b : bodies_) {
        if (b.parent < 0 || b.mode != PhysicsBodyMode::Dynamic || b.drive.physicsWeight <= 0.0f) {
            continue;
        }
        const Body& p = bodies_[static_cast<cysokl::u32>(b.parent)];
        const cyskalyr::Quat parentRot = boneFrame(p).rotation;
        const cyskalyr::Quat childRot = boneFrame(b).rotation;
        const cyskalyr::Quat local = cyskalyr::normalizeOr(conjugate(parentRot) * childRot, cyskalyr::Quat::identity(), kUnitEpsilon);
        const cyskalyr::Vec3 wc = fromCyphys(world_->getBodyAngularVelocity(b.id));
        const cyskalyr::Vec3 wp = fromCyphys(world_->getBodyAngularVelocity(p.id));
        const cyskalyr::Vec3 wRel = rotate(conjugate(parentRot), wc - wp);
        // Stable PD: raw PD torque, then each component (child capsule long axis / transverse)
        // is scaled by 1 / (1 + (d h + k h^2) * invI) so that a torque held constant over h
        // never overshoots, whatever the stiffness / inertia ratio.
        const float h = dt > 0.0f ? dt : 1.0f / 60.0f;
        const JointDriveTarget& drive = b.drive;
        const cyskalyr::Vec3 tauRaw = rotate(parentRot, computePdTorque(local, wRel, drive)) * drive.physicsWeight;
        const cyskalyr::Vec3 axis = cyskalyr::normalizeOr(rotate(childRot, rotate(b.offset.rotation, cyskalyr::Vec3{0, 1, 0})), cyskalyr::Quat::identity(), kUnitEpsilon);
        const float parentInv = p.mode == PhysicsBodyMode::Dynamic ? p.invInertiaAxial : 0.0f;
        const float k = drive.stiffness * h * h + drive.damping * h;
        const float gAxial = 1.0f / (1.0f + k * (b.invInertiaAxial + parentInv));
        const float gTrans = 1.0f / (1.0f + k * (b.invInertiaTransverse + parentInv));
        const cyskalyr::Vec3 tauAxial = axis * dot(tauRaw, axis);
        const cyskalyr::Vec3 tau = tauAxial * gAxial + (tauRaw - tauAxial) * gTrans;
        world_->applyTorque(b.id, toCyphys(tau));
        if (p.mode == PhysicsBodyMode::Dynamic) {
            world_->applyTorque(p.id, toCyphys(-tau));
        }
    }
}

void CyphysRigBridge::step(cyphys::PhysicsWorld& world, float dt, cysokl::u32 subSteps) {
    const cysokl::u32 n = subSteps == 0 ? 1u : subSteps;
    const float h = dt / static_cast<float>(n);
    for (cysokl::u32 i = 0; i < n; ++i) {
        applyDrives(h);
        world.step(h);
    }
}

bool CyphysTerrainRaycaster::raycast(cyskalyr::Vec3 origin, cyskalyr::Vec3 direction, float maxDistance, RaycastHit& hit) const {
    cyphys::RaycastHit h;
    if (!world_->queries().raycast(toCyphysPos(origin), toCyphys(cyskalyr::normalizeOr(direction, cyskalyr::Quat::identity(), kUnitEpsilon)), maxDistance, filter_, h)) {
        return false;
    }
    hit.position = fromCyphys(h.position);
    hit.normal = fromCyphys(h.normal);
    hit.distance = h.distance;
    return true;
}

}  // namespace cykine::bridge
