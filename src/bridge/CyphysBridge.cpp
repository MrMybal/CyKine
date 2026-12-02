// CyKine — Cyphys bridge implementation.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/bridge/CyphysBridge.h"
#include "core/Trace.h"

#include <algorithm>
#include <memory>

#include <cyskalyr/geom/Triangle.h>

#include <cyphys/collision/Primitives.h>

namespace cykine::bridge {
namespace {

/// A CyKine pose (f32) as Cyphys takes a pose in the world: widened exactly, its rotation brought
/// back to unit length (CySkalyr's constructor).
cyskalyr::WorldRigidTransform toWorldPose(const cyskalyr::RigidTransform& pose) {
    return cyskalyr::WorldRigidTransform(cyskalyr::DRigidTransform(pose));
}

/// A scaled CyKine transform: its rigid part (the scale is dropped), then as above.
cyskalyr::WorldRigidTransform toWorldPose(const cyskalyr::Transform& t) {
    return cyskalyr::WorldRigidTransform(cyskalyr::rigidPart(cyskalyr::DTransform(t)));
}

/// A Cyphys world pose back in CyKine's f32 world.
cyskalyr::RigidTransform fromWorldPose(const cyskalyr::WorldRigidTransform& pose) {
    return cyskalyr::RigidTransform(pose.widened());
}

}  // namespace

CyphysRigBridge::~CyphysRigBridge() { destroy(); }

void CyphysRigBridge::destroy() {
    if (world_ == nullptr) {
        return;
    }
    for (const auto& [a, b] : exclusions_) {
        world_->removeCollisionExclusion(a, b);
    }
    exclusions_.clear();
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

cyskalyr::WorldRigidTransform CyphysRigBridge::boneWorldPose(cysokl::u32 i) const {
    const Body& b = bodies_[i];
    return world_->getBodyTransform(b.id) * cyskalyr::inverse(b.offset);
}

void CyphysRigBridge::placeBody(Body& b, const cyskalyr::WorldRigidTransform& boneWorld, cyskalyr::Vec3 linear,
                                cyskalyr::Vec3 angular) {
    world_->setBodyTransform(b.id, cyskalyr::normalizedOr(boneWorld * b.offset));
    // Velocity of the capsule centre from the velocity of the bone origin.
    const cyskalyr::Vec3 r = cyskalyr::transformDirection(boneWorld, b.offset.translation);
    world_->setBodyLinearVelocity(b.id, linear + cross(angular, r));
    world_->setBodyAngularVelocity(b.id, angular);
}

Status CyphysRigBridge::create(cyphys::PhysicsWorld& world, cyphys::JointManager& joints, const Skeleton& skeleton,
                               std::span<const CyphysRigBone> bones, const cyskalyr::Transform& characterWorld,
                               const LocalPose& pose, const CyphysRigSettings& settings) {
    CYKINE_TRACE_SCOPE("CyKine.CyphysRigBridge::create");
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
    std::vector<cyskalyr::Capsule> capsules(bones.size());  // at creation, in the character's f32 world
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
        // The segment toward the first child (bind space) is the capsule axis; a bone without a
        // child gets 10 cm along its local Z.
        cyskalyr::Vec3 segment{0, 0, 10.0f};
        for (cysokl::u32 c = bone + 1; c < skeleton.boneCount(); ++c) {
            if (skeleton.parent(c) == static_cast<cysokl::i16>(bone)) {
                segment = skeleton.bindLocal(c).translation;
                break;
            }
        }
        const float len = std::max(length(segment), 2.0f);  // cm
        const cyskalyr::Vec3 axis = cyskalyr::normalizeOr(segment, cyskalyr::Vec3::up(), kLengthEpsilon);
        // Cyphys capsules lie along their local Z: turn Z onto the segment.
        b.offset = cyskalyr::RigidTransform{segment * 0.5f, cyskalyr::Quat::fromTo(cyskalyr::Vec3::up(), axis)};
        const cyskalyr::Transform boneWorldF32 = characterWorld * cyskalyr::decompose(model[bone]).transform;
        const cyskalyr::WorldRigidTransform boneWorld = toWorldPose(boneWorldF32);
        cyphys::BodyDesc desc;
        desc.motionType = cyphys::MotionType::Dynamic;
        desc.transform = cyskalyr::normalizedOr(boneWorld * b.offset);
        const float radius = std::max(bones[i].radius, 1.0f);  // cm
        const float halfHeight = std::max(0.5f * len - radius, 0.0f);
        desc.shape = std::make_shared<cyphys::CapsuleShape>(radius, halfHeight);
        const cyskalyr::RigidTransform capsuleFrame = cyskalyr::rigidPart(boneWorldF32) * b.offset;
        capsules[i] = cyskalyr::Capsule{cyskalyr::transformPoint(capsuleFrame, cyskalyr::Vec3{0, 0, -halfHeight}),
                                        cyskalyr::transformPoint(capsuleFrame, cyskalyr::Vec3{0, 0, halfHeight}), radius};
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
            // Joint frame at the bone origin, its primary axis (local X: twist) along the segment;
            // the swings turn about local Y and Z.
            const Body& p = bodies_[static_cast<cysokl::u32>(b.parent)];
            const cyskalyr::WorldRigidTransform jointWorld{
                boneWorld.translation,
                cyskalyr::Quat::fromTo(cyskalyr::Vec3::forward(),
                                       cyskalyr::normalizeOr(rotate(boneWorld.rotation, segment), cyskalyr::Vec3::forward(), kLengthEpsilon))};
            cyphys::JointDesc jd;
            jd.type = cyphys::JointType::ConeTwist;
            jd.bodyA = p.id;
            jd.bodyB = b.id;
            jd.localFrameA = cyskalyr::normalizedOr(cyskalyr::relativeTo(jointWorld, world.getBodyTransform(p.id)),
                                                    cyskalyr::Quat::identity(), kUnitEpsilon);
            jd.localFrameB = cyskalyr::normalizedOr(cyskalyr::relativeTo(jointWorld, desc.transform), cyskalyr::Quat::identity(),
                                                    kUnitEpsilon);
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
    // Self collision. Jointed pairs are excluded by Cyphys itself while collideConnected is false.
    for (cysokl::usize i = 0; i < bodies_.size(); ++i) {
        for (cysokl::usize j = i + 1; j < bodies_.size(); ++j) {
            const bool jointed = bodies_[j].parent == static_cast<cysokl::i32>(i) || bodies_[i].parent == static_cast<cysokl::i32>(j);
            if (jointed && !settings.collideConnected) {
                continue;
            }
            if (settings.disableSelfCollision || (!jointed && cyskalyr::overlaps(capsules[i], capsules[j]))) {
                world.addCollisionExclusion(bodies_[i].id, bodies_[j].id);
                exclusions_.emplace_back(bodies_[i].id, bodies_[j].id);
            }
        }
    }
    // Capsule inertias (solid capsule approximated as a cylinder spanning the segment), kg.cm^2.
    for (cysokl::usize i = 0; i < bodies_.size(); ++i) {
        Body& b = bodies_[i];
        const float r = std::max(bones[i].radius, 1.0f);
        const float len = std::max(2.0f * length(b.offset.translation), 2.0f * r);
        const float axial = 0.5f * b.mass * r * r;
        const float transverse = b.mass * (3.0f * r * r + len * len) / 12.0f;
        b.invInertiaAxial = 1.0f / std::max(axial, 1.0e-2f);  // floor: 1e-6 kg.m^2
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
        b.invInertiaTransverse = 1.0f / std::max(swing, 1.0e-2f);
    }
    motors_ = true;
    return Status::Ok;
}

void CyphysRigBridge::readBodies(std::span<PhysicsBodyState> out) const {
    const cysokl::usize n = std::min(out.size(), bodies_.size());
    for (cysokl::usize i = 0; i < n; ++i) {
        const Body& b = bodies_[i];
        const cyskalyr::WorldRigidTransform body = world_->getBodyTransform(b.id);
        const cyskalyr::Vec3 w = world_->getBodyAngularVelocity(b.id);
        const cyskalyr::Vec3 v = world_->getBodyLinearVelocity(b.id);
        PhysicsBodyState& s = out[i];
        s.pose = fromWorldPose(body * cyskalyr::inverse(b.offset));
        s.angularVelocity = w;
        // Velocity of the bone origin: the centre's, plus w x (origin - centre).
        s.linearVelocity = v + cross(w, cyskalyr::transformDirection(body, cyskalyr::inverse(b.offset).translation));
        s.mass = b.mass;
    }
}

void CyphysRigBridge::setKinematicTargets(std::span<const cyskalyr::RigidTransform> worldPoses, float dt) {
    const cysokl::usize n = std::min(worldPoses.size(), bodies_.size());
    const float inv = dt > 0.0f ? 1.0f / dt : 0.0f;
    for (cysokl::usize i = 0; i < n; ++i) {
        Body& b = bodies_[i];
        if (b.mode != PhysicsBodyMode::Kinematic) {
            continue;
        }
        const cyskalyr::WorldRigidTransform previous = boneWorldPose(static_cast<cysokl::u32>(i));
        const cyskalyr::WorldRigidTransform target = toWorldPose(worldPoses[i]);
        const cyskalyr::Vec3 linear = cyskalyr::Vec3(target.translation - previous.translation) * inv;
        const cyskalyr::Vec3 angular =
            cyskalyr::rotationVector(cyskalyr::normalizeOr(target.rotation * conjugate(alignHemisphere(previous.rotation, target.rotation)),
                                                           cyskalyr::Quat::identity(), kUnitEpsilon)) *
            inv;
        placeBody(b, target, linear, angular);
    }
}

void CyphysRigBridge::writeDrives(std::span<const JointDriveTarget> drives) {
    const cysokl::usize n = std::min(drives.size(), bodies_.size());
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
    world_->applyImpulseAtPoint(bodies_[body].id, impulse, cyskalyr::DVec3(worldPoint));
}

void CyphysRigBridge::teleport(std::span<const PhysicsBodyState> states) {
    const cysokl::usize n = std::min(states.size(), bodies_.size());
    for (cysokl::usize i = 0; i < n; ++i) {
        placeBody(bodies_[i], toWorldPose(states[i].pose), states[i].linearVelocity, states[i].angularVelocity);
    }
}

cyskalyr::Vec3 CyphysRigBridge::gravity() const { return world_->gravity(); }

void CyphysRigBridge::applyDrives(float dt) {
    CYKINE_TRACE_SCOPE("CyKine.CyphysRigBridge::applyDrives");
    if (!motors_) {
        return;
    }
    for (cysokl::u32 i = 0; i < bodies_.size(); ++i) {
        const Body& b = bodies_[i];
        if (b.parent < 0 || b.mode != PhysicsBodyMode::Dynamic || b.drive.physicsWeight <= 0.0f) {
            continue;
        }
        const Body& p = bodies_[static_cast<cysokl::u32>(b.parent)];
        const cyskalyr::Quat parentRot = boneWorldPose(static_cast<cysokl::u32>(b.parent)).rotation;
        const cyskalyr::Quat childRot = boneWorldPose(i).rotation;
        const cyskalyr::Quat local = cyskalyr::normalizeOr(conjugate(parentRot) * childRot, cyskalyr::Quat::identity(), kUnitEpsilon);
        const cyskalyr::Vec3 wc = world_->getBodyAngularVelocity(b.id);
        const cyskalyr::Vec3 wp = world_->getBodyAngularVelocity(p.id);
        const cyskalyr::Vec3 wRel = rotate(conjugate(parentRot), wc - wp);
        // Stable PD: raw PD torque, then each component (child capsule long axis / transverse)
        // is scaled by 1 / (1 + (d h + k h^2) * invI) so that a torque held constant over h
        // never overshoots, whatever the stiffness / inertia ratio. Gains in kg.cm^2/s^2 per rad
        // and inertias in kg.cm^2: the product is a pure number.
        const float h = dt > 0.0f ? dt : 1.0f / 60.0f;
        const JointDriveTarget& drive = b.drive;
        const cyskalyr::Vec3 tauRaw = rotate(parentRot, computePdTorque(local, wRel, drive)) * drive.physicsWeight;
        const cyskalyr::Vec3 axis = cyskalyr::normalizeOr(rotate(childRot, rotate(b.offset.rotation, cyskalyr::Vec3::up())),
                                                          cyskalyr::Vec3::up(), kUnitEpsilon);
        const float parentInv = p.mode == PhysicsBodyMode::Dynamic ? p.invInertiaAxial : 0.0f;
        const float k = drive.stiffness * h * h + drive.damping * h;
        const float gAxial = 1.0f / (1.0f + k * (b.invInertiaAxial + parentInv));
        const float gTrans = 1.0f / (1.0f + k * (b.invInertiaTransverse + parentInv));
        const cyskalyr::Vec3 tauAxial = axis * dot(tauRaw, axis);
        const cyskalyr::Vec3 tau = tauAxial * gAxial + (tauRaw - tauAxial) * gTrans;
        world_->applyTorque(b.id, tau);
        if (p.mode == PhysicsBodyMode::Dynamic) {
            world_->applyTorque(p.id, -tau);
        }
    }
}

void CyphysRigBridge::step(cyphys::PhysicsWorld& world, float dt, cysokl::u32 subSteps) {
    CYKINE_TRACE_SCOPE("CyKine.CyphysRigBridge::step");
    const cysokl::u32 n = subSteps == 0 ? 1u : subSteps;
    const float h = dt / static_cast<float>(n);
    for (cysokl::u32 i = 0; i < n; ++i) {
        applyDrives(h);
        world.step(h);
    }
}

bool CyphysTerrainRaycaster::raycast(cyskalyr::Vec3 origin, cyskalyr::Vec3 direction, float maxDistance, RaycastHit& hit) const {
    cyphys::RaycastHit h;
    if (!world_->queries().raycast(cyskalyr::DVec3(origin), cyskalyr::normalizeOr(direction, cyskalyr::Vec3::down(), kUnitEpsilon),
                                   maxDistance, filter_, h)) {
        return false;
    }
    hit.position = cyskalyr::Vec3(h.position);
    hit.normal = h.normal;
    hit.distance = h.distance;
    return true;
}

}  // namespace cykine::bridge
