// CyKine — Secondary motion chains.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/rigging/SecondaryMotion.h"

#include <algorithm>
#include <cmath>

#include "cykine/rigging/IkSolvers.h"

namespace cykine {

Status SecondaryMotion::create(const Skeleton& skeleton, std::span<const SecondaryChainDesc> chains, float subStep) {
    skeleton_ = &skeleton;
    chains_.clear();
    bones_.clear();
    lengths_.clear();
    for (const SecondaryChainDesc& d : chains) {
        if (d.bones.size() < 2) {
            return Status::InvalidArgument;
        }
        for (cysokl::usize i = 0; i < d.bones.size(); ++i) {
            if (d.bones[i] >= skeleton.boneCount() ||
                (i > 0 && skeleton.parent(d.bones[i]) != static_cast<cysokl::i16>(d.bones[i - 1]))) {
                return Status::InvalidArgument;
            }
        }
        Chain c;
        c.first = static_cast<cysokl::u32>(bones_.size());
        c.count = static_cast<cysokl::u32>(d.bones.size());
        c.stiffness = saturate(d.stiffness);
        c.damping = saturate(d.damping);
        c.gravityScale = d.gravityScale;
        c.maxDeviation = d.maxDeviation;
        for (cysokl::usize i = 0; i < d.bones.size(); ++i) {
            bones_.push_back(d.bones[i]);
            lengths_.push_back(i == 0 ? 0.0f
                                      : distance(translationOf(skeleton.bindModel(d.bones[i])),
                                                 translationOf(skeleton.bindModel(d.bones[i - 1]))));
        }
        chains_.push_back(c);
    }
    particles_.assign(bones_.size(), Particle{});
    animated_.assign(bones_.size(), Vec3{});
    subStep_ = subStep > 0.0f ? subStep : 1.0f / 120.0f;
    accumulator_ = 0.0f;
    initialized_ = false;
    return Status::Ok;
}

void SecondaryMotion::reset(const ModelPose& model, const Transform& world) {
    for (cysokl::usize i = 0; i < bones_.size(); ++i) {
        const Vec3 p = transformPoint(world, model.position(bones_[i]));
        particles_[i] = {p, p};
    }
    accumulator_ = 0.0f;
    initialized_ = true;
}

void SecondaryMotion::update(float dt, const Transform& world, LocalPose& local, ModelPose& model, Vec3 gravity,
                             Vec3 wind) {
    if (!initialized_) {
        reset(model, world);
    }
    for (cysokl::usize i = 0; i < bones_.size(); ++i) {
        animated_[i] = transformPoint(world, model.position(bones_[i]));
    }
    accumulator_ += dt;
    const float h = subStep_;
    int steps = 0;
    while (accumulator_ >= h && steps < 16) {
        accumulator_ -= h;
        ++steps;
        for (const Chain& c : chains_) {
            Particle& root = particles_[c.first];
            root.previous = root.position;
            root.position = animated_[c.first];  // pinned to the animation
            for (cysokl::u32 k = 1; k < c.count; ++k) {
                Particle& p = particles_[c.first + k];
                const Vec3 velocity = (p.position - p.previous) * (1.0f - c.damping);
                p.previous = p.position;
                p.position = p.position + velocity + (gravity * c.gravityScale + wind) * (h * h);
                p.position = lerp(p.position, animated_[c.first + k], c.stiffness);
            }
            // Length constraints from the root outward (2 passes).
            for (int pass = 0; pass < 2; ++pass) {
                for (cysokl::u32 k = 1; k < c.count; ++k) {
                    const Particle& parent = particles_[c.first + k - 1];
                    Particle& p = particles_[c.first + k];
                    const Vec3 animDir = normalize(animated_[c.first + k] - animated_[c.first + k - 1]);
                    Vec3 dir = normalize(p.position - parent.position, animDir);
                    const float a = std::acos(clamp(dot(dir, animDir), -1.0f, 1.0f));
                    if (a > c.maxDeviation) {
                        dir = rotate(quatFromAxisAngle(normalize(cross(animDir, dir), anyOrthogonal(animDir)), c.maxDeviation), animDir);
                    }
                    p.position = parent.position + dir * lengths_[c.first + k];
                }
            }
        }
    }
    // Write rotations back (model space).
    const Transform toModel = inverse(world);
    lastDeviation_ = 0.0f;
    for (const Chain& c : chains_) {
        for (cysokl::u32 k = 0; k + 1 < c.count; ++k) {
            const cysokl::u32 bone = bones_[c.first + k];
            const cysokl::u32 child = bones_[c.first + k + 1];
            const Vec3 cur = model.position(child) - model.position(bone);
            const Vec3 want = transformPoint(toModel, particles_[c.first + k + 1].position) -
                              transformPoint(toModel, particles_[c.first + k].position);
            if (lengthSq(cur) < 1.0e-12f || lengthSq(want) < 1.0e-12f) {
                continue;
            }
            const Vec3 animDir = normalize(transformVector(toModel, animated_[c.first + k + 1] - animated_[c.first + k]));
            lastDeviation_ = std::max(lastDeviation_, std::acos(clamp(dot(animDir, normalize(want)), -1.0f, 1.0f)));
            setModelRotation(*skeleton_, local, model, bone,
                             quatFromTo(normalize(cur), normalize(want)) * modelRotation(model, bone));
        }
    }
}

}  // namespace cykine
