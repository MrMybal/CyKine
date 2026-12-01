// CyKine — Lightweight secondary motion: damped Verlet chains (capes, tails,
// antennas, ponytails) pulled toward the animated pose. Fixed sub-steps,
// deterministic, zero allocation in update().
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

struct SecondaryChainDesc {
    std::vector<cysokl::u32> bones;  // root (animated, pinned) .. tip; consecutive parent/child
    float stiffness = 0.15f;      // pull toward the animated pose per sub-step [0..1]
    float damping = 0.08f;        // velocity damping per sub-step [0..1]
    float gravityScale = 1.0f;
    float maxDeviation = 1.2f;    // max angle (rad) from the animated direction
};

class SecondaryMotion {
public:
    Status create(const Skeleton& skeleton, std::span<const SecondaryChainDesc> chains, float subStep = 1.0f / 120.0f);
    /// Snaps the particles to the animated pose (teleports, first frame).
    void reset(const ModelPose& model, const cyskalyr::Transform& characterWorld);
    void update(float dt, const cyskalyr::Transform& characterWorld, LocalPose& local, ModelPose& model,
                cyskalyr::Vec3 gravity = {0.0f, 0.0f, -981.0f}, cyskalyr::Vec3 wind = {});

    /// Max angle between simulated and animated directions after the last update.
    float lastMaxDeviation() const { return lastDeviation_; }

private:
    struct Particle {
        cyskalyr::Vec3 position{};
        cyskalyr::Vec3 previous{};
    };
    struct Chain {
        cysokl::u32 first = 0;
        cysokl::u32 count = 0;
        float stiffness = 0.0f;
        float damping = 0.0f;
        float gravityScale = 1.0f;
        float maxDeviation = 1.0f;
    };

    const Skeleton* skeleton_ = nullptr;
    std::vector<Chain> chains_;
    std::vector<cysokl::u32> bones_;
    std::vector<float> lengths_;
    std::vector<Particle> particles_;
    std::vector<cyskalyr::Vec3> animated_;
    float subStep_ = 1.0f / 120.0f;
    float accumulator_ = 0.0f;
    bool initialized_ = false;
    float lastDeviation_ = 0.0f;
};

}  // namespace cykine
