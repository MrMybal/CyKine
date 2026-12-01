// CyKine — Lightweight secondary motion: damped Verlet chains (capes, tails,
// antennas, ponytails) pulled toward the animated pose. Fixed sub-steps,
// deterministic, zero allocation in update().
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/skeleton/Pose.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

struct SecondaryChainDesc {
    std::vector<uint32_t> bones;  // root (animated, pinned) .. tip; consecutive parent/child
    float stiffness = 0.15f;      // pull toward the animated pose per sub-step [0..1]
    float damping = 0.08f;        // velocity damping per sub-step [0..1]
    float gravityScale = 1.0f;
    float maxDeviation = 1.2f;    // max angle (rad) from the animated direction
};

class SecondaryMotion {
public:
    Status create(const Skeleton& skeleton, std::span<const SecondaryChainDesc> chains, float subStep = 1.0f / 120.0f);
    /// Snaps the particles to the animated pose (teleports, first frame).
    void reset(const ModelPose& model, const Transform& characterWorld);
    void update(float dt, const Transform& characterWorld, LocalPose& local, ModelPose& model,
                Vec3 gravity = {0.0f, -9.81f, 0.0f}, Vec3 wind = {});

    /// Max angle between simulated and animated directions after the last update.
    float lastMaxDeviation() const { return lastDeviation_; }

private:
    struct Particle {
        Vec3 position{};
        Vec3 previous{};
    };
    struct Chain {
        uint32_t first = 0;
        uint32_t count = 0;
        float stiffness = 0.0f;
        float damping = 0.0f;
        float gravityScale = 1.0f;
        float maxDeviation = 1.0f;
    };

    const Skeleton* skeleton_ = nullptr;
    std::vector<Chain> chains_;
    std::vector<uint32_t> bones_;
    std::vector<float> lengths_;
    std::vector<Particle> particles_;
    std::vector<Vec3> animated_;
    float subStep_ = 1.0f / 120.0f;
    float accumulator_ = 0.0f;
    bool initialized_ = false;
    float lastDeviation_ = 0.0f;
};

}  // namespace cykine
