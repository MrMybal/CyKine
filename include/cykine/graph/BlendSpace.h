// CyKine — BlendSpaces 1D (sorted segments) and 2D (Delaunay triangulation +
// barycentric weights, hull projection outside the sample set).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"

namespace cykine {

struct BlendSample {
    Vec2 position{};
    uint32_t clip = 0;  // clip index in the owning graph
};

struct BlendWeight {
    uint32_t sample = 0;
    float weight = 0.0f;
};

class BlendSpace1D {
public:
    Status build(std::span<const BlendSample> samples);  // uses position.x
    /// Writes up to 2 weights; returns the count.
    uint32_t evaluate(float x, BlendWeight out[2]) const;
    uint32_t sampleCount() const { return static_cast<uint32_t>(samples_.size()); }
    const BlendSample& sample(uint32_t i) const { return samples_[i]; }

private:
    std::vector<BlendSample> samples_;  // sorted by x
};

class BlendSpace2D {
public:
    struct Triangle {
        uint32_t a, b, c;
    };
    struct Edge {
        uint32_t a, b;
    };

    Status build(std::span<const BlendSample> samples);
    /// Writes up to 3 weights; returns the count (weights sum to 1).
    uint32_t evaluate(Vec2 p, BlendWeight out[3]) const;
    uint32_t sampleCount() const { return static_cast<uint32_t>(samples_.size()); }
    const BlendSample& sample(uint32_t i) const { return samples_[i]; }
    std::span<const Triangle> triangles() const { return triangles_; }
    std::span<const Edge> hullEdges() const { return hull_; }

private:
    std::vector<BlendSample> samples_;
    std::vector<Triangle> triangles_;
    std::vector<Edge> hull_;
};

}  // namespace cykine
