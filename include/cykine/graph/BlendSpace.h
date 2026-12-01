// CyKine — BlendSpaces 1D (sorted segments) and 2D (Delaunay triangulation +
// barycentric weights, hull projection outside the sample set).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"

namespace cykine {

struct BlendSample {
    cyskalyr::Vec2 position{};
    cysokl::u32 clip = 0;  // clip index in the owning graph
};

struct BlendWeight {
    cysokl::u32 sample = 0;
    float weight = 0.0f;
};

class BlendSpace1D {
public:
    Status build(std::span<const BlendSample> samples);  // uses position.x
    /// Writes up to 2 weights; returns the count.
    cysokl::u32 evaluate(float x, BlendWeight out[2]) const;
    cysokl::u32 sampleCount() const { return static_cast<cysokl::u32>(samples_.size()); }
    const BlendSample& sample(cysokl::u32 i) const { return samples_[i]; }

private:
    std::vector<BlendSample> samples_;  // sorted by x
};

class BlendSpace2D {
public:
    struct Triangle {
        cysokl::u32 a, b, c;
    };
    struct Edge {
        cysokl::u32 a, b;
    };

    Status build(std::span<const BlendSample> samples);
    /// Writes up to 3 weights; returns the count (weights sum to 1).
    cysokl::u32 evaluate(cyskalyr::Vec2 p, BlendWeight out[3]) const;
    cysokl::u32 sampleCount() const { return static_cast<cysokl::u32>(samples_.size()); }
    const BlendSample& sample(cysokl::u32 i) const { return samples_[i]; }
    std::span<const Triangle> triangles() const { return triangles_; }
    std::span<const Edge> hullEdges() const { return hull_; }

private:
    std::vector<BlendSample> samples_;
    std::vector<Triangle> triangles_;
    std::vector<Edge> hull_;
};

}  // namespace cykine
