// CyKine — BlendSpace 1D / 2D.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/graph/BlendSpace.h"

#include <algorithm>
#include <cyskalyr/core/Math.h>

namespace cykine {

// --- 1D ------------------------------------------------------------------------
Status BlendSpace1D::build(std::span<const BlendSample> samples) {
    if (samples.empty()) {
        return Status::InvalidArgument;
    }
    samples_.assign(samples.begin(), samples.end());
    std::stable_sort(samples_.begin(), samples_.end(),
                     [](const BlendSample& a, const BlendSample& b) { return a.position.x < b.position.x; });
    for (cysokl::usize i = 1; i < samples_.size(); ++i) {
        if (samples_[i].position.x == samples_[i - 1].position.x) {
            return Status::InvalidArgument;
        }
    }
    return Status::Ok;
}

cysokl::u32 BlendSpace1D::evaluate(float x, BlendWeight out[2]) const {
    const cysokl::u32 n = sampleCount();
    if (n == 0) {
        return 0;
    }
    if (n == 1 || x <= samples_[0].position.x) {
        out[0] = {0, 1.0f};
        return 1;
    }
    if (x >= samples_[n - 1].position.x) {
        out[0] = {n - 1, 1.0f};
        return 1;
    }
    for (cysokl::u32 i = 0; i + 1 < n; ++i) {
        const float x0 = samples_[i].position.x;
        const float x1 = samples_[i + 1].position.x;
        if (x >= x0 && x <= x1) {
            const float t = (x - x0) / (x1 - x0);
            out[0] = {i, 1.0f - t};
            out[1] = {i + 1, t};
            return 2;
        }
    }
    out[0] = {n - 1, 1.0f};
    return 1;
}

// --- 2D (Bowyer-Watson Delaunay) ---------------------------------------------------
namespace {

struct Circum {
    cyskalyr::Vec2 c;
    float r2;
};

Circum circumcircle(cyskalyr::Vec2 a, cyskalyr::Vec2 b, cyskalyr::Vec2 c) {
    const float d = 2.0f * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if (cyskalyr::abs(d) < 1.0e-12f) {
        return {{0, 0}, -1.0f};
    }
    const float a2 = dot(a, a), b2 = dot(b, b), c2 = dot(c, c);
    const cyskalyr::Vec2 center{(a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d,
                      (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d};
    const cyskalyr::Vec2 ra = a - center;
    return {center, dot(ra, ra)};
}

bool barycentric(cyskalyr::Vec2 p, cyskalyr::Vec2 a, cyskalyr::Vec2 b, cyskalyr::Vec2 c, float& u, float& v, float& w) {
    const cyskalyr::Vec2 v0 = b - a, v1 = c - a, v2 = p - a;
    const float den = cross(v0, v1);
    if (cyskalyr::abs(den) < 1.0e-12f) {
        return false;
    }
    v = cross(v2, v1) / den;
    w = cross(v0, v2) / den;
    u = 1.0f - v - w;
    return true;
}

}  // namespace

Status BlendSpace2D::build(std::span<const BlendSample> samples) {
    if (samples.empty()) {
        return Status::InvalidArgument;
    }
    samples_.assign(samples.begin(), samples.end());
    triangles_.clear();
    hull_.clear();
    const cysokl::u32 n = sampleCount();
    if (n >= 3) {
        cyskalyr::Vec2 mn = samples_[0].position, mx = samples_[0].position;
        for (const BlendSample& s : samples_) {
            mn = {std::min(mn.x, s.position.x), std::min(mn.y, s.position.y)};
            mx = {std::max(mx.x, s.position.x), std::max(mx.y, s.position.y)};
        }
        const float span = std::max(mx.x - mn.x, mx.y - mn.y) + 1.0f;
        const cyskalyr::Vec2 mid = (mn + mx) * 0.5f;
        std::vector<cyskalyr::Vec2> pts;
        pts.reserve(n + 3);
        for (const BlendSample& s : samples_) {
            pts.push_back(s.position);
        }
        pts.push_back({mid.x - 20.0f * span, mid.y - span});
        pts.push_back({mid.x, mid.y + 20.0f * span});
        pts.push_back({mid.x + 20.0f * span, mid.y - span});
        std::vector<Triangle> tris{{n, n + 1, n + 2}};
        for (cysokl::u32 i = 0; i < n; ++i) {
            const cyskalyr::Vec2 p = pts[i];
            std::vector<Edge> poly;
            std::vector<Triangle> keep;
            for (const Triangle& t : tris) {
                const Circum cc = circumcircle(pts[t.a], pts[t.b], pts[t.c]);
                const cyskalyr::Vec2 d = p - cc.c;
                if (cc.r2 >= 0.0f && dot(d, d) < cc.r2) {
                    const Edge es[3] = {{t.a, t.b}, {t.b, t.c}, {t.c, t.a}};
                    for (const Edge& e : es) {
                        auto it = std::find_if(poly.begin(), poly.end(), [&](const Edge& o) {
                            return (o.a == e.a && o.b == e.b) || (o.a == e.b && o.b == e.a);
                        });
                        if (it != poly.end()) {
                            poly.erase(it);  // shared edge -> interior
                        } else {
                            poly.push_back(e);
                        }
                    }
                } else {
                    keep.push_back(t);
                }
            }
            for (const Edge& e : poly) {
                keep.push_back({e.a, e.b, i});
            }
            tris.swap(keep);
        }
        for (const Triangle& t : tris) {
            if (t.a < n && t.b < n && t.c < n) {
                float u, v, w;
                if (barycentric(pts[t.a], pts[t.a], pts[t.b], pts[t.c], u, v, w)) {
                    triangles_.push_back(t);
                }
            }
        }
    }
    // Hull edges = edges used by exactly one triangle (or all pairs when degenerate).
    if (!triangles_.empty()) {
        std::vector<Edge> all;
        for (const Triangle& t : triangles_) {
            all.push_back({std::min(t.a, t.b), std::max(t.a, t.b)});
            all.push_back({std::min(t.b, t.c), std::max(t.b, t.c)});
            all.push_back({std::min(t.c, t.a), std::max(t.c, t.a)});
        }
        for (const Edge& e : all) {
            const auto c = std::count_if(all.begin(), all.end(), [&](const Edge& o) { return o.a == e.a && o.b == e.b; });
            if (c == 1) {
                hull_.push_back(e);
            }
        }
    } else {
        for (cysokl::u32 a = 0; a < n; ++a) {
            for (cysokl::u32 b = a + 1; b < n; ++b) {
                hull_.push_back({a, b});
            }
        }
    }
    return Status::Ok;
}

cysokl::u32 BlendSpace2D::evaluate(cyskalyr::Vec2 p, BlendWeight out[3]) const {
    const cysokl::u32 n = sampleCount();
    if (n == 0) {
        return 0;
    }
    if (n == 1) {
        out[0] = {0, 1.0f};
        return 1;
    }
    constexpr float kEps = -1.0e-5f;
    for (const Triangle& t : triangles_) {
        float u, v, w;
        if (barycentric(p, samples_[t.a].position, samples_[t.b].position, samples_[t.c].position, u, v, w) &&
            u >= kEps && v >= kEps && w >= kEps) {
            u = std::max(u, 0.0f);
            v = std::max(v, 0.0f);
            w = std::max(w, 0.0f);
            const float s = u + v + w;
            out[0] = {t.a, u / s};
            out[1] = {t.b, v / s};
            out[2] = {t.c, w / s};
            return 3;
        }
    }
    // Outside: project onto the closest hull edge.
    float best = 1.0e30f;
    BlendWeight a{0, 1.0f}, b{0, 0.0f};
    for (const Edge& e : hull_) {
        const cyskalyr::Vec2 pa = samples_[e.a].position, pb = samples_[e.b].position;
        const cyskalyr::Vec2 ab = pb - pa;
        const float len2 = dot(ab, ab);
        const float t = len2 > 0.0f ? cyskalyr::clamp(dot(p - pa, ab) / len2, 0.0f, 1.0f) : 0.0f;
        const cyskalyr::Vec2 q = pa + ab * t;
        const cyskalyr::Vec2 d = p - q;
        const float dist = dot(d, d);
        if (dist < best) {
            best = dist;
            a = {e.a, 1.0f - t};
            b = {e.b, t};
        }
    }
    out[0] = a;
    out[1] = b;
    return 2;
}

}  // namespace cykine
