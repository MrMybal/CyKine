// CyKine — CPU reference skinning.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/tiers/Skinning.h"

#include <cmath>

namespace cykine {

Status SkinnedMesh::validate(cysokl::u32 boneCount) const {
    const cysokl::usize n = positions.size();
    if (n == 0 || normals.size() != n || joints.size() != n || weights.size() != n) {
        return Status::InvalidArgument;
    }
    for (cysokl::usize v = 0; v < n; ++v) {
        float sum = 0.0f;
        for (int k = 0; k < 4; ++k) {
            if (weights[v][k] > 0.0f && joints[v][k] >= boneCount) {
                return Status::InvalidArgument;
            }
            sum += weights[v][k];
        }
        if (std::fabs(sum - 1.0f) > 1.0e-3f) {
            return Status::InvalidArgument;
        }
    }
    return Status::Ok;
}

std::vector<gpu::GpuSkinInfluence> SkinnedMesh::packInfluences() const {
    std::vector<gpu::GpuSkinInfluence> out(positions.size());
    auto unorm16 = [](float w) { return static_cast<cysokl::u32>(clamp(w, 0.0f, 1.0f) * 65535.0f + 0.5f); };
    for (cysokl::usize v = 0; v < positions.size(); ++v) {
        out[v].joints01 = static_cast<cysokl::u32>(joints[v][0]) | (static_cast<cysokl::u32>(joints[v][1]) << 16);
        out[v].joints23 = static_cast<cysokl::u32>(joints[v][2]) | (static_cast<cysokl::u32>(joints[v][3]) << 16);
        out[v].weights01 = unorm16(weights[v][0]) | (unorm16(weights[v][1]) << 16);
        out[v].weights23 = unorm16(weights[v][2]) | (unorm16(weights[v][3]) << 16);
    }
    return out;
}

void skinDualQuat(const SkinnedMesh& mesh, std::span<const DualQuat> palette, std::span<Vec3> outPositions,
                  std::span<Vec3> outNormals) {
    const cysokl::usize n = mesh.positions.size() < outPositions.size() ? mesh.positions.size() : outPositions.size();
    for (cysokl::usize v = 0; v < n; ++v) {
        const DualQuat& first = palette[mesh.joints[v][0]];
        Quat r{0, 0, 0, 0}, d{0, 0, 0, 0};
        for (int k = 0; k < 4; ++k) {
            const float w = mesh.weights[v][k];
            if (w <= 0.0f) {
                continue;
            }
            const DualQuat& q = palette[mesh.joints[v][k]];
            const float s = dot(q.real, first.real) < 0.0f ? -w : w;
            r = {r.x + q.real.x * s, r.y + q.real.y * s, r.z + q.real.z * s, r.w + q.real.w * s};
            d = {d.x + q.dual.x * s, d.y + q.dual.y * s, d.z + q.dual.z * s, d.w + q.dual.w * s};
        }
        Quat rot;
        Vec3 t;
        fromDualQuat(DualQuat{r, d}, rot, t);
        outPositions[v] = rotate(rot, mesh.positions[v]) + t;
        if (v < outNormals.size()) {
            outNormals[v] = rotate(rot, mesh.normals[v]);
        }
    }
}

void skinLinear(const SkinnedMesh& mesh, std::span<const Mat3x4> palette, std::span<Vec3> outPositions,
                std::span<Vec3> outNormals) {
    const cysokl::usize n = mesh.positions.size() < outPositions.size() ? mesh.positions.size() : outPositions.size();
    for (cysokl::usize v = 0; v < n; ++v) {
        Vec3 p{}, nn{};
        for (int k = 0; k < 4; ++k) {
            const float w = mesh.weights[v][k];
            if (w <= 0.0f) {
                continue;
            }
            const Mat3x4& m = palette[mesh.joints[v][k]];
            p += transformPoint(m, mesh.positions[v]) * w;
            nn += transformVector(m, mesh.normals[v]) * w;
        }
        outPositions[v] = p;
        if (v < outNormals.size()) {
            outNormals[v] = normalize(nn, {0, 1, 0});
        }
    }
}

void buildDualQuatPalette(std::span<const Mat3x4> model, std::span<const Mat3x4> inverseBind, std::span<DualQuat> out) {
    const cysokl::usize n = model.size() < out.size() ? model.size() : out.size();
    for (cysokl::usize i = 0; i < n; ++i) {
        const Mat3x4 skin = mul(model[i], inverseBind[i]);
        out[i] = toDualQuat(quatFromMat3x4(skin), translationOf(skin));
    }
}

}  // namespace cykine
