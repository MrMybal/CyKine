// CyKine — CPU reference skinning.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/tiers/Skinning.h"
#include "core/Trace.h"

#include <cyskalyr/core/Math.h>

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
        if (cyskalyr::abs(sum - 1.0f) > 1.0e-3f) {
            return Status::InvalidArgument;
        }
    }
    return Status::Ok;
}

std::vector<gpu::GpuSkinInfluence> SkinnedMesh::packInfluences() const {
    std::vector<gpu::GpuSkinInfluence> out(positions.size());
    auto unorm16 = [](float w) { return static_cast<cysokl::u32>(cyskalyr::clamp(w, 0.0f, 1.0f) * 65535.0f + 0.5f); };
    for (cysokl::usize v = 0; v < positions.size(); ++v) {
        out[v].joints01 = static_cast<cysokl::u32>(joints[v][0]) | (static_cast<cysokl::u32>(joints[v][1]) << 16);
        out[v].joints23 = static_cast<cysokl::u32>(joints[v][2]) | (static_cast<cysokl::u32>(joints[v][3]) << 16);
        out[v].weights01 = unorm16(weights[v][0]) | (unorm16(weights[v][1]) << 16);
        out[v].weights23 = unorm16(weights[v][2]) | (unorm16(weights[v][3]) << 16);
    }
    return out;
}

void skinDualQuat(const SkinnedMesh& mesh, std::span<const cyskalyr::DualQuat> palette, std::span<cyskalyr::Vec3> outPositions,
                  std::span<cyskalyr::Vec3> outNormals) {
    CYKINE_TRACE_SCOPE("CyKine.skinDualQuat");
    const cysokl::usize n = mesh.positions.size() < outPositions.size() ? mesh.positions.size() : outPositions.size();
    for (cysokl::usize v = 0; v < n; ++v) {
        const cyskalyr::DualQuat& first = palette[mesh.joints[v][0]];
        cyskalyr::DualQuat sum = cyskalyr::DualQuat::zero();
        for (int k = 0; k < 4; ++k) {
            const float w = mesh.weights[v][k];
            if (w <= 0.0f) {
                continue;
            }
            // Weighted sum in the hemisphere of the first influence.
            sum = cyskalyr::accumulate(sum, palette[mesh.joints[v][k]], w, first);
        }
        cyskalyr::Quat rot;
        cyskalyr::Vec3 t;
        fromDualQuat(sum, rot, t);
        outPositions[v] = rotate(rot, mesh.positions[v]) + t;
        if (v < outNormals.size()) {
            outNormals[v] = rotate(rot, mesh.normals[v]);
        }
    }
}

void skinLinear(const SkinnedMesh& mesh, std::span<const cyskalyr::Mat3x4> palette, std::span<cyskalyr::Vec3> outPositions,
                std::span<cyskalyr::Vec3> outNormals) {
    CYKINE_TRACE_SCOPE("CyKine.skinLinear");
    const cysokl::usize n = mesh.positions.size() < outPositions.size() ? mesh.positions.size() : outPositions.size();
    for (cysokl::usize v = 0; v < n; ++v) {
        cyskalyr::Vec3 p{}, nn{};
        for (int k = 0; k < 4; ++k) {
            const float w = mesh.weights[v][k];
            if (w <= 0.0f) {
                continue;
            }
            const cyskalyr::Mat3x4& m = palette[mesh.joints[v][k]];
            p += transformPoint(m, mesh.positions[v]) * w;
            nn += transformVector(m, mesh.normals[v]) * w;
        }
        outPositions[v] = p;
        if (v < outNormals.size()) {
            outNormals[v] = cyskalyr::normalizeOr(nn, cyskalyr::Vec3::up(), kUnitEpsilon);
        }
    }
}

void buildDualQuatPalette(std::span<const cyskalyr::Mat3x4> model, std::span<const cyskalyr::Mat3x4> inverseBind, std::span<cyskalyr::DualQuat> out) {
    const cysokl::usize n = model.size() < out.size() ? model.size() : out.size();
    for (cysokl::usize i = 0; i < n; ++i) {
        const cyskalyr::Mat3x4 skin = (model[i] * inverseBind[i]);
        out[i] = cyskalyr::DualQuat::fromRotationTranslation(cyskalyr::decompose(skin).transform.rotation, skin.translation());
    }
}

}  // namespace cykine
