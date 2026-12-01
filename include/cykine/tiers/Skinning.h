// CyKine — CPU reference skinning (dual quaternion + linear blend), bit-for-bit
// the same math as CyKineSkinning.slang. Used by the BAT/VAT baker and tests.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <array>
#include <cysokl/types/Primitives.h>
#include <span>
#include <vector>

#include "cykine/core/Status.h"
#include "cykine/core/Types.h"
#include "cykine/shared/GpuSkinPalette.h"

namespace cykine {

struct SkinnedMesh {
    std::vector<cyskalyr::Vec3> positions;  // bind (rest) pose, model space
    std::vector<cyskalyr::Vec3> normals;
    std::vector<std::array<cysokl::u16, 4>> joints;
    std::vector<std::array<float, 4>> weights;  // normalized (sum = 1)

    cysokl::u32 vertexCount() const { return static_cast<cysokl::u32>(positions.size()); }
    Status validate(cysokl::u32 boneCount) const;
    /// GPU influence stream (4 x uint16 joints + 4 x unorm16 weights).
    std::vector<gpu::GpuSkinInfluence> packInfluences() const;
};

/// Dual quaternion linear blending (DLB) skinning. Zero allocation.
void skinDualQuat(const SkinnedMesh& mesh, std::span<const cyskalyr::DualQuat> palette, std::span<cyskalyr::Vec3> outPositions,
                  std::span<cyskalyr::Vec3> outNormals);
/// Linear blend skinning with cyskalyr::Mat3x4 palette. Zero allocation.
void skinLinear(const SkinnedMesh& mesh, std::span<const cyskalyr::Mat3x4> palette, std::span<cyskalyr::Vec3> outPositions,
                std::span<cyskalyr::Vec3> outNormals);

/// Skinning dual quaternions from a model pose (model * inverseBind).
void buildDualQuatPalette(std::span<const cyskalyr::Mat3x4> model, std::span<const cyskalyr::Mat3x4> inverseBind, std::span<cyskalyr::DualQuat> out);

}  // namespace cykine
