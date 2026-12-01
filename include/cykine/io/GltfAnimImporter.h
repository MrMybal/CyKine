// CyKine — glTF 2.0 / GLB importer (optional target CyKine::Gltf, vendored cgltf MIT):
// skeleton (skin joints + inverse bind matrices), animations resampled to raw
// clips (STEP / LINEAR / CUBICSPLINE), morph target weight curves, skinned mesh
// (positions, normals, JOINTS_0 / WEIGHTS_0) and sparse morph targets.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <string>
#include <vector>

#include "cykine/clip/AnimClip.h"
#include "cykine/core/Status.h"
#include "cykine/rigging/FacialRig.h"
#include "cykine/skeleton/Skeleton.h"
#include "cykine/tiers/Skinning.h"

namespace cykine {

struct GltfImportSettings {
    float sampleRate = 30.0f;     // resampling rate of every animation
    float unitScale = 1.0f;       // metres per unit of the file (0.01 for a file in centimetres); the
                                  // importer then converts metres to the Cyngine frame (cm, kGltfFrame)
    cysokl::u32 skinIndex = 0;       // skin defining the skeleton
    bool importMesh = true;       // first primitive skinned by the skin
    bool importMorphTargets = true;
    RootMotionMode rootMotion = RootMotionMode::None;
    bool loopClips = true;
};

struct GltfImportResult {
    Skeleton skeleton;
    std::vector<RawAnimClip> clips;    // tracks in skeleton (sorted) order
    SkinnedMesh mesh;                  // joints remapped to skeleton indices
    MorphTargetSet morphTargets;
    std::vector<std::string> morphTargetNames;
    std::vector<std::string> warnings;
};

Status importGltfFile(const std::string& path, const GltfImportSettings& settings, GltfImportResult& out);
/// GLB or .gltf JSON with data URIs (external buffers need importGltfFile).
Status importGltfMemory(std::span<const cysokl::u8> bytes, const GltfImportSettings& settings, GltfImportResult& out);

}  // namespace cykine
