// CyKine — ACL-style clip compression (static track removal, adaptive
// Smallest-Three rotations, range-reduced translations/scales) with a
// model-space virtual-vertex error verification loop.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstddef>
#include <cysokl/types/Primitives.h>

#include "cykine/clip/AnimClip.h"
#include "cykine/core/Status.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

struct CompressionSettings {
    /// Max model-space error at virtual vertices (cm). Default 0.05 cm (0.5 mm).
    float toleranceMeters = 0.05f;  // cm (the name changes with the API, phase 3)
    /// Minimal virtual vertex distance (shell) for bones without children (cm).
    float virtualVertexDistance = 10.0f;  // cm
    /// Fraction of the tolerance under which a track is considered static.
    float staticThresholdFraction = 0.05f;
    cysokl::u8 minBits = 4;
    cysokl::u8 maxRotationBits = 16;
    cysokl::u8 maxTranslationBits = 20;
    cysokl::u8 curveBits = 16;
    cysokl::u32 maxIterations = 512;
};

struct CompressionReport {
    cysokl::usize rawBytes = 0;
    cysokl::usize compressedBytes = 0;
    float ratio = 0.0f;
    float maxErrorMeters = 0.0f;  // cm, verified at every key frame
    cysokl::u32 worstBone = 0;
    cysokl::u32 iterations = 0;
    cysokl::u32 bindTracks = 0;
    cysokl::u32 constantTracks = 0;
    cysokl::u32 animatedTracks = 0;
    float averageRotationBits = 0.0f;
};

/// Compresses `raw` (tracks in skeleton order). Fails with NotConverged if the
/// tolerance could not be met at the maximal bit widths.
Status compressClip(const Skeleton& skeleton, const RawAnimClip& raw, const CompressionSettings& settings,
                    AnimClip& out, CompressionReport* report = nullptr);

/// Max model-space virtual-vertex error of `clip` versus `raw` over all key frames.
/// Returns +infinity (and worstBone = 0) when `clip` does not match `skeleton` and `raw`
/// (empty clip, failed compression, other bone or frame count).
float measureClipError(const Skeleton& skeleton, const RawAnimClip& raw, const AnimClip& clip,
                       float virtualVertexDistance = 10.0f, cysokl::u32* worstBone = nullptr);

}  // namespace cykine
