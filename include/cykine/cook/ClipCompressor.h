// CyKine — ACL-style clip compression (static track removal, adaptive
// Smallest-Three rotations, range-reduced translations/scales) with a
// model-space virtual-vertex error verification loop.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstddef>
#include <cstdint>

#include "cykine/clip/AnimClip.h"
#include "cykine/core/Status.h"
#include "cykine/skeleton/Skeleton.h"

namespace cykine {

struct CompressionSettings {
    /// Max model-space error at virtual vertices (meters). Default 0.5 mm.
    float toleranceMeters = 0.0005f;
    /// Minimal virtual vertex distance (shell) for bones without children (meters).
    float virtualVertexDistance = 0.10f;
    /// Fraction of the tolerance under which a track is considered static.
    float staticThresholdFraction = 0.05f;
    uint8_t minBits = 4;
    uint8_t maxRotationBits = 16;
    uint8_t maxTranslationBits = 20;
    uint8_t curveBits = 16;
    uint32_t maxIterations = 512;
};

struct CompressionReport {
    size_t rawBytes = 0;
    size_t compressedBytes = 0;
    float ratio = 0.0f;
    float maxErrorMeters = 0.0f;  // verified at every key frame
    uint32_t worstBone = 0;
    uint32_t iterations = 0;
    uint32_t bindTracks = 0;
    uint32_t constantTracks = 0;
    uint32_t animatedTracks = 0;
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
                       float virtualVertexDistance = 0.10f, uint32_t* worstBone = nullptr);

}  // namespace cykine
