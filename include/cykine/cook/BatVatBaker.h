// CyKine — Automatic baking of GPU BAT (bone poses) and VAT (vertex deltas)
// atlases from the very same compressed CyKine clips used by the CPU rigs.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Adaptive rate: between two baked frames the BAT path interpolates dual
// quaternions while the VAT path interpolates vertices. The baker raises the
// sample rate of each clip until both interpolations differ by less than
// `interpolationTolerance`, so promotions GpuVat <-> GpuBat stay seamless.
#pragma once

#include <cstddef>
#include <cysokl/types/Primitives.h>
#include <span>

#include "cykine/clip/AnimClip.h"
#include "cykine/core/Status.h"
#include "cykine/skeleton/Skeleton.h"
#include "cykine/tiers/BatAtlas.h"
#include "cykine/tiers/Skinning.h"
#include "cykine/tiers/VatAtlas.h"

namespace cykine {

struct BatVatBakeSettings {
    float sampleRate = 30.0f;               // base frames per second (first and last frame inclusive)
    bool adaptiveRate = true;               // raise the rate of fast clips (see header comment)
    float maxSampleRate = 240.0f;
    float interpolationTolerance = 0.0005f; // meters (VAT vertex lerp vs BAT dual quaternion lerp)
};

struct BakeReport {
    cysokl::usize gpuBytes = 0;
    cysokl::u32 totalFrames = 0;
    float maxQuantizationError = 0.0f;   // meters (joint positions for BAT, vertices for VAT)
    float maxInterpolationError = 0.0f;  // meters, BAT vs VAT between baked frames (unquantized)
    float maxSampleRate = 0.0f;          // highest per-clip rate selected
};

/// BAT records = skinning dual quaternions sampled from the CPU clips (root motion removed).
/// `mesh` (optional) drives the adaptive rate check; bone virtual vertices are used otherwise.
Status bakeBatAtlas(const Skeleton& skeleton, std::span<const AnimClip* const> clips, const BatVatBakeSettings& settings,
                    BatAtlas& out, BakeReport* report = nullptr, const SkinnedMesh* mesh = nullptr);

/// VAT records = mesh skinned with the *decoded* BAT records (same frames, same clip table),
/// so VAT and BAT display the same shape for the same GpuAnimDriver.
Status bakeVatAtlas(const SkinnedMesh& mesh, const BatAtlas& bat, VatAtlas& out, BakeReport* report = nullptr);

}  // namespace cykine
