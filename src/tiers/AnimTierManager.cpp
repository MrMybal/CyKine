// CyKine — 4-tier manager.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/tiers/AnimTierManager.h"
#include "core/Trace.h"

#include <cyskalyr/core/Math.h>

#include "simd/SimdKernels.h"

namespace cykine {
namespace {
CYKINE_TRACE_VALUE(kTierAgents, "CyKine.TierAgents", "agents", UInt64);
}  // namespace

const char* toString(AnimTier tier) {
    switch (tier) {
        case AnimTier::FullPhysicalRig: return "FullPhysicalRig";
        case AnimTier::CpuSkeletonLod: return "CpuSkeletonLod";
        case AnimTier::GpuBat: return "GpuBat";
        case AnimTier::GpuVat: return "GpuVat";
    }
    return "Unknown";
}

Status AnimTierManager::create(cysokl::u32 maxAgents, std::span<const float> clipDurations, const TierSettings& settings) {
    if (maxAgents == 0 || clipDurations.empty()) {
        return Status::InvalidArgument;
    }
    for (const float d : clipDurations) {
        if (!(d > 0.0f)) {
            return Status::InvalidArgument;
        }
    }
    settings_ = settings;
    capacity_ = maxAgents;
    stride_ = roundUp(maxAgents, 16);
    clipDurations_.assign(clipDurations.begin(), clipDurations.end());
    bool ok = true;
    for (AlignedArray<float>* a : {&timeA_, &timeB_, &rateA_, &rateB_, &loopA_, &loopB_, &alpha_, &alphaRate_, &zeroMask_,
                                   &posX_, &posY_, &posZ_, &speed_}) {
        ok &= a->resize(stride_);
        a->fill(0.0f);
    }
    for (AlignedArray<cysokl::u32>* a : {&clipA_, &clipB_, &atlas_, &custom_, &freeList_, &fading_}) {
        ok &= a->resize(stride_);
        a->fill(0u);
    }
    for (AlignedArray<cysokl::u8>* a : {&tier_, &desired_, &active_, &inFading_}) {
        ok &= a->resize(stride_);
        a->fill(0u);
    }
    ok &= drivers_.resize(stride_);
    if (!ok) {
        return Status::OutOfMemory;
    }
    drivers_.fill(gpu::GpuAnimDriver{0, 0.0f, 0, 0.0f, 0.0f, 0, 0, 0});
    freeCount_ = maxAgents;
    for (cysokl::u32 i = 0; i < maxAgents; ++i) {
        freeList_[i] = maxAgents - 1 - i;
    }
    agentCount_ = 0;
    fadingCount_ = 0;
    sliceCursor_ = 0;
    tierCounts_[0] = tierCounts_[1] = tierCounts_[2] = tierCounts_[3] = 0;
    return Status::Ok;
}

void AnimTierManager::addFading(cysokl::u32 a) {
    if (inFading_[a] == 0) {
        inFading_[a] = 1;
        fading_[fadingCount_++] = a;
    }
}

float AnimTierManager::rateFor(cysokl::u32 clip, float speed) const {
    return speed / clipDurations_[clip < clipDurations_.size() ? clip : 0];
}

cysokl::i32 AnimTierManager::addAgent(const AgentDesc& d) {
    if (freeCount_ == 0 || d.clip >= clipDurations_.size()) {
        return -1;
    }
    const cysokl::u32 a = freeList_[--freeCount_];
    active_[a] = 1;
    clipA_[a] = clipB_[a] = d.clip;
    timeA_[a] = timeB_[a] = cyskalyr::clamp(d.startTime, 0.0f, 1.0f);
    speed_[a] = d.speed;
    rateA_[a] = rateB_[a] = rateFor(d.clip, d.speed);
    loopA_[a] = loopB_[a] = d.loop ? 1.0f : 0.0f;
    alpha_[a] = 0.0f;
    alphaRate_[a] = 0.0f;
    atlas_[a] = d.atlasId;
    custom_[a] = d.customData;
    posX_[a] = d.position.x;
    posY_[a] = d.position.y;
    posZ_[a] = d.position.z;
    tier_[a] = desired_[a] = static_cast<cysokl::u8>(d.tier);
    countTier(tier_[a], +1);
    ++agentCount_;
    writeDriver(a);
    return static_cast<cysokl::i32>(a);
}

void AnimTierManager::removeAgent(cysokl::u32 a) {
    if (!alive(a)) {
        return;
    }
    active_[a] = 0;
    countTier(tier_[a], -1);
    rateA_[a] = rateB_[a] = alphaRate_[a] = 0.0f;
    freeList_[freeCount_++] = a;
    --agentCount_;
    writeDriver(a);
}

void AnimTierManager::play(cysokl::u32 a, cysokl::u32 clip, float fade, bool loop) {
    if (!alive(a) || clip >= clipDurations_.size()) {
        return;
    }
    if (alpha_[a] > 0.0f) {
        // Collapse a running crossfade onto its dominant side.
        if (alpha_[a] >= 0.5f) {
            clipA_[a] = clipB_[a];
            timeA_[a] = timeB_[a];
            rateA_[a] = rateB_[a];
            loopA_[a] = loopB_[a];
        }
        alpha_[a] = 0.0f;
        alphaRate_[a] = 0.0f;
    }
    if (fade <= 0.0f) {
        clipA_[a] = clipB_[a] = clip;
        timeA_[a] = timeB_[a] = 0.0f;
        rateA_[a] = rateB_[a] = rateFor(clip, speed_[a]);
        loopA_[a] = loopB_[a] = loop ? 1.0f : 0.0f;
    } else {
        clipB_[a] = clip;
        timeB_[a] = 0.0f;
        rateB_[a] = rateFor(clip, speed_[a]);
        loopB_[a] = loop ? 1.0f : 0.0f;
        alphaRate_[a] = 1.0f / fade;
        addFading(a);
    }
    writeDriver(a);
}

void AnimTierManager::setSpeed(cysokl::u32 a, float speed) {
    if (!alive(a)) {
        return;
    }
    speed_[a] = speed;
    rateA_[a] = rateFor(clipA_[a], speed);
    rateB_[a] = rateFor(clipB_[a], speed);
}

void AnimTierManager::setPosition(cysokl::u32 a, cyskalyr::Vec3 p) {
    posX_[a] = p.x;
    posY_[a] = p.y;
    posZ_[a] = p.z;
}

void AnimTierManager::setTier(cysokl::u32 a, AnimTier tier) {
    if (active_[a] != 0) {
        countTier(tier_[a], -1);
        countTier(static_cast<cysokl::u8>(tier), +1);
    }
    tier_[a] = static_cast<cysokl::u8>(tier);
    writeDriver(a);
}

void AnimTierManager::writeDriver(cysokl::u32 a) {
    gpu::GpuAnimDriver& d = drivers_[a];
    d.clipA = clipA_[a];
    d.timeA = timeA_[a];
    d.clipB = alpha_[a] > 0.0f || alphaRate_[a] > 0.0f ? clipB_[a] : clipA_[a];
    d.timeB = alpha_[a] > 0.0f || alphaRate_[a] > 0.0f ? timeB_[a] : timeA_[a];
    d.blendAlpha = alpha_[a];
    d.atlasId = atlas_[a];
    d.customData = custom_[a];
    cysokl::u32 flags = static_cast<cysokl::u32>(tier_[a]) & gpu::kDriverTierMask;
    const bool fading = alpha_[a] > 0.0f || alphaRate_[a] > 0.0f;
    if (tier_[a] == static_cast<cysokl::u8>(AnimTier::GpuVat) && fading) {
        // VAT only plays single clips: crossfades are rendered by the BAT path (same driver).
        flags = gpu::kDriverTierGpuBat | gpu::kDriverFlagVatViaBat;
    }
    flags |= loopA_[a] != 0.0f ? gpu::kDriverFlagLoopA : 0u;
    flags |= loopB_[a] != 0.0f ? gpu::kDriverFlagLoopB : 0u;
    flags |= active_[a] != 0 ? gpu::kDriverFlagActive : 0u;
    d.flags = flags;
}

void AnimTierManager::updateTiers(float dt, cyskalyr::Vec3 cam) {
    CYKINE_TRACE_SCOPE("CyKine.AnimTierManager::updateTiers");
    CYKINE_TRACE_SET(kTierAgents, agentCount_);
    // 1. Every timer / crossfade weight in three SIMD passes.
    const simd::SimdKernels& k = simd::activeKernels();
    k.advanceNormalizedTimes(timeA_.data(), rateA_.data(), loopA_.data(), stride_, dt);
    k.advanceNormalizedTimes(timeB_.data(), rateB_.data(), loopB_.data(), stride_, dt);
    k.advanceNormalizedTimes(alpha_.data(), alphaRate_.data(), zeroMask_.data(), stride_, dt);
    // 2. Crossfades: only the compact list of fading agents.
    for (cysokl::u32 i = 0; i < fadingCount_;) {
        const cysokl::u32 a = fading_[i];
        if (active_[a] != 0 && alpha_[a] < 1.0f && alphaRate_[a] > 0.0f) {
            ++i;
            continue;
        }
        if (active_[a] != 0 && alpha_[a] >= 1.0f) {  // finished: B becomes A
            clipA_[a] = clipB_[a];
            timeA_[a] = timeB_[a];
            rateA_[a] = rateB_[a];
            loopA_[a] = loopB_[a];
        }
        alpha_[a] = 0.0f;
        alphaRate_[a] = 0.0f;
        inFading_[a] = 0;
        fading_[i] = fading_[--fadingCount_];
        writeDriver(a);
    }
    for (cysokl::u32 i = 0; i < fadingCount_; ++i) {
        writeDriver(fading_[i]);
    }
    // 3. Hot driver fields (times) for everyone.
    gpu::GpuAnimDriver* drivers = drivers_.data();
    const float* ta = timeA_.data();
    const float* tb = timeB_.data();
    for (cysokl::u32 a = 0; a < capacity_; ++a) {
        drivers[a].timeA = ta[a];
        drivers[a].timeB = inFading_[a] != 0 ? tb[a] : ta[a];
    }
    for (cysokl::u32 i = 0; i < fadingCount_; ++i) {
        drivers[fading_[i]].blendAlpha = alpha_[fading_[i]];
    }
    // 4. Desired tiers by camera distance, amortized over `tierUpdateSlices` frames.
    const cysokl::u32 slices = settings_.tierUpdateSlices == 0 ? 1u : settings_.tierUpdateSlices;
    const cysokl::u32 chunk = (capacity_ + slices - 1) / slices;
    const cysokl::u32 begin = sliceCursor_ * chunk;
    const cysokl::u32 end = begin + chunk < capacity_ ? begin + chunk : capacity_;
    sliceCursor_ = (sliceCursor_ + 1) % slices;
    const float h = settings_.hysteresis;
    const float t0 = settings_.fullRigDistance, t1 = settings_.cpuLodDistance, t2 = settings_.batDistance;
    auto bandOf = [&](float d) -> cysokl::u8 { return d < t0 ? 0 : (d < t1 ? 1 : (d < t2 ? 2 : 3)); };
    for (cysokl::u32 a = begin; a < end; ++a) {
        if (active_[a] == 0) {
            continue;
        }
        const float dx = posX_[a] - cam.x, dy = posY_[a] - cam.y, dz = posZ_[a] - cam.z;
        const float dist = cyskalyr::sqrt(dx * dx + dy * dy + dz * dz);
        const cysokl::u8 cur = desired_[a];
        const cysokl::u8 raw = bandOf(dist);
        if (raw != cur) {
            const float bias = raw > cur ? -h : h;  // leaving a band must cross the threshold by h
            desired_[a] = bandOf(dist + bias) == raw ? raw : cur;
        }
    }
}

void AnimTierManager::refreshDesiredTiers(cyskalyr::Vec3 cam) {
    const cysokl::u32 saved = settings_.tierUpdateSlices;
    settings_.tierUpdateSlices = 1;
    const cysokl::u32 cursor = sliceCursor_;
    sliceCursor_ = 0;
    updateTiers(0.0f, cam);
    sliceCursor_ = cursor;
    settings_.tierUpdateSlices = saved;
}

}  // namespace cykine
