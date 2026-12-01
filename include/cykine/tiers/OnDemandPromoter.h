// CyKine — On-demand promotion / demotion between tiers without visual pops.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
//  * GpuVat <-> GpuBat: same driver, same baked frames: flag switch only.
//  * GpuBat / GpuVat -> CPU (FullPhysicalRig / CpuSkeletonLod): a CPU slot is
//    allocated, the exact BAT pose of the current driver is decoded (same math as
//    CyKineBatEval.slang) and seeds an inertializer, so the first CPU frame is the
//    GPU frame; the offset then decays toward the CPU clip evaluation.
//  * CPU -> GpuBat / GpuVat: the CPU rig converges (inertialization) toward the
//    BAT pose of its driver, then the slot is released and the tier switches.
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "cykine/clip/AnimClip.h"
#include "cykine/clip/ClipSampler.h"
#include "cykine/core/Status.h"
#include "cykine/graph/Inertializer.h"
#include "cykine/skeleton/Pose.h"
#include "cykine/tiers/AnimTierManager.h"
#include "cykine/tiers/BatAtlas.h"

namespace cykine {

struct PromoterSettings {
    float promoteBlendTime = 0.3f;
    float demoteBlendTime = 0.35f;
    uint32_t lodUpdateInterval = 2;  // CpuSkeletonLod: evaluate 1 frame out of N (URO)
    uint32_t lodLevel = 1;           // skeleton LOD used by CpuSkeletonLod
    bool followDesiredTiers = false; // apply AnimTierManager::desiredTier() automatically
    uint32_t maxTransitionsPerFrame = 8;
};

class OnDemandPromoter {
public:
    Status create(AnimTierManager& manager, const Skeleton& skeleton, std::span<const AnimClip* const> clips,
                  const BatAtlas& bat, uint32_t maxCpuRigs, const PromoterSettings& settings = {});

    /// Queues a promotion (GpuVat -> GpuBat, Gpu* -> CPU tiers). Returns false if impossible.
    bool requestPromote(uint32_t agent, AnimTier target);
    /// Queues a demotion (CPU -> Gpu*, GpuBat -> GpuVat).
    bool requestDemote(uint32_t agent, AnimTier target);

    /// Processes requests and evaluates CPU rigs. Call after AnimTierManager::updateTiers(). Zero allocation.
    void update(float dt);

    int32_t slotOf(uint32_t agent) const;
    const LocalPose& slotPose(uint32_t slot) const { return slots_[slot].pose; }
    const ModelPose& slotModel(uint32_t slot) const { return slots_[slot].model; }
    const SkinPalette& slotPalette(uint32_t slot) const { return slots_[slot].palette; }
    std::span<const DualQuat> slotDualQuats(uint32_t slot) const { return slots_[slot].dq.span(); }
    bool slotDemoting(uint32_t slot) const { return slots_[slot].demoting; }
    uint32_t activeRigCount() const { return activeRigs_; }
    uint32_t pendingCount() const { return pendingCount_; }

    /// BAT pose of a driver as a local pose (reference decode + inverse FK). Zero allocation.
    void decodeBatPose(const gpu::GpuAnimDriver& driver, LocalPose& out, ModelPose& scratchModel) const;

private:
    struct Slot {
        int32_t agent = -1;
        AnimTier tier = AnimTier::FullPhysicalRig;
        LocalPose pose;
        LocalPose target;
        LocalPose sampleB;
        ModelPose model;
        SkinPalette palette;
        AlignedArray<DualQuat> dq;
        Inertializer inertializer;
        ClipSampler sampler;
        bool demoting = false;
        AnimTier demoteTarget = AnimTier::GpuBat;
        uint32_t uroCounter = 0;
    };
    struct Request {
        uint32_t agent = 0;
        AnimTier target = AnimTier::GpuBat;
    };

    void sampleCpuTarget(Slot& slot, const gpu::GpuAnimDriver& driver);
    void finalize(Slot& slot);
    void process(const Request& r);

    AnimTierManager* manager_ = nullptr;
    const Skeleton* skeleton_ = nullptr;
    const BatAtlas* bat_ = nullptr;
    std::vector<const AnimClip*> clips_;
    PromoterSettings settings_{};
    std::vector<Slot> slots_;
    std::vector<int32_t> slotOfAgent_;
    std::vector<Request> pending_;
    std::vector<uint8_t> fresh_;
    uint32_t pendingCount_ = 0;
    uint32_t activeRigs_ = 0;
    mutable AlignedArray<DualQuat> scratchDq_;
    mutable ModelPose scratchModel_;
    LocalPose scratchPose_;
};

}  // namespace cykine
