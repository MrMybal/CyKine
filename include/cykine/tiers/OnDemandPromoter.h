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

#include <cysokl/types/Primitives.h>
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
    cysokl::u32 lodUpdateInterval = 2;  // CpuSkeletonLod: evaluate 1 frame out of N (URO)
    cysokl::u32 lodLevel = 1;           // skeleton LOD used by CpuSkeletonLod
    bool followDesiredTiers = false; // apply AnimTierManager::desiredTier() automatically
    cysokl::u32 maxTransitionsPerFrame = 8;
};

class OnDemandPromoter {
public:
    Status create(AnimTierManager& manager, const Skeleton& skeleton, std::span<const AnimClip* const> clips,
                  const BatAtlas& bat, cysokl::u32 maxCpuRigs, const PromoterSettings& settings = {});

    /// Queues a promotion (GpuVat -> GpuBat, Gpu* -> CPU tiers). Returns false if impossible.
    bool requestPromote(cysokl::u32 agent, AnimTier target);
    /// Queues a demotion (CPU -> Gpu*, GpuBat -> GpuVat).
    bool requestDemote(cysokl::u32 agent, AnimTier target);

    /// Processes requests and evaluates CPU rigs. Call after AnimTierManager::updateTiers(). Zero allocation.
    void update(float dt);

    cysokl::i32 slotOf(cysokl::u32 agent) const;
    const LocalPose& slotPose(cysokl::u32 slot) const { return slots_[slot].pose; }
    const ModelPose& slotModel(cysokl::u32 slot) const { return slots_[slot].model; }
    const SkinPalette& slotPalette(cysokl::u32 slot) const { return slots_[slot].palette; }
    std::span<const cyskalyr::DualQuat> slotDualQuats(cysokl::u32 slot) const { return slots_[slot].dq.span(); }
    bool slotDemoting(cysokl::u32 slot) const { return slots_[slot].demoting; }
    cysokl::u32 activeRigCount() const { return activeRigs_; }
    cysokl::u32 pendingCount() const { return pendingCount_; }

    /// BAT pose of a driver as a local pose (reference decode + inverse FK). Zero allocation.
    void decodeBatPose(const gpu::GpuAnimDriver& driver, LocalPose& out, ModelPose& scratchModel) const;

private:
    struct Slot {
        cysokl::i32 agent = -1;
        AnimTier tier = AnimTier::FullPhysicalRig;
        LocalPose pose;
        LocalPose target;
        LocalPose sampleB;
        ModelPose model;
        SkinPalette palette;
        AlignedArray<cyskalyr::DualQuat> dq;
        Inertializer inertializer;
        ClipSampler sampler;
        bool demoting = false;
        AnimTier demoteTarget = AnimTier::GpuBat;
        cysokl::u32 uroCounter = 0;
    };
    struct Request {
        cysokl::u32 agent = 0;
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
    std::vector<cysokl::i32> slotOfAgent_;
    std::vector<Request> pending_;
    std::vector<cysokl::u8> fresh_;
    cysokl::u32 pendingCount_ = 0;
    cysokl::u32 activeRigs_ = 0;
    mutable AlignedArray<cyskalyr::DualQuat> scratchDq_;
    mutable ModelPose scratchModel_;
    LocalPose scratchPose_;
};

}  // namespace cykine
