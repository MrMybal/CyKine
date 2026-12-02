// CyKine — On-demand tier promotion / demotion.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/tiers/OnDemandPromoter.h"
#include "core/Trace.h"

#include <cmath>

#include "cykine/tiers/Skinning.h"

namespace cykine {
namespace {

constexpr cysokl::u32 kMaxPending = 512;

inline bool isCpu(AnimTier t) { return t == AnimTier::FullPhysicalRig || t == AnimTier::CpuSkeletonLod; }

}  // namespace

Status OnDemandPromoter::create(AnimTierManager& manager, const Skeleton& skeleton, std::span<const AnimClip* const> clips,
                                const BatAtlas& bat, cysokl::u32 maxCpuRigs, const PromoterSettings& settings) {
    if (bat.boneCount() != skeleton.boneCount() || clips.size() != bat.clipCount() || maxCpuRigs == 0) {
        return Status::InvalidArgument;
    }
    for (cysokl::u32 c = 0; c < clips.size(); ++c) {
        if (clips[c] == nullptr || clips[c]->boneCount() != skeleton.boneCount()) {
            return Status::InvalidArgument;
        }
    }
    manager_ = &manager;
    skeleton_ = &skeleton;
    bat_ = &bat;
    clips_.assign(clips.begin(), clips.end());
    settings_ = settings;
    settings_.lodUpdateInterval = settings.lodUpdateInterval == 0 ? 1 : settings.lodUpdateInterval;
    slots_.resize(maxCpuRigs);
    Status s = Status::Ok;
    for (Slot& slot : slots_) {
        if (failed(s = slot.pose.create(skeleton)) || failed(s = slot.target.create(skeleton)) ||
            failed(s = slot.sampleB.create(skeleton)) || failed(s = slot.model.create(skeleton)) ||
            failed(s = slot.palette.create(skeleton)) || failed(s = slot.inertializer.create(skeleton.boneCount())) ||
            failed(s = slot.sampler.create(skeleton))) {
            return s;
        }
        if (!slot.dq.resize(skeleton.boneCount())) {
            return Status::OutOfMemory;
        }
        slot.agent = -1;
    }
    slotOfAgent_.assign(manager.capacity(), -1);
    pending_.assign(kMaxPending, Request{});
    fresh_.assign(maxCpuRigs, 0);
    pendingCount_ = 0;
    activeRigs_ = 0;
    if (!scratchDq_.resize(skeleton.boneCount())) {
        return Status::OutOfMemory;
    }
    if (failed(s = scratchModel_.create(skeleton)) || failed(s = scratchPose_.create(skeleton))) {
        return s;
    }
    return Status::Ok;
}

bool OnDemandPromoter::requestPromote(cysokl::u32 agent, AnimTier target) {
    if (!manager_->alive(agent) || static_cast<cysokl::u8>(target) >= static_cast<cysokl::u8>(manager_->tier(agent)) ||
        pendingCount_ >= kMaxPending) {
        return false;
    }
    pending_[pendingCount_++] = {agent, target};
    return true;
}

bool OnDemandPromoter::requestDemote(cysokl::u32 agent, AnimTier target) {
    if (!manager_->alive(agent) || static_cast<cysokl::u8>(target) <= static_cast<cysokl::u8>(manager_->tier(agent)) ||
        pendingCount_ >= kMaxPending) {
        return false;
    }
    pending_[pendingCount_++] = {agent, target};
    return true;
}

cysokl::i32 OnDemandPromoter::slotOf(cysokl::u32 agent) const {
    return agent < slotOfAgent_.size() ? slotOfAgent_[agent] : -1;
}

void OnDemandPromoter::decodeBatPose(const gpu::GpuAnimDriver& driver, LocalPose& out, ModelPose& model) const {
    bat_->evaluatePalette(driver, scratchDq_.span());
    for (cysokl::u32 b = 0; b < skeleton_->boneCount(); ++b) {
        cyskalyr::Quat r;
        cyskalyr::Vec3 t;
        fromDualQuat(scratchDq_[b], r, t);
        model[b] = (((cyskalyr::Transform{t, r, {1, 1, 1}}).toMat3x4()) * (skeleton_->bindModel(b)));
    }
    modelToLocal(*skeleton_, model, out);
}

void OnDemandPromoter::sampleCpuTarget(Slot& slot, const gpu::GpuAnimDriver& d) {
    const AnimClip& a = *clips_[d.clipA];
    slot.sampler.sample(a, d.timeA * a.duration(), slot.target, true);
    if (d.blendAlpha > 0.0f) {
        const AnimClip& b = *clips_[d.clipB];
        slot.sampler.sample(b, d.timeB * b.duration(), slot.sampleB, true);
        blendPoses(slot.target, slot.sampleB, d.blendAlpha, slot.target);
    }
}

void OnDemandPromoter::finalize(Slot& slot) {
    const cysokl::u32 lod = slot.tier == AnimTier::CpuSkeletonLod ? settings_.lodLevel : 0u;
    localToModel(*skeleton_, slot.pose, slot.model, lod);
    buildSkinPalette(*skeleton_, slot.model, slot.palette);
    buildDualQuatPalette(slot.model.span(), skeleton_->inverseBindModels(), slot.dq.span());
}

void OnDemandPromoter::process(const Request& r) {
    if (!manager_->alive(r.agent)) {
        return;
    }
    const AnimTier cur = manager_->tier(r.agent);
    const gpu::GpuAnimDriver& driver = manager_->driver(r.agent);
    if (!isCpu(cur) && !isCpu(r.target)) {
        manager_->setTier(r.agent, r.target);  // VAT <-> BAT: same driver, flag switch
        return;
    }
    if (isCpu(cur) && isCpu(r.target)) {
        const cysokl::i32 s = slotOfAgent_[r.agent];
        if (s >= 0) {
            slots_[static_cast<cysokl::u32>(s)].tier = r.target;
        }
        manager_->setTier(r.agent, r.target);
        return;
    }
    if (!isCpu(cur)) {
        // GPU -> CPU promotion: find a free slot.
        cysokl::i32 free = -1;
        for (cysokl::u32 i = 0; i < slots_.size(); ++i) {
            if (slots_[i].agent < 0) {
                free = static_cast<cysokl::i32>(i);
                break;
            }
        }
        if (free < 0) {
            return;  // no CPU rig available: stays on the GPU
        }
        Slot& slot = slots_[static_cast<cysokl::u32>(free)];
        slot.agent = static_cast<cysokl::i32>(r.agent);
        slot.tier = r.target;
        slot.demoting = false;
        slot.uroCounter = 0;
        sampleCpuTarget(slot, driver);
        decodeBatPose(driver, slot.pose, slot.model);  // exactly what the GPU displayed
        slot.inertializer.startFromPose(slot.pose, slot.target, settings_.promoteBlendTime);
        slot.inertializer.apply(slot.target, 0.0f, slot.pose);  // == BAT pose
        finalize(slot);
        slotOfAgent_[r.agent] = free;
        ++activeRigs_;
        manager_->setTier(r.agent, r.target);
        return;
    }
    // CPU -> GPU demotion: converge toward the BAT pose of the driver.
    const cysokl::i32 s = slotOfAgent_[r.agent];
    if (s < 0) {
        manager_->setTier(r.agent, r.target);
        return;
    }
    Slot& slot = slots_[static_cast<cysokl::u32>(s)];
    slot.demoting = true;
    slot.demoteTarget = r.target;
    decodeBatPose(driver, slot.target, scratchModel_);
    slot.inertializer.startFromPose(slot.pose, slot.target, settings_.demoteBlendTime);
}

void OnDemandPromoter::update(float dt) {
    CYKINE_TRACE_SCOPE("CyKine.OnDemandPromoter::update");
    if (settings_.followDesiredTiers) {
        cysokl::u32 queued = 0;
        for (cysokl::u32 a = 0; a < manager_->capacity() && queued < settings_.maxTransitionsPerFrame; ++a) {
            if (!manager_->alive(a) || manager_->desiredTier(a) == manager_->tier(a)) {
                continue;
            }
            const cysokl::i32 s = slotOfAgent_[a];
            if (s >= 0 && slots_[static_cast<cysokl::u32>(s)].demoting) {
                continue;
            }
            const bool ok = static_cast<cysokl::u8>(manager_->desiredTier(a)) < static_cast<cysokl::u8>(manager_->tier(a))
                                ? requestPromote(a, manager_->desiredTier(a))
                                : requestDemote(a, manager_->desiredTier(a));
            queued += ok ? 1u : 0u;
        }
    }
    // Slots promoted during this update are already displaying the BAT pose: skip their evaluation.
    for (cysokl::u8& f : fresh_) {
        f = 0;
    }
    for (cysokl::u32 i = 0; i < pendingCount_; ++i) {
        const cysokl::i32 before = slotOfAgent_[pending_[i].agent];
        process(pending_[i]);
        const cysokl::i32 after = slotOfAgent_[pending_[i].agent];
        if (before < 0 && after >= 0) {
            fresh_[static_cast<cysokl::u32>(after)] = 1;
        }
    }
    pendingCount_ = 0;
    for (cysokl::u32 i = 0; i < slots_.size(); ++i) {
        Slot& slot = slots_[i];
        if (slot.agent < 0 || fresh_[i] != 0) {
            continue;
        }
        const cysokl::u32 agent = static_cast<cysokl::u32>(slot.agent);
        const gpu::GpuAnimDriver& driver = manager_->driver(agent);
        if (slot.demoting) {
            decodeBatPose(driver, slot.target, scratchModel_);
            slot.inertializer.apply(slot.target, dt, slot.pose);
            finalize(slot);
            if (!slot.inertializer.active()) {
                // The CPU pose now equals the BAT pose: hand the agent back to the GPU.
                manager_->setTier(agent, slot.demoteTarget);
                slotOfAgent_[agent] = -1;
                slot.agent = -1;
                --activeRigs_;
            }
            continue;
        }
        if (slot.tier == AnimTier::CpuSkeletonLod) {
            // URO: full evaluation 1 frame out of N, interpolation toward it in between.
            const cysokl::u32 n = settings_.lodUpdateInterval;
            const cysokl::u32 phase = slot.uroCounter % n;
            ++slot.uroCounter;
            if (phase == 0) {
                sampleCpuTarget(slot, driver);
            }
            scratchPose_.copyFrom(slot.target);
            slot.inertializer.apply(scratchPose_, dt, scratchPose_);
            blendPoses(slot.pose, scratchPose_, 1.0f / static_cast<float>(n - phase), slot.pose);
        } else {
            sampleCpuTarget(slot, driver);
            slot.inertializer.apply(slot.target, dt, slot.pose);
        }
        finalize(slot);
    }
}

}  // namespace cykine
