// CyKine — Compiled flat animation graph (cache-friendly node array) and its
// per-character instance (zero allocation in update() / evaluate()).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <string>
#include <vector>

#include "cykine/clip/AnimClip.h"
#include "cykine/clip/AnimNotifies.h"
#include "cykine/clip/ClipSampler.h"
#include "cykine/graph/BlendSpace.h"
#include "cykine/graph/Blending.h"
#include "cykine/graph/Inertializer.h"
#include "cykine/graph/StateMachine.h"
#include "cykine/skeleton/Pose.h"

namespace cykine {

enum class NodeType : cysokl::u8 {
    Clip = 0,        // plays `clip`
    BlendSpace1D,    // resource = blend space index, param = x
    BlendSpace2D,    // resource = blend space index, param = x, paramY = y
    Blend2,          // inputA / inputB, param (or constantWeight) = alpha
    Layered,         // inputA = base, inputB = layer, resource = mask, param = layer weight
    Additive,        // inputA = base, inputB = additive source, clip = reference (bind if invalid), param = weight
    StateMachine,    // resource = state machine index
};

struct NodeDesc {
    NodeType type = NodeType::Clip;
    cysokl::u32 clip = kInvalidIndex;
    cysokl::u32 inputA = kInvalidIndex;
    cysokl::u32 inputB = kInvalidIndex;
    cysokl::u32 param = kInvalidIndex;
    cysokl::u32 paramY = kInvalidIndex;
    cysokl::u32 resource = kInvalidIndex;
    float playRate = 1.0f;
    float constantWeight = 1.0f;
    cysokl::i32 syncGroup = -1;
    bool loop = true;
};

struct AnimGraphDesc {
    std::vector<NodeDesc> nodes;
    cysokl::u32 root = 0;
    std::vector<ParamDesc> params;
    std::vector<BlendSpace1D> blendSpaces1D;
    std::vector<BlendSpace2D> blendSpaces2D;
    std::vector<BoneMask> masks;
    std::vector<StateMachineDesc> stateMachines;
    std::vector<SyncMode> syncGroups;
    InertialCurve inertialCurve = InertialCurve::Quintic;

    Status validate(cysokl::u32 clipCount) const;
};

/// Convenience builder producing an AnimGraphDesc.
class AnimGraphBuilder {
public:
    cysokl::u32 addParam(const std::string& name, ParamType type, float defaultValue = 0.0f);
    cysokl::u32 addSyncGroup(SyncMode mode);
    cysokl::u32 addClip(cysokl::u32 clip, bool loop = true, float playRate = 1.0f, cysokl::i32 syncGroup = -1);
    cysokl::u32 addBlendSpace1D(std::span<const BlendSample> samples, cysokl::u32 paramX, cysokl::i32 syncGroup = -1);
    cysokl::u32 addBlendSpace2D(std::span<const BlendSample> samples, cysokl::u32 paramX, cysokl::u32 paramY,
                             cysokl::i32 syncGroup = -1);
    cysokl::u32 addBlend2(cysokl::u32 a, cysokl::u32 b, cysokl::u32 alphaParam, float constantAlpha = 0.5f);
    cysokl::u32 addLayered(cysokl::u32 base, cysokl::u32 layer, BoneMask mask, cysokl::u32 weightParam = kInvalidIndex);
    cysokl::u32 addAdditive(cysokl::u32 base, cysokl::u32 additive, cysokl::u32 referenceClip, cysokl::u32 weightParam = kInvalidIndex);
    cysokl::u32 addStateMachine(StateMachineDesc desc);
    void setRoot(cysokl::u32 node) { desc_.root = node; }
    AnimGraphDesc& desc() { return desc_; }
    AnimGraphDesc build() const { return desc_; }

private:
    AnimGraphDesc desc_;
};

class AnimGraphInstance {
public:
    Status create(const AnimGraphDesc& desc, const Skeleton& skeleton, std::span<const AnimClip* const> clips,
                  cysokl::u32 maxDepth = 8, cysokl::u32 notifyCapacity = 64);

    ParamTable& params() { return params_; }
    cysokl::i32 findParam(const char* name) const { return params_.find(name); }
    void setFloat(cysokl::u32 param, float v) { params_.set(param, v); }
    void setBool(cysokl::u32 param, bool v) { params_.setBool(param, v); }
    void fireTrigger(cysokl::u32 param) { params_.fire(param); }

    /// Advances time, sync groups, state machines, notifies and root motion.
    void update(float dt);
    /// Evaluates the local pose (with automatic inertialization). Zero allocation.
    void evaluate(LocalPose& out);

    std::span<const NotifyEvent> notifies() const { return notifies_.events(); }
    /// Root motion accumulated by the last update (character space).
    const cyskalyr::Transform& rootMotionDelta() const { return rootMotion_; }
    const StateMachineInstance& stateMachine(cysokl::u32 index) const { return machines_[index]; }
    cysokl::u32 currentState(cysokl::u32 smIndex) const { return machines_[smIndex].currentState(); }
    bool inertializing() const { return inertializer_.active() || pendingInertialization_; }
    float nodeWeight(cysokl::u32 node) const { return nodes_[node].weight; }
    float nodeTime(cysokl::u32 node) const { return nodes_[node].time; }

private:
    struct NodeState {
        float time = 0.0f;
        float prevTime = 0.0f;
        float phase = 0.0f;
        float weight = 0.0f;
        bool wrapped = false;
        bool rootMotion = true;
        cysokl::i32 syncMember = -1;
        cysokl::i32 additiveRef = -1;
        cysokl::u32 blendCount = 0;
        BlendWeight blend[3];
    };

    void updateNode(cysokl::u32 node, float weight, float dt, bool rootMotion);
    void finishClip(cysokl::u32 node, const AnimClip& clip, float weight, bool rootMotion);
    void resetSubtree(cysokl::u32 node);
    float normalizedTime(cysokl::u32 node) const;
    void evalNode(cysokl::u32 node, LocalPose& out, cysokl::u32 depth);
    float paramOr(cysokl::u32 param, float fallback) const {
        return param < params_.size() ? params_.get(param) : fallback;
    }
    void accumulateRootMotion(const cyskalyr::Transform& delta, float weight);

    const AnimGraphDesc* desc_ = nullptr;
    const Skeleton* skeleton_ = nullptr;
    std::vector<const AnimClip*> clips_;
    std::vector<NodeState> nodes_;
    std::vector<StateMachineInstance> machines_;
    std::vector<SyncGroup> syncGroups_;
    std::vector<cysokl::u32> syncedNodes_;
    cysokl::u32 syncedCount_ = 0;
    std::vector<LocalPose> temps_;
    std::vector<LocalPose> additiveReferences_;
    cysokl::u32 maxDepth_ = 0;
    ParamTable params_;
    ClipSampler sampler_;
    NotifyQueue notifies_;
    Inertializer inertializer_;
    LocalPose history_[2];
    bool historyValid_ = false;
    bool pendingInertialization_ = false;
    float pendingDuration_ = 0.0f;
    float lastDt_ = 1.0f / 60.0f;
    cyskalyr::Transform rootMotion_{};
    cyskalyr::Quat rootRotationAcc_{0, 0, 0, 0};
    float rootWeightAcc_ = 0.0f;
};

}  // namespace cykine
