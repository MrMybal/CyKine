// CyKine — Compiled flat animation graph (cache-friendly node array) and its
// per-character instance (zero allocation in update() / evaluate()).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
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

enum class NodeType : uint8_t {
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
    uint32_t clip = kInvalidIndex;
    uint32_t inputA = kInvalidIndex;
    uint32_t inputB = kInvalidIndex;
    uint32_t param = kInvalidIndex;
    uint32_t paramY = kInvalidIndex;
    uint32_t resource = kInvalidIndex;
    float playRate = 1.0f;
    float constantWeight = 1.0f;
    int32_t syncGroup = -1;
    bool loop = true;
};

struct AnimGraphDesc {
    std::vector<NodeDesc> nodes;
    uint32_t root = 0;
    std::vector<ParamDesc> params;
    std::vector<BlendSpace1D> blendSpaces1D;
    std::vector<BlendSpace2D> blendSpaces2D;
    std::vector<BoneMask> masks;
    std::vector<StateMachineDesc> stateMachines;
    std::vector<SyncMode> syncGroups;
    InertialCurve inertialCurve = InertialCurve::Quintic;

    Status validate(uint32_t clipCount) const;
};

/// Convenience builder producing an AnimGraphDesc.
class AnimGraphBuilder {
public:
    uint32_t addParam(const std::string& name, ParamType type, float defaultValue = 0.0f);
    uint32_t addSyncGroup(SyncMode mode);
    uint32_t addClip(uint32_t clip, bool loop = true, float playRate = 1.0f, int32_t syncGroup = -1);
    uint32_t addBlendSpace1D(std::span<const BlendSample> samples, uint32_t paramX, int32_t syncGroup = -1);
    uint32_t addBlendSpace2D(std::span<const BlendSample> samples, uint32_t paramX, uint32_t paramY,
                             int32_t syncGroup = -1);
    uint32_t addBlend2(uint32_t a, uint32_t b, uint32_t alphaParam, float constantAlpha = 0.5f);
    uint32_t addLayered(uint32_t base, uint32_t layer, BoneMask mask, uint32_t weightParam = kInvalidIndex);
    uint32_t addAdditive(uint32_t base, uint32_t additive, uint32_t referenceClip, uint32_t weightParam = kInvalidIndex);
    uint32_t addStateMachine(StateMachineDesc desc);
    void setRoot(uint32_t node) { desc_.root = node; }
    AnimGraphDesc& desc() { return desc_; }
    AnimGraphDesc build() const { return desc_; }

private:
    AnimGraphDesc desc_;
};

class AnimGraphInstance {
public:
    Status create(const AnimGraphDesc& desc, const Skeleton& skeleton, std::span<const AnimClip* const> clips,
                  uint32_t maxDepth = 8, uint32_t notifyCapacity = 64);

    ParamTable& params() { return params_; }
    int32_t findParam(const char* name) const { return params_.find(name); }
    void setFloat(uint32_t param, float v) { params_.set(param, v); }
    void setBool(uint32_t param, bool v) { params_.setBool(param, v); }
    void fireTrigger(uint32_t param) { params_.fire(param); }

    /// Advances time, sync groups, state machines, notifies and root motion.
    void update(float dt);
    /// Evaluates the local pose (with automatic inertialization). Zero allocation.
    void evaluate(LocalPose& out);

    std::span<const NotifyEvent> notifies() const { return notifies_.events(); }
    /// Root motion accumulated by the last update (character space).
    const Transform& rootMotionDelta() const { return rootMotion_; }
    const StateMachineInstance& stateMachine(uint32_t index) const { return machines_[index]; }
    uint32_t currentState(uint32_t smIndex) const { return machines_[smIndex].currentState(); }
    bool inertializing() const { return inertializer_.active() || pendingInertialization_; }
    float nodeWeight(uint32_t node) const { return nodes_[node].weight; }
    float nodeTime(uint32_t node) const { return nodes_[node].time; }

private:
    struct NodeState {
        float time = 0.0f;
        float prevTime = 0.0f;
        float phase = 0.0f;
        float weight = 0.0f;
        bool wrapped = false;
        bool rootMotion = true;
        int32_t syncMember = -1;
        int32_t additiveRef = -1;
        uint32_t blendCount = 0;
        BlendWeight blend[3];
    };

    void updateNode(uint32_t node, float weight, float dt, bool rootMotion);
    void finishClip(uint32_t node, const AnimClip& clip, float weight, bool rootMotion);
    void resetSubtree(uint32_t node);
    float normalizedTime(uint32_t node) const;
    void evalNode(uint32_t node, LocalPose& out, uint32_t depth);
    float paramOr(uint32_t param, float fallback) const {
        return param < params_.size() ? params_.get(param) : fallback;
    }
    void accumulateRootMotion(const Transform& delta, float weight);

    const AnimGraphDesc* desc_ = nullptr;
    const Skeleton* skeleton_ = nullptr;
    std::vector<const AnimClip*> clips_;
    std::vector<NodeState> nodes_;
    std::vector<StateMachineInstance> machines_;
    std::vector<SyncGroup> syncGroups_;
    std::vector<uint32_t> syncedNodes_;
    uint32_t syncedCount_ = 0;
    std::vector<LocalPose> temps_;
    std::vector<LocalPose> additiveReferences_;
    uint32_t maxDepth_ = 0;
    ParamTable params_;
    ClipSampler sampler_;
    NotifyQueue notifies_;
    Inertializer inertializer_;
    LocalPose history_[2];
    bool historyValid_ = false;
    bool pendingInertialization_ = false;
    float pendingDuration_ = 0.0f;
    float lastDt_ = 1.0f / 60.0f;
    Transform rootMotion_{};
    Quat rootRotationAcc_{0, 0, 0, 0};
    float rootWeightAcc_ = 0.0f;
};

}  // namespace cykine
