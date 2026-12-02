// CyKine — Animation graph instance.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/graph/AnimGraph.h"
#include "core/Trace.h"

#include <algorithm>
#include <cyskalyr/core/Math.h>

namespace cykine {

// --- Desc validation ---------------------------------------------------------------
Status AnimGraphDesc::validate(cysokl::u32 clipCount) const {
    const cysokl::u32 n = static_cast<cysokl::u32>(nodes.size());
    if (n == 0 || root >= n) {
        return Status::InvalidArgument;
    }
    std::vector<cysokl::u32> refs(n, 0);
    auto ref = [&](cysokl::u32 child) -> bool {
        if (child >= n) {
            return false;
        }
        ++refs[child];
        return true;
    };
    for (const NodeDesc& d : nodes) {
        switch (d.type) {
            case NodeType::Clip:
                if (d.clip >= clipCount) {
                    return Status::InvalidArgument;
                }
                break;
            case NodeType::BlendSpace1D:
                if (d.resource >= blendSpaces1D.size()) {
                    return Status::InvalidArgument;
                }
                for (cysokl::u32 i = 0; i < blendSpaces1D[d.resource].sampleCount(); ++i) {
                    if (blendSpaces1D[d.resource].sample(i).clip >= clipCount) {
                        return Status::InvalidArgument;
                    }
                }
                break;
            case NodeType::BlendSpace2D:
                if (d.resource >= blendSpaces2D.size()) {
                    return Status::InvalidArgument;
                }
                for (cysokl::u32 i = 0; i < blendSpaces2D[d.resource].sampleCount(); ++i) {
                    if (blendSpaces2D[d.resource].sample(i).clip >= clipCount) {
                        return Status::InvalidArgument;
                    }
                }
                break;
            case NodeType::Blend2:
            case NodeType::Layered:
            case NodeType::Additive:
                if (!ref(d.inputA) || !ref(d.inputB)) {
                    return Status::InvalidArgument;
                }
                if (d.type == NodeType::Layered && d.resource >= masks.size()) {
                    return Status::InvalidArgument;
                }
                if (d.type == NodeType::Additive && d.clip != kInvalidIndex && d.clip >= clipCount) {
                    return Status::InvalidArgument;
                }
                break;
            case NodeType::StateMachine:
                if (d.resource >= stateMachines.size()) {
                    return Status::InvalidArgument;
                }
                for (const StateDesc& s : stateMachines[d.resource].states) {
                    if (!ref(s.node)) {
                        return Status::InvalidArgument;
                    }
                }
                break;
        }
        if (d.syncGroup >= static_cast<cysokl::i32>(syncGroups.size())) {
            return Status::InvalidArgument;
        }
    }
    for (cysokl::u32 i = 0; i < n; ++i) {
        if (refs[i] > 1 || (i == root && refs[i] != 0)) {
            return Status::InvalidArgument;  // the compiled graph is a tree
        }
    }
    return Status::Ok;
}

// --- Builder ------------------------------------------------------------------------
cysokl::u32 AnimGraphBuilder::addParam(const std::string& name, ParamType type, float defaultValue) {
    ParamDesc p;
    p.name = name;
    p.id = ParamId(std::string_view(name));
    p.type = type;
    p.defaultValue = defaultValue;
    desc_.params.push_back(p);
    return static_cast<cysokl::u32>(desc_.params.size() - 1);
}

cysokl::u32 AnimGraphBuilder::addSyncGroup(SyncMode mode) {
    desc_.syncGroups.push_back(mode);
    return static_cast<cysokl::u32>(desc_.syncGroups.size() - 1);
}

cysokl::u32 AnimGraphBuilder::addClip(cysokl::u32 clip, bool loop, float playRate, cysokl::i32 syncGroup) {
    NodeDesc d;
    d.type = NodeType::Clip;
    d.clip = clip;
    d.loop = loop;
    d.playRate = playRate;
    d.syncGroup = syncGroup;
    desc_.nodes.push_back(d);
    return static_cast<cysokl::u32>(desc_.nodes.size() - 1);
}

cysokl::u32 AnimGraphBuilder::addBlendSpace1D(std::span<const BlendSample> samples, cysokl::u32 paramX, cysokl::i32 syncGroup) {
    BlendSpace1D bs;
    (void)bs.build(samples);
    desc_.blendSpaces1D.push_back(bs);
    NodeDesc d;
    d.type = NodeType::BlendSpace1D;
    d.resource = static_cast<cysokl::u32>(desc_.blendSpaces1D.size() - 1);
    d.param = paramX;
    d.syncGroup = syncGroup;
    desc_.nodes.push_back(d);
    return static_cast<cysokl::u32>(desc_.nodes.size() - 1);
}

cysokl::u32 AnimGraphBuilder::addBlendSpace2D(std::span<const BlendSample> samples, cysokl::u32 paramX, cysokl::u32 paramY,
                                           cysokl::i32 syncGroup) {
    BlendSpace2D bs;
    (void)bs.build(samples);
    desc_.blendSpaces2D.push_back(bs);
    NodeDesc d;
    d.type = NodeType::BlendSpace2D;
    d.resource = static_cast<cysokl::u32>(desc_.blendSpaces2D.size() - 1);
    d.param = paramX;
    d.paramY = paramY;
    d.syncGroup = syncGroup;
    desc_.nodes.push_back(d);
    return static_cast<cysokl::u32>(desc_.nodes.size() - 1);
}

cysokl::u32 AnimGraphBuilder::addBlend2(cysokl::u32 a, cysokl::u32 b, cysokl::u32 alphaParam, float constantAlpha) {
    NodeDesc d;
    d.type = NodeType::Blend2;
    d.inputA = a;
    d.inputB = b;
    d.param = alphaParam;
    d.constantWeight = constantAlpha;
    desc_.nodes.push_back(d);
    return static_cast<cysokl::u32>(desc_.nodes.size() - 1);
}

cysokl::u32 AnimGraphBuilder::addLayered(cysokl::u32 base, cysokl::u32 layer, BoneMask mask, cysokl::u32 weightParam) {
    desc_.masks.push_back(std::move(mask));
    NodeDesc d;
    d.type = NodeType::Layered;
    d.inputA = base;
    d.inputB = layer;
    d.resource = static_cast<cysokl::u32>(desc_.masks.size() - 1);
    d.param = weightParam;
    desc_.nodes.push_back(d);
    return static_cast<cysokl::u32>(desc_.nodes.size() - 1);
}

cysokl::u32 AnimGraphBuilder::addAdditive(cysokl::u32 base, cysokl::u32 additive, cysokl::u32 referenceClip, cysokl::u32 weightParam) {
    NodeDesc d;
    d.type = NodeType::Additive;
    d.inputA = base;
    d.inputB = additive;
    d.clip = referenceClip;
    d.param = weightParam;
    desc_.nodes.push_back(d);
    return static_cast<cysokl::u32>(desc_.nodes.size() - 1);
}

cysokl::u32 AnimGraphBuilder::addStateMachine(StateMachineDesc sm) {
    for (StateDesc& s : sm.states) {
        if (!s.id.valid()) {
            s.id = StateId(std::string_view(s.name));
        }
    }
    desc_.stateMachines.push_back(std::move(sm));
    NodeDesc d;
    d.type = NodeType::StateMachine;
    d.resource = static_cast<cysokl::u32>(desc_.stateMachines.size() - 1);
    desc_.nodes.push_back(d);
    return static_cast<cysokl::u32>(desc_.nodes.size() - 1);
}

// --- Instance -------------------------------------------------------------------------
Status AnimGraphInstance::create(const AnimGraphDesc& desc, const Skeleton& skeleton,
                                 std::span<const AnimClip* const> clips, cysokl::u32 maxDepth, cysokl::u32 notifyCapacity) {
    Status s = desc.validate(static_cast<cysokl::u32>(clips.size()));
    if (failed(s)) {
        return s;
    }
    for (const AnimClip* c : clips) {
        if (c == nullptr || c->boneCount() != skeleton.boneCount()) {
            return Status::InvalidArgument;
        }
    }
    desc_ = &desc;
    skeleton_ = &skeleton;
    clips_.assign(clips.begin(), clips.end());
    nodes_.assign(desc.nodes.size(), NodeState{});
    machines_.resize(desc.stateMachines.size());
    for (cysokl::usize i = 0; i < machines_.size(); ++i) {
        s = machines_[i].create(desc.stateMachines[i]);
        if (failed(s)) {
            return s;
        }
    }
    syncGroups_.resize(desc.syncGroups.size());
    for (cysokl::usize i = 0; i < syncGroups_.size(); ++i) {
        syncGroups_[i].setMode(desc.syncGroups[i]);
    }
    syncedNodes_.assign(desc.nodes.size(), 0);
    maxDepth_ = maxDepth;
    temps_.resize(static_cast<cysokl::usize>(maxDepth) * 3);
    for (LocalPose& p : temps_) {
        if (failed(s = p.create(skeleton))) {
            return s;
        }
        p.setBind(skeleton);
    }
    s = sampler_.create(skeleton);
    if (failed(s)) {
        return s;
    }
    additiveReferences_.clear();
    for (cysokl::usize i = 0; i < desc.nodes.size(); ++i) {
        const NodeDesc& d = desc.nodes[i];
        if (d.type != NodeType::Additive) {
            continue;
        }
        LocalPose ref;
        if (failed(s = ref.create(skeleton))) {
            return s;
        }
        ref.setBind(skeleton);
        if (d.clip != kInvalidIndex) {
            sampler_.sample(*clips_[d.clip], 0.0f, ref);
        }
        nodes_[i].additiveRef = static_cast<cysokl::i32>(additiveReferences_.size());
        additiveReferences_.push_back(std::move(ref));
    }
    if (failed(s = params_.create(desc.params)) || failed(s = notifies_.create(notifyCapacity)) ||
        failed(s = inertializer_.create(skeleton.boneCount())) || failed(s = history_[0].create(skeleton)) ||
        failed(s = history_[1].create(skeleton))) {
        return s;
    }
    historyValid_ = false;
    pendingInertialization_ = false;
    return Status::Ok;
}

void AnimGraphInstance::accumulateRootMotion(const cyskalyr::Transform& delta, float weight) {
    rootMotion_.translation += delta.translation * weight;
    const cyskalyr::Quat q = delta.rotation.w < 0.0f ? (-delta.rotation) : delta.rotation;
    rootRotationAcc_ = {rootRotationAcc_.x + q.x * weight, rootRotationAcc_.y + q.y * weight,
                        rootRotationAcc_.z + q.z * weight, rootRotationAcc_.w + q.w * weight};
    rootWeightAcc_ += weight;
}

void AnimGraphInstance::finishClip(cysokl::u32 node, const AnimClip& clip, float weight, bool rootMotion) {
    NodeState& s = nodes_[node];
    collectNotifies(clip, s.prevTime, s.time, s.wrapped, weight, notifies_);
    if (rootMotion && clip.rootMotion() != RootMotionMode::None) {
        accumulateRootMotion(sampler_.rootMotionDelta(clip, s.prevTime, s.time, s.wrapped), weight);
    }
}

void AnimGraphInstance::resetSubtree(cysokl::u32 node) {
    if (node >= nodes_.size()) {
        return;
    }
    NodeState& s = nodes_[node];
    s.time = s.prevTime = 0.0f;
    s.phase = desc_->nodes[node].type == NodeType::BlendSpace1D || desc_->nodes[node].type == NodeType::BlendSpace2D
                  ? 0.0f
                  : s.phase;
    const NodeDesc& d = desc_->nodes[node];
    if (d.type == NodeType::Blend2 || d.type == NodeType::Layered || d.type == NodeType::Additive) {
        resetSubtree(d.inputA);
        resetSubtree(d.inputB);
    } else if (d.type == NodeType::StateMachine) {
        machines_[d.resource].reset();
        resetSubtree(desc_->stateMachines[d.resource].states[machines_[d.resource].currentState()].node);
    }
}

float AnimGraphInstance::normalizedTime(cysokl::u32 node) const {
    const NodeDesc& d = desc_->nodes[node];
    const NodeState& s = nodes_[node];
    switch (d.type) {
        case NodeType::Clip: {
            const float dur = clips_[d.clip]->duration();
            return dur > 0.0f ? s.time / dur : 0.0f;
        }
        case NodeType::BlendSpace1D:
        case NodeType::BlendSpace2D: return s.phase;
        case NodeType::Blend2: return normalizedTime(s.phase < 0.5f ? d.inputA : d.inputB);
        case NodeType::Layered:
        case NodeType::Additive: return normalizedTime(d.inputA);
        case NodeType::StateMachine: {
            const StateMachineInstance& m = machines_[d.resource];
            return normalizedTime(desc_->stateMachines[d.resource].states[m.currentState()].node);
        }
    }
    return 0.0f;
}

void AnimGraphInstance::updateNode(cysokl::u32 node, float weight, float dt, bool rootMotion) {
    const NodeDesc& d = desc_->nodes[node];
    NodeState& s = nodes_[node];
    s.weight = weight;
    s.rootMotion = rootMotion;
    if (weight <= 0.0f) {
        return;
    }
    switch (d.type) {
        case NodeType::Clip: {
            const AnimClip& clip = *clips_[d.clip];
            if (d.syncGroup >= 0) {
                s.syncMember = syncGroups_[static_cast<cysokl::u32>(d.syncGroup)].addMember(clip.duration(), weight,
                                                                                        clip.syncMarkers());
                if (s.syncMember >= 0) {
                    syncedNodes_[syncedCount_++] = node;
                    return;
                }
            }
            const float dur = clip.duration();
            s.prevTime = s.time;
            float t = s.time + dt * d.playRate;
            s.wrapped = false;
            if (d.loop && dur > 0.0f) {
                if (t >= dur) {
                    t = cyskalyr::fmod(t, dur);
                    s.wrapped = true;
                } else if (t < 0.0f) {
                    t = dur + cyskalyr::fmod(t, dur);
                    s.wrapped = true;
                }
            } else {
                t = cyskalyr::clamp(t, 0.0f, dur);
            }
            s.time = t;
            finishClip(node, clip, weight, rootMotion);
            return;
        }
        case NodeType::BlendSpace1D:
        case NodeType::BlendSpace2D: {
            const bool is1D = d.type == NodeType::BlendSpace1D;
            const float x = paramOr(d.param, 0.0f);
            const float y = paramOr(d.paramY, 0.0f);
            s.blendCount = is1D ? desc_->blendSpaces1D[d.resource].evaluate(x, s.blend)
                                : desc_->blendSpaces2D[d.resource].evaluate({x, y}, s.blend);
            float duration = 0.0f;
            cysokl::u32 dominant = 0;
            for (cysokl::u32 i = 0; i < s.blendCount; ++i) {
                const cysokl::u32 clipIndex = is1D ? desc_->blendSpaces1D[d.resource].sample(s.blend[i].sample).clip
                                                : desc_->blendSpaces2D[d.resource].sample(s.blend[i].sample).clip;
                duration += s.blend[i].weight * clips_[clipIndex]->duration();
                if (s.blend[i].weight > s.blend[dominant].weight) {
                    dominant = i;
                }
            }
            duration = std::max(duration, 1.0e-4f);
            if (d.syncGroup >= 0) {
                SyncGroup& g = syncGroups_[static_cast<cysokl::u32>(d.syncGroup)];
                const cysokl::u32 domClip = is1D ? desc_->blendSpaces1D[d.resource].sample(s.blend[dominant].sample).clip
                                              : desc_->blendSpaces2D[d.resource].sample(s.blend[dominant].sample).clip;
                const AnimClip& dc = *clips_[domClip];
                const bool markers = g.mode() == SyncMode::Markers && !dc.syncMarkers().empty();
                s.prevTime = markers ? dc.duration() : duration;  // registered duration
                s.syncMember = g.addMember(s.prevTime, weight,
                                           markers ? dc.syncMarkers() : std::span<const SyncMarkerDesc>{});
                if (s.syncMember >= 0) {
                    syncedNodes_[syncedCount_++] = node;
                    return;
                }
            }
            const float prevPhase = s.phase;
            float p = s.phase + dt * d.playRate / duration;
            s.wrapped = p >= 1.0f || p < 0.0f;
            p = p - cyskalyr::floor(p);
            s.phase = p;
            s.time = p * duration;
            for (cysokl::u32 i = 0; i < s.blendCount; ++i) {
                const cysokl::u32 clipIndex = is1D ? desc_->blendSpaces1D[d.resource].sample(s.blend[i].sample).clip
                                                : desc_->blendSpaces2D[d.resource].sample(s.blend[i].sample).clip;
                const AnimClip& c = *clips_[clipIndex];
                const float w = weight * s.blend[i].weight;
                collectNotifies(c, prevPhase * c.duration(), p * c.duration(), s.wrapped, w, notifies_);
                if (rootMotion && c.rootMotion() != RootMotionMode::None) {
                    accumulateRootMotion(sampler_.rootMotionDelta(c, prevPhase * c.duration(), p * c.duration(), s.wrapped), w);
                }
            }
            return;
        }
        case NodeType::Blend2: {
            const float alpha = cyskalyr::saturate(paramOr(d.param, d.constantWeight));
            s.phase = alpha;
            updateNode(d.inputA, weight * (1.0f - alpha), dt, rootMotion);
            updateNode(d.inputB, weight * alpha, dt, rootMotion);
            return;
        }
        case NodeType::Layered:
        case NodeType::Additive: {
            s.phase = cyskalyr::saturate(paramOr(d.param, d.constantWeight));
            updateNode(d.inputA, weight, dt, rootMotion);
            updateNode(d.inputB, s.phase > 0.0f ? weight : 0.0f, dt, false);
            return;
        }
        case NodeType::StateMachine: {
            StateMachineInstance& m = machines_[d.resource];
            const StateMachineDesc& smd = desc_->stateMachines[d.resource];
            const StateTransitionEvent ev = m.update(dt, params_, normalizedTime(smd.states[m.currentState()].node));
            if (ev.fired) {
                resetSubtree(smd.states[ev.to].node);
                if (ev.blend == TransitionBlend::Inertialize) {
                    pendingInertialization_ = true;
                    pendingDuration_ = ev.duration;
                }
            }
            const float cw = m.currentWeight();
            updateNode(smd.states[m.currentState()].node, weight * cw, dt, rootMotion);
            if (m.crossfading() && m.previousState() != m.currentState()) {
                updateNode(smd.states[m.previousState()].node, weight * (1.0f - cw), dt, rootMotion);
            }
            return;
        }
    }
}

void AnimGraphInstance::update(float dt) {
    CYKINE_TRACE_SCOPE("CyKine.AnimGraphInstance::update");
    lastDt_ = dt > 0.0f ? dt : lastDt_;
    notifies_.clear();
    rootMotion_ = cyskalyr::Transform{};
    rootRotationAcc_ = cyskalyr::Quat{0, 0, 0, 0};
    rootWeightAcc_ = 0.0f;
    syncedCount_ = 0;
    for (NodeState& s : nodes_) {
        s.weight = 0.0f;
    }
    for (SyncGroup& g : syncGroups_) {
        g.begin();
    }
    updateNode(desc_->root, 1.0f, dt, true);
    for (SyncGroup& g : syncGroups_) {
        g.advance(dt);
    }
    for (cysokl::u32 i = 0; i < syncedCount_; ++i) {
        const cysokl::u32 node = syncedNodes_[i];
        const NodeDesc& d = desc_->nodes[node];
        NodeState& s = nodes_[node];
        const SyncGroup::Member& m = syncGroups_[static_cast<cysokl::u32>(d.syncGroup)].member(static_cast<cysokl::u32>(s.syncMember));
        if (d.type == NodeType::Clip) {
            s.prevTime = m.previousTime;
            s.time = m.time;
            s.wrapped = m.wrapped;
            finishClip(node, *clips_[d.clip], s.weight, s.rootMotion);
            continue;
        }
        // Synced blend space: member times are expressed over the registered duration.
        const float reg = std::max(m.duration, 1.0e-4f);
        const float prevPhase = m.previousTime / reg;
        s.phase = m.time / reg;
        s.wrapped = m.wrapped;
        const bool is1D = d.type == NodeType::BlendSpace1D;
        for (cysokl::u32 k = 0; k < s.blendCount; ++k) {
            const cysokl::u32 clipIndex = is1D ? desc_->blendSpaces1D[d.resource].sample(s.blend[k].sample).clip
                                            : desc_->blendSpaces2D[d.resource].sample(s.blend[k].sample).clip;
            const AnimClip& c = *clips_[clipIndex];
            const float w = s.weight * s.blend[k].weight;
            collectNotifies(c, prevPhase * c.duration(), s.phase * c.duration(), s.wrapped, w, notifies_);
            if (s.rootMotion && c.rootMotion() != RootMotionMode::None) {
                accumulateRootMotion(
                    sampler_.rootMotionDelta(c, prevPhase * c.duration(), s.phase * c.duration(), s.wrapped), w);
            }
        }
    }
    if (rootWeightAcc_ > 0.0f) {
        rootMotion_.rotation = cyskalyr::normalizeOr(rootRotationAcc_, cyskalyr::Quat::identity(), kUnitEpsilon);
    }
}

void AnimGraphInstance::evalNode(cysokl::u32 node, LocalPose& out, cysokl::u32 depth) {
    const NodeDesc& d = desc_->nodes[node];
    const NodeState& s = nodes_[node];
    if (depth >= maxDepth_) {
        out.setBind(*skeleton_);
        return;
    }
    LocalPose* tmp = &temps_[static_cast<cysokl::usize>(depth) * 3];
    switch (d.type) {
        case NodeType::Clip: sampler_.sample(*clips_[d.clip], s.time, out); return;
        case NodeType::BlendSpace1D:
        case NodeType::BlendSpace2D: {
            const bool is1D = d.type == NodeType::BlendSpace1D;
            if (s.blendCount == 0) {
                out.setBind(*skeleton_);
                return;
            }
            const LocalPose* poses[3] = {nullptr, nullptr, nullptr};
            float weights[3] = {0, 0, 0};
            for (cysokl::u32 i = 0; i < s.blendCount; ++i) {
                const cysokl::u32 clipIndex = is1D ? desc_->blendSpaces1D[d.resource].sample(s.blend[i].sample).clip
                                                : desc_->blendSpaces2D[d.resource].sample(s.blend[i].sample).clip;
                const AnimClip& c = *clips_[clipIndex];
                LocalPose& target = s.blendCount == 1 ? out : tmp[i];
                sampler_.sample(c, s.phase * c.duration(), target);
                poses[i] = &tmp[i];
                weights[i] = s.blend[i].weight;
            }
            if (s.blendCount > 1) {
                blendPosesWeighted(std::span<const LocalPose* const>(poses, s.blendCount),
                                   std::span<const float>(weights, s.blendCount), out);
            }
            return;
        }
        case NodeType::Blend2: {
            if (s.phase <= 1.0e-4f) {
                evalNode(d.inputA, out, depth + 1);
            } else if (s.phase >= 1.0f - 1.0e-4f) {
                evalNode(d.inputB, out, depth + 1);
            } else {
                evalNode(d.inputA, out, depth + 1);
                evalNode(d.inputB, tmp[0], depth + 1);
                blendPoses(out, tmp[0], s.phase, out);
            }
            return;
        }
        case NodeType::Layered: {
            evalNode(d.inputA, out, depth + 1);
            if (s.phase > 0.0f) {
                evalNode(d.inputB, tmp[0], depth + 1);
                blendPosesMasked(out, tmp[0], desc_->masks[d.resource], s.phase, out, tmp[1].data());
            }
            return;
        }
        case NodeType::Additive: {
            evalNode(d.inputA, out, depth + 1);
            if (s.phase > 0.0f) {
                evalNode(d.inputB, tmp[0], depth + 1);
                makeAdditive(tmp[0], additiveReferences_[static_cast<cysokl::usize>(s.additiveRef)], tmp[0]);
                addPose(out, tmp[0], s.phase, out);
            }
            return;
        }
        case NodeType::StateMachine: {
            const StateMachineInstance& m = machines_[d.resource];
            const StateMachineDesc& smd = desc_->stateMachines[d.resource];
            evalNode(smd.states[m.currentState()].node, out, depth + 1);
            if (m.crossfading() && m.previousState() != m.currentState()) {
                evalNode(smd.states[m.previousState()].node, tmp[0], depth + 1);
                blendPoses(tmp[0], out, m.currentWeight(), out);
            }
            return;
        }
    }
}

void AnimGraphInstance::evaluate(LocalPose& out) {
    CYKINE_TRACE_SCOPE("CyKine.AnimGraphInstance::evaluate");
    evalNode(desc_->root, out, 0);
    if (!historyValid_) {
        history_[0].copyFrom(out);
        history_[1].copyFrom(out);
        historyValid_ = true;
    }
    if (pendingInertialization_) {
        inertializer_.start(history_[0], history_[1], out, nullptr, lastDt_, pendingDuration_, desc_->inertialCurve);
        pendingInertialization_ = false;
    }
    if (inertializer_.active()) {
        inertializer_.apply(out, lastDt_, out);
    }
    history_[1].swapStorage(history_[0]);
    history_[0].copyFrom(out);
}

}  // namespace cykine
