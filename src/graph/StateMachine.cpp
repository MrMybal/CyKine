// CyKine — Parameters and state machines.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include "cykine/graph/StateMachine.h"

namespace cykine {

Status ParamTable::create(std::span<const ParamDesc> params) {
    values_.resize(params.size());
    defaults_.resize(params.size());
    types_.resize(params.size());
    ids_.resize(params.size());
    for (cysokl::usize i = 0; i < params.size(); ++i) {
        ids_[i] = params[i].id.valid() ? params[i].id : ParamId(std::string_view(params[i].name));
        types_[i] = params[i].type;
        defaults_[i] = params[i].type == ParamType::Trigger ? 0.0f : params[i].defaultValue;
    }
    reset();
    return Status::Ok;
}

void ParamTable::reset() {
    for (cysokl::usize i = 0; i < values_.size(); ++i) {
        values_[i] = defaults_[i];
    }
}

cysokl::i32 ParamTable::find(ParamId id) const {
    for (cysokl::usize i = 0; i < ids_.size(); ++i) {
        if (ids_[i] == id) {
            return static_cast<cysokl::i32>(i);
        }
    }
    return -1;
}

cysokl::i32 StateMachineDesc::findState(StateId id) const {
    for (cysokl::usize i = 0; i < states.size(); ++i) {
        const StateId sid = states[i].id.valid() ? states[i].id : StateId(std::string_view(states[i].name));
        if (sid == id) {
            return static_cast<cysokl::i32>(i);
        }
    }
    return -1;
}

Status StateMachineInstance::create(const StateMachineDesc& desc) {
    if (desc.states.empty() || desc.entryState >= desc.states.size()) {
        return Status::InvalidArgument;
    }
    for (const TransitionDesc& t : desc.transitions) {
        if (t.to >= desc.states.size() || t.from >= static_cast<cysokl::i32>(desc.states.size())) {
            return Status::InvalidArgument;
        }
    }
    desc_ = &desc;
    reset();
    return Status::Ok;
}

void StateMachineInstance::reset() {
    current_ = previous_ = desc_ != nullptr ? desc_->entryState : 0;
    crossfading_ = false;
    blend_ = 1.0f;
    timeInState_ = 0.0f;
}

bool StateMachineInstance::conditionsHold(const TransitionDesc& t, const ParamTable& params) const {
    for (const TransitionCondition& c : t.conditions) {
        if (c.param >= params.size()) {
            return false;
        }
        const float v = params.get(c.param);
        bool ok = false;
        switch (c.op) {
            case CompareOp::Greater: ok = v > c.value; break;
            case CompareOp::Less: ok = v < c.value; break;
            case CompareOp::GreaterEqual: ok = v >= c.value; break;
            case CompareOp::LessEqual: ok = v <= c.value; break;
            case CompareOp::Equal: ok = v == c.value; break;
            case CompareOp::NotEqual: ok = v != c.value; break;
            case CompareOp::IsTrue:
            case CompareOp::Triggered: ok = v != 0.0f; break;
            case CompareOp::IsFalse: ok = v == 0.0f; break;
        }
        if (!ok) {
            return false;
        }
    }
    return true;
}

StateTransitionEvent StateMachineInstance::update(float dt, ParamTable& params, float currentNormalizedTime) {
    StateTransitionEvent ev;
    timeInState_ += dt;
    if (crossfading_) {
        blend_ += blendDuration_ > 0.0f ? dt / blendDuration_ : 1.0f;
        if (blend_ >= 1.0f) {
            blend_ = 1.0f;
            crossfading_ = false;
        }
    }
    const TransitionDesc* best = nullptr;
    for (const TransitionDesc& t : desc_->transitions) {
        if (t.from >= 0 && static_cast<cysokl::u32>(t.from) != current_) {
            continue;
        }
        if (t.from < 0 && t.to == current_) {
            continue;  // any-state transitions never re-enter the current state
        }
        if (crossfading_ && !t.interruptible) {
            continue;
        }
        if (t.exitTime >= 0.0f && currentNormalizedTime < t.exitTime) {
            continue;
        }
        if (t.conditions.empty() && t.exitTime < 0.0f) {
            continue;  // a transition needs at least a condition or an exit time
        }
        if (!conditionsHold(t, params)) {
            continue;
        }
        if (best == nullptr || t.priority > best->priority) {
            best = &t;
        }
    }
    if (best == nullptr) {
        return ev;
    }
    for (const TransitionCondition& c : best->conditions) {
        if (c.param < params.size()) {
            params.consume(c.param);
        }
    }
    ev.fired = true;
    ev.from = current_;
    ev.to = best->to;
    ev.blend = best->blend;
    ev.duration = best->duration;
    previous_ = current_;
    current_ = best->to;
    timeInState_ = 0.0f;
    if (best->blend == TransitionBlend::Crossfade && best->duration > 0.0f) {
        crossfading_ = true;
        blend_ = 0.0f;
        blendDuration_ = best->duration;
    } else {
        crossfading_ = false;
        blend_ = 1.0f;
    }
    return ev;
}

}  // namespace cykine
