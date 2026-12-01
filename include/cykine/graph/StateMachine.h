// CyKine — Parameters + hierarchical state machines (states point to graph
// nodes, which may themselves be state machines), conditions, exit times,
// priorities, crossfade / inertialized / immediate transitions.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <span>
#include <string>
#include <vector>

#include "cykine/core/Hash.h"
#include "cykine/core/Status.h"

namespace cykine {

inline constexpr cysokl::u32 kInvalidIndex = 0xFFFFFFFFu;

enum class ParamType : cysokl::u8 { Float = 0, Bool = 1, Trigger = 2 };

struct ParamDesc {
    std::string name;
    ParamId id{};
    ParamType type = ParamType::Float;
    float defaultValue = 0.0f;
};

/// Flat parameter storage (floats; bools/triggers stored as 0/1).
class ParamTable {
public:
    Status create(std::span<const ParamDesc> params);
    cysokl::u32 size() const { return static_cast<cysokl::u32>(values_.size()); }
    cysokl::i32 find(ParamId id) const;
    cysokl::i32 find(const char* name) const { return find(ParamId(name)); }
    float get(cysokl::u32 i) const { return values_[i]; }
    void set(cysokl::u32 i, float v) { values_[i] = v; }
    void setBool(cysokl::u32 i, bool v) { values_[i] = v ? 1.0f : 0.0f; }
    void fire(cysokl::u32 i) { values_[i] = 1.0f; }
    ParamType type(cysokl::u32 i) const { return types_[i]; }
    void consume(cysokl::u32 i) {
        if (types_[i] == ParamType::Trigger) {
            values_[i] = 0.0f;
        }
    }
    void reset();

private:
    std::vector<float> values_;
    std::vector<float> defaults_;
    std::vector<ParamType> types_;
    std::vector<ParamId> ids_;
};

enum class CompareOp : cysokl::u8 { Greater, Less, GreaterEqual, LessEqual, Equal, NotEqual, IsTrue, IsFalse, Triggered };

struct TransitionCondition {
    cysokl::u32 param = kInvalidIndex;
    CompareOp op = CompareOp::Greater;
    float value = 0.0f;
};

enum class TransitionBlend : cysokl::u8 { Crossfade = 0, Inertialize = 1, Immediate = 2 };

struct TransitionDesc {
    cysokl::i32 from = -1;          // -1 = any state
    cysokl::u32 to = 0;
    float duration = 0.2f;      // seconds
    float exitTime = -1.0f;     // normalized time of the source state (< 0 = none)
    TransitionBlend blend = TransitionBlend::Crossfade;
    std::vector<TransitionCondition> conditions;  // all must hold
    cysokl::i32 priority = 0;       // higher wins
    bool interruptible = false; // may fire while a crossfade is running
};

struct StateDesc {
    std::string name;
    StateId id{};
    cysokl::u32 node = kInvalidIndex;  // graph node evaluated by this state
};

struct StateMachineDesc {
    std::vector<StateDesc> states;
    std::vector<TransitionDesc> transitions;
    cysokl::u32 entryState = 0;
    cysokl::i32 findState(StateId id) const;
};

struct StateTransitionEvent {
    bool fired = false;
    cysokl::u32 from = 0;
    cysokl::u32 to = 0;
    TransitionBlend blend = TransitionBlend::Crossfade;
    float duration = 0.0f;
};

class StateMachineInstance {
public:
    Status create(const StateMachineDesc& desc);
    void reset();

    /// Evaluates transitions. `currentNormalizedTime` = normalized time of the
    /// current state's node (for exit times). Consumes fired triggers.
    StateTransitionEvent update(float dt, ParamTable& params, float currentNormalizedTime);

    cysokl::u32 currentState() const { return current_; }
    cysokl::u32 previousState() const { return previous_; }
    bool crossfading() const { return crossfading_; }
    /// Weight of the current state during a crossfade (1 when idle).
    float currentWeight() const { return crossfading_ ? blend_ : 1.0f; }
    float timeInState() const { return timeInState_; }
    const StateMachineDesc& desc() const { return *desc_; }

private:
    bool conditionsHold(const TransitionDesc& t, const ParamTable& params) const;

    const StateMachineDesc* desc_ = nullptr;
    cysokl::u32 current_ = 0;
    cysokl::u32 previous_ = 0;
    bool crossfading_ = false;
    float blend_ = 1.0f;
    float blendDuration_ = 0.0f;
    float timeInState_ = 0.0f;
};

}  // namespace cykine
