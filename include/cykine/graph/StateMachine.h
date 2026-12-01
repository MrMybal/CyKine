// CyKine — Parameters + hierarchical state machines (states point to graph
// nodes, which may themselves be state machines), conditions, exit times,
// priorities, crossfade / inertialized / immediate transitions.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "cykine/core/Hash.h"
#include "cykine/core/Status.h"

namespace cykine {

inline constexpr uint32_t kInvalidIndex = 0xFFFFFFFFu;

enum class ParamType : uint8_t { Float = 0, Bool = 1, Trigger = 2 };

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
    uint32_t size() const { return static_cast<uint32_t>(values_.size()); }
    int32_t find(ParamId id) const;
    int32_t find(const char* name) const { return find(ParamId(name)); }
    float get(uint32_t i) const { return values_[i]; }
    void set(uint32_t i, float v) { values_[i] = v; }
    void setBool(uint32_t i, bool v) { values_[i] = v ? 1.0f : 0.0f; }
    void fire(uint32_t i) { values_[i] = 1.0f; }
    ParamType type(uint32_t i) const { return types_[i]; }
    void consume(uint32_t i) {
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

enum class CompareOp : uint8_t { Greater, Less, GreaterEqual, LessEqual, Equal, NotEqual, IsTrue, IsFalse, Triggered };

struct TransitionCondition {
    uint32_t param = kInvalidIndex;
    CompareOp op = CompareOp::Greater;
    float value = 0.0f;
};

enum class TransitionBlend : uint8_t { Crossfade = 0, Inertialize = 1, Immediate = 2 };

struct TransitionDesc {
    int32_t from = -1;          // -1 = any state
    uint32_t to = 0;
    float duration = 0.2f;      // seconds
    float exitTime = -1.0f;     // normalized time of the source state (< 0 = none)
    TransitionBlend blend = TransitionBlend::Crossfade;
    std::vector<TransitionCondition> conditions;  // all must hold
    int32_t priority = 0;       // higher wins
    bool interruptible = false; // may fire while a crossfade is running
};

struct StateDesc {
    std::string name;
    StateId id{};
    uint32_t node = kInvalidIndex;  // graph node evaluated by this state
};

struct StateMachineDesc {
    std::vector<StateDesc> states;
    std::vector<TransitionDesc> transitions;
    uint32_t entryState = 0;
    int32_t findState(StateId id) const;
};

struct StateTransitionEvent {
    bool fired = false;
    uint32_t from = 0;
    uint32_t to = 0;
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

    uint32_t currentState() const { return current_; }
    uint32_t previousState() const { return previous_; }
    bool crossfading() const { return crossfading_; }
    /// Weight of the current state during a crossfade (1 when idle).
    float currentWeight() const { return crossfading_ ? blend_ : 1.0f; }
    float timeInState() const { return timeInState_; }
    const StateMachineDesc& desc() const { return *desc_; }

private:
    bool conditionsHold(const TransitionDesc& t, const ParamTable& params) const;

    const StateMachineDesc* desc_ = nullptr;
    uint32_t current_ = 0;
    uint32_t previous_ = 0;
    bool crossfading_ = false;
    float blend_ = 1.0f;
    float blendDuration_ = 0.0f;
    float timeInState_ = 0.0f;
};

}  // namespace cykine
