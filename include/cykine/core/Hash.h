// CyKine — 64-bit identifiers (FNV-1a) for clips, bones, states, notifies, params.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>
#include <string_view>

namespace cykine {

inline constexpr uint64_t kFnvOffset64 = 0xcbf29ce484222325ull;
inline constexpr uint64_t kFnvPrime64 = 0x100000001b3ull;

constexpr uint64_t fnv1a64(std::string_view text, uint64_t seed = kFnvOffset64) {
    uint64_t h = seed;
    for (const char c : text) {
        h ^= static_cast<uint8_t>(c);
        h *= kFnvPrime64;
    }
    return h;
}

inline uint64_t fnv1a64Bytes(const void* data, uint64_t size, uint64_t seed = kFnvOffset64) {
    const auto* bytes = static_cast<const uint8_t*>(data);
    uint64_t h = seed;
    for (uint64_t i = 0; i < size; ++i) {
        h ^= bytes[i];
        h *= kFnvPrime64;
    }
    return h;
}

/// Strongly typed 64-bit id. `value == 0` is the invalid id.
template <typename Tag>
struct StrongId {
    uint64_t value = 0;

    constexpr StrongId() = default;
    constexpr explicit StrongId(uint64_t v) : value(v) {}
    constexpr explicit StrongId(std::string_view name) : value(fnv1a64(name)) {}
    constexpr explicit StrongId(const char* name) : value(fnv1a64(std::string_view(name))) {}

    constexpr bool valid() const { return value != 0; }
    friend constexpr bool operator==(StrongId a, StrongId b) { return a.value == b.value; }
    friend constexpr bool operator!=(StrongId a, StrongId b) { return a.value != b.value; }
    friend constexpr bool operator<(StrongId a, StrongId b) { return a.value < b.value; }
};

using ClipId = StrongId<struct ClipIdTag>;
using BoneId = StrongId<struct BoneIdTag>;
using StateId = StrongId<struct StateIdTag>;
using NotifyId = StrongId<struct NotifyIdTag>;
using ParamId = StrongId<struct ParamIdTag>;
using CurveId = StrongId<struct CurveIdTag>;
using SyncMarkerId = StrongId<struct SyncMarkerIdTag>;

}  // namespace cykine
