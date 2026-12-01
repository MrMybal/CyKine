// CyKine — 64-bit identifiers (FNV-1a) for clips, bones, states, notifies, params.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <string_view>

namespace cykine {

inline constexpr cysokl::u64 kFnvOffset64 = 0xcbf29ce484222325ull;
inline constexpr cysokl::u64 kFnvPrime64 = 0x100000001b3ull;

constexpr cysokl::u64 fnv1a64(std::string_view text, cysokl::u64 seed = kFnvOffset64) {
    cysokl::u64 h = seed;
    for (const char c : text) {
        h ^= static_cast<cysokl::u8>(c);
        h *= kFnvPrime64;
    }
    return h;
}

inline cysokl::u64 fnv1a64Bytes(const void* data, cysokl::u64 size, cysokl::u64 seed = kFnvOffset64) {
    const auto* bytes = static_cast<const cysokl::u8*>(data);
    cysokl::u64 h = seed;
    for (cysokl::u64 i = 0; i < size; ++i) {
        h ^= bytes[i];
        h *= kFnvPrime64;
    }
    return h;
}

/// Strongly typed 64-bit id. `value == 0` is the invalid id.
template <typename Tag>
struct StrongId {
    cysokl::u64 value = 0;

    constexpr StrongId() = default;
    constexpr explicit StrongId(cysokl::u64 v) : value(v) {}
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
