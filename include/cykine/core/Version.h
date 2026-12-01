// CyKine — Library version.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstdint>

#define CYKINE_VERSION_MAJOR 0
#define CYKINE_VERSION_MINOR 1
#define CYKINE_VERSION_PATCH 0
#define CYKINE_VERSION_STRING "0.1.0"

namespace cykine {

struct Version {
    uint32_t major;
    uint32_t minor;
    uint32_t patch;
};

inline constexpr Version kVersion{CYKINE_VERSION_MAJOR, CYKINE_VERSION_MINOR, CYKINE_VERSION_PATCH};

/// Binary `.cykine` container version (bumped on incompatible layout changes).
inline constexpr uint16_t kBinaryFormatMajor = 1;
inline constexpr uint16_t kBinaryFormatMinor = 0;

/// Runtime accessor compiled into CyKine::Core (detects header/library mismatch).
const char* versionString();

/// False when CyKine::Core itself was compiled with implicit FMA contraction or fast-math
/// (cyskalyr::floatEnvironmentIsStrict() evaluated inside the library). Every CyKine result is
/// reproducible across machines only when this and cyskalyr::libraryFloatEnvironmentIsStrict()
/// are true.
bool libraryFloatEnvironmentIsStrict();

}  // namespace cykine
