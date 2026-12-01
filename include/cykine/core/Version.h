// CyKine — Library version.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>

#define CYKINE_VERSION_MAJOR 0
#define CYKINE_VERSION_MINOR 2
#define CYKINE_VERSION_PATCH 0
#define CYKINE_VERSION_STRING "0.2.0"

namespace cykine {

struct Version {
    cysokl::u32 major;
    cysokl::u32 minor;
    cysokl::u32 patch;
};

inline constexpr Version kVersion{CYKINE_VERSION_MAJOR, CYKINE_VERSION_MINOR, CYKINE_VERSION_PATCH};

/// Binary `.cykine` container version (bumped on incompatible layout changes). Format 2: CyKine
/// 0.2, centimetres in the Cyngine frame, every structure written field by field.
inline constexpr cysokl::u16 kBinaryFormatMajor = 2;
inline constexpr cysokl::u16 kBinaryFormatMinor = 0;

/// Runtime accessor compiled into CyKine::Core (detects header/library mismatch).
const char* versionString();

/// False when CyKine::Core itself was compiled with implicit FMA contraction or fast-math
/// (cyskalyr::floatEnvironmentIsStrict() evaluated inside the library). Every CyKine result is
/// reproducible across machines only when this and cyskalyr::libraryFloatEnvironmentIsStrict()
/// are true.
bool libraryFloatEnvironmentIsStrict();

}  // namespace cykine
