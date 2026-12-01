// CyKine — C++20 <-> Slang compatibility macros for shared GPU structures.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
//
// Every struct in include/cykine/shared/ compiles unchanged in C++20 and Slang.
// Rules: only 32-bit scalars and 4-component vectors, members ordered so that
// each 16-byte row is filled, total size a multiple of 16 bytes (std430-safe).
#pragma once

#if defined(__SLANG__) || defined(__HLSL_VERSION)
#define CYK_GPU_CODE 1
#define CYK_ALIGN16
#define CYK_NAMESPACE_BEGIN
#define CYK_NAMESPACE_END
#define CYK_CONSTANT(type, name, value) static const type name = value;
#define CYK_STATIC_ASSERT_LAYOUT(type, size)
#define GpuFloat4 float4
#define GpuUint4 uint4
#else
#include <cstddef>
#include <cstdint>
#define CYK_GPU_CODE 0
#define CYK_ALIGN16 alignas(16)
#define CYK_NAMESPACE_BEGIN \
    namespace cykine {      \
    namespace gpu {
#define CYK_NAMESPACE_END \
    }                     \
    }
#define CYK_CONSTANT(type, name, value) inline constexpr type name = value;
#define CYK_STATIC_ASSERT_LAYOUT(type, size)                                        \
    static_assert(sizeof(type) == (size), #type " size must match the Slang layout"); \
    static_assert(alignof(type) == 16, #type " must be 16-byte aligned");             \
    static_assert(sizeof(type) % 16 == 0, #type " size must be a multiple of 16");

CYK_NAMESPACE_BEGIN
struct CYK_ALIGN16 GpuFloat4 {
    float x;
    float y;
    float z;
    float w;
};
struct CYK_ALIGN16 GpuUint4 {
    uint32_t x;
    uint32_t y;
    uint32_t z;
    uint32_t w;
};
CYK_NAMESPACE_END
#endif
