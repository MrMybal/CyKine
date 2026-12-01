// CyKine — Minimal test harness + global allocation counter (one TU per test executable).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cysokl/types/Primitives.h>
#include <atomic>
#include <cyskalyr/core/Math.h>
#include <cstdio>
#include <cstdlib>
#include <new>

#include "cykine/core/Memory.h"

namespace cyktest {

inline int gFailures = 0;
inline int gChecks = 0;
inline std::atomic<cysokl::u64> gHeapAllocations{0};

/// Heap allocations (operator new) + CyKine aligned allocations.
inline cysokl::u64 allocationCount() { return gHeapAllocations.load() + cykine::alignedAllocationCount(); }

/// Scope measuring allocations performed while alive.
class AllocationProbe {
public:
    AllocationProbe() : start_(allocationCount()) {}
    cysokl::u64 count() const { return allocationCount() - start_; }

private:
    cysokl::u64 start_;
};

inline void check(bool ok, const char* expr, const char* file, int line) {
    ++gChecks;
    if (!ok) {
        ++gFailures;
        std::printf("  FAILED: %s (%s:%d)\n", expr, file, line);
    }
}

inline void checkNear(double a, double b, double tol, const char* expr, const char* file, int line) {
    ++gChecks;
    if (!(cyskalyr::abs(a - b) <= tol)) {
        ++gFailures;
        std::printf("  FAILED: %s -> %.9g vs %.9g (tol %.3g) (%s:%d)\n", expr, a, b, tol, file, line);
    }
}

inline int finish(const char* name) {
    std::printf("[%s] %d checks, %d failures -> %s\n", name, gChecks, gFailures, gFailures == 0 ? "PASS" : "FAIL");
    return gFailures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

}  // namespace cyktest

#define CYK_CHECK(cond) ::cyktest::check(static_cast<bool>(cond), #cond, __FILE__, __LINE__)
#define CYK_CHECK_NEAR(a, b, tol) ::cyktest::checkNear(static_cast<double>(a), static_cast<double>(b), static_cast<double>(tol), #a " ~ " #b, __FILE__, __LINE__)
#define CYK_SECTION(name) std::printf("- %s\n", name)

// ---------------------------------------------------------------------------
// Global operator new/delete replacement counting heap allocations.
// ---------------------------------------------------------------------------
// ThreadSanitizer's runtime defines operator new/delete itself (a second definition fails to
// link): under TSan the heap is not counted and the zero-allocation checks only see CyKine's
// aligned allocations. Every other build counts.
#if defined(__SANITIZE_THREAD__)
#define CYKTEST_COUNT_HEAP 0
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
#define CYKTEST_COUNT_HEAP 0
#endif
#endif
#ifndef CYKTEST_COUNT_HEAP
#define CYKTEST_COUNT_HEAP 1
#endif

#if CYKTEST_COUNT_HEAP
#if defined(_MSC_VER)
#include <malloc.h>
#define CYKTEST_ALIGNED_ALLOC(size, align) _aligned_malloc(size, align)
#define CYKTEST_ALIGNED_FREE(p) _aligned_free(p)
#else
#define CYKTEST_ALIGNED_ALLOC(size, align) std::aligned_alloc(align, ((size) + (align) - 1) / (align) * (align))
#define CYKTEST_ALIGNED_FREE(p) std::free(p)
#endif

// GCC 13 cannot tell that these replacements pair malloc with free themselves and reports
// -Wmismatched-new-delete on every delete below (an error with -Werror).
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
#endif

void* operator new(cysokl::usize size) {
    ::cyktest::gHeapAllocations.fetch_add(1, std::memory_order_relaxed);
    if (void* p = std::malloc(size == 0 ? 1 : size)) {
        return p;
    }
    throw std::bad_alloc();
}
void* operator new[](cysokl::usize size) { return ::operator new(size); }
void* operator new(cysokl::usize size, const std::nothrow_t&) noexcept {
    ::cyktest::gHeapAllocations.fetch_add(1, std::memory_order_relaxed);
    return std::malloc(size == 0 ? 1 : size);
}
void* operator new[](cysokl::usize size, const std::nothrow_t& t) noexcept { return ::operator new(size, t); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, cysokl::usize) noexcept { std::free(p); }
void operator delete[](void* p, cysokl::usize) noexcept { std::free(p); }
void* operator new(cysokl::usize size, std::align_val_t align) {
    ::cyktest::gHeapAllocations.fetch_add(1, std::memory_order_relaxed);
    if (void* p = CYKTEST_ALIGNED_ALLOC(size == 0 ? 1 : size, static_cast<cysokl::usize>(align))) {
        return p;
    }
    throw std::bad_alloc();
}
void* operator new[](cysokl::usize size, std::align_val_t align) { return ::operator new(size, align); }
void operator delete(void* p, std::align_val_t) noexcept { CYKTEST_ALIGNED_FREE(p); }
void operator delete[](void* p, std::align_val_t) noexcept { CYKTEST_ALIGNED_FREE(p); }
void operator delete(void* p, cysokl::usize, std::align_val_t) noexcept { CYKTEST_ALIGNED_FREE(p); }
void operator delete[](void* p, cysokl::usize, std::align_val_t) noexcept { CYKTEST_ALIGNED_FREE(p); }

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif

#endif  // CYKTEST_COUNT_HEAP
