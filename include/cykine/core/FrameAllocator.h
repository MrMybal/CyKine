// CyKine — Linear per-thread frame allocator (preallocated, zero heap traffic per frame).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstddef>
#include <cysokl/types/Primitives.h>
#include <type_traits>

#include "cykine/core/Memory.h"
#include "cykine/core/Status.h"

namespace cykine {

class FrameAllocator {
public:
    using Marker = cysokl::usize;

    FrameAllocator() = default;
    explicit FrameAllocator(cysokl::usize capacityBytes) { (void)create(capacityBytes); }

    /// Allocates the backing block (creation time only).
    Status create(cysokl::usize capacityBytes);

    /// Bump allocation; returns nullptr when exhausted (never touches the heap).
    void* allocate(cysokl::usize size, cysokl::usize alignment = 16);

    template <typename T>
    T* allocateArray(cysokl::usize count) {
        static_assert(std::is_trivially_copyable_v<T>, "frame allocations must be trivially copyable");
        return static_cast<T*>(allocate(count * sizeof(T), alignof(T) > 16 ? alignof(T) : 16));
    }

    Marker mark() const { return offset_; }
    void rewind(Marker marker) { offset_ = marker <= offset_ ? marker : offset_; }
    void reset() { offset_ = 0; }

    cysokl::usize capacity() const { return storage_.size(); }
    cysokl::usize used() const { return offset_; }
    cysokl::usize highWater() const { return highWater_; }

private:
    AlignedArray<cysokl::u8> storage_;
    cysokl::usize offset_ = 0;
    cysokl::usize highWater_ = 0;
};

/// RAII scope restoring the allocator marker.
class FrameScope {
public:
    explicit FrameScope(FrameAllocator& allocator) : allocator_(allocator), marker_(allocator.mark()) {}
    ~FrameScope() { allocator_.rewind(marker_); }
    FrameScope(const FrameScope&) = delete;
    FrameScope& operator=(const FrameScope&) = delete;

private:
    FrameAllocator& allocator_;
    FrameAllocator::Marker marker_;
};

}  // namespace cykine
