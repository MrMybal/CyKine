// CyKine — Linear per-thread frame allocator (preallocated, zero heap traffic per frame).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "cykine/core/Memory.h"
#include "cykine/core/Status.h"

namespace cykine {

class FrameAllocator {
public:
    using Marker = size_t;

    FrameAllocator() = default;
    explicit FrameAllocator(size_t capacityBytes) { (void)create(capacityBytes); }

    /// Allocates the backing block (creation time only).
    Status create(size_t capacityBytes);

    /// Bump allocation; returns nullptr when exhausted (never touches the heap).
    void* allocate(size_t size, size_t alignment = 16);

    template <typename T>
    T* allocateArray(size_t count) {
        static_assert(std::is_trivially_copyable_v<T>, "frame allocations must be trivially copyable");
        return static_cast<T*>(allocate(count * sizeof(T), alignof(T) > 16 ? alignof(T) : 16));
    }

    Marker mark() const { return offset_; }
    void rewind(Marker marker) { offset_ = marker <= offset_ ? marker : offset_; }
    void reset() { offset_ = 0; }

    size_t capacity() const { return storage_.size(); }
    size_t used() const { return offset_; }
    size_t highWater() const { return highWater_; }

private:
    AlignedArray<uint8_t> storage_;
    size_t offset_ = 0;
    size_t highWater_ = 0;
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
