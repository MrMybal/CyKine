// CyKine — Aligned owning arrays (allocation only at creation time, never in evaluate()).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <cstddef>
#include <cysokl/types/Primitives.h>
#include <cstring>
#include <new>
#include <span>
#include <type_traits>
#include <utility>

namespace cykine {

inline constexpr cysokl::usize kSimdAlignment = 64;  // AVX-512 / cache-line friendly

void* alignedAllocate(cysokl::usize size, cysokl::usize alignment);
void alignedFree(void* ptr);
/// Number of alignedAllocate() calls since process start (zero-allocation audits).
cysokl::u64 alignedAllocationCount();

/// Fixed-size, 64-byte aligned array of trivially copyable values.
template <typename T>
class AlignedArray {
    static_assert(std::is_trivially_copyable_v<T>, "AlignedArray requires trivially copyable T");

public:
    AlignedArray() = default;
    explicit AlignedArray(cysokl::usize count) { (void)resize(count); }
    AlignedArray(const AlignedArray& other) { *this = other; }
    AlignedArray(AlignedArray&& other) noexcept { swap(other); }
    ~AlignedArray() { reset(); }

    AlignedArray& operator=(const AlignedArray& other) {
        if (this != &other) {
            (void)resize(other.size_);
            if (size_ > 0) {
                std::memcpy(static_cast<void*>(data_), other.data_, size_ * sizeof(T));
            }
        }
        return *this;
    }
    AlignedArray& operator=(AlignedArray&& other) noexcept {
        if (this != &other) {
            reset();
            swap(other);
        }
        return *this;
    }

    /// (Re)allocates storage; elements are value-initialized. Never call in evaluate().
    bool resize(cysokl::usize count) {
        if (count == size_) {
            return true;
        }
        reset();
        if (count == 0) {
            return true;
        }
        void* mem = alignedAllocate(count * sizeof(T), kSimdAlignment);
        if (mem == nullptr) {
            return false;
        }
        data_ = static_cast<T*>(mem);
        size_ = count;
        for (cysokl::usize i = 0; i < count; ++i) {
            new (&data_[i]) T{};
        }
        return true;
    }

    void reset() {
        if (data_ != nullptr) {
            alignedFree(data_);
        }
        data_ = nullptr;
        size_ = 0;
    }

    void fill(const T& value) {
        for (cysokl::usize i = 0; i < size_; ++i) {
            data_[i] = value;
        }
    }

    void swap(AlignedArray& other) noexcept {
        std::swap(data_, other.data_);
        std::swap(size_, other.size_);
    }

    T* data() { return data_; }
    const T* data() const { return data_; }
    cysokl::usize size() const { return size_; }
    bool empty() const { return size_ == 0; }
    T& operator[](cysokl::usize i) { return data_[i]; }
    const T& operator[](cysokl::usize i) const { return data_[i]; }
    T* begin() { return data_; }
    T* end() { return data_ + size_; }
    const T* begin() const { return data_; }
    const T* end() const { return data_ + size_; }
    std::span<T> span() { return {data_, size_}; }
    std::span<const T> span() const { return {data_, size_}; }

private:
    T* data_ = nullptr;
    cysokl::usize size_ = 0;
};

/// Rounds `value` up to a multiple of `multiple`.
constexpr cysokl::u32 roundUp(cysokl::u32 value, cysokl::u32 multiple) {
    return multiple == 0 ? value : ((value + multiple - 1) / multiple) * multiple;
}

}  // namespace cykine
