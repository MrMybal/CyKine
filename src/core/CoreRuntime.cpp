// CyKine — Core runtime pieces: aligned memory, frame allocator, job systems, version.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <atomic>
#include <cstdlib>

#include "cykine/core/FrameAllocator.h"
#include "cykine/core/JobSystem.h"
#include "cykine/core/Memory.h"
#include "cykine/core/Version.h"

#include <cyskalyr/core/Approx.h>

#if defined(_MSC_VER)
#include <malloc.h>
#endif

namespace cykine {

const char* versionString() { return CYKINE_VERSION_STRING; }

bool libraryFloatEnvironmentIsStrict() { return cyskalyr::floatEnvironmentIsStrict(); }

namespace {
std::atomic<uint64_t> gAlignedAllocations{0};
}  // namespace

uint64_t alignedAllocationCount() { return gAlignedAllocations.load(std::memory_order_relaxed); }

void* alignedAllocate(size_t size, size_t alignment) {
    if (size == 0) {
        return nullptr;
    }
    gAlignedAllocations.fetch_add(1, std::memory_order_relaxed);
#if defined(_MSC_VER)
    return _aligned_malloc(size, alignment);
#else
    const size_t rounded = ((size + alignment - 1) / alignment) * alignment;
    return std::aligned_alloc(alignment, rounded);
#endif
}

void alignedFree(void* ptr) {
#if defined(_MSC_VER)
    _aligned_free(ptr);
#else
    std::free(ptr);
#endif
}

// --- FrameAllocator --------------------------------------------------------
Status FrameAllocator::create(size_t capacityBytes) {
    if (!storage_.resize(capacityBytes)) {
        return Status::OutOfMemory;
    }
    offset_ = 0;
    highWater_ = 0;
    return Status::Ok;
}

void* FrameAllocator::allocate(size_t size, size_t alignment) {
    if (alignment == 0) {
        alignment = 1;
    }
    const auto base = reinterpret_cast<uintptr_t>(storage_.data());
    const uintptr_t current = base + offset_;
    const uintptr_t aligned = (current + alignment - 1) & ~(static_cast<uintptr_t>(alignment) - 1);
    const size_t newOffset = static_cast<size_t>(aligned - base) + size;
    if (storage_.data() == nullptr || newOffset > storage_.size()) {
        return nullptr;
    }
    offset_ = newOffset;
    highWater_ = offset_ > highWater_ ? offset_ : highWater_;
    return reinterpret_cast<void*>(aligned);
}

// --- Job systems -----------------------------------------------------------
void InlineJobSystem::parallelFor(uint32_t count, uint32_t grain, RangeJobFn fn, void* context) {
    if (fn == nullptr || count == 0) {
        return;
    }
    grain = grain == 0 ? 1 : grain;
    for (uint32_t begin = 0; begin < count; begin += grain) {
        const uint32_t end = (count - begin) < grain ? count : begin + grain;
        fn(context, begin, end);
    }
}

ThreadPoolJobSystem::ThreadPoolJobSystem(uint32_t threadCount) {
    if (threadCount == 0) {
        const unsigned hw = std::thread::hardware_concurrency();
        threadCount = hw > 1 ? hw - 1 : 0;
    }
    threads_.reserve(threadCount);
    for (uint32_t i = 0; i < threadCount; ++i) {
        threads_.emplace_back([this] { workerLoop(); });
    }
}

ThreadPoolJobSystem::~ThreadPoolJobSystem() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
        ++generation_;
    }
    wake_.notify_all();
    for (auto& t : threads_) {
        t.join();
    }
}

namespace {
void runRange(std::atomic<uint32_t>& next, uint32_t count, uint32_t grain, RangeJobFn fn, void* context) {
    for (;;) {
        const uint32_t begin = next.fetch_add(grain);
        if (begin >= count) {
            break;
        }
        const uint32_t end = (count - begin) < grain ? count : begin + grain;
        fn(context, begin, end);
    }
}
}  // namespace

void ThreadPoolJobSystem::workerLoop() {
    uint64_t seen = 0;
    for (;;) {
        RangeJobFn fn = nullptr;
        void* context = nullptr;
        uint32_t count = 0;
        uint32_t grain = 1;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [&] { return generation_ != seen; });
            seen = generation_;
            if (stop_) {
                return;
            }
            fn = fn_;
            context = context_;
            count = count_;
            grain = grain_;
            activeWorkers_.fetch_add(1);
        }
        if (fn != nullptr) {
            runRange(next_, count, grain, fn, context);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            activeWorkers_.fetch_sub(1);
        }
        done_.notify_all();
    }
}

void ThreadPoolJobSystem::parallelFor(uint32_t count, uint32_t grain, RangeJobFn fn, void* context) {
    if (fn == nullptr || count == 0) {
        return;
    }
    grain = grain == 0 ? 1 : grain;
    if (threads_.empty() || count <= grain) {
        InlineJobSystem inlineJobs;
        inlineJobs.parallelFor(count, grain, fn, context);
        return;
    }
    {
        std::unique_lock<std::mutex> lock(mutex_);
        done_.wait(lock, [&] { return activeWorkers_.load() == 0; });
        fn_ = fn;
        context_ = context;
        count_ = count;
        grain_ = grain;
        next_.store(0);
        ++generation_;
    }
    wake_.notify_all();
    runRange(next_, count, grain, fn, context);
    std::unique_lock<std::mutex> lock(mutex_);
    done_.wait(lock, [&] { return activeWorkers_.load() == 0; });
}

namespace {
InlineJobSystem gInlineJobs;
IJobSystem* gDefaultJobs = &gInlineJobs;
}  // namespace

IJobSystem& defaultJobSystem() { return *gDefaultJobs; }
void setDefaultJobSystem(IJobSystem* jobSystem) { gDefaultJobs = jobSystem != nullptr ? jobSystem : &gInlineJobs; }

}  // namespace cykine
