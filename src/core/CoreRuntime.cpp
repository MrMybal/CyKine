// CyKine — Core runtime pieces: aligned memory, frame allocator, job systems, version.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#include <cysokl/types/Primitives.h>
#include "core/Trace.h"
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
std::atomic<cysokl::u64> gAlignedAllocations{0};
}  // namespace

cysokl::u64 alignedAllocationCount() { return gAlignedAllocations.load(std::memory_order_relaxed); }

void* alignedAllocate(cysokl::usize size, cysokl::usize alignment) {
    if (size == 0) {
        return nullptr;
    }
    gAlignedAllocations.fetch_add(1, std::memory_order_relaxed);
#if defined(_MSC_VER)
    return _aligned_malloc(size, alignment);
#else
    const cysokl::usize rounded = ((size + alignment - 1) / alignment) * alignment;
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
Status FrameAllocator::create(cysokl::usize capacityBytes) {
    if (!storage_.resize(capacityBytes)) {
        return Status::OutOfMemory;
    }
    offset_ = 0;
    highWater_ = 0;
    return Status::Ok;
}

void* FrameAllocator::allocate(cysokl::usize size, cysokl::usize alignment) {
    if (alignment == 0) {
        alignment = 1;
    }
    const auto base = reinterpret_cast<cysokl::uptr>(storage_.data());
    const cysokl::uptr current = base + offset_;
    const cysokl::uptr aligned = (current + alignment - 1) & ~(static_cast<cysokl::uptr>(alignment) - 1);
    const cysokl::usize newOffset = static_cast<cysokl::usize>(aligned - base) + size;
    if (storage_.data() == nullptr || newOffset > storage_.size()) {
        return nullptr;
    }
    offset_ = newOffset;
    highWater_ = offset_ > highWater_ ? offset_ : highWater_;
    return reinterpret_cast<void*>(aligned);
}

// --- Job systems -----------------------------------------------------------
void InlineJobSystem::parallelFor(cysokl::u32 count, cysokl::u32 grain, RangeJobFn fn, void* context) {
    CYKINE_TRACE_SCOPE("CyKine.InlineJobSystem::parallelFor");
    if (fn == nullptr || count == 0) {
        return;
    }
    grain = grain == 0 ? 1 : grain;
    for (cysokl::u32 begin = 0; begin < count; begin += grain) {
        const cysokl::u32 end = (count - begin) < grain ? count : begin + grain;
        fn(context, begin, end);
    }
}

ThreadPoolJobSystem::ThreadPoolJobSystem(cysokl::u32 threadCount) {
    if (threadCount == 0) {
        const unsigned hw = std::thread::hardware_concurrency();
        threadCount = hw > 1 ? hw - 1 : 0;
    }
    threads_.reserve(threadCount);
    for (cysokl::u32 i = 0; i < threadCount; ++i) {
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
void runRange(std::atomic<cysokl::u32>& next, cysokl::u32 count, cysokl::u32 grain, RangeJobFn fn, void* context) {
    CYKINE_TRACE_SCOPE("CyKine.runRange");
    for (;;) {
        const cysokl::u32 begin = next.fetch_add(grain);
        if (begin >= count) {
            break;
        }
        const cysokl::u32 end = (count - begin) < grain ? count : begin + grain;
        fn(context, begin, end);
    }
}
}  // namespace

void ThreadPoolJobSystem::workerLoop() {
    CYKINE_TRACE_THREAD("CyKine.Worker");
    cysokl::u64 seen = 0;
    for (;;) {
        RangeJobFn fn = nullptr;
        void* context = nullptr;
        cysokl::u32 count = 0;
        cysokl::u32 grain = 1;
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

void ThreadPoolJobSystem::parallelFor(cysokl::u32 count, cysokl::u32 grain, RangeJobFn fn, void* context) {
    CYKINE_TRACE_SCOPE("CyKine.ThreadPoolJobSystem::parallelFor");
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
