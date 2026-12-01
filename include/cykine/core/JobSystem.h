// CyKine — Injectable job system (function pointer + context, no std::function allocations).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cysokl/types/Primitives.h>
#include <mutex>
#include <thread>
#include <vector>

namespace cykine {

/// Range job: processes items [begin, end).
using RangeJobFn = void (*)(void* context, cysokl::u32 begin, cysokl::u32 end);

class IJobSystem {
public:
    virtual ~IJobSystem() = default;
    virtual cysokl::u32 workerCount() const = 0;
    /// Splits [0, count) in chunks of `grain` and blocks until every chunk is done.
    virtual void parallelFor(cysokl::u32 count, cysokl::u32 grain, RangeJobFn fn, void* context) = 0;
};

/// Serial fallback (deterministic, default).
class InlineJobSystem final : public IJobSystem {
public:
    cysokl::u32 workerCount() const override { return 1; }
    void parallelFor(cysokl::u32 count, cysokl::u32 grain, RangeJobFn fn, void* context) override;
};

/// Minimal fixed-size thread pool. Threads are created once; parallelFor() never allocates.
class ThreadPoolJobSystem final : public IJobSystem {
public:
    explicit ThreadPoolJobSystem(cysokl::u32 threadCount = 0);
    ~ThreadPoolJobSystem() override;
    ThreadPoolJobSystem(const ThreadPoolJobSystem&) = delete;
    ThreadPoolJobSystem& operator=(const ThreadPoolJobSystem&) = delete;

    cysokl::u32 workerCount() const override { return static_cast<cysokl::u32>(threads_.size()) + 1; }
    void parallelFor(cysokl::u32 count, cysokl::u32 grain, RangeJobFn fn, void* context) override;

private:
    void workerLoop();

    std::vector<std::thread> threads_;
    std::mutex mutex_;
    std::condition_variable wake_;
    std::condition_variable done_;
    cysokl::u64 generation_ = 0;
    bool stop_ = false;
    RangeJobFn fn_ = nullptr;
    void* context_ = nullptr;
    cysokl::u32 count_ = 0;
    cysokl::u32 grain_ = 1;
    std::atomic<cysokl::u32> next_{0};
    std::atomic<cysokl::u32> activeWorkers_{0};
};

/// Process-wide default job system (InlineJobSystem unless overridden).
IJobSystem& defaultJobSystem();
void setDefaultJobSystem(IJobSystem* jobSystem);

}  // namespace cykine
