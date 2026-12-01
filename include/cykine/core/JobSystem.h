// CyKine — Injectable job system (function pointer + context, no std::function allocations).
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

namespace cykine {

/// Range job: processes items [begin, end).
using RangeJobFn = void (*)(void* context, uint32_t begin, uint32_t end);

class IJobSystem {
public:
    virtual ~IJobSystem() = default;
    virtual uint32_t workerCount() const = 0;
    /// Splits [0, count) in chunks of `grain` and blocks until every chunk is done.
    virtual void parallelFor(uint32_t count, uint32_t grain, RangeJobFn fn, void* context) = 0;
};

/// Serial fallback (deterministic, default).
class InlineJobSystem final : public IJobSystem {
public:
    uint32_t workerCount() const override { return 1; }
    void parallelFor(uint32_t count, uint32_t grain, RangeJobFn fn, void* context) override;
};

/// Minimal fixed-size thread pool. Threads are created once; parallelFor() never allocates.
class ThreadPoolJobSystem final : public IJobSystem {
public:
    explicit ThreadPoolJobSystem(uint32_t threadCount = 0);
    ~ThreadPoolJobSystem() override;
    ThreadPoolJobSystem(const ThreadPoolJobSystem&) = delete;
    ThreadPoolJobSystem& operator=(const ThreadPoolJobSystem&) = delete;

    uint32_t workerCount() const override { return static_cast<uint32_t>(threads_.size()) + 1; }
    void parallelFor(uint32_t count, uint32_t grain, RangeJobFn fn, void* context) override;

private:
    void workerLoop();

    std::vector<std::thread> threads_;
    std::mutex mutex_;
    std::condition_variable wake_;
    std::condition_variable done_;
    uint64_t generation_ = 0;
    bool stop_ = false;
    RangeJobFn fn_ = nullptr;
    void* context_ = nullptr;
    uint32_t count_ = 0;
    uint32_t grain_ = 1;
    std::atomic<uint32_t> next_{0};
    std::atomic<uint32_t> activeWorkers_{0};
};

/// Process-wide default job system (InlineJobSystem unless overridden).
IJobSystem& defaultJobSystem();
void setDefaultJobSystem(IJobSystem* jobSystem);

}  // namespace cykine
