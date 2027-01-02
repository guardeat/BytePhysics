#pragma once

// Private to bytee::physics_jolt: the jobs of a step, on the program's threads (docs/architecture.md §12).

#include "jolt.hpp"

#include <bytee/physics/parallel_for.hpp>

#include <Jolt/Core/FixedSizeFreeList.h>
#include <Jolt/Core/JobSystemWithBarrier.h>
#include <atomic>
#include <concepts>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <vector>

namespace bytee::physics::detail {

// Jolt splits a step into jobs that wait for each other and start new ones, which a parallel loop cannot express. So
// one loop spans the whole step: the first thread to arrive takes the step, every other one helps with the jobs that
// come up until the step is over. The step needs no helper: who waits for jobs does those nobody has taken. So it works
// with any loop, even one that runs everything on its caller, in any order.
class StepJobs final : public JPH::JobSystemWithBarrier {
private:
    // First in, first out. Never full: it holds each job once, and there are no more jobs than it has room for.
    class Queue {
    private:
        std::vector<Job*> jobs_;
        std::size_t first_ = 0;
        std::size_t count_ = 0;

    public:
        explicit Queue(std::size_t capacity)
            : jobs_(capacity) {}

        [[nodiscard]] bool empty() const noexcept { return count_ == 0; }
        void push(Job* job) noexcept;
        [[nodiscard]] Job* pop() noexcept;
    };

    std::uint32_t max_threads_;
    std::uint32_t threads_ = 1; // of the running step
    JPH::FixedSizeFreeList<Job> jobs_;
    std::mutex mutex_; // guards everything below
    std::condition_variable work_changed_;
    Queue queue_;
    std::uint32_t idle_helpers_ = 0;
    bool stepping_ = false;

public:
    explicit StepJobs(std::uint32_t max_threads);

    // Calls `step` once, which may use this job system, and returns when it is done. As many threads of `parallel_for`
    // as `moving_bodies` are worth share the work; for few, and without threads, it all happens here.
    template <std::invocable Step_>
    void run(const ParallelFor& parallel_for, std::uint32_t moving_bodies, Step_&& step) {
        threads_ = parallel_for.has_threads() ? threads_for(moving_bodies) : 1;
        if (threads_ == 1) {
            step();
            return;
        }
        begin();
        std::atomic<bool> taken = false;
        parallel_for(threads_, 1, [&](std::size_t, std::size_t) {
            if (taken.exchange(true, std::memory_order_relaxed)) {
                help();
            } else {
                step();
                end();
            }
        });
    }

    // JPH::JobSystem
    [[nodiscard]] int GetMaxConcurrency() const override { return static_cast<int>(threads_); }
    [[nodiscard]] JobHandle CreateJob(const char* name, JPH::ColorArg color, const JobFunction& function,
                                      JPH::uint32 dependencies) override;
    void CreateJobs(const char* name, JPH::ColorArg color, const JobFunction& function, JobHandle* out,
                    JPH::uint32 count, JPH::uint32 dependencies) override;

private:
    [[nodiscard]] std::uint32_t threads_for(std::uint32_t moving_bodies) const noexcept;
    void begin();
    void end();
    void help();

    [[nodiscard]] Job* make_job(const char* name, JPH::ColorArg color, const JobFunction& function,
                                JPH::uint32 dependencies);
    void QueueJob(Job* job) override;
    void QueueJobs(Job** jobs, JPH::uint count) override;
    void FreeJob(Job* job) override;
};

} // namespace bytee::physics::detail
