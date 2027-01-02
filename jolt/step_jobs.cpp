#include "step_jobs.hpp"

#include <bytee/physics/config.hpp>
#include <bytee/physics/world.hpp>

#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsUpdateContext.h>
#include <algorithm>

namespace bytee::physics::detail {

static_assert(World::k_max_threads == JPH::PhysicsUpdateContext::cMaxConcurrency);

void StepJobs::Queue::push(Job* job) noexcept {
    BYTEE_PHYSICS_ASSERT(count_ < jobs_.size(), "{} jobs are queued: each is queued once", count_);
    jobs_[(first_ + count_) % jobs_.size()] = job;
    ++count_;
}

StepJobs::Job* StepJobs::Queue::pop() noexcept {
    Job* const job = jobs_[first_];
    first_ = (first_ + 1) % jobs_.size();
    --count_;
    return job;
}

StepJobs::StepJobs(std::uint32_t max_threads)
    : JobSystemWithBarrier(JPH::cMaxPhysicsBarriers)
    , max_threads_(max_threads)
    , queue_(JPH::cMaxPhysicsJobs) {
    jobs_.Init(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsJobs);
}

std::uint32_t StepJobs::threads_for(std::uint32_t moving_bodies) const noexcept {
    constexpr std::uint32_t k_bodies_per_thread = 200; // measured: waking a thread for fewer costs more than it saves
    return std::min(1 + moving_bodies / k_bodies_per_thread, max_threads_);
}

void StepJobs::begin() {
    const std::scoped_lock lock{mutex_};
    stepping_ = true;
}

void StepJobs::end() {
    const std::scoped_lock lock{mutex_};
    stepping_ = false;
    while (!queue_.empty()) { // done by who waited for them
        queue_.pop()->Release();
    }
    work_changed_.notify_all();
}

void StepJobs::help() {
    std::unique_lock lock{mutex_};
    while (true) {
        ++idle_helpers_;
        work_changed_.wait(lock, [this] { return !queue_.empty() || !stepping_; });
        --idle_helpers_;
        if (!stepping_) {
            return;
        }
        Job* const job = queue_.pop();
        lock.unlock();
        job->Execute(); // nothing, when who waits for it was faster
        job->Release();
        lock.lock();
    }
}

StepJobs::Job* StepJobs::make_job(const char* name, JPH::ColorArg color, const JobFunction& function,
                                  JPH::uint32 dependencies) {
    const JPH::uint32 index = jobs_.ConstructObject(name, color, this, function, dependencies);
    BYTEE_PHYSICS_ASSERT(index != jobs_.cInvalidObjectIndex, "a step needs more than {} jobs: take shorter steps",
                         JPH::cMaxPhysicsJobs);
    return &jobs_.Get(index);
}

JPH::JobHandle StepJobs::CreateJob(const char* name, JPH::ColorArg color, const JobFunction& function,
                                   JPH::uint32 dependencies) {
    JobHandle handle{make_job(name, color, function, dependencies)};
    if (dependencies == 0) {
        QueueJob(handle.GetPtr());
    }
    return handle;
}

void StepJobs::CreateJobs(const char* name, JPH::ColorArg color, const JobFunction& function, JobHandle* out,
                          JPH::uint32 count, JPH::uint32 dependencies) {
    for (JPH::uint32 i = 0; i < count; ++i) {
        out[i] = CreateJob(name, color, function, dependencies);
    }
}

void StepJobs::QueueJob(Job* job) {
    QueueJobs(&job, 1);
}

void StepJobs::QueueJobs(Job** jobs, JPH::uint count) {
    if (threads_ == 1) {
        return; // who waits for them does them
    }
    bool wake = false;
    {
        const std::scoped_lock lock{mutex_};
        for (JPH::uint i = 0; i < count; ++i) {
            jobs[i]->AddRef(); // the queue's
            queue_.push(jobs[i]);
        }
        wake = idle_helpers_ > 0;
    }
    if (!wake) {
        return;
    }
    if (count == 1) {
        work_changed_.notify_one();
    } else {
        work_changed_.notify_all();
    }
}

void StepJobs::FreeJob(Job* job) {
    jobs_.DestructObject(job);
}

} // namespace bytee::physics::detail
