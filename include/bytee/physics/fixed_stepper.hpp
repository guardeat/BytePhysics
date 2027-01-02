#pragma once

// FixedStepper: turns variable frame times into fixed simulation steps — what keeps a simulation stable and
// reproducible whatever the frame rate. Leftover time carries over to the next frame; after a long hitch the backlog
// beyond max_steps is dropped (at most one step stays owed), so a slow frame never snowballs.
//
//   physics::FixedStepper stepper{{.step = 1.0f / 60.0f}};
//   // every frame:
//   stepper.advance(frame_seconds, [&](float dt) {
//       world.drive(body, drives);     // per-step work: drives, character moves...
//       world.step(dt);
//       handle(world.contacts());      // ...and each step's contacts
//   });
//   const float alpha = stepper.alpha(); // blend the last two states for rendering
//
// Header-only; independent of any implementation.

#include <bytee/physics/config.hpp>
#include <bytee/physics/world.hpp>

#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstdint>

namespace bytee::physics {

struct FixedStepperDesc {
    float step = 1.0f / 60.0f;   // seconds per step (> 0)
    std::uint32_t max_steps = 8; // at most this many steps per advance (> 0)
};

class FixedStepper {
private:
    float step_;
    std::uint32_t max_steps_;
    float leftover_ = 0.0f; // simulated time owed to the next advance, in [0, step_)

public:
    explicit FixedStepper(const FixedStepperDesc& desc = {}) noexcept
        : step_(desc.step)
        , max_steps_(desc.max_steps) {
        BYTEE_PHYSICS_ASSERT(desc.step > 0.0f && std::isfinite(desc.step) && desc.max_steps > 0,
                             "fixed stepper: step {} must be positive and max_steps {} at least 1", desc.step,
                             desc.max_steps);
    }

    // Calls `step_function(step())` once per fixed step that fits in the leftover plus `seconds` (≥ 0), at most
    // max_steps times. Returns the steps taken.
    template <std::invocable<float> StepFunction_>
    std::uint32_t advance(float seconds, StepFunction_&& step_function) {
        BYTEE_PHYSICS_ASSERT(seconds >= 0.0f && std::isfinite(seconds), "advance: {} s is not a frame time", seconds);
        leftover_ += seconds;
        std::uint32_t steps = 0;
        while (leftover_ >= step_ && steps < max_steps_) {
            step_function(step_);
            leftover_ -= step_;
            ++steps;
        }
        if (leftover_ >= step_) {
            leftover_ = std::fmod(leftover_, step_); // the dropped backlog of a hitch
        }
        return steps;
    }

    // Steps `world` alone.
    std::uint32_t advance(World& world, float seconds, const ParallelFor& parallel_for = {}) {
        return advance(seconds, [&](float step) { world.step(step, parallel_for); });
    }

    // How far into the next step the leftover reaches, in [0, 1): the weight of the newest state when blending the
    // last two for rendering.
    [[nodiscard]] float alpha() const noexcept { return leftover_ / step_; }
    [[nodiscard]] float step() const noexcept { return step_; }
    [[nodiscard]] std::uint32_t max_steps() const noexcept { return max_steps_; }
    // Forgets the leftover (after a teleport or a pause).
    void reset() noexcept { leftover_ = 0.0f; }
};

} // namespace bytee::physics
