#pragma once

// Callers' threads for World::step(seconds, jobs).

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <thread>
#include <vector>

namespace bytee::tests {

// Everything on the calling thread, the last range first.
struct SerialLoops {
    template <class Function_>
    void parallel_for(std::size_t count, std::size_t range_size, Function_&& function) {
        for (std::size_t range = (count + range_size - 1) / range_size; range-- > 0;) {
            function(range * range_size, std::min((range + 1) * range_size, count));
        }
    }
};

// On the calling thread and `helpers` more, started for every loop.
struct ThreadLoops {
    std::size_t helpers = 3;

    template <class Function_>
    void parallel_for(std::size_t count, std::size_t range_size, Function_&& function) {
        std::atomic<std::size_t> next = 0;
        const auto work = [&] {
            for (std::size_t begin = next.fetch_add(range_size); begin < count; begin = next.fetch_add(range_size)) {
                function(begin, std::min(begin + range_size, count));
            }
        };
        std::vector<std::jthread> threads;
        for (std::size_t i = 0; i < helpers; ++i) {
            threads.emplace_back(work);
        }
        work();
    }
};

} // namespace bytee::tests
