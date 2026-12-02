#pragma once

#include <chrono>
#include <cstdint>

namespace lamapf {
using Clock = std::chrono::steady_clock;
using TimePoint = Clock::time_point;
using Milliseconds = std::chrono::milliseconds;
using Nanoseconds = std::chrono::nanoseconds;

inline TimePoint now() {
    return Clock::now();
}

inline TimePoint deadline_in(uint32_t ms) {
    return now() + Milliseconds(ms);
}

class Timer {
public:
    Timer() : start_(now()) {}

    void reset() { start_ = now(); }

    [[nodiscard]] double seconds() const {
        return static_cast<double>(nanoseconds()) * 1e-9;
    }

    [[nodiscard]] uint64_t milliseconds() const {
        return static_cast<uint64_t>(
                std::chrono::duration_cast<Milliseconds>(now() - start_).count());
    }

    [[nodiscard]] uint64_t nanoseconds() const {
        return static_cast<uint64_t>(
                std::chrono::duration_cast<Nanoseconds>(now() - start_).count());
    }

private:
    TimePoint start_;
};
}// namespace lamapf
