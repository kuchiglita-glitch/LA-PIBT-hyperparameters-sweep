#pragma once

#include <cstdint>
#include <map>
#include <unordered_map>

namespace lamapf {
// Failed pushes over the run. A failed push (a, b) at tick t: agent a pushed agent b and
// the push was rejected by backtracking. A pair counts once per tick. A streak is a maximal
// run of consecutive ticks with a failed push of the same pair; streaks are kept per size
// class k of the pusher. Read-only for the planner: it does not change any decision.
class PushLog {
public:
    struct Summary {
        uint64_t failed_pushes = 0;  // events, a pair may fail several times in a tick
        uint64_t failed_pairs = 0;   // (a, b, t), each pair once per tick
        uint64_t repeated_pairs = 0; // (a, b, t) that also failed at t - 1
        uint32_t max_streak = 0;
        std::map<uint32_t, std::map<uint32_t, uint64_t>> streaks;// k of pusher -> length -> count
    };

    void begin_tick() {
        tick_++;
        // close the streaks that ended before the previous tick (bounds the memory)
        if ((tick_ & 63u) == 0) {
            for (auto it = open_.begin(); it != open_.end();) {
                if (it->second.last + 1 < tick_) {
                    close(it->second);
                    it = open_.erase(it);
                } else {
                    ++it;
                }
            }
        }
    }

    void failed(uint32_t pusher, uint32_t pushed, uint32_t k_pusher) {
        sum_.failed_pushes++;
        const uint64_t key = (static_cast<uint64_t>(pusher) << 32) | pushed;
        auto it = open_.find(key);
        if (it == open_.end()) {
            open_.emplace(key, Streak{1, tick_, k_pusher});
            sum_.failed_pairs++;
            return;
        }
        Streak &s = it->second;
        if (s.last == tick_) return;
        sum_.failed_pairs++;
        if (s.last + 1 == tick_) {
            s.len++;
            sum_.repeated_pairs++;
        } else {
            close(s);
            s.len = 1;
            s.k = k_pusher;
        }
        s.last = tick_;
    }

    // totals with the open streaks closed at the end of the run
    [[nodiscard]] Summary summary() const {
        Summary out = sum_;
        for (const auto &entry: open_) {
            out.streaks[entry.second.k][entry.second.len]++;
            if (entry.second.len > out.max_streak) out.max_streak = entry.second.len;
        }
        return out;
    }

    [[nodiscard]] bool empty() const { return sum_.failed_pushes == 0; }

private:
    struct Streak {
        uint32_t len = 0;
        uint64_t last = 0;
        uint32_t k = 0;
    };

    void close(const Streak &s) {
        sum_.streaks[s.k][s.len]++;
        if (s.len > sum_.max_streak) sum_.max_streak = s.len;
    }

    uint64_t tick_ = 0;
    Summary sum_;
    std::unordered_map<uint64_t, Streak> open_;
};
}// namespace lamapf
