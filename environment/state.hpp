#pragma once

#include <cstdint>
#include <functional>

namespace lamapf {
struct State {
    uint32_t node = 0;
    uint32_t time = 0;

    State() = default;
    State(uint32_t node, uint32_t time) : node(node), time(time) {}

    friend bool operator==(const State &a, const State &b) {
        return a.node == b.node && a.time == b.time;
    }
    friend bool operator!=(const State &a, const State &b) { return !(a == b); }
    friend bool operator<(const State &a, const State &b) {
        if (a.time != b.time) return a.time < b.time;
        return a.node < b.node;
    }

    struct Hasher {
        uint64_t operator()(const State &s) const {
            return static_cast<uint64_t>(s.node) * 1000003ull + s.time;
        }
    };
};
}// namespace lamapf
