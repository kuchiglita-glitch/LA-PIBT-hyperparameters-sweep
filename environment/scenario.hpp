#pragma once

#include <environment/instance.hpp>
#include <utils/randomizer.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace lamapf {

// Goal stream. One goal per agent in one-shot; in lifelong a new goal is
// issued on arrival, either from a file or deterministically from a seed.
class Scenario {
public:
    Scenario() = default;

    static Scenario random(const Instance &instance, uint64_t seed);

    static Scenario from_file(const std::string &path, const Instance &instance);

    uint32_t next_goal(uint32_t agent, uint32_t current_pos);

    void reset(uint64_t seed);

private:
    const Instance *instance_ = nullptr;
    Randomizer rnd_;
    uint64_t seed_ = 0;

    std::vector<std::vector<uint32_t>> scripted_;
    std::vector<uint32_t> cursor_;

    std::vector<std::vector<uint32_t>> candidates_;

    void build_candidates();
};
}// namespace lamapf
