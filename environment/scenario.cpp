#include <environment/scenario.hpp>
#include <algorithm>

#include <utils/assert.hpp>

#include <fstream>
#include <sstream>

namespace lamapf {
void Scenario::build_candidates() {
    ASSERT(instance_ != nullptr, "scenario is not bound to an instance");
    const Grid &grid = instance_->grid();
    uint32_t k_max = 0;
    for (uint32_t k: instance_->size_classes()) {
        k_max = std::max(k_max, k);
    }
    candidates_.assign(k_max + 1, {});
    for (uint32_t k: instance_->size_classes()) {
        auto &list = candidates_[k];
        for (uint32_t pos = 1; pos < grid.cells_num(); pos++) {
            if (grid.is_free(pos, k)) {
                list.push_back(pos);
            }
        }
        VERIFY(!list.empty(),
               "V^(" + std::to_string(k) + ") is empty: no goal can be assigned");
    }
}

Scenario Scenario::random(const Instance &instance, uint64_t seed) {
    Scenario s;
    s.instance_ = &instance;
    s.seed_ = seed;
    s.rnd_ = Randomizer(seed);
    s.build_candidates();
    return s;
}

Scenario Scenario::from_file(const std::string &path, const Instance &instance) {
    Scenario s;
    s.instance_ = &instance;
    s.build_candidates();

    std::ifstream input(path);
    VERIFY(input.is_open(), "cannot open goal sequence file: " + path);

    const Grid &grid = instance.grid();
    std::string line;
    while (std::getline(input, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::istringstream stream(line);
        std::vector<uint32_t> goals;
        int32_t row = 0, col = 0;
        while (stream >> row >> col) {
            uint32_t pos = grid.to_pos(row, col);
            VERIFY(pos != 0, "goal outside the map in " + path);
            goals.push_back(pos);
        }
        s.scripted_.push_back(std::move(goals));
    }

    VERIFY(s.scripted_.size() >= instance.agents_num(),
           "goal sequence file has fewer lines than agents");
    s.cursor_.assign(instance.agents_num(), 0);
    return s;
}

void Scenario::reset(uint64_t seed) {
    seed_ = seed;
    rnd_ = Randomizer(seed);
    if (!cursor_.empty()) {
        std::fill(cursor_.begin(), cursor_.end(), 0u);
    }
}

uint32_t Scenario::next_goal(uint32_t agent, uint32_t current_pos) {
    ASSERT(instance_ != nullptr, "scenario is not bound to an instance");
    const Agent &a = instance_->agents()[agent];
    const Grid &grid = instance_->grid();

    if (!scripted_.empty()) {
        const auto &list = scripted_[agent];
        VERIFY(!list.empty(), "empty goal sequence for agent " + std::to_string(agent));
        for (uint32_t tries = 0; tries < list.size(); tries++) {
            uint32_t pos = list[cursor_[agent] % list.size()];
            cursor_[agent]++;
            if (pos != current_pos && grid.is_free(pos, a.k) &&
                grid.connected(current_pos, pos, a.k)) {
                return pos;
            }
        }
        FAILED_ASSERT("no reachable goal in the sequence for agent " +
                      std::to_string(agent));
        return current_pos;
    }

    const auto &list = candidates_[a.k];
    for (uint32_t tries = 0; tries < 1000; tries++) {
        uint32_t pos = list[static_cast<size_t>(rnd_.get(0, static_cast<int64_t>(list.size()) - 1))];
        if (pos != current_pos && grid.connected(current_pos, pos, a.k)) {
            return pos;
        }
    }

    for (uint32_t pos: list) {
        if (pos != current_pos && grid.connected(current_pos, pos, a.k)) {
            return pos;
        }
    }
    FAILED_ASSERT("agent " + std::to_string(agent) +
                  " has no alternative goal in its component of G^(k)");
    return current_pos;
}
}// namespace lamapf
