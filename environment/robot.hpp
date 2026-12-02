#pragma once

#include <environment/grid.hpp>
#include <environment/position.hpp>
#include <utils/assert.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace lamapf {

// Agent of size class k: side 2k+1, anchored at the centre cell.
struct Agent {
    uint32_t k = 0;
    uint32_t start = 0;
    uint32_t goal = 0;
    uint8_t start_dir = 0;

    [[nodiscard]] uint32_t side() const { return 2 * k + 1; }
    [[nodiscard]] uint32_t area() const { return side() * side(); }
};

class AgentSet {
public:
    AgentSet() = default;

    [[nodiscard]] uint32_t size() const { return static_cast<uint32_t>(agents_.size()); }
    [[nodiscard]] bool empty() const { return agents_.empty(); }

    Agent &operator[](uint32_t i) {
        ASSERT(i < agents_.size(), "invalid agent index");
        return agents_[i];
    }
    const Agent &operator[](uint32_t i) const {
        ASSERT(i < agents_.size(), "invalid agent index");
        return agents_[i];
    }

    [[nodiscard]] auto begin() const { return agents_.begin(); }
    [[nodiscard]] auto end() const { return agents_.end(); }

    void push_back(const Agent &agent) { agents_.push_back(agent); }
    void clear() { agents_.clear(); }
    void reserve(uint32_t n) { agents_.reserve(n); }

    [[nodiscard]] std::vector<uint32_t> size_classes() const;
    [[nodiscard]] uint32_t max_size_class() const;
    [[nodiscard]] uint32_t min_size_class() const;

    [[nodiscard]] double size_ratio() const;

    [[nodiscard]] double occupancy(const Grid &grid) const;

    enum class SizeColumn : uint8_t {
        SIDE_LENGTH = 0,
        RADIUS = 1,
        ABSENT = 2,
    };

    enum class EvenSidePolicy : uint8_t {
        REJECT = 0,
        ROUND_UP = 1,
    };

    struct ScenFormat {
        SizeColumn size_column = SizeColumn::SIDE_LENGTH;
        EvenSidePolicy even_policy = EvenSidePolicy::REJECT;
        uint32_t default_k = 0;
        uint32_t num_agents = 0;

        [[nodiscard]] static ScenFormat mdpibt() { return {}; }
        [[nodiscard]] static ScenFormat native() {
            ScenFormat f;
            f.size_column = SizeColumn::RADIUS;
            return f;
        }
        mutable uint32_t rounded_up = 0;
    };

    static AgentSet from_scen(const std::string &path, const Grid &grid,
                              const ScenFormat &format);

    void to_scen(const std::string &path, const Grid &grid,
                 const std::string &map_name) const;

    struct Validation {
        bool ok = true;
        std::vector<uint32_t> start_not_free;
        std::vector<uint32_t> goal_not_free;
        std::vector<uint32_t> disconnected;
        std::vector<std::pair<uint32_t, uint32_t>> start_overlaps;
        std::vector<std::pair<uint32_t, uint32_t>> goal_overlaps;

        [[nodiscard]] std::string report() const;
    };

    [[nodiscard]] Validation validate(const Grid &grid) const;

private:
    std::vector<Agent> agents_;
};
}// namespace lamapf
