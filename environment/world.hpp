#pragma once

#include <environment/collision.hpp>
#include <environment/instance.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace lamapf {

// Priority rules. In LA this is not cosmetic: an agent sitting on its goal
// blocks (2k+1)^2 cells, so the rules behave qualitatively differently
// than in the point-agent case.
enum class PriorityRule : uint8_t {
    SHORTER_DISTANCE = 0,
    LONGER_ELAPSED = 1,
    LARGER_AGENT = 2,
    SINCE_GOAL = 3,
    // size tiers, SINCE_GOAL inside a tier
    TIER_LARGE_FIRST = 4,// 5x5 before 3x3 before 1x1
    TIER_SMALL_FIRST = 5,// 1x1 before 3x3 before 5x5
    // SINCE_GOAL shifted by lambda * k ticks (set_size_bias): lambda > 0 favours
    // small agents, but a large agent that waited lambda * k ticks longer wins
    SIZE_BIAS = 6,
    // SHORTER_DISTANCE, but an agent that has not reached a goal for T ticks
    // (set_priority_age) goes before all others, ordered among them by SINCE_GOAL:
    // the oldest agent is eventually the top one and stays top (theorem 1 holds)
    SD_AGED = 8,
    // the rule of the official MD-PIBT / multi-size EPIBT scripts: since_goal, and until the
    // agent first reaches a goal, plus its distance to the goal at t = 0 (farther first)
    SG_DIST = 9,
};

const char *priority_rule_name(PriorityRule rule);

// Mutable run state: positions, goals, priorities.
// validate() checks actions independently of planner reservation tables.
// A cell-based fast path uses the pairwise implementation for diagnostics.
class World {
public:
    enum class ConflictKind : uint8_t {
        VERTEX = 0,
        EDGE = 1,
        FOLLOWER = 2,
    };

    struct Conflict {
        uint32_t a = 0;
        uint32_t b = 0;
        uint32_t timestep = 0;
        ConflictKind kind = ConflictKind::VERTEX;

        [[nodiscard]] std::string describe() const;
    };

    explicit World(const Instance &instance);

    void reset();

    [[nodiscard]] const Instance &instance() const { return *instance_; }
    [[nodiscard]] uint32_t agents_num() const { return instance_->agents_num(); }
    [[nodiscard]] uint32_t time() const { return time_; }

    [[nodiscard]] uint32_t node(uint32_t agent) const { return nodes_[agent]; }
    [[nodiscard]] uint32_t pos(uint32_t agent) const { return positions_[agent]; }
    [[nodiscard]] uint8_t dir(uint32_t agent) const;
    [[nodiscard]] Position position(uint32_t agent) const;
    [[nodiscard]] uint32_t size_of(uint32_t agent) const {
        return instance_->agents()[agent].k;
    }

    [[nodiscard]] const std::vector<uint32_t> &nodes() const { return nodes_; }
    [[nodiscard]] const std::vector<uint32_t> &positions() const { return positions_; }
    [[nodiscard]] const std::vector<uint32_t> &sizes() const { return sizes_; }

    [[nodiscard]] uint32_t goal(uint32_t agent) const { return goals_[agent]; }
    void set_goal(uint32_t agent, uint32_t goal_pos);

    [[nodiscard]] bool at_goal(uint32_t agent) const {
        return positions_[agent] == goals_[agent];
    }

    [[nodiscard]] uint32_t elapsed(uint32_t agent) const { return elapsed_[agent]; }

    [[nodiscard]] uint32_t since_goal(uint32_t agent) const { return since_goal_[agent]; }

    static constexpr int64_t SINCE_GOAL_BASE = 1 << 30;

    static constexpr int64_t DISABLED = -1;
    [[nodiscard]] int64_t priority(uint32_t agent) const { return priorities_[agent]; }
    void set_priority(uint32_t agent, int64_t value) { priorities_[agent] = value; }
    [[nodiscard]] bool is_disabled(uint32_t agent) const {
        return priorities_[agent] == DISABLED;
    }

    void refresh_priorities(PriorityRule rule);
    void set_size_bias(int64_t lambda) { size_bias_ = lambda; }
    void set_priority_age(int64_t ticks) { priority_age_ = ticks; }

    [[nodiscard]] uint32_t distance_to_goal(uint32_t agent) const;

    [[nodiscard]] uint64_t blocked_goal_area() const;

    [[nodiscard]] bool validate(const std::vector<ActionType> &actions,
                               std::vector<Conflict> *out = nullptr) const;

    void apply(const std::vector<ActionType> &actions);

    [[nodiscard]] uint32_t simulate(uint32_t agent, ActionType action) const;

private:
    [[nodiscard]] bool validate_pairwise(const std::vector<ActionType> &actions,
                                        std::vector<Conflict> *out) const;

    const Instance *instance_ = nullptr;
    bool guided_priorities_ = false;
    int64_t size_bias_ = 0;
    int64_t priority_age_ = 200;

    uint32_t time_ = 0;
    std::vector<uint32_t> nodes_;
    std::vector<uint32_t> positions_;
    std::vector<uint32_t> sizes_;
    std::vector<uint32_t> goals_;
    std::vector<uint32_t> elapsed_;
    std::vector<uint32_t> since_goal_;
    // distance to the goal at the first refresh, until the agent first reaches a goal (SG_DIST)
    std::vector<int64_t> first_dist_;
    std::vector<int64_t> priorities_;
};
}// namespace lamapf