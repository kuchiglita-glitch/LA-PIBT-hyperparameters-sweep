#pragma once

#include <algorithms/base.hpp>
#include <algorithms/common/step_context.hpp>

#include <string>
#include <unordered_map>
#include <vector>

namespace lamapf {
struct PPConfig {
    CommonConfig common;

    uint32_t max_horizon = 0;
    uint32_t horizon_factor = 4;

    uint32_t restarts = 0;

    uint32_t replan_period = 0;

    [[nodiscard]] std::string describe() const;
};

// Prioritized planning baseline: full space-time A* per agent in priority
// order, with iterative pinning of agents that find no path.
class PPPlanner final : public Planner {
public:
    struct Stats {
        uint64_t replans = 0;
        uint64_t searches = 0;
        uint64_t expansions = 0;
        uint64_t failed_agents = 0;
        uint64_t restarts_used = 0;
        uint64_t timeouts = 0;

        [[nodiscard]] std::string describe() const;
    };

    PPPlanner(const Instance &instance, PPConfig config);

    [[nodiscard]] std::string name() const override;
    std::vector<ActionType> plan(const World &world, TimePoint deadline) override;
    void on_step_end(const World &world) override;
    void reset() override;
    [[nodiscard]] bool last_call_timed_out() const override { return timed_out_; }
    [[nodiscard]] std::string stats_string() const override { return stats_.describe(); }

    [[nodiscard]] const Stats &stats() const { return stats_; }

private:
    struct SpaceTime {
        std::unordered_map<uint64_t, uint32_t> cells;
        std::vector<uint32_t> parked_from;
        std::vector<uint32_t> free_from;
        std::vector<std::vector<uint32_t>> centers;

        void init(uint32_t cells_num, uint32_t agents_num);
        void clear();
        [[nodiscard]] uint32_t owner(uint32_t cell, uint32_t t) const;
        [[nodiscard]] uint32_t center_at(uint32_t agent, uint32_t t) const;
    };

    bool plan_all(const World &world, TimePoint deadline);
    bool plan_pass(const World &world, const std::vector<uint32_t> &order,
                   TimePoint deadline);
    bool search_agent(const World &world, uint32_t agent, uint32_t start_node,
                      TimePoint deadline);
    void reserve_agent(uint32_t agent, uint32_t k);
    [[nodiscard]] bool plan_matches(const World &world) const;

    [[nodiscard]] bool vertex_free(uint32_t centre, uint32_t k, uint32_t t) const;
    [[nodiscard]] bool edge_free(uint32_t from, uint32_t to, uint32_t k,
                                 uint32_t t) const;
    [[nodiscard]] uint32_t earliest_settle(uint32_t centre, uint32_t k) const;

    PPConfig config_;
    const Instance *instance_ = nullptr;
    uint32_t n_ = 0;
    uint32_t horizon_ = 0;

    SpaceTime table_;

    std::vector<std::vector<uint32_t>> paths_;
    std::vector<std::vector<ActionType>> actions_;
    uint32_t plan_cursor_ = 0;
    std::vector<uint8_t> pinned_;
    std::vector<uint32_t> goal_snapshot_;
    bool have_plan_ = false;
    uint32_t steps_since_replan_ = 0;

    std::unordered_map<uint64_t, uint32_t> g_value_;
    std::unordered_map<uint64_t, uint64_t> came_from_;
    std::unordered_map<uint64_t, uint8_t> came_action_;

    Randomizer rnd_;
    Stats stats_;
    bool timed_out_ = false;
};
}// namespace lamapf
