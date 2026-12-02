#pragma once

#include <algorithms/base.hpp>
#include <algorithms/common/inherit.hpp>
#include <algorithms/common/reservation.hpp>
#include <algorithms/common/step_context.hpp>
#include <algorithms/md_pibt/agent_queue.hpp>
#include <algorithms/md_pibt/dependency.hpp>

#include <array>
#include <string>
#include <vector>

namespace lamapf {
enum class FindPathMode : uint8_t {
    EPIBT = 0,
    PIBT = 1,
};

const char *find_path_mode_name(FindPathMode mode);
FindPathMode find_path_mode_from_string(const std::string &str);

struct MDPIBTConfig {
    CommonConfig common;

    uint32_t max_bump_agents = 4;
    uint32_t max_replan = 1000;
    // m
    FindPathMode find_path_mode = FindPathMode::EPIBT;

    ParentSelection soft_fail_parent = ParentSelection::LATEST;
    ParentSelection hard_fail_parent = ParentSelection::LATEST;

    bool queue_as_stack = true;
    bool add_soft_edges = true;  // Definition 3
    bool allow_replan_l2h = true;// Section IV-C.2
    bool allow_multiple_hard_fail = false;

    bool include_wait_operation = true;
    uint32_t commit_steps = 1;

    uint64_t attempt_budget_factor = 4;

    [[nodiscard]] std::string describe() const;
};

// MD-PIBT: resolves paths that collide with several agents at once via an
// agent dependency graph.
class MDPIBTPlanner final : public Planner {
public:
    static constexpr uint32_t NO_OP = OperationSet::NO_OP;

    struct Stats {
        uint64_t reroots = 0;
        uint64_t root_calls = 0;
        uint64_t attempts = 0;
        uint64_t hard_failures = 0;
        uint64_t replans = 0;
        uint64_t aborted_calls = 0;
        uint64_t timeouts = 0;
        uint64_t inherited_repairs = 0;
        std::array<uint64_t, 17> dependency_hist{};

        [[nodiscard]] std::string describe() const;
    };

    MDPIBTPlanner(const Instance &instance, MDPIBTConfig config);

    [[nodiscard]] std::string name() const override;
    std::vector<ActionType> plan(const World &world, TimePoint deadline) override;
    void on_step_end(const World &world) override;
    void reset() override;
    [[nodiscard]] bool last_call_timed_out() const override { return timed_out_; }
    [[nodiscard]] std::string stats_string() const override { return stats_.describe(); }

    [[nodiscard]] const Stats &stats() const { return stats_; }
    [[nodiscard]] uint64_t memory_bytes() const { return ctx_.memory_bytes(); }
    [[nodiscard]] uint32_t bump_limit(uint32_t k) const;

private:
    void init_tables();
    void solve(TimePoint deadline);
    void call(uint32_t root, TimePoint deadline);
    bool find_best_path(uint32_t agent, int64_t root_rank, uint32_t &out_op);
    void remove_dependency(uint32_t root);
    void force_to_safe(uint32_t agent);
    void push_children(std::vector<uint32_t> &agents);
    void commit();
    void rollback();
    void reserve_op(ReservationTable &table, uint32_t agent, uint32_t op);

    [[nodiscard]] bool in_call(uint32_t agent) const {
        return in_call_version_[agent] == call_counter_;
    }
    void mark_in_call(uint32_t agent) { in_call_version_[agent] = call_counter_; }
    void unmark_in_call(uint32_t agent) { in_call_version_[agent] = 0; }

    MDPIBTConfig config_;
    StepContext ctx_;
    ConflictScanner scanner_;

    uint32_t n_ = 0;

    ReservationTable safe_, tentative_;
    std::vector<uint32_t> safe_desires_, tent_desires_;
    std::vector<uint32_t> inherited_, chosen_;

    std::vector<uint8_t> planned_;
    std::vector<uint8_t> ever_planned_;
    std::vector<uint32_t> path_idx_;
    std::vector<uint32_t> attempt_;
    std::vector<uint32_t> in_call_version_;

    AgentQueue queue_;
    AgDG dep_;

    std::vector<uint32_t> conflict_buffer_, soft_buffer_, tentative_buffer_;
    std::vector<uint32_t> parents_buffer_, affected_buffer_, child_buffer_;
    std::vector<uint32_t> pending_roots_, planned_list_, commit_buffer_;
    std::vector<uint32_t> dirty_path_idx_;

    uint32_t call_counter_ = 0;
    uint64_t attempt_budget_ = 0;
    uint32_t commit_left_ = 0;

    CellPath cells_buffer_{}, cells_buffer2_{};

    Stats stats_;
    bool timed_out_ = false;
};
}// namespace lamapf
