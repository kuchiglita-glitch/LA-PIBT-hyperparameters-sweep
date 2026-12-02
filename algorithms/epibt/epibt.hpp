#pragma once

#include <algorithms/base.hpp>
#include <algorithms/common/inherit.hpp>
#include <algorithms/common/push_log.hpp>
#include <algorithms/common/reservation.hpp>
#include <algorithms/common/step_context.hpp>

#include <string>
#include <vector>

namespace lamapf {
struct EPIBTConfig {
    CommonConfig common;

    // L: an agent is visited at most L times per tick
    uint32_t revisit_limit = 3;
    // a failed push also counts as a visit of the pusher (official script: visited[k] += 1)
    bool revisit_inc_on_backtrack = false;

    // the wait-only operation is a candidate also off the goal
    bool include_wait_operation = false;

    uint32_t commit_steps = 1;

    // a pushed agent first tries operations that end sideways of the pusher's motion
    bool yield_sideways = true;

    // hit_k <- 0 on success: an accepted agent can be pushed again in the same tick
    // (official script); off: it stays marked until the end of the tick
    bool repush_accepted = false;

    [[nodiscard]] std::string describe() const;
};

// EPIBT: PIBT over multi-action operations of horizon w.
class EPIBTPlanner final : public Planner {
public:
    struct Stats {
        uint64_t root_calls = 0;
        uint64_t attempts = 0;
        uint64_t backtracks = 0;
        uint64_t timeouts = 0;
        uint64_t inherited_repairs = 0;
        uint64_t reroots = 0;
        uint64_t failed_pushes = 0;

        [[nodiscard]] std::string describe() const;
    };

    EPIBTPlanner(const Instance &instance, EPIBTConfig config);

    [[nodiscard]] std::string name() const override;
    std::vector<ActionType> plan(const World &world, TimePoint deadline) override;
    void on_step_end(const World &world) override;
    void reset() override;
    [[nodiscard]] bool last_call_timed_out() const override { return timed_out_; }
    [[nodiscard]] std::string stats_string() const override { return stats_.describe(); }
    [[nodiscard]] const PushLog *push_log() const override { return &push_log_; }

    [[nodiscard]] const Stats &stats() const { return stats_; }
    [[nodiscard]] uint64_t memory_bytes() const { return ctx_.memory_bytes(); }

private:
    enum class RetType { FAILED, ACCEPTED, REJECTED };

    RetType build(uint32_t agent);
    void build_root(uint32_t agent);
    [[nodiscard]] bool is_sideways(uint32_t agent, uint32_t op) const;
    void reserve_op(uint32_t agent, uint32_t op);

    EPIBTConfig config_;
    StepContext ctx_;
    ConflictScanner scanner_;
    ReservationTable table_;

    uint32_t n_ = 0;

    std::vector<uint32_t> inherited_;
    std::vector<uint32_t> desires_;
    std::vector<uint32_t> chosen_;

    std::vector<uint32_t> visited_, visited_num_, curr_visited_;
    std::vector<uint32_t> accepted_;// visit_version_ when the agent's build was accepted
    std::vector<uint32_t> rank_;
    uint32_t reroots_this_tick_ = 0;
    uint32_t visit_version_ = 0;
    uint32_t root_rank_ = 0;

    bool push_active_ = false;
    uint32_t push_from_ = 0, push_to_ = 0, push_k_ = 0;

    uint32_t commit_left_ = 0;

    CellPath cells_buffer_{}, cells_buffer2_{};
    uint64_t recursion_counter_ = 0;
    TimePoint deadline_{};

    Stats stats_;
    PushLog push_log_;
    bool timed_out_ = false;
};
}// namespace lamapf
