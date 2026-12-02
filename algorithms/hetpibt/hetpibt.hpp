#pragma once

#include <algorithms/base.hpp>
#include <algorithms/common/reservation.hpp>
#include <algorithms/common/step_context.hpp>

#include <string>
#include <vector>

namespace lamapf {
struct HetPIBTConfig {
    CommonConfig common;

    uint32_t base_depth = 0;

    bool scale_depth_by_size = true;

    bool single_blocker_only = true;
    uint32_t max_blockers = 4;

    uint32_t max_candidates = 16;

    uint32_t max_chain = 16;

    uint64_t attempt_budget_factor = 8;

    [[nodiscard]] std::string describe() const;
};

// HetPIBT baseline: keep-out zones over committed paths and look-ahead
// scaled by the size ratio. See README for what degenerates here.
class HetPIBTPlanner final : public Planner {
public:
    struct Stats {
        uint64_t root_calls = 0;
        uint64_t searches = 0;
        uint64_t expansions = 0;
        uint64_t chains = 0;
        uint64_t multi_block = 0;
        uint64_t stayed = 0;
        uint64_t timeouts = 0;

        [[nodiscard]] std::string describe() const;
    };

    HetPIBTPlanner(const Instance &instance, HetPIBTConfig config);

    [[nodiscard]] std::string name() const override;
    std::vector<ActionType> plan(const World &world, TimePoint deadline) override;
    void on_step_end(const World &world) override;
    void reset() override;
    [[nodiscard]] bool last_call_timed_out() const override { return timed_out_; }
    [[nodiscard]] std::string stats_string() const override { return stats_.describe(); }

    [[nodiscard]] const Stats &stats() const { return stats_; }

private:
    static constexpr uint32_t MAX_STATE_BLOCKERS = 4;

    struct SearchState {
        uint32_t node = 0;
        uint32_t tick = 0;
        uint32_t parent = 0;
        ActionType action = ActionType::WAIT;
    };

    struct Candidate {
        int64_t score = 0;
        int64_t tie = 0;
        uint32_t tick = 0;
        uint8_t blockers_num = 0;
        uint32_t blockers[MAX_STATE_BLOCKERS]{};
        CellPath cells{};
        ActionType action = ActionType::WAIT;
    };

    void search(uint32_t agent, uint32_t depth, std::vector<Candidate> &out);

    bool traverse(uint32_t agent, uint32_t depth, uint32_t chain);

    void materialise(uint32_t agent, uint32_t state, CellPath &cells,
                     ActionType &first_action) const;

    void commit(uint32_t agent, const Candidate &candidate, uint32_t level);
    void rollback_to(size_t mark);
    void park(uint32_t agent);
    void unpark(uint32_t agent);

    [[nodiscard]] bool outside_keep_out(uint32_t centre, uint32_t k) const;
    [[nodiscard]] uint32_t depth_for(uint32_t pusher, uint32_t blocked) const;

    [[nodiscard]] int64_t score_of(uint32_t agent, uint32_t node, uint32_t tick) const;

    HetPIBTConfig config_;
    StepContext ctx_;
    const Instance *instance_ = nullptr;
    const World *world_ = nullptr;
    ReservationTable table_;

    uint32_t n_ = 0;
    uint32_t horizon_ = 1;

    std::vector<uint8_t> planned_;
    std::vector<uint8_t> in_chain_;
    std::vector<uint8_t> parked_;
    std::vector<ActionType> plan_action_;

    std::vector<uint32_t> keep_out_;
    std::vector<uint32_t> keep_out_cells_;

    struct Commit {
        uint32_t agent = 0;
        uint32_t level = 0;
        size_t keep_out_begin = 0;
        bool self_was_parked = false;
        uint8_t blockers_num = 0;
        uint32_t blockers[MAX_STATE_BLOCKERS]{};
    };
    std::vector<Commit> commit_stack_;

    std::vector<SearchState> states_;
    std::vector<uint16_t> tick_mask_;
    std::vector<uint32_t> touched_;

    ConflictScanner scanner_;
    std::vector<std::vector<Candidate>> candidates_by_level_;
    std::vector<uint32_t> blockers_buffer_;
    CellPath cells_buffer_{};

    uint64_t attempts_ = 0, attempt_budget_ = 0;
    TimePoint deadline_{};
    Stats stats_;
    bool timed_out_ = false;
};
}// namespace lamapf
