#pragma once

#include <algorithms/base.hpp>
#include <algorithms/common/inherit.hpp>
#include <algorithms/common/push_log.hpp>
#include <algorithms/common/reservation.hpp>
#include <algorithms/common/step_context.hpp>

#include <string>
#include <vector>

namespace lamapf {
// SQM = EPIBT_R + S (memory of failed pushes: boost T_B, request T_R, safe top, hold)
// + Q (request ordered by the escape distance) + M (multi-push of smaller agents).
// The EPIBT part (revisit .. yield_sideways) is the same as EPIBTConfig.
struct SQMConfig {
    CommonConfig common;// common.reroot_failed is on (EPIBT_R)

    uint32_t revisit_limit = 3;
    bool revisit_inc_on_backtrack = false;
    bool include_wait_operation = false;
    uint32_t commit_steps = 1;
    bool yield_sideways = true;
    // hit_k <- 0 on success: an accepted agent can be pushed again in the same tick
    bool repush_accepted = false;

    // S: after a failed push A -> B
    // yield_boost = T_B: for T_B ticks B plans right before A (p_B = p_A + eps)
    uint32_t yield_boost = 1;
    // yield_request = T_R: for T_R ticks B prefers operations that clear A's target
    uint32_t yield_request = 3;
    // push_tabu = T: for T ticks A does not push B again (off)
    uint32_t push_tabu = 0;
    // boost never places an agent before the top agent; the top agent ignores requests
    bool yield_safe_top = true;
    // the request orders B's operations by the clearance deficit, not by "clear or not"
    bool yield_graded = true;
    // Q: the request orders operations by the exact escape distance (BFS around the pusher)
    bool yield_escape = true;
    // the top agent whose push failed keeps its place while the pushed agent escapes
    bool yield_hold = true;
    // when a note is written: 0 every failed push; 1 only if E = k_A + k_B + 1 (+2 in RM) > w;
    // 2, 3 measured E (walls; walls and agents) with w < E < inf; 4 every failed push and
    // hold whenever the note is the top agent's and the pushed agent can escape
    uint8_t yield_gate = 4;

    // M: push up to multi_push agents at once if all are smaller than the pusher
    uint32_t multi_push = 4;
    // also agents of the pusher's size (k >= 1 only)
    bool multi_push_same = false;
    // a failed multi-push of agents of the pusher's size leaves a note on every blocker
    bool multi_push_notes = false;

    [[nodiscard]] std::string describe() const;

    // S, Q, M all off, notes only when E > w: SQM reduces to EPIBT_R (ablation base)
    [[nodiscard]] static SQMConfig off() {
        SQMConfig c;
        c.yield_boost = 0;
        c.yield_request = 0;
        c.yield_safe_top = false;
        c.yield_graded = false;
        c.yield_escape = false;
        c.yield_hold = false;
        c.yield_gate = 1;
        c.multi_push = 0;
        return c;
    }
};

// SQM planner: EPIBT over multi-action operations of horizon w plus S, Q, M.
class SQMPlanner final : public Planner {
public:
    struct Stats {
        uint64_t root_calls = 0;
        uint64_t attempts = 0;
        uint64_t backtracks = 0;
        uint64_t timeouts = 0;
        uint64_t inherited_repairs = 0;
        uint64_t reroots = 0;
        uint64_t failed_pushes = 0;
        uint64_t boosted = 0;
        uint64_t requests_served = 0;
        uint64_t tabu_skips = 0;
        uint64_t multi_pushes = 0;
        uint64_t multi_push_fails = 0;
        uint64_t gated = 0;       // notes skipped by --yield-gate
        uint64_t holds = 0;       // planning calls of the top agent that ended in hold
        uint64_t escape_bfs = 0;  // escape maps built (--yield-escape)

        [[nodiscard]] std::string describe() const;
    };

    SQMPlanner(const Instance &instance, SQMConfig config);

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
    void tab_reserve(uint32_t agent, const CellPath &cells);
    void tab_release(uint32_t agent);
    RetType try_multi_push(uint32_t agent, uint32_t op, uint32_t old_desired, uint32_t revisit);
    // blockers of the last multi-push that failed in the recursion (all of them got a note
    // with multi_push_notes)
    std::vector<uint32_t> multi_failed_;
    [[nodiscard]] uint32_t request_deficit(uint32_t agent, uint32_t op) const;
    // escape distance of the agent's operation end: moves to a cell clear of the pusher's
    // target that avoid the pusher's current body (BFS in a window, cached per tick)
    [[nodiscard]] uint32_t escape_dist(uint32_t agent, uint32_t pos);
    struct EscapeMap {
        uint64_t tick = UINT64_MAX;
        uint32_t target = UINT32_MAX, pusher_pos = UINT32_MAX, pusher_k = 0;
        int32_t row0 = 0, col0 = 0, side = 0;
        std::vector<uint16_t> dist;
    };
    std::vector<EscapeMap> escape_maps_;
    std::vector<int32_t> bfs_queue_;
    const World *world_ = nullptr;

    // multi-push rollback: state of an agent before a change
    struct JournalEntry {
        uint32_t agent, op;
        uint8_t in_table;
    };
    void journal(uint32_t agent);
    void rollback(size_t mark, uint32_t keep_on_stack);
    std::vector<JournalEntry> journal_;
    std::vector<uint8_t> in_table_;
    std::vector<uint32_t> rollback_seen_;
    uint32_t rollback_version_ = 0;
    uint32_t top_agent_ = UINT32_MAX;

    SQMConfig config_;
    StepContext ctx_;
    ConflictScanner scanner_;
    ReservationTable table_;

    uint32_t n_ = 0;

    std::vector<uint32_t> inherited_;
    std::vector<uint32_t> desires_;
    std::vector<uint32_t> chosen_;

    std::vector<uint32_t> visited_, visited_num_, curr_visited_;
    std::vector<uint32_t> accepted_;// visit_version_ when the agent's build was accepted

    // failed pushes: pusher, its target centre and size, valid until tick
    struct YieldNote {
        uint32_t pusher = UINT32_MAX;
        uint32_t target = 0;
        uint32_t pusher_k = 0;
        uint64_t boost_until = 0, request_until = 0;
    };
    // returns true when a note was written
    bool note_failed_push(uint32_t pusher, uint32_t pushed, uint32_t target);
    // BFS escape length of pushed out of the footprint of pusher at target (moves; UINT32_MAX
    // if there is none); with_agents: current bodies of the others block too
    [[nodiscard]] uint32_t escape_length(uint32_t pusher, uint32_t pushed, uint32_t target, bool with_agents);
    [[nodiscard]] bool clears_request(uint32_t agent, uint32_t op) const;
    [[nodiscard]] uint32_t rank_of(uint32_t agent) const { return rank_[agent]; }
    std::vector<YieldNote> notes_;
    std::vector<uint32_t> tabu_target_;
    std::vector<uint64_t> tabu_until_;
    std::vector<uint32_t> order_, rank_;
    std::vector<uint8_t> in_order_;
    std::vector<uint32_t> cand_buffer_;
    uint64_t tick_ = 0;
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
