#include <algorithms/pibt/pibt.hpp>
#include <algorithm>

#include <utils/assert.hpp>

#include <cstdlib>
#include <sstream>
#include <cmath>

namespace lamapf {
std::string PIBTConfig::describe() const {
    std::ostringstream out;
    out << "PIBT{" << common.describe();
    if (!yield_sideways) out << ", no_yield_sideways";
    out << '}';
    return out.str();
}

std::string PIBTPlanner::Stats::describe() const {
    std::ostringstream out;
    out << "roots=" << root_calls << " attempts=" << attempts
        << " timeouts=" << timeouts;
    if (reroots > 0) out << " reroots=" << reroots;
    return out.str();
}

// ============================================================================

PIBTPlanner::PIBTPlanner(const Instance &instance, PIBTConfig config)
    : config_(config),
      ctx_(instance, instance.kinematics().pibt_horizon(), config.common),
      n_(instance.agents_num()) {
    scanner_.assign(n_);
    table_.init(instance.grid(), n_, ctx_.horizon());

    desires_.assign(n_, ctx_.wait_op());
    visited_.assign(n_, 0);
    accepted_.assign(n_, 0);
}

std::string PIBTPlanner::name() const {
    return config_.describe();
}

void PIBTPlanner::reset() {
    std::fill(desires_.begin(), desires_.end(), ctx_.wait_op());
    std::fill(visited_.begin(), visited_.end(), 0);
    visit_version_ = 0;
    stats_ = Stats{};
    timed_out_ = false;
}

bool PIBTPlanner::is_sideways(uint32_t agent, uint32_t op) const {
    if (!push_active_) return false;

    const Grid &grid = ctx_.grid();
    const int32_t from_row = grid.row_of(push_from_), from_col = grid.col_of(push_from_);
    const int32_t d_row = grid.row_of(push_to_) - from_row;
    const int32_t d_col = grid.col_of(push_to_) - from_col;
    if (d_row == 0 && d_col == 0) return false;

    const uint32_t *nodes = ctx_.omap_of(agent).nodes(ctx_.base_node(agent), op);
    const uint32_t tail =
            ctx_.instance().graph_of_agent(agent).pos_of(nodes[ctx_.horizon() - 1]);

    const int32_t need = static_cast<int32_t>(push_k_ + ctx_.size_of(agent) + 1);
    if (std::abs(d_row) >= std::abs(d_col)) {
        return std::abs(grid.col_of(tail) - from_col) >= need;
    }
    return std::abs(grid.row_of(tail) - from_row) >= need;
}

PIBTPlanner::RetType PIBTPlanner::build(uint32_t agent) {
    if ((recursion_counter_ & 3u) == 0 && now() >= deadline_) {
        timed_out_ = true;
        return RetType::REJECTED;
    }

    visited_[agent] = visit_version_;
    stats_.attempts++;

    const uint32_t old_desired = desires_[agent];

    const bool two_pass = config_.yield_sideways && push_active_;

    for (uint32_t pass = two_pass ? 0u : 1u; pass < 2; pass++) {
        for (uint32_t op: ctx_.candidates(agent)) {
            if (pass == 0 && !is_sideways(agent, op)) continue;
            if (pass == 1 && two_pass && is_sideways(agent, op)) continue;

            ctx_.fill_cells(agent, op, cells_buffer_);
            uint32_t other = scanner_.single(ctx_, table_, agent, cells_buffer_);

            if (other == ConflictScanner::NO_AGENT) {
                desires_[agent] = op;
                table_.reserve(agent, ctx_.size_of(agent), cells_buffer_);
                accepted_[agent] = visit_version_;
                return RetType::ACCEPTED;
            }
            if (other == ConflictScanner::MULTI_AGENT) continue;

            if (visited_[other] == visit_version_) continue;
            if (ctx_.rank(other) <= root_rank_) continue;

            table_.release(other, ctx_.size_of(other));
            desires_[agent] = op;
            table_.reserve(agent, ctx_.size_of(agent), cells_buffer_);

            const bool saved_active = push_active_;
            const uint32_t saved_from = push_from_, saved_to = push_to_,
                           saved_k = push_k_;
            push_active_ = true;
            push_from_ = ctx_.base_pos(agent);
            push_to_ = cells_buffer_[ctx_.horizon() - 1];
            push_k_ = ctx_.size_of(agent);

            recursion_counter_++;
            RetType res = build(other);

            push_active_ = saved_active;
            push_from_ = saved_from;
            push_to_ = saved_to;
            push_k_ = saved_k;

            if (res == RetType::ACCEPTED) {
                accepted_[agent] = visit_version_;
                return res;
            }

            table_.release(agent, ctx_.size_of(agent));
            ctx_.fill_cells(other, desires_[other], cells_buffer_);
            table_.reserve(other, ctx_.size_of(other), cells_buffer_);

            if (res == RetType::REJECTED) {
                desires_[agent] = old_desired;
                return res;
            }
        }
    }

    desires_[agent] = old_desired;
    return RetType::FAILED;
}

void PIBTPlanner::build_root(uint32_t agent) {
    stats_.root_calls++;
    recursion_counter_ = 0;
    root_rank_ = ctx_.rank(agent);
    push_active_ = false;

    table_.release(agent, ctx_.size_of(agent));
    if (build(agent) != RetType::ACCEPTED) {
        ctx_.fill_cells(agent, desires_[agent], cells_buffer_);
        table_.reserve(agent, ctx_.size_of(agent), cells_buffer_);
    }
}

// ============================================================================
// Planner
// ============================================================================

std::vector<ActionType> PIBTPlanner::plan(const World &world, TimePoint deadline) {
    timed_out_ = false;
    deadline_ = deadline;

    CandidatePolicy policy;
    policy.canonical_only = true;
    policy.include_wait_operation = true;
    ctx_.begin_step(world, policy, /*need_candidates=*/true);

    const uint32_t wait = ctx_.wait_op();
    std::fill(desires_.begin(), desires_.end(), wait);
    table_.clear_planning_layers();
    table_.set_base(ctx_.base_positions(), ctx_.sizes());
    for (uint32_t r = 0; r < n_; r++) {
        ctx_.fill_cells(r, wait, cells_buffer_);
        table_.reserve(r, ctx_.size_of(r), cells_buffer_);
    }

    visit_version_++;
    for (uint32_t r: ctx_.order()) {
        if (now() >= deadline) {
            timed_out_ = true;
            stats_.timeouts++;
            break;
        }
        if (visited_[r] != visit_version_) {
            build_root(r);
        } else if (ctx_.config().reroot_failed && accepted_[r] != visit_version_) {
            // pushed, could not make way (it stays): under RM it may still rotate,
            // and the pusher may have left, so let it choose for itself
            stats_.reroots++;
            build_root(r);
        }
    }

    std::vector<ActionType> actions(n_);
    for (uint32_t r = 0; r < n_; r++) {
        actions[r] = ctx_.first_action(desires_[r]);
    }
    return actions;
}

void PIBTPlanner::on_step_end(const World &world) {
    (void) world;
}
}// namespace lamapf
