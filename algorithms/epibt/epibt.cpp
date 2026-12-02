#include <algorithms/epibt/epibt.hpp>

#include <utils/assert.hpp>

#include <algorithm>
#include <cstdlib>
#include <sstream>
#include <cmath>

namespace lamapf {
std::string EPIBTConfig::describe() const {
    std::ostringstream out;
    out << "EPIBT{" << common.describe() << ", L=" << revisit_limit;
    if (revisit_inc_on_backtrack) out << "+inc";
    if (include_wait_operation) out << ", wait_op";
    if (commit_steps != 1) out << ", commit=" << commit_steps;
    if (!yield_sideways) out << ", no_yield_sideways";
    if (repush_accepted) out << ", repush_accepted";
    out << '}';
    return out.str();
}

std::string EPIBTPlanner::Stats::describe() const {
    std::ostringstream out;
    out << "roots=" << root_calls << " attempts=" << attempts
        << " backtracks=" << backtracks << " timeouts=" << timeouts
        << " inherited_repairs=" << inherited_repairs;
    if (reroots > 0) out << " reroots=" << reroots;
    if (failed_pushes > 0) out << " failed_pushes=" << failed_pushes;
    return out.str();
}

// ============================================================================

EPIBTPlanner::EPIBTPlanner(const Instance &instance, EPIBTConfig config)
    : config_(config), ctx_(instance, instance.horizon(), config.common),
      n_(instance.agents_num()) {
    scanner_.assign(n_);
    table_.init(instance.grid(), n_, ctx_.horizon());

    inherited_.assign(n_, ctx_.wait_op());
    desires_.assign(n_, ctx_.wait_op());
    chosen_.assign(n_, ctx_.wait_op());
    visited_.assign(n_, 0);
    visited_num_.assign(n_, 0);
    curr_visited_.assign(n_, 0);
    accepted_.assign(n_, 0);
    rank_.assign(n_, 0);
}

std::string EPIBTPlanner::name() const {
    return config_.describe();
}

void EPIBTPlanner::reset() {
    std::fill(inherited_.begin(), inherited_.end(), ctx_.wait_op());
    std::fill(chosen_.begin(), chosen_.end(), ctx_.wait_op());
    visit_version_ = 0;
    commit_left_ = 0;
    stats_ = Stats{};
    push_log_ = PushLog{};
    timed_out_ = false;
}

void EPIBTPlanner::reserve_op(uint32_t agent, uint32_t op) {
    ctx_.fill_cells(agent, op, cells_buffer2_);
    table_.reserve(agent, ctx_.size_of(agent), cells_buffer2_);
}

// The pushed agent ends at least k_pusher + k_agent + 1 cells off the pusher's start
// across the push direction.
bool EPIBTPlanner::is_sideways(uint32_t agent, uint32_t op) const {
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

EPIBTPlanner::RetType EPIBTPlanner::build(uint32_t agent) {
    if ((recursion_counter_ & 3u) == 0 && now() >= deadline_) {
        timed_out_ = true;
        return RetType::REJECTED;
    }

    if (visited_[agent] != visit_version_) {
        visited_num_[agent] = 0;
    }
    visited_num_[agent]++;
    visited_[agent] = visit_version_;
    curr_visited_[agent] = visit_version_;
    stats_.attempts++;

    const uint32_t old_desired = desires_[agent];
    const uint32_t revisit = std::max(1u, config_.revisit_limit);

    const bool two_pass = config_.yield_sideways && push_active_;
    const auto &cands = ctx_.candidates(agent);

    for (uint32_t pass = two_pass ? 0u : 1u; pass < 2; pass++) {
        for (uint32_t op: cands) {
            if (pass == 0 && !is_sideways(agent, op)) continue;
            if (pass == 1 && two_pass && is_sideways(agent, op)) continue;

            ctx_.fill_cells(agent, op, cells_buffer_);
            uint32_t other = scanner_.single(ctx_, table_, agent, cells_buffer_);

            if (other == ConflictScanner::NO_AGENT) {
                desires_[agent] = op;
                table_.reserve(agent, ctx_.size_of(agent), cells_buffer_);
                accepted_[agent] = visit_version_;
                if (config_.repush_accepted) curr_visited_[agent] = 0;
                return RetType::ACCEPTED;
            }
            if (other == ConflictScanner::MULTI_AGENT) continue;

            if (curr_visited_[other] == visit_version_) continue;
            if (visited_[other] == visit_version_ && visited_num_[other] >= revisit) {
                continue;
            }
            if (rank_[other] <= root_rank_) continue;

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
                if (config_.repush_accepted) curr_visited_[agent] = 0;
                return res;
            }
            if (res == RetType::REJECTED) {
                table_.release(agent, ctx_.size_of(agent));
                reserve_op(other, desires_[other]);
                desires_[agent] = old_desired;
                return res;
            }

            // backtrack: the push failed
            stats_.backtracks++;
            stats_.failed_pushes++;
            push_log_.failed(agent, other, ctx_.size_of(agent));
            table_.release(agent, ctx_.size_of(agent));
            reserve_op(other, desires_[other]);

            if (config_.revisit_inc_on_backtrack) {
                visited_num_[agent]++;
            }
        }
    }

    desires_[agent] = old_desired;
    curr_visited_[agent] = 0;
    return RetType::FAILED;
}

void EPIBTPlanner::build_root(uint32_t agent) {
    stats_.root_calls++;
    recursion_counter_ = 0;
    root_rank_ = rank_[agent];
    push_active_ = false;

    table_.release(agent, ctx_.size_of(agent));
    if (build(agent) != RetType::ACCEPTED) {
        reserve_op(agent, desires_[agent]);
    }
}

// ============================================================================
// Planner
// ============================================================================

std::vector<ActionType> EPIBTPlanner::plan(const World &world, TimePoint deadline) {
    timed_out_ = false;
    deadline_ = deadline;

    CandidatePolicy policy;
    policy.canonical_only = false;
    policy.include_wait_operation = config_.include_wait_operation;

    const bool replan = (commit_left_ == 0);
    commit_left_ = replan ? (config_.commit_steps - 1) : (commit_left_ - 1);

    ctx_.begin_step(world, policy, /*need_candidates=*/replan);

    InheritRepair repair;
    repair_inherited(ctx_, scanner_, table_, inherited_, repair);
    stats_.inherited_repairs += repair.repairs;
    desires_ = inherited_;

    if (!replan) {
        chosen_ = desires_;
    } else {
        visit_version_++;
        push_log_.begin_tick();
        reroots_this_tick_ = 0;
        const std::vector<uint32_t> &order = ctx_.order();
        for (uint32_t i = 0; i < order.size(); i++) rank_[order[i]] = i;

        const uint32_t limit = ctx_.config().reroot_limit;
        for (uint32_t r: order) {
            if (now() >= deadline) {
                timed_out_ = true;
                stats_.timeouts++;
                break;
            }
            if (visited_[r] != visit_version_) {
                build_root(r);
            } else if (ctx_.config().reroot_failed && accepted_[r] != visit_version_ &&
                       (limit == 0 || reroots_this_tick_ < limit)) {
                // pushed, could not make way: its previous plan is still reserved;
                // build_root releases it and lets the agent choose for itself
                stats_.reroots++;
                reroots_this_tick_++;
                build_root(r);
            }
        }
        chosen_ = desires_;
    }

    std::vector<ActionType> actions(n_);
    for (uint32_t r = 0; r < n_; r++) {
        actions[r] = ctx_.first_action(chosen_[r]);
    }
    return actions;
}

void EPIBTPlanner::on_step_end(const World &world) {
    (void) world;
    for (uint32_t r = 0; r < n_; r++) {
        inherited_[r] = ctx_.next_op(chosen_[r]);
    }
}
}// namespace lamapf
