#include <algorithms/md_pibt/md_pibt.hpp>

#include <utils/assert.hpp>

#include <algorithm>
#include <sstream>

namespace lamapf {
const char *find_path_mode_name(FindPathMode mode) {
    return mode == FindPathMode::EPIBT ? "EPIBT" : "PIBT";
}

FindPathMode find_path_mode_from_string(const std::string &str) {
    if (str == "EPIBT" || str == "epibt") return FindPathMode::EPIBT;
    if (str == "PIBT" || str == "pibt") return FindPathMode::PIBT;
    FAILED_ASSERT("unknown find-path mode: " + str);
    return FindPathMode::EPIBT;
}

std::string MDPIBTConfig::describe() const {
    std::ostringstream out;
    out << "MD-PIBT{" << common.describe()
        << ", C=" << max_bump_agents
        << ", R=" << max_replan
        << ", m=" << find_path_mode_name(find_path_mode)
        << ", sf=" << parent_selection_name(soft_fail_parent)
        << ", hf=" << parent_selection_name(hard_fail_parent)
        << ", queue=" << (queue_as_stack ? "STACK" : "FIFO")
        << ", soft_edges=" << (add_soft_edges ? "on" : "off");
    if (!include_wait_operation) out << ", no_wait_op";
    if (commit_steps != 1) out << ", commit=" << commit_steps;
    out << '}';
    return out.str();
}

std::string MDPIBTPlanner::Stats::describe() const {
    std::ostringstream out;
    out << "roots=" << root_calls
        << " attempts=" << attempts
        << " hard_fail=" << hard_failures
        << " replans=" << replans
        << " aborted=" << aborted_calls
        << " timeouts=" << timeouts
        << " inherited_repairs=" << inherited_repairs
        << (reroots > 0 ? " reroots=" + std::to_string(reroots) : std::string())
        << " deps=[";
    for (uint32_t c = 0; c < dependency_hist.size(); c++) {
        if (dependency_hist[c] == 0) continue;
        out << c << ':' << dependency_hist[c] << ' ';
    }
    out << ']';
    return out.str();
}

// ============================================================================

MDPIBTPlanner::MDPIBTPlanner(const Instance &instance, MDPIBTConfig config)
    : config_(config), ctx_(instance, instance.horizon(), config.common),
      n_(instance.agents_num()) {
    scanner_.assign(n_);
    safe_.init(instance.grid(), n_, ctx_.horizon());
    tentative_.init(instance.grid(), n_, ctx_.horizon());

    const uint32_t wait = ctx_.wait_op();
    safe_desires_.assign(n_, wait);
    tent_desires_.assign(n_, NO_OP);
    inherited_.assign(n_, wait);
    chosen_.assign(n_, wait);

    planned_.assign(n_, 0);
    ever_planned_.assign(n_, 0);
    path_idx_.assign(n_, 0);
    attempt_.assign(n_, 0);
    in_call_version_.assign(n_, 0);

    queue_.assign(n_);
    dep_.assign(n_);

    conflict_buffer_.reserve(n_);
    soft_buffer_.reserve(16);
    tentative_buffer_.reserve(16);
    child_buffer_.reserve(16);
    affected_buffer_.reserve(n_);
    planned_list_.reserve(n_);
    commit_buffer_.reserve(n_);
    dirty_path_idx_.reserve(n_);
    pending_roots_.reserve(n_);
}

std::string MDPIBTPlanner::name() const {
    return config_.describe();
}

void MDPIBTPlanner::reset() {
    std::fill(inherited_.begin(), inherited_.end(), ctx_.wait_op());
    std::fill(chosen_.begin(), chosen_.end(), ctx_.wait_op());
    call_counter_ = 0;
    commit_left_ = 0;
    stats_ = Stats{};
    timed_out_ = false;
}

uint32_t MDPIBTPlanner::bump_limit(uint32_t k) const {
    return ctx_.scaled_limit(config_.max_bump_agents, k);
}

void MDPIBTPlanner::reserve_op(ReservationTable &table, uint32_t agent, uint32_t op) {
    ctx_.fill_cells(agent, op, cells_buffer2_);
    table.reserve(agent, ctx_.size_of(agent), cells_buffer2_);
}

void MDPIBTPlanner::init_tables() {
    tentative_.clear_planning_layers();
    tentative_.set_base(ctx_.base_positions(), ctx_.sizes());

    safe_desires_ = inherited_;
    std::fill(tent_desires_.begin(), tent_desires_.end(), NO_OP);
    std::fill(planned_.begin(), planned_.end(), 0);
    std::fill(ever_planned_.begin(), ever_planned_.end(), 0);
    std::fill(path_idx_.begin(), path_idx_.end(), 0);
    std::fill(attempt_.begin(), attempt_.end(), 0);
    std::fill(in_call_version_.begin(), in_call_version_.end(), 0);
    call_counter_ = 0;
    planned_list_.clear();
    dirty_path_idx_.clear();
}

bool MDPIBTPlanner::find_best_path(uint32_t agent, int64_t root_rank,
                                   uint32_t &out_op) {
    const auto &list = ctx_.candidates(agent);
    const uint32_t limit = bump_limit(ctx_.size_of(agent));

    if (path_idx_[agent] == 0 && !list.empty()) {
        dirty_path_idx_.push_back(agent);
    }

    const ConflictScanner::View views[2] = {
            ConflictScanner::View{&tentative_, nullptr},
            ConflictScanner::View{&safe_, &planned_},
    };

    while (path_idx_[agent] < static_cast<uint32_t>(list.size())) {
        uint32_t op = list[path_idx_[agent]];
        path_idx_[agent]++;

        ctx_.fill_cells(agent, op, cells_buffer_);
        if (!scanner_.collect(ctx_, views, 2, agent, cells_buffer_,
                              conflict_buffer_, limit)) {
            continue;
        }

        bool valid = true;
        if (config_.find_path_mode == FindPathMode::EPIBT) {
            // AVOID_HIGH_P_AND_CURR
            for (uint32_t other: conflict_buffer_) {
                if (in_call(other) ||
                    ctx_.rank(other) < static_cast<uint32_t>(root_rank) ||
                    attempt_[other] >= config_.max_replan) {
                    valid = false;
                    break;
                }
            }
        } else {
            // AVOID_VISITED
            for (uint32_t other: conflict_buffer_) {
                if (in_call(other) || ever_planned_[other] != 0 ||
                    attempt_[other] >= config_.max_replan) {
                    valid = false;
                    break;
                }
            }
        }

        if (valid) {
            out_op = op;
            return true;
        }
    }
    return false;
}

void MDPIBTPlanner::remove_dependency(uint32_t root) {
    pending_roots_.clear();
    pending_roots_.push_back(root);

    while (!pending_roots_.empty()) {
        uint32_t curr = pending_roots_.back();
        pending_roots_.pop_back();

        dep_.remove_dependency(curr, affected_buffer_);

        for (uint32_t i = 0; i < affected_buffer_.size(); i++) {
            uint32_t agent = affected_buffer_[i];
            if (planned_[agent]) {
                tentative_.release(agent, ctx_.size_of(agent));
                planned_[agent] = 0;
                tent_desires_[agent] = NO_OP;
            }
            unmark_in_call(agent);
            if (i > 0) {
                path_idx_[agent] = 0;
            }
        }

        dep_.convert_soft_to_hard(affected_buffer_);

        for (uint32_t agent: affected_buffer_) {
            if (dep_.hard_parents_num(agent) == 0) {
                queue_.erase(agent);
            } else {
                queue_.push_back(agent);
            }
        }

        if (!config_.add_soft_edges) {
            for (uint32_t agent: affected_buffer_) {
                ctx_.fill_cells(agent, safe_desires_[agent], cells_buffer2_);
                scanner_.collect_touching(ctx_, tentative_, agent, cells_buffer2_,
                                          tentative_buffer_, &planned_);
                for (uint32_t victim: tentative_buffer_) {
                    pending_roots_.push_back(victim);
                }
            }
        }
    }
}

void MDPIBTPlanner::force_to_safe(uint32_t agent) {
    ASSERT(!planned_[agent], "agent must be unplanned before falling back to safe");

    uint32_t guard = 0;
    while (true) {
        VERIFY(guard++ <= n_ + 1, "force_to_safe does not converge");
        ctx_.fill_cells(agent, safe_desires_[agent], cells_buffer2_);
        scanner_.collect_touching(ctx_, tentative_, agent, cells_buffer2_,
                                  tentative_buffer_, &planned_);
        if (tentative_buffer_.empty()) {
            break;
        }
        remove_dependency(tentative_buffer_.front());
    }
}

void MDPIBTPlanner::push_children(std::vector<uint32_t> &agents) {
    if (agents.empty()) return;

    if (!config_.queue_as_stack) {
        for (uint32_t agent: agents) {
            queue_.push_back(agent);
        }
        return;
    }

    std::sort(agents.begin(), agents.end(), [&](uint32_t a, uint32_t b) {
        return ctx_.rank(a) < ctx_.rank(b);
    });
    for (uint32_t i = static_cast<uint32_t>(agents.size()); i-- > 0;) {
        if (!queue_.contains(agents[i])) {
            queue_.push_front(agents[i]);
        }
    }
}

void MDPIBTPlanner::rollback() {
    for (uint32_t agent: planned_list_) {
        if (planned_[agent]) {
            planned_[agent] = 0;
            tentative_.release(agent, ctx_.size_of(agent));
            tent_desires_[agent] = NO_OP;
            unmark_in_call(agent);
        }
    }
    planned_list_.clear();

    for (uint32_t agent: dirty_path_idx_) {
        path_idx_[agent] = 0;
    }
    dirty_path_idx_.clear();

    dep_.clear();
    queue_.clear();
    stats_.aborted_calls++;
}

void MDPIBTPlanner::commit() {
    commit_buffer_.clear();
    for (uint32_t agent: planned_list_) {
        if (planned_[agent]) {
            planned_[agent] = 0;
            commit_buffer_.push_back(agent);
        }
    }
    planned_list_.clear();

    for (uint32_t agent: commit_buffer_) {
        tentative_.release(agent, ctx_.size_of(agent));
        safe_.release(agent, ctx_.size_of(agent));
    }
    for (uint32_t agent: commit_buffer_) {
        safe_desires_[agent] = tent_desires_[agent];
        tent_desires_[agent] = NO_OP;
        reserve_op(safe_, agent, safe_desires_[agent]);
        ever_planned_[agent] = 1;
        unmark_in_call(agent);
        stats_.replans++;
    }

    for (uint32_t agent: dirty_path_idx_) {
        path_idx_[agent] = 0;
    }
    dirty_path_idx_.clear();

    dep_.clear();
    queue_.clear();
}

void MDPIBTPlanner::call(uint32_t root, TimePoint deadline) {
    call_counter_++;
    stats_.root_calls++;

    planned_list_.clear();
    queue_.clear();
    queue_.push_back(root);

    const int64_t root_rank = static_cast<int64_t>(ctx_.rank(root));
    uint32_t loop_guard = 0;
    bool aborted = false;

    while (!queue_.empty()) {
        if (attempt_budget_ == 0) {
            timed_out_ = true;
            aborted = true;
            break;
        }
        attempt_budget_--;

        if ((loop_guard++ & 15u) == 0 && now() >= deadline) {
            timed_out_ = true;
            aborted = true;
            break;
        }

        uint32_t curr = queue_.front();

        if (planned_[curr]) {
            tentative_.release(curr, ctx_.size_of(curr));
            planned_[curr] = 0;
            tent_desires_[curr] = NO_OP;
        }

        attempt_[curr]++;
        stats_.attempts++;

        uint32_t op = NO_OP;
        bool found = find_best_path(curr, root_rank, op);

        if (!found) {
            bool has_parent = dep_.has_parent(curr);

            if (config_.allow_replan_l2h && has_parent &&
                attempt_[curr] < config_.max_replan) {
                uint32_t parent = dep_.get_parent(config_.soft_fail_parent, curr,
                                                  ctx_.rnd().get());
                ASSERT(parent != AgDG::NO_AGENT, "parent must exist");
                remove_dependency(parent);
                queue_.push_front(parent);
                unmark_in_call(curr);
                continue;
            }

            stats_.hard_failures++;

            uint32_t parent = AgDG::NO_AGENT;
            if (has_parent) {
                parent = dep_.get_parent(config_.hard_fail_parent, curr,
                                         ctx_.rnd().get());
                remove_dependency(parent);
                dep_.get_all_parents(curr, parents_buffer_);
                for (uint32_t p: parents_buffer_) {
                    remove_dependency(p);
                }
            }

            force_to_safe(curr);

            if (config_.allow_multiple_hard_fail) {
                unmark_in_call(curr);
            } else {
                mark_in_call(curr);
            }
            queue_.erase(curr);

            if (parent != AgDG::NO_AGENT && !planned_[parent] &&
                !queue_.contains(parent)) {
                queue_.push_front(parent);
            }
            continue;
        }

        if (conflict_buffer_.size() < stats_.dependency_hist.size()) {
            stats_.dependency_hist[conflict_buffer_.size()]++;
        }
        child_buffer_.assign(conflict_buffer_.begin(), conflict_buffer_.end());

        ctx_.fill_cells(curr, op, cells_buffer_);
        if (config_.add_soft_edges) {
            scanner_.collect_touching(ctx_, safe_, curr, cells_buffer_,
                                      soft_buffer_, &planned_);
        }

        tentative_.reserve(curr, ctx_.size_of(curr), cells_buffer_);
        tent_desires_[curr] = op;
        if (!planned_[curr]) {
            planned_[curr] = 1;
            planned_list_.push_back(curr);
        }

        for (uint32_t other: child_buffer_) {
            ASSERT(!in_call(other), "valid path must not collide with in-call agents");
            dep_.add_edge(curr, other, AgDG::EdgeType::HARD);
        }
        if (config_.add_soft_edges) {
            for (uint32_t other: soft_buffer_) {
                if (in_call(other)) {
                    dep_.add_edge(curr, other, AgDG::EdgeType::SOFT);
                }
            }
        }

        mark_in_call(curr);
        queue_.erase(curr);
        push_children(child_buffer_);
    }

    if (aborted) {
        rollback();
    } else {
        commit();
    }
}

void MDPIBTPlanner::solve(TimePoint deadline) {
    attempt_budget_ = config_.attempt_budget_factor *
                      std::max<uint64_t>(1, config_.max_replan) *
                      std::max<uint64_t>(1, n_);

    for (uint32_t r: ctx_.order()) {
        if (now() >= deadline) {
            timed_out_ = true;
            stats_.timeouts++;
            break;
        }
        if (attempt_[r] != 0) {
            // pushed and fell back to its safe path without ever planning its own:
            // with reroot_failed it still gets its own call
            if (!ctx_.config().reroot_failed || ever_planned_[r]) continue;
            stats_.reroots++;
        }
        call(r, deadline);
    }

    for (uint32_t r = 0; r < n_; r++) {
        ASSERT(!planned_[r], "agent still has a tentative path after solve");
    }
    chosen_ = safe_desires_;
}

// ============================================================================
// Planner
// ============================================================================

std::vector<ActionType> MDPIBTPlanner::plan(const World &world, TimePoint deadline) {
    timed_out_ = false;

    CandidatePolicy policy;
    policy.canonical_only = false;
    policy.include_wait_operation = config_.include_wait_operation;

    const bool replan = (commit_left_ == 0);
    commit_left_ = replan ? (config_.commit_steps - 1) : (commit_left_ - 1);

    ctx_.begin_step(world, policy, /*need_candidates=*/replan);

    InheritRepair repair;
    repair_inherited(ctx_, scanner_, safe_, inherited_, repair);
    stats_.inherited_repairs += repair.repairs;

    if (!replan) {
        chosen_ = inherited_;
    } else {
        init_tables();
        solve(deadline);
    }

    std::vector<ActionType> actions(n_);
    for (uint32_t r = 0; r < n_; r++) {
        actions[r] = ctx_.first_action(chosen_[r]);
    }
    return actions;
}

void MDPIBTPlanner::on_step_end(const World &world) {
    (void) world;
    for (uint32_t r = 0; r < n_; r++) {
        inherited_[r] = ctx_.next_op(chosen_[r]);
    }
}
}// namespace lamapf
