#include <algorithms/hetpibt/hetpibt.hpp>

#include <utils/assert.hpp>

#include <algorithm>
#include <limits>
#include <sstream>

namespace lamapf {
namespace {
constexpr uint32_t NO_PARENT = static_cast<uint32_t>(-1);

uint32_t ceil_div(uint32_t a, uint32_t b) {
    return b == 0 ? a : (a + b - 1) / b;
}
}// namespace

std::string HetPIBTConfig::describe() const {
    std::ostringstream out;
    out << "HetPIBT{" << common.describe();
    if (base_depth > 0) out << ", d=" << base_depth;
    if (!scale_depth_by_size) out << ", no_size_scaling";
    if (!single_blocker_only) out << ", blockers<=" << max_blockers;
    out << ", cand=" << max_candidates << ", chain=" << max_chain << '}';
    return out.str();
}

std::string HetPIBTPlanner::Stats::describe() const {
    std::ostringstream out;
    out << "roots=" << root_calls << " searches=" << searches
        << " expansions=" << expansions << " chains=" << chains
        << " multi_block=" << multi_block << " stayed=" << stayed
        << " timeouts=" << timeouts;
    return out.str();
}

// ============================================================================

namespace {
uint32_t resolve_horizon(const Instance &instance, const HetPIBTConfig &config) {
    const uint32_t base = config.base_depth > 0
                                  ? config.base_depth
                                  : instance.kinematics().pibt_horizon();
    uint32_t ratio = 1;
    if (config.scale_depth_by_size) {
        const auto &agents = instance.agents();
        const uint32_t side_max = 2 * agents.max_size_class() + 1;
        const uint32_t side_min = 2 * agents.min_size_class() + 1;
        ratio = ceil_div(side_max, side_min);
    }
    return std::min<uint32_t>(MAX_HORIZON, std::max<uint32_t>(1, base * ratio));
}
}// namespace

HetPIBTPlanner::HetPIBTPlanner(const Instance &instance, HetPIBTConfig config)
    : config_(config),
      ctx_(instance, resolve_horizon(instance, config), config.common, false),
      instance_(&instance), n_(instance.agents_num()),
      horizon_(resolve_horizon(instance, config)) {
    table_.init(instance.grid(), n_, horizon_);
    scanner_.assign(n_);

    planned_.assign(n_, 0);
    in_chain_.assign(n_, 0);
    parked_.assign(n_, 0);
    plan_action_.assign(n_, ActionType::WAIT);

    keep_out_.assign(instance.grid().cells_num(), 0);

    uint32_t max_nodes = 0;
    for (uint32_t k: instance.size_classes()) {
        max_nodes = std::max(max_nodes, instance.graph(k).nodes_num());
    }
    tick_mask_.assign(max_nodes + 1, 0);

    candidates_by_level_.assign(config_.max_chain + 2, {});
    attempt_budget_ = static_cast<uint64_t>(n_) * config_.attempt_budget_factor + 64;
}

std::string HetPIBTPlanner::name() const {
    return config_.describe();
}

void HetPIBTPlanner::reset() {
    std::fill(planned_.begin(), planned_.end(), 0);
    std::fill(in_chain_.begin(), in_chain_.end(), 0);
    std::fill(parked_.begin(), parked_.end(), 0);
    std::fill(plan_action_.begin(), plan_action_.end(), ActionType::WAIT);
    std::fill(keep_out_.begin(), keep_out_.end(), 0);
    keep_out_cells_.clear();
    commit_stack_.clear();
    stats_ = Stats{};
    timed_out_ = false;
}

bool HetPIBTPlanner::outside_keep_out(uint32_t centre, uint32_t k) const {
    const Grid &grid = ctx_.grid();
    const int32_t kk = static_cast<int32_t>(k);
    const int32_t row = grid.row_of(centre), col = grid.col_of(centre);
    for (int32_t dr = -kk; dr <= kk; dr++) {
        for (int32_t dc = -kk; dc <= kk; dc++) {
            const uint32_t cell = grid.to_pos(row + dr, col + dc);
            if (cell == 0) return false;
            if (keep_out_[cell] != 0) return false;
        }
    }
    return true;
}

uint32_t HetPIBTPlanner::depth_for(uint32_t pusher, uint32_t blocked) const {
    const uint32_t base = config_.base_depth > 0
                                  ? config_.base_depth
                                  : instance_->kinematics().pibt_horizon();
    if (!config_.scale_depth_by_size) return std::min(base, horizon_);

    const uint32_t side_p = 2 * ctx_.size_of(pusher) + 1;
    const uint32_t side_b = 2 * ctx_.size_of(blocked) + 1;
    const uint32_t ratio = side_p > side_b ? ceil_div(side_p, side_b) : 1;
    return std::min(base * ratio, horizon_);
}

void HetPIBTPlanner::materialise(uint32_t agent, uint32_t state, CellPath &cells,
                                 ActionType &first_action) const {
    const Graph &graph = instance_->graph_of_agent(agent);

    static thread_local std::vector<uint32_t> nodes;
    nodes.clear();
    first_action = ActionType::WAIT;

    uint32_t cursor = state;
    while (true) {
        const SearchState &s = states_[cursor];
        nodes.push_back(s.node);
        if (s.parent == NO_PARENT) break;
        first_action = s.action;
        cursor = s.parent;
    }
    std::reverse(nodes.begin(), nodes.end());

    for (uint32_t d = 0; d < horizon_; d++) {
        const size_t index = std::min<size_t>(d + 1, nodes.size() - 1);
        cells[d] = graph.pos_of(nodes[index]);
    }
}

int64_t HetPIBTPlanner::score_of(uint32_t agent, uint32_t node,
                                 uint32_t tick) const {
    if (world_->is_disabled(agent)) {
        return static_cast<int64_t>(tick);
    }

    const Graph &graph = instance_->graph_of_agent(agent);
    HeuristicMatrix &heuristic = instance_->ranking_heuristic_of_agent(agent);
    const uint32_t goal = world_->goal(agent);

    int64_t score;
    if (graph.pos_of(node) == goal) {
        score = static_cast<int64_t>(tick);
    } else {
        const uint32_t distance = heuristic.get(node, goal);
        if (distance == HeuristicMatrix::UNREACHABLE) {
            return std::numeric_limits<int64_t>::max() / 4;
        }
        score = static_cast<int64_t>(distance) + static_cast<int64_t>(horizon_);
    }

    if (config_.common.penalise_leaving_goal && ctx_.base_pos(agent) == goal &&
        graph.pos_of(node) != goal) {
        score += static_cast<int64_t>(horizon_) + 1;
    }
    return score;
}

void HetPIBTPlanner::search(uint32_t agent, uint32_t depth,
                            std::vector<Candidate> &out) {
    stats_.searches++;
    out.clear();
    states_.clear();

    for (uint32_t node: touched_) tick_mask_[node] = 0;
    touched_.clear();

    const Graph &graph = instance_->graph_of_agent(agent);
    const Kinematics &kin = instance_->kinematics();
    const uint32_t k = ctx_.size_of(agent);
    const uint32_t limit = std::min(depth, horizon_);

    const uint32_t start = ctx_.base_node(agent);
    states_.push_back({start, 0, NO_PARENT, ActionType::WAIT});
    if (tick_mask_[start] == 0) touched_.push_back(start);
    tick_mask_[start] |= 1u;

    for (uint32_t head = 0; head < states_.size(); head++) {
        const SearchState s = states_[head];
        stats_.expansions++;

        if (outside_keep_out(graph.pos_of(s.node), k)) {
            Candidate candidate;
            candidate.score = score_of(agent, s.node, s.tick);
            candidate.tie = ctx_.config().tie_break == TieBreak::RANDOM
                                    ? static_cast<int64_t>(ctx_.rnd().get() & 0x3fffffff)
                                    : static_cast<int64_t>(s.tick);
            candidate.tick = s.tick;
            candidate.blockers[0] = head;
            out.push_back(candidate);
        }
        if (s.tick >= limit) continue;

        for (ActionType action: kin.actions()) {
            const uint32_t next = graph.to_node(s.node, action);
            if (next == 0) continue;
            const uint16_t bit = static_cast<uint16_t>(1u << (s.tick + 1));
            if (tick_mask_[next] & bit) continue;
            if (tick_mask_[next] == 0) touched_.push_back(next);
            tick_mask_[next] |= bit;
            states_.push_back({next, s.tick + 1, head, action});
        }
    }

    std::sort(out.begin(), out.end(), [](const Candidate &a, const Candidate &b) {
        if (a.score != b.score) return a.score < b.score;
        return a.tie < b.tie;
    });
    if (out.size() > config_.max_candidates) out.resize(config_.max_candidates);

    const uint32_t allowed = config_.single_blocker_only
                                     ? 1u
                                     : std::min<uint32_t>(config_.max_blockers,
                                                          MAX_STATE_BLOCKERS);
    ConflictScanner::View view{&table_, nullptr};

    size_t write = 0;
    for (size_t i = 0; i < out.size(); i++) {
        Candidate candidate = out[i];
        const uint32_t state = candidate.blockers[0];
        materialise(agent, state, candidate.cells, candidate.action);

        if (!scanner_.collect(ctx_, &view, 1, agent, candidate.cells,
                              blockers_buffer_, allowed)) {
            stats_.multi_block++;
            continue;
        }

        bool hard = false;
        candidate.blockers_num = 0;
        for (uint32_t other: blockers_buffer_) {
            if (planned_[other] != 0) {
                hard = true;
                break;
            }
            if (candidate.blockers_num < MAX_STATE_BLOCKERS) {
                candidate.blockers[candidate.blockers_num++] = other;
            }
        }
        if (hard) continue;

        out[write++] = candidate;
    }
    out.resize(write);

    std::stable_sort(out.begin(), out.end(),
                     [](const Candidate &a, const Candidate &b) {
                         if (a.score != b.score) return a.score < b.score;
                         return a.blockers_num < b.blockers_num;
                     });
}

void HetPIBTPlanner::park(uint32_t agent) {
    if (parked_[agent] != 0) return;
    const uint32_t pos = ctx_.base_pos(agent);
    for (uint32_t d = 0; d < horizon_; d++) cells_buffer_[d] = pos;
    table_.reserve(agent, ctx_.size_of(agent), cells_buffer_);
    parked_[agent] = 1;
}

void HetPIBTPlanner::unpark(uint32_t agent) {
    if (parked_[agent] == 0) return;
    table_.release(agent, ctx_.size_of(agent));
    parked_[agent] = 0;
}

void HetPIBTPlanner::commit(uint32_t agent, const Candidate &candidate,
                            uint32_t level) {
    const uint32_t k = ctx_.size_of(agent);

    Commit record;
    record.agent = agent;
    record.level = level;
    record.keep_out_begin = keep_out_cells_.size();
    record.blockers_num = candidate.blockers_num;
    record.self_was_parked = parked_[agent] != 0;
    for (uint8_t i = 0; i < candidate.blockers_num; i++) {
        record.blockers[i] = candidate.blockers[i];
    }

    for (uint8_t i = 0; i < record.blockers_num; i++) {
        unpark(record.blockers[i]);
    }
    unpark(agent);
    table_.reserve(agent, k, candidate.cells);
    plan_action_[agent] = candidate.action;
    planned_[agent] = 1;

    const Grid &grid = ctx_.grid();
    const int32_t kk = static_cast<int32_t>(k);
    for (uint32_t d = 0; d < horizon_; d++) {
        const int32_t row = grid.row_of(candidate.cells[d]);
        const int32_t col = grid.col_of(candidate.cells[d]);
        for (int32_t dr = -kk; dr <= kk; dr++) {
            for (int32_t dc = -kk; dc <= kk; dc++) {
                const uint32_t cell = grid.to_pos(row + dr, col + dc);
                if (cell == 0 || keep_out_[cell] != 0) continue;
                keep_out_[cell] = level + 1;
                keep_out_cells_.push_back(cell);
            }
        }
    }

    commit_stack_.push_back(record);
}

void HetPIBTPlanner::rollback_to(size_t mark) {
    while (commit_stack_.size() > mark) {
        const Commit record = commit_stack_.back();
        commit_stack_.pop_back();

        while (keep_out_cells_.size() > record.keep_out_begin) {
            keep_out_[keep_out_cells_.back()] = 0;
            keep_out_cells_.pop_back();
        }

        if (parked_[record.agent] == 0) {
            table_.release(record.agent, ctx_.size_of(record.agent));
        }
        for (uint8_t i = 0; i < record.blockers_num; i++) {
            park(record.blockers[i]);
        }
        if (record.self_was_parked) park(record.agent);
        plan_action_[record.agent] = ActionType::WAIT;
        planned_[record.agent] = 0;
    }
}

bool HetPIBTPlanner::traverse(uint32_t agent, uint32_t depth, uint32_t chain) {
    if (chain >= config_.max_chain) return false;
    if (++attempts_ > attempt_budget_) return false;
    if ((attempts_ & 15u) == 0 && now() >= deadline_) {
        timed_out_ = true;
        return false;
    }

    in_chain_[agent] = 1;
    std::vector<Candidate> &candidates = candidates_by_level_[chain];
    search(agent, depth, candidates);

    for (size_t index = 0; index < candidates.size(); index++) {
        const Candidate candidate = candidates[index];
        if (candidate.blockers_num == 0) {
            commit(agent, candidate, chain);
            in_chain_[agent] = 0;
            return true;
        }
        if (config_.single_blocker_only && candidate.blockers_num > 1) {
            stats_.multi_block++;
            continue;
        }

        bool usable = true;
        for (uint8_t i = 0; i < candidate.blockers_num; i++) {
            const uint32_t other = candidate.blockers[i];
            if (in_chain_[other] != 0 || planned_[other] != 0) usable = false;
        }
        if (!usable) continue;

        const size_t mark = commit_stack_.size();
        commit(agent, candidate, chain);
        stats_.chains++;

        bool all_moved = true;
        for (uint8_t i = 0; i < candidate.blockers_num && all_moved; i++) {
            const uint32_t other = candidate.blockers[i];
            all_moved = traverse(other, depth_for(agent, other), chain + 1);
        }
        if (all_moved) {
            in_chain_[agent] = 0;
            return true;
        }
        rollback_to(mark);
        if (timed_out_) break;
    }

    in_chain_[agent] = 0;
    return false;
}

// ============================================================================
// Planner
// ============================================================================

std::vector<ActionType> HetPIBTPlanner::plan(const World &world, TimePoint deadline) {
    timed_out_ = false;
    deadline_ = deadline;
    attempts_ = 0;
    world_ = &world;

    CandidatePolicy policy;
    ctx_.begin_step(world, policy, /*need_candidates=*/false);

    table_.clear_planning_layers();
    table_.set_base(ctx_.base_positions(), ctx_.sizes());
    std::fill(planned_.begin(), planned_.end(), 0);
    std::fill(in_chain_.begin(), in_chain_.end(), 0);
    std::fill(parked_.begin(), parked_.end(), 0);
    std::fill(plan_action_.begin(), plan_action_.end(), ActionType::WAIT);

    std::fill(keep_out_.begin(), keep_out_.end(), 0);
    keep_out_cells_.clear();
    commit_stack_.clear();

    for (uint32_t r = 0; r < n_; r++) park(r);

    for (uint32_t r: ctx_.order()) {
        if (now() >= deadline) {
            timed_out_ = true;
            stats_.timeouts++;
            break;
        }
        if (planned_[r] != 0) continue;

        stats_.root_calls++;
        const uint32_t depth = config_.base_depth > 0
                                       ? std::min(config_.base_depth, horizon_)
                                       : std::min(instance_->kinematics().pibt_horizon(),
                                                  horizon_);
        if (!traverse(r, depth, 0)) {
            stats_.stayed++;
            planned_[r] = 1;
        }
    }

    return plan_action_;
}

void HetPIBTPlanner::on_step_end(const World &world) {
    (void) world;
}
}// namespace lamapf
