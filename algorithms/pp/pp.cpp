#include <algorithms/pp/pp.hpp>

#include <utils/assert.hpp>

#include <algorithm>
#include <limits>
#include <queue>
#include <sstream>

namespace lamapf {
namespace {
constexpr uint32_t NO_OWNER = static_cast<uint32_t>(-1);
constexpr uint32_t NEVER = std::numeric_limits<uint32_t>::max();
}// namespace

std::string PPConfig::describe() const {
    std::ostringstream out;
    out << "PP{" << common.describe();
    if (max_horizon > 0) out << ", T=" << max_horizon;
    else out << ", T=" << horizon_factor << "*LB";
    if (restarts > 0) out << ", restarts=" << restarts;
    if (replan_period > 0) out << ", replan=" << replan_period;
    out << '}';
    return out.str();
}

std::string PPPlanner::Stats::describe() const {
    std::ostringstream out;
    out << "replans=" << replans << " searches=" << searches
        << " expansions=" << expansions << " failed=" << failed_agents
        << " restarts=" << restarts_used << " timeouts=" << timeouts;
    return out.str();
}

// ============================================================================
// SpaceTime
// ============================================================================

void PPPlanner::SpaceTime::init(uint32_t cells_num, uint32_t agents_num) {
    parked_from.assign(cells_num, NEVER);
    free_from.assign(cells_num, 0);
    centers.assign(agents_num, {});
    cells.clear();
}

void PPPlanner::SpaceTime::clear() {
    std::fill(parked_from.begin(), parked_from.end(), NEVER);
    std::fill(free_from.begin(), free_from.end(), 0);
    for (auto &path: centers) path.clear();
    cells.clear();
}

uint32_t PPPlanner::SpaceTime::owner(uint32_t cell, uint32_t t) const {
    auto it = cells.find((static_cast<uint64_t>(t) << 32) | cell);
    return it == cells.end() ? NO_OWNER : it->second;
}

uint32_t PPPlanner::SpaceTime::center_at(uint32_t agent, uint32_t t) const {
    const auto &path = centers[agent];
    if (path.empty()) return 0;
    return t < path.size() ? path[t] : path.back();
}

// ============================================================================

PPPlanner::PPPlanner(const Instance &instance, PPConfig config)
    : config_(config), instance_(&instance), n_(instance.agents_num()),
      rnd_(config.common.seed) {
    horizon_ = config_.max_horizon;
    if (horizon_ == 0) {
        const uint64_t lb = instance.makespan_lower_bound();
        horizon_ = static_cast<uint32_t>(
                std::min<uint64_t>(4096, std::max<uint64_t>(
                                                 16, lb * config_.horizon_factor)));
    }

    table_.init(instance.grid().cells_num(), n_);
    paths_.assign(n_, {});
    actions_.assign(n_, {});
    pinned_.assign(n_, 0);
    goal_snapshot_.assign(n_, 0);
}

std::string PPPlanner::name() const {
    return config_.describe();
}

void PPPlanner::reset() {
    table_.clear();
    for (auto &path: paths_) path.clear();
    for (auto &acts: actions_) acts.clear();
    std::fill(pinned_.begin(), pinned_.end(), 0);
    have_plan_ = false;
    plan_cursor_ = 0;
    steps_since_replan_ = 0;
    stats_ = Stats{};
    timed_out_ = false;
}

bool PPPlanner::vertex_free(uint32_t centre, uint32_t k, uint32_t t) const {
    const Grid &grid = instance_->grid();
    const int32_t kk = static_cast<int32_t>(k);
    const int32_t row = grid.row_of(centre), col = grid.col_of(centre);

    for (int32_t dr = -kk; dr <= kk; dr++) {
        for (int32_t dc = -kk; dc <= kk; dc++) {
            const uint32_t cell = grid.to_pos(row + dr, col + dc);
            if (cell == 0) return false;
            if (table_.parked_from[cell] <= t) return false;
            if (table_.owner(cell, t) != NO_OWNER) return false;
        }
    }
    return true;
}

bool PPPlanner::edge_free(uint32_t from, uint32_t to, uint32_t k, uint32_t t) const {
    const Grid &grid = instance_->grid();
    const ConflictModel model = instance_->conflict_model();

    uint32_t touched[32];
    uint32_t touched_num = 0;

    auto gather = [&](uint32_t centre, uint32_t tick) {
        const int32_t kk = static_cast<int32_t>(k);
        const int32_t row = grid.row_of(centre), col = grid.col_of(centre);
        for (int32_t dr = -kk; dr <= kk; dr++) {
            for (int32_t dc = -kk; dc <= kk; dc++) {
                const uint32_t cell = grid.to_pos(row + dr, col + dc);
                if (cell == 0) continue;
                const uint32_t who = table_.owner(cell, tick);
                if (who == NO_OWNER) continue;
                bool seen = false;
                for (uint32_t i = 0; i < touched_num; i++) {
                    if (touched[i] == who) {
                        seen = true;
                        break;
                    }
                }
                if (!seen && touched_num < 32) touched[touched_num++] = who;
            }
        }
    };

    gather(from, t);
    gather(to, t);
    gather(from, t + 1);
    gather(to, t + 1);

    for (uint32_t i = 0; i < touched_num; i++) {
        const uint32_t j = touched[i];
        const uint32_t kj = instance_->agents()[j].k;
        const uint32_t from_j = table_.center_at(j, t);
        const uint32_t to_j = table_.center_at(j, t + 1);
        if (from_j == 0 || to_j == 0) continue;
        if (step_conflict(model, from, to, k, from_j, to_j, kj, grid)) return false;
    }
    return true;
}

uint32_t PPPlanner::earliest_settle(uint32_t centre, uint32_t k) const {
    const Grid &grid = instance_->grid();
    const int32_t kk = static_cast<int32_t>(k);
    const int32_t row = grid.row_of(centre), col = grid.col_of(centre);

    uint32_t earliest = 0;
    for (int32_t dr = -kk; dr <= kk; dr++) {
        for (int32_t dc = -kk; dc <= kk; dc++) {
            const uint32_t cell = grid.to_pos(row + dr, col + dc);
            if (cell == 0) return NEVER;
            if (table_.parked_from[cell] != NEVER) return NEVER;
            earliest = std::max(earliest, table_.free_from[cell]);
        }
    }
    return earliest;
}

void PPPlanner::reserve_agent(uint32_t agent, uint32_t k) {
    const Grid &grid = instance_->grid();
    const Graph &graph = instance_->graph_of_agent(agent);
    const auto &path = paths_[agent];
    ASSERT(!path.empty(), "reserving an empty path");

    auto &centers = table_.centers[agent];
    centers.clear();
    centers.reserve(path.size());
    for (uint32_t node: path) centers.push_back(graph.pos_of(node));

    const int32_t kk = static_cast<int32_t>(k);
    for (uint32_t t = 0; t < centers.size(); t++) {
        const int32_t row = grid.row_of(centers[t]), col = grid.col_of(centers[t]);
        for (int32_t dr = -kk; dr <= kk; dr++) {
            for (int32_t dc = -kk; dc <= kk; dc++) {
                const uint32_t cell = grid.to_pos(row + dr, col + dc);
                ASSERT(cell != 0, "reserving outside the map");
                table_.cells[(static_cast<uint64_t>(t) << 32) | cell] = agent;
                table_.free_from[cell] = std::max(table_.free_from[cell], t + 1);
            }
        }
    }

    const uint32_t settle = static_cast<uint32_t>(centers.size()) - 1;
    const int32_t row = grid.row_of(centers.back()), col = grid.col_of(centers.back());
    for (int32_t dr = -kk; dr <= kk; dr++) {
        for (int32_t dc = -kk; dc <= kk; dc++) {
            const uint32_t cell = grid.to_pos(row + dr, col + dc);
            table_.parked_from[cell] = std::min(table_.parked_from[cell], settle);
        }
    }
}

bool PPPlanner::search_agent(const World &world, uint32_t agent,
                             uint32_t start_node, TimePoint deadline) {
    stats_.searches++;

    const Graph &graph = instance_->graph_of_agent(agent);
    const Kinematics &kin = instance_->kinematics();
    const HeuristicMatrix &heuristic = instance_->ranking_heuristic_of_agent(agent);
    const uint32_t k = instance_->agents()[agent].k;
    const uint32_t goal = world.goal(agent);

    const uint32_t settle = earliest_settle(goal, k);
    if (settle == NEVER) return false;

    const uint64_t span = horizon_ + 1;
    auto key_of = [span](uint32_t node, uint32_t t) {
        return static_cast<uint64_t>(node) * span + t;
    };

    g_value_.clear();
    came_from_.clear();
    came_action_.clear();

    struct Open {
        uint64_t key;
        uint32_t f;
        uint32_t g;
    };
    auto worse = [](const Open &a, const Open &b) {
        if (a.f != b.f) return a.f > b.f;
        return a.g < b.g;
    };
    std::priority_queue<Open, std::vector<Open>, decltype(worse)> open(worse);

    const uint32_t h0 = heuristic.get(start_node, goal);
    if (h0 == HeuristicMatrix::UNREACHABLE) return false;

    g_value_[key_of(start_node, 0)] = 0;
    open.push({key_of(start_node, 0), h0, 0});

    uint64_t found_key = 0;
    bool found = false;
    uint64_t checked = 0;

    while (!open.empty()) {
        if ((++checked & 255u) == 0 && now() >= deadline) {
            timed_out_ = true;
            stats_.timeouts++;
            return false;
        }

        Open current = open.top();
        open.pop();

        const uint32_t node = static_cast<uint32_t>(current.key / span);
        const uint32_t t = static_cast<uint32_t>(current.key % span);

        auto it = g_value_.find(current.key);
        if (it == g_value_.end() || it->second != current.g) continue;
        stats_.expansions++;

        if (graph.pos_of(node) == goal && t >= settle) {
            found_key = current.key;
            found = true;
            break;
        }
        if (t >= horizon_) continue;

        for (ActionType action: kin.actions()) {
            const uint32_t next = graph.to_node(node, action);
            if (next == 0) continue;

            const uint32_t from_pos = graph.pos_of(node);
            const uint32_t to_pos = graph.pos_of(next);
            if (!vertex_free(to_pos, k, t + 1)) continue;
            if (!edge_free(from_pos, to_pos, k, t)) continue;

            const uint32_t g = current.g +
                               (graph.has_guidance()
                                        ? graph.guidance_weight(node, action)
                                        : 1u);
            const uint64_t next_key = key_of(next, t + 1);
            auto found_g = g_value_.find(next_key);
            if (found_g != g_value_.end() && found_g->second <= g) continue;

            const uint32_t h = heuristic.get(next, goal);
            if (h == HeuristicMatrix::UNREACHABLE) continue;

            g_value_[next_key] = g;
            came_from_[next_key] = current.key;
            came_action_[next_key] = static_cast<uint8_t>(action);
            open.push({next_key, g + h, g});
        }
    }

    if (!found) return false;

    std::vector<uint32_t> nodes;
    std::vector<ActionType> acts;
    uint64_t cursor = found_key;
    while (true) {
        nodes.push_back(static_cast<uint32_t>(cursor / span));
        auto parent = came_from_.find(cursor);
        if (parent == came_from_.end()) break;
        acts.push_back(static_cast<ActionType>(came_action_[cursor]));
        cursor = parent->second;
    }
    std::reverse(nodes.begin(), nodes.end());
    std::reverse(acts.begin(), acts.end());

    paths_[agent] = std::move(nodes);
    actions_[agent] = std::move(acts);
    return true;
}

bool PPPlanner::plan_all(const World &world, TimePoint deadline) {
    stats_.replans++;

    std::vector<uint32_t> order(n_);
    for (uint32_t r = 0; r < n_; r++) order[r] = r;

    pinned_.assign(n_, 0);
    bool clean = false;
    const uint32_t attempts = config_.restarts + 1;

    for (uint32_t attempt = 0; attempt < attempts && !clean; attempt++) {
        if (attempt == 0) {
            std::stable_sort(order.begin(), order.end(),
                             [&](uint32_t a, uint32_t b) {
                                 const int64_t pa = world.priority(a);
                                 const int64_t pb = world.priority(b);
                                 if (pa != pb) return pa < pb;
                                 return a < b;
                             });
        } else {
            stats_.restarts_used++;
            std::shuffle(order.begin(), order.end(), rnd_.generator);
        }
        std::fill(pinned_.begin(), pinned_.end(), 0);
        clean = plan_pass(world, order, deadline);
        if (timed_out_) break;
    }

    if (timed_out_) {
        for (uint32_t r = 0; r < n_; r++) {
            paths_[r] = {world.node(r)};
            actions_[r].clear();
        }
        clean = false;
    }

    uint32_t pinned_num = 0;
    for (uint32_t r = 0; r < n_; r++) pinned_num += pinned_[r];
    stats_.failed_agents = pinned_num;

    plan_cursor_ = 0;
    steps_since_replan_ = 0;
    have_plan_ = true;
    for (uint32_t r = 0; r < n_; r++) goal_snapshot_[r] = world.goal(r);
    return clean;
}

bool PPPlanner::plan_pass(const World &world, const std::vector<uint32_t> &order,
                          TimePoint deadline) {
    for (uint32_t round = 0; round <= n_; round++) {
        table_.clear();
        for (auto &path: paths_) path.clear();
        for (auto &acts: actions_) acts.clear();

        for (uint32_t r = 0; r < n_; r++) {
            if (pinned_[r] == 0) continue;
            paths_[r] = {world.node(r)};
            reserve_agent(r, instance_->agents()[r].k);
        }

        bool failed_any = false;
        for (uint32_t agent: order) {
            if (pinned_[agent] != 0) continue;
            if (now() >= deadline) {
                timed_out_ = true;
                stats_.timeouts++;
                return false;
            }
            if (search_agent(world, agent, world.node(agent), deadline)) {
                reserve_agent(agent, instance_->agents()[agent].k);
            } else {
                pinned_[agent] = 1;
                failed_any = true;
            }
        }
        if (!failed_any) return true;
    }
    return false;
}

// ============================================================================
// Planner
// ============================================================================

bool PPPlanner::plan_matches(const World &world) const {
    for (uint32_t r = 0; r < n_; r++) {
        if (goal_snapshot_[r] != world.goal(r)) return false;
        const auto &path = paths_[r];
        if (path.empty()) return false;
        const uint32_t expected = plan_cursor_ < path.size() ? path[plan_cursor_]
                                                             : path.back();
        if (world.node(r) != expected) return false;
    }
    return true;
}

std::vector<ActionType> PPPlanner::plan(const World &world, TimePoint deadline) {
    timed_out_ = false;

    bool need_replan = !have_plan_ || !plan_matches(world);
    if (!need_replan && config_.replan_period > 0 &&
        steps_since_replan_ >= config_.replan_period) {
        need_replan = true;
    }
    if (!need_replan) {
        bool exhausted = true;
        for (uint32_t r = 0; r < n_; r++) {
            if (plan_cursor_ < actions_[r].size()) {
                exhausted = false;
                break;
            }
        }
        if (exhausted && instance_->task() == TaskType::LIFELONG) need_replan = true;
    }

    if (need_replan) plan_all(world, deadline);

    std::vector<ActionType> actions(n_, ActionType::WAIT);
    for (uint32_t r = 0; r < n_; r++) {
        if (plan_cursor_ < actions_[r].size()) actions[r] = actions_[r][plan_cursor_];
    }
    return actions;
}

void PPPlanner::on_step_end(const World &world) {
    (void) world;
    plan_cursor_++;
    steps_since_replan_++;
}
}// namespace lamapf
