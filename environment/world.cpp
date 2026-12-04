#include <environment/world.hpp>

#include <utils/assert.hpp>

#include <algorithm>
#include <sstream>

namespace lamapf {
const char *priority_rule_name(PriorityRule rule) {
    switch (rule) {
        case PriorityRule::SHORTER_DISTANCE: return "SHORTER_DISTANCE";
        case PriorityRule::LONGER_ELAPSED: return "LONGER_ELAPSED";
        case PriorityRule::SINCE_GOAL: return "SINCE_GOAL";
        case PriorityRule::TIER_LARGE_FIRST: return "TIER_LARGE_FIRST";
        case PriorityRule::TIER_SMALL_FIRST: return "TIER_SMALL_FIRST";
        case PriorityRule::SIZE_BIAS: return "SIZE_BIAS";
        case PriorityRule::SD_AGED: return "SD_AGED";
        case PriorityRule::SG_DIST: return "SG_DIST";
        default: return "LARGER_AGENT";
    }
}

std::string World::Conflict::describe() const {
    const char *kind_name = kind == ConflictKind::VERTEX
                                    ? "vertex"
                                    : (kind == ConflictKind::EDGE ? "edge" : "follower");
    std::ostringstream out;
    out << kind_name << " conflict between agents " << a << " and " << b
        << " at timestep " << timestep;
    return out.str();
}

World::World(const Instance &instance) : instance_(&instance) {
    guided_priorities_ = instance.has_guidance() &&
                         instance.guidance().affect_priorities;
    const uint32_t n = instance.agents_num();
    nodes_.resize(n);
    positions_.resize(n);
    sizes_.resize(n);
    goals_.resize(n);
    elapsed_.assign(n, 0);
    since_goal_.assign(n, 0);
    first_dist_.assign(n, -1);
    priorities_.assign(n, 0);
    reset();
}

void World::reset() {
    time_ = 0;
    for (uint32_t r = 0; r < agents_num(); r++) {
        const Agent &a = instance_->agents()[r];
        nodes_[r] = instance_->start_node(r);
        positions_[r] = a.start;
        sizes_[r] = a.k;
        goals_[r] = a.goal;
        elapsed_[r] = 0;
        since_goal_[r] = 0;
        first_dist_[r] = -1;
    }
    refresh_priorities(PriorityRule::SHORTER_DISTANCE);
}

uint8_t World::dir(uint32_t agent) const {
    return instance_->graph_of_agent(agent).dir_of(nodes_[agent]);
}

Position World::position(uint32_t agent) const {
    return instance_->graph_of_agent(agent).position_of(nodes_[agent]);
}

void World::set_goal(uint32_t agent, uint32_t goal_pos) {
    ASSERT(agent < agents_num(), "invalid agent");
    VERIFY(instance_->grid().is_free(goal_pos, sizes_[agent]),
           "goal is outside V^(k) of agent " + std::to_string(agent));
    goals_[agent] = goal_pos;
    elapsed_[agent] = 0;
}

uint32_t World::distance_to_goal(uint32_t agent) const {
    return instance_->heuristic_of_agent(agent).get(nodes_[agent], goals_[agent]);
}

void World::refresh_priorities(PriorityRule rule) {
    for (uint32_t r = 0; r < agents_num(); r++) {
        if (at_goal(r) && instance_->task() == TaskType::ONE_SHOT) {
            priorities_[r] = DISABLED;
            continue;
        }

        uint32_t dist = guided_priorities_
                                ? instance_->ranking_heuristic_of_agent(r).get(
                                          nodes_[r], goals_[r])
                                : distance_to_goal(r);
        VERIFY(dist != HeuristicMatrix::UNREACHABLE,
               "agent " + std::to_string(r) + " cannot reach its goal");

        switch (rule) {
            case PriorityRule::SHORTER_DISTANCE:
                priorities_[r] = static_cast<int64_t>(dist);
                break;
            case PriorityRule::LONGER_ELAPSED:
                priorities_[r] = static_cast<int64_t>(dist) -
                                 static_cast<int64_t>(elapsed_[r]);
                break;
            case PriorityRule::SINCE_GOAL:
                priorities_[r] = SINCE_GOAL_BASE -
                                 static_cast<int64_t>(since_goal_[r]);
                break;
            case PriorityRule::LARGER_AGENT:
                priorities_[r] = static_cast<int64_t>(dist) -
                                 static_cast<int64_t>(sizes_[r]) * 1000000;
                break;
            case PriorityRule::SIZE_BIAS:
                priorities_[r] = SINCE_GOAL_BASE - static_cast<int64_t>(since_goal_[r]) +
                                 size_bias_ * static_cast<int64_t>(sizes_[r]);
                break;
            case PriorityRule::SG_DIST:
                if (first_dist_[r] == -1) first_dist_[r] = static_cast<int64_t>(dist);
                priorities_[r] = SINCE_GOAL_BASE - static_cast<int64_t>(since_goal_[r]) -
                                 std::max<int64_t>(0, first_dist_[r]);
                break;
            case PriorityRule::SD_AGED:
                // aged agents: [0, BASE) by since_goal; the rest: 2 BASE + distance
                priorities_[r] = static_cast<int64_t>(since_goal_[r]) >= priority_age_
                                         ? SINCE_GOAL_BASE - static_cast<int64_t>(since_goal_[r])
                                         : 2 * SINCE_GOAL_BASE + static_cast<int64_t>(dist);
                break;
            case PriorityRule::TIER_LARGE_FIRST:
            case PriorityRule::TIER_SMALL_FIRST: {
                // tier offset exceeds the whole SINCE_GOAL range, so tiers never mix
                constexpr int64_t TIER = 2 * SINCE_GOAL_BASE;
                constexpr int64_t K_MAX = 8;
                const int64_t k = std::min<int64_t>(sizes_[r], K_MAX);
                const int64_t tier = rule == PriorityRule::TIER_LARGE_FIRST ? K_MAX - k : k;
                priorities_[r] = SINCE_GOAL_BASE - static_cast<int64_t>(since_goal_[r]) +
                                 tier * TIER;
                break;
            }
        }
        if (priorities_[r] < 0) {
            priorities_[r] = 0;
        }
    }
}

uint64_t World::blocked_goal_area() const {
    uint64_t total = 0;
    for (uint32_t r = 0; r < agents_num(); r++) {
        if (at_goal(r)) {
            total += instance_->agents()[r].area();
        }
    }
    return total;
}

uint32_t World::simulate(uint32_t agent, ActionType action) const {
    const Graph &graph = instance_->graph_of_agent(agent);
    return graph.to_node(nodes_[agent], action);
}

bool World::validate(const std::vector<ActionType> &actions,
                     std::vector<Conflict> *out) const {
    VERIFY(actions.size() == agents_num(), "actions size mismatch");
    const Grid &grid = instance_->grid();
    const ConflictModel model = instance_->conflict_model();
    const uint32_t n = agents_num();
    constexpr uint32_t none = OccupancyTable::NO_AGENT;

    // Independent of planner tables. On failure, preserve the original
    // complete, ordered conflict report (including invalid actions).
    auto invalid = [&]() {
        return out ? validate_pairwise(actions, out) : false;
    };

    std::vector<uint32_t> from_owner(grid.cells_num(), none);
    std::vector<uint32_t> to_owner(grid.cells_num(), none);
    std::vector<uint32_t> to(n);
    auto footprint = [&](uint32_t pos, uint32_t k, auto &&visit) {
        const int32_t row = grid.row_of(pos), col = grid.col_of(pos);
        const int32_t kk = static_cast<int32_t>(k);
        for (int32_t dr = -kk; dr <= kk; ++dr) {
            for (int32_t dc = -kk; dc <= kk; ++dc) {
                const uint32_t cell = grid.to_pos(row + dr, col + dc);
                if (cell == 0 || !visit(cell)) return false;
            }
        }
        return true;
    };

    for (uint32_t r = 0; r < n; ++r) {
        const uint32_t next = simulate(r, actions[r]);
        if (next == 0) return invalid();
        to[r] = instance_->graph_of_agent(r).pos_of(next);
        if (!footprint(positions_[r], sizes_[r], [&](uint32_t cell) {
                if (from_owner[cell] != none) return false;
                from_owner[cell] = r;
                return true;
            })) {
            // An overlapping or invalid initial configuration is not the
            // usual case; preserve legacy semantics even for such inputs.
            return validate_pairwise(actions, out);
        }
        if (!footprint(to[r], sizes_[r], [&](uint32_t cell) {
                if (to_owner[cell] != none) return false;
                to_owner[cell] = r;
                return true;
            })) return invalid();
    }

    // Vertex conflicts have been ruled out. For each intersection of
    // B(to[r], k_r) with B(from[j], k_j), the swept model rejects it,
    // while vertex/edge requires the reverse intersection as well.
    // Scanning all r covers both directions of every pair.
    for (uint32_t r = 0; r < n; ++r) {
        if (!footprint(to[r], sizes_[r], [&](uint32_t cell) {
                const uint32_t j = from_owner[cell];
                if (j == none || j == r) return true;
                if (model == ConflictModel::SWEPT) return false;
                return !overlap(positions_[r], sizes_[r], to[j], sizes_[j], grid);
            })) return invalid();
    }
    return true;
}

bool World::validate_pairwise(const std::vector<ActionType> &actions,
                              std::vector<Conflict> *out) const {
    VERIFY(actions.size() == agents_num(), "actions size mismatch");

    const Grid &grid = instance_->grid();
    const ConflictModel model = instance_->conflict_model();
    const uint32_t n = agents_num();

    std::vector<uint32_t> to(n);
    bool ok = true;

    for (uint32_t r = 0; r < n; r++) {
        uint32_t to_node = simulate(r, actions[r]);
        if (to_node == 0) {
            ok = false;
            if (out) {
                out->push_back(Conflict{r, r, time_, ConflictKind::VERTEX});
            }
            to[r] = positions_[r];
            continue;
        }
        to[r] = instance_->graph_of_agent(r).pos_of(to_node);
    }

    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = i + 1; j < n; j++) {
            uint32_t ki = sizes_[i];
            uint32_t kj = sizes_[j];

            if (overlap(to[i], ki, to[j], kj, grid)) {
                ok = false;
                if (out) out->push_back(Conflict{i, j, time_, ConflictKind::VERTEX});
                continue;
            }
            if (edge_conflict(positions_[i], to[i], ki,
                              positions_[j], to[j], kj, grid)) {
                ok = false;
                if (out) out->push_back(Conflict{i, j, time_, ConflictKind::EDGE});
                continue;
            }
            if (model == ConflictModel::SWEPT &&
                swept_conflict(positions_[i], to[i], ki,
                               positions_[j], to[j], kj, grid)) {
                ok = false;
                if (out) out->push_back(Conflict{i, j, time_, ConflictKind::FOLLOWER});
            }
        }
    }

    return ok;
}

void World::apply(const std::vector<ActionType> &actions) {
    std::vector<Conflict> conflicts;
    bool ok = validate(actions, &conflicts);
    if (!ok) {
        std::ostringstream out;
        out << "planner returned an invalid action set at timestep " << time_ << ":\n";
        for (uint32_t i = 0; i < conflicts.size() && i < 10; i++) {
            out << "  " << conflicts[i].describe() << '\n';
        }
        if (conflicts.size() > 10) {
            out << "  ... and " << (conflicts.size() - 10) << " more\n";
        }
        FAILED_ASSERT(out.str());
    }

    for (uint32_t r = 0; r < agents_num(); r++) {
        uint32_t to_node = simulate(r, actions[r]);
        nodes_[r] = to_node;
        positions_[r] = instance_->graph_of_agent(r).pos_of(to_node);
        elapsed_[r]++;
    }

    for (uint32_t r = 0; r < agents_num(); r++) {
        if (at_goal(r)) {
            since_goal_[r] = 0;
            first_dist_[r] = -2;  // reached a goal once: no distance term any more
        } else if (since_goal_[r] < SINCE_GOAL_BASE) {
            since_goal_[r]++;
        }
    }
    time_++;
}
}// namespace lamapf