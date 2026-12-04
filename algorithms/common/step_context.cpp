#include <algorithms/common/step_context.hpp>

#include <utils/assert.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <sstream>

namespace lamapf {
const char *tie_break_name(TieBreak rule) {
    switch (rule) {
        case TieBreak::RANDOM: return "RANDOM";
        case TieBreak::ACTIVE_FIRST: return "ACTIVE_FIRST";
        case TieBreak::PASSIVE_FIRST: return "PASSIVE_FIRST";
        case TieBreak::FRW: return "FRW";
        case TieBreak::FWR: return "FWR";
    }
    return "RANDOM";
}

TieBreak tie_break_from_string(const std::string &str) {
    if (str == "random" || str == "RANDOM") return TieBreak::RANDOM;
    if (str == "active" || str == "ACTIVE_FIRST") return TieBreak::ACTIVE_FIRST;
    if (str == "passive" || str == "PASSIVE_FIRST") return TieBreak::PASSIVE_FIRST;
    if (str == "frw" || str == "FRW") return TieBreak::FRW;
    if (str == "fwr" || str == "FWR") return TieBreak::FWR;
    FAILED_ASSERT("unknown tie-break rule: " + str);
    return TieBreak::RANDOM;
}

const char *size_scaling_name(SizeScaling scaling) {
    return scaling == SizeScaling::NONE ? "NONE" : "LINEAR";
}

std::string CommonConfig::describe() const {
    std::ostringstream out;
    out << "prio=" << priority_rule_name(priority)
        << ", tie=" << tie_break_name(tie_break)
        << ", scaling=" << size_scaling_name(size_scaling);
    if (priority == PriorityRule::SIZE_BIAS) out << ", size_bias=" << size_bias;
    if (priority == PriorityRule::SD_AGED) out << ", age=" << priority_age;
    if (reroot_failed) out << ", reroot_failed";
    if (reroot_limit > 0) out << ", reroot_limit=" << reroot_limit;
    return out.str();
}

// ============================================================================

StepContext::StepContext(const Instance &instance, uint32_t horizon,
                         CommonConfig config, bool need_operations)
    : instance_(&instance), config_(config), rnd_(config.seed),
      n_(instance.agents_num()), horizon_(horizon) {
    if (need_operations) {
        ops_ = std::make_unique<OperationSet>(instance.kinematics(), horizon_);

        uint32_t k_max = instance.agents().max_size_class();
        omaps_.resize(k_max + 1);
        for (uint32_t k: instance.size_classes()) {
            omaps_[k] = std::make_unique<OperationMap>(instance.graph(k), *ops_);
        }
    }

    base_node_.assign(n_, 0);
    base_pos_.assign(n_, 0);
    sizes_.assign(n_, 0);
    priorities_.assign(n_, 0);
    order_.resize(n_);
    rank_.assign(n_, 0);
    power_.assign(n_, 0.0);
    candidates_.assign(n_, {});
}

const OperationMap &StepContext::omap_of(uint32_t agent) const {
    uint32_t k = sizes_[agent];
    ASSERT(k < omaps_.size() && omaps_[k] != nullptr, "no operation map for size class");
    return *omaps_[k];
}

bool StepContext::op_valid(uint32_t agent, uint32_t op) const {
    return omap_of(agent).valid(base_node_[agent], op);
}

void StepContext::fill_cells(uint32_t agent, uint32_t op, CellPath &out) const {
    omap_of(agent).fill_cells(base_node_[agent], op, out);
}

uint32_t StepContext::scaled_limit(uint32_t base, uint32_t k) const {
    if (config_.size_scaling == SizeScaling::NONE) return base;
    return base * (2 * k + 1);
}

uint64_t StepContext::memory_bytes() const {
    uint64_t total = 0;
    for (const auto &omap: omaps_) {
        if (omap != nullptr) total += omap->memory_bytes();
    }
    return total;
}

int64_t StepContext::smart_dist(const World &world, uint32_t agent,
                                uint32_t op,
                                const std::vector<uint32_t> *distances) const {
    if (world.is_disabled(agent) && !config_.rank_at_goal) {
        return static_cast<int64_t>(op);
    }

    const OperationMap &omap = omap_of(agent);
    const Graph &graph = instance_->graph_of_agent(agent);
    const uint32_t *nodes = omap.nodes(base_node_[agent], op);
    const uint32_t target = world.goal(agent);

    uint32_t tail = nodes[horizon_ - 1];
    ASSERT(distances != nullptr && tail < distances->size(), "invalid heuristic row");
    uint32_t tail_dist = (*distances)[tail];
    if (tail_dist == HeuristicMatrix::UNREACHABLE) {
        return std::numeric_limits<int64_t>::max() / 4;
    }

    const bool leaves = base_pos_[agent] == target && [&] {
        for (uint32_t d = 0; d < horizon_; d++) {
            if (graph.pos_of(nodes[d]) != target) return true;
        }
        return false;
    }();
    if (config_.rank_tail) {
        // official multi-size scripts: (end distance, leaves the goal), lexicographic
        const int64_t key = 2 * static_cast<int64_t>(tail_dist) + (config_.penalise_leaving_goal && leaves ? 1 : 0);
        return key;
    }

    int64_t dist = static_cast<int64_t>(tail_dist) + static_cast<int64_t>(horizon_);
    for (uint32_t d = 0; d < horizon_; d++) {
        if (graph.pos_of(nodes[d]) == target) {
            dist = static_cast<int64_t>(d);
            break;
        }
    }

    if (config_.penalise_leaving_goal && leaves) {
        dist += static_cast<int64_t>(horizon_) + 1;
    }

    return dist;
}

int64_t StepContext::tie_break(uint32_t op) {
    switch (config_.tie_break) {
        case TieBreak::ACTIVE_FIRST:
            return -static_cast<int64_t>(op);
        case TieBreak::PASSIVE_FIRST:
            return static_cast<int64_t>(op);
        case TieBreak::FRW:
            return static_cast<int64_t>(ops_->lex_rank(op, false));
        case TieBreak::FWR:
            return static_cast<int64_t>(ops_->lex_rank(op, true));
        case TieBreak::RANDOM:
            return static_cast<int64_t>(rnd_.get() & 0x3fffffff);
    }
    return -static_cast<int64_t>(op);
}

void StepContext::build_order(const World &world) {
    std::iota(order_.begin(), order_.end(), 0u);
    std::stable_sort(order_.begin(), order_.end(), [&](uint32_t a, uint32_t b) {
        return priorities_[a] < priorities_[b];
    });

    std::vector<int32_t> weight(n_);
    for (uint32_t i = 0; i < n_; i++) {
        weight[order_[i]] = static_cast<int32_t>(i);
    }
    const int32_t max_weight = static_cast<int32_t>(n_) + 1;

    for (uint32_t r = 0; r < n_; r++) {
        double p = static_cast<double>(max_weight - weight[r]) / max_weight;
        if (world.is_disabled(r)) {
            p = 0.0;
        }
        power_[r] = p * p;
    }

    std::stable_sort(order_.begin(), order_.end(), [&](uint32_t a, uint32_t b) {
        if (power_[a] != power_[b]) return power_[a] > power_[b];
        return a < b;
    });

    for (uint32_t i = 0; i < n_; i++) {
        rank_[order_[i]] = i;
    }
}

void StepContext::build_candidates(const World &world, const CandidatePolicy &policy) {
    const uint32_t wait = ops_->wait_id();
    // Reuse scoring storage across agents without changing candidate order.
    std::vector<std::pair<std::pair<int64_t, int64_t>, uint32_t>> scored;
    scored.reserve(ops_->size());

    for (uint32_t i = 0; i < n_; i++) {
        const uint32_t r = i;
        auto &list = candidates_[r];
        list.clear();

        const bool at_goal = world.is_disabled(r) || base_pos_[r] == world.goal(r);
        const bool allow_wait = policy.include_wait_operation || at_goal;
        const bool score_distance = !world.is_disabled(r) || config_.rank_at_goal;
        const std::vector<uint32_t> *distances = nullptr;

        scored.clear();

        for (uint32_t op = 0; op < ops_->size(); op++) {
            if (op == wait && !allow_wait) continue;
            if (policy.canonical_only && !ops_->is_canonical(op)) continue;
            if (!op_valid(r, op)) continue;
            // Fetch lazily on the first valid operation only. No mutex/hash
            // lookup is needed for subsequent operations of this agent.
            if (score_distance && distances == nullptr) {
                distances = &instance_->ranking_heuristic_of_agent(r).distances_to(world.goal(r));
            }
            scored.push_back({{smart_dist(world, r, op, distances), tie_break(op)}, op});
        }

        std::sort(scored.begin(), scored.end());

        list.reserve(scored.size());
        for (const auto &entry: scored) {
            list.push_back(entry.second);
        }
    }
}

void StepContext::begin_step(const World &world, const CandidatePolicy &policy,
                             bool need_candidates) {
    for (uint32_t r = 0; r < n_; r++) {
        base_node_[r] = world.node(r);
        base_pos_[r] = world.pos(r);
        sizes_[r] = world.size_of(r);
        priorities_[r] = world.is_disabled(r)
                                 ? std::numeric_limits<int64_t>::max()
                                 : world.priority(r);
    }

    build_order(world);
    if (need_candidates) {
        build_candidates(world, policy);
    }
}
}// namespace lamapf