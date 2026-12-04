#pragma once

#include <algorithms/common/operations.hpp>
#include <environment/instance.hpp>
#include <environment/world.hpp>
#include <utils/randomizer.hpp>

#include <memory>
#include <string>
#include <vector>

namespace lamapf {

// How to break ties between equally scored operations. In LA this matters:
// an agent of size k displaces neighbours up to k_i + k_j away, so ties
// are frequent. PIBT breaks them randomly; the deterministic variants are
// kept for comparison.
enum class TieBreak : uint8_t {
    RANDOM = 0,
    ACTIVE_FIRST = 1,
    PASSIVE_FIRST = 2,
    // EPIBT paper: lexicographic over actions, move < rotation < wait / move < wait < rotation
    FRW = 3,
    FWR = 4,
};

const char *tie_break_name(TieBreak rule);
TieBreak tie_break_from_string(const std::string &str);

// How per-agent limits scale with size. NONE reproduces point-agent
// behaviour; LINEAR assumes a size-k agent touches ~(2k+1) times more
// neighbours.
enum class SizeScaling : uint8_t {
    NONE = 0,
    LINEAR = 1,
};

const char *size_scaling_name(SizeScaling scaling);

// Settings shared by every algorithm in the family.
struct CommonConfig {
    PriorityRule priority = PriorityRule::SINCE_GOAL;
    TieBreak tie_break = TieBreak::RANDOM;
    SizeScaling size_scaling = SizeScaling::NONE;

    bool penalise_leaving_goal = true;
    // one-shot: agents resting at their goal rank operations by distance like the others
    // (official multi-size scripts) instead of by operation index (EPIBT)
    bool rank_at_goal = false;
    // rank by the distance of the operation's end only (official multi-size scripts)
    bool rank_tail = false;

    // An agent that was pushed and could not make way is marked visited and, in the
    // papers (PIBT Alg. 1 l. 6/20, EPIBT Alg. 1 l. 8 / Alg. 2 l. 19, MD-PIBT Alg. 2 l. 3),
    // never gets its own root call in that tick. The push constrains it (the pusher's
    // operation already holds its cell), so "could not make way" is not "cannot move":
    // under RM it cannot even rotate, and a large agent at a wall needs more than w
    // actions to clear, so every push fails and it never plans for itself. With this
    // flag such an agent gets its own root call when its turn in the priority order comes.
    bool reroot_failed = false;
    // reroot_limit > 0: at most that many re-root calls per tick (EPIBT, SQM)
    uint32_t reroot_limit = 0;

    // lambda for PriorityRule::SIZE_BIAS
    int64_t size_bias = 0;
    // T for PriorityRule::SD_AGED
    int64_t priority_age = 200;

    uint64_t seed = 42;

    [[nodiscard]] std::string describe() const;
};

// What goes into the candidate list -- the only part of tick setup that
// differs between algorithms.
struct CandidatePolicy {
    bool canonical_only = false;
    bool include_wait_operation = false;
};

// Per-tick snapshot shared by PIBT, EPIBT and MD-PIBT: positions, sizes,
// priorities, ordering, candidate lists. Algorithms read it and do not
// modify it, so ordering and scoring cannot drift between them.
class StepContext {
public:
    StepContext(const Instance &instance, uint32_t horizon, CommonConfig config,
                bool need_operations = true);

    void begin_step(const World &world, const CandidatePolicy &policy,
                    bool need_candidates);

    [[nodiscard]] const Instance &instance() const { return *instance_; }
    [[nodiscard]] const Grid &grid() const { return instance_->grid(); }
    [[nodiscard]] const OperationSet &ops() const { return *ops_; }
    [[nodiscard]] uint32_t agents_num() const { return n_; }
    [[nodiscard]] uint32_t horizon() const { return horizon_; }
    [[nodiscard]] const CommonConfig &config() const { return config_; }
    [[nodiscard]] Randomizer &rnd() { return rnd_; }

    [[nodiscard]] uint32_t base_node(uint32_t agent) const { return base_node_[agent]; }
    [[nodiscard]] uint32_t base_pos(uint32_t agent) const { return base_pos_[agent]; }
    [[nodiscard]] uint32_t size_of(uint32_t agent) const { return sizes_[agent]; }
    [[nodiscard]] const std::vector<uint32_t> &base_positions() const { return base_pos_; }
    [[nodiscard]] const std::vector<uint32_t> &sizes() const { return sizes_; }
    [[nodiscard]] const std::vector<uint32_t> &order() const { return order_; }
    [[nodiscard]] uint32_t rank(uint32_t agent) const { return rank_[agent]; }
    [[nodiscard]] const std::vector<uint32_t> &candidates(uint32_t agent) const {
        return candidates_[agent];
    }

    [[nodiscard]] const OperationMap &omap_of(uint32_t agent) const;
    [[nodiscard]] bool op_valid(uint32_t agent, uint32_t op) const;
    void fill_cells(uint32_t agent, uint32_t op, CellPath &out) const;
    [[nodiscard]] uint32_t wait_op() const { return ops_->wait_id(); }
    [[nodiscard]] ActionType first_action(uint32_t op) const {
        return ops_->first_action(op);
    }
    [[nodiscard]] uint32_t next_op(uint32_t op) const { return ops_->next(op); }

    [[nodiscard]] uint32_t cell_before(const std::vector<CellPath> &paths,
                                       uint32_t agent, uint32_t depth) const {
        return depth == 0 ? base_pos_[agent] : paths[agent][depth - 1];
    }

    [[nodiscard]] uint32_t scaled_limit(uint32_t base, uint32_t k) const;

    [[nodiscard]] uint64_t memory_bytes() const;

private:
    void build_order(const World &world);
    void build_candidates(const World &world, const CandidatePolicy &policy);
    [[nodiscard]] int64_t smart_dist(const World &world, uint32_t agent,
                                     uint32_t op,
                                     const std::vector<uint32_t> *distances) const;
    int64_t tie_break(uint32_t op);

    const Instance *instance_ = nullptr;
    CommonConfig config_;
    Randomizer rnd_;

    uint32_t n_ = 0;
    uint32_t horizon_ = 1;

    std::unique_ptr<OperationSet> ops_;
    std::vector<std::unique_ptr<OperationMap>> omaps_;

    std::vector<uint32_t> base_node_, base_pos_, sizes_;
    std::vector<int64_t> priorities_;
    std::vector<uint32_t> order_, rank_;
    std::vector<double> power_;
    std::vector<std::vector<uint32_t>> candidates_;
};
}// namespace lamapf