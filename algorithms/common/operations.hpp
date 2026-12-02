#pragma once

#include <environment/collision.hpp>
#include <environment/graph.hpp>
#include <environment/kinematics.hpp>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace lamapf {
using Operation = std::array<ActionType, MAX_HORIZON>;

std::string operation_to_string(const Operation &op, uint32_t horizon);

// Enumeration of multi-action operations of length w, filtered and sorted.
// An operation is a fixed sequence of actions executed over w ticks.
class OperationSet {
public:
    static constexpr uint32_t NO_OP = static_cast<uint32_t>(-1);

    OperationSet(const Kinematics &kin, uint32_t horizon);

    [[nodiscard]] uint32_t size() const { return static_cast<uint32_t>(ops_.size()); }
    [[nodiscard]] uint32_t horizon() const { return horizon_; }

    const Operation &operator[](uint32_t id) const {
        ASSERT(id < ops_.size(), "invalid operation id");
        return ops_[id];
    }

    [[nodiscard]] ActionType first_action(uint32_t id) const {
        return operator[](id)[0];
    }

    [[nodiscard]] uint32_t depth(uint32_t id) const {
        ASSERT(id < depth_.size(), "invalid operation id");
        return depth_[id];
    }

    [[nodiscard]] uint32_t next(uint32_t id) const {
        ASSERT(id < next_.size(), "invalid operation id");
        return next_[id];
    }

    [[nodiscard]] uint32_t wait_id() const { return 0; }

    // lexicographic rank of the EPIBT paper, 0 = most preferred: FRW (move < rotation < wait)
    // or FWR (move < wait < rotation)
    [[nodiscard]] uint32_t lex_rank(uint32_t id, bool fwr) const {
        ASSERT(id < frw_rank_.size(), "invalid operation id");
        return fwr ? fwr_rank_[id] : frw_rank_[id];
    }

    [[nodiscard]] const std::vector<uint32_t> &canonical_ids() const {
        return canonical_;
    }

    [[nodiscard]] bool is_canonical(uint32_t id) const {
        ASSERT(id < canonical_flag_.size(), "invalid operation id");
        return canonical_flag_[id] != 0;
    }

    [[nodiscard]] uint32_t swept_cells(uint32_t id, uint32_t k) const;

    [[nodiscard]] std::string describe() const;

private:
    std::vector<uint32_t> frw_rank_, fwr_rank_;
    void generate(const Kinematics &kin);
    void finalise(const Kinematics &kin);

    uint32_t horizon_ = 1;
    std::vector<Operation> ops_;
    std::vector<uint32_t> depth_;
    std::vector<uint32_t> next_;
    std::vector<uint8_t> canonical_flag_;
    std::vector<uint32_t> canonical_;
    std::vector<std::array<int32_t, MAX_HORIZON>> rel_row_;
    std::vector<std::array<int32_t, MAX_HORIZON>> rel_col_;
};

// Precomputed (node, operation) -> visited nodes and cells for one graph.
class OperationMap {
public:
    OperationMap() = default;
    OperationMap(const Graph &graph, const OperationSet &ops);

    [[nodiscard]] const uint32_t *nodes(uint32_t node, uint32_t op) const {
        ASSERT(node < nodes_num_, "invalid node");
        ASSERT(op < ops_num_, "invalid operation");
        return paths_.data() +
               (static_cast<size_t>(node) * ops_num_ + op) * horizon_;
    }

    [[nodiscard]] bool valid(uint32_t node, uint32_t op) const {
        return nodes(node, op)[0] != 0;
    }

    void fill_cells(uint32_t node, uint32_t op, CellPath &out) const;

    [[nodiscard]] uint32_t horizon() const { return horizon_; }
    [[nodiscard]] uint64_t memory_bytes() const;

private:
    const Graph *graph_ = nullptr;
    uint32_t nodes_num_ = 0;
    uint32_t ops_num_ = 0;
    uint32_t horizon_ = 1;
    std::vector<uint32_t> paths_;
};
}// namespace lamapf
