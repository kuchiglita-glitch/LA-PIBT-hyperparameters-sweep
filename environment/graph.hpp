#pragma once

#include <environment/grid.hpp>
#include <environment/kinematics.hpp>
#include <environment/position.hpp>
#include <utils/assert.hpp>

#include <cstdint>
#include <vector>

namespace lamapf {

// State graph of one size class k under one motion model.
// PM: node = cell of V^(k). RM: node = (cell, orientation).
// Nodes are 1-based; 0 means "no node". Reverse adjacency is stored
// explicitly because heuristics run Dijkstra backwards from the goal.
class Graph {
public:
    struct ReverseEdge {
        uint32_t from;
        uint32_t action;
        uint32_t weight;
    };

    Graph() = default;
    Graph(const Grid &grid, const Kinematics &kin, uint32_t k);

    [[nodiscard]] uint32_t size_class() const { return k_; }
    [[nodiscard]] MotionModel model() const { return model_; }
    [[nodiscard]] const Grid &grid() const { return *grid_; }
    [[nodiscard]] const Kinematics &kinematics() const { return *kin_; }

    [[nodiscard]] uint32_t nodes_num() const {
        return static_cast<uint32_t>(node_to_pos_.size());
    }

    [[nodiscard]] uint32_t node_of(uint32_t pos, uint8_t dir = 0) const;
    [[nodiscard]] uint32_t node_of(const Position &p) const;

    [[nodiscard]] uint32_t pos_of(uint32_t node) const {
        ASSERT(0 < node && node < node_to_pos_.size(), "invalid node");
        return node_to_pos_[node];
    }
    [[nodiscard]] uint8_t dir_of(uint32_t node) const {
        ASSERT(0 < node && node < node_to_dir_.size(), "invalid node");
        return node_to_dir_[node];
    }
    [[nodiscard]] Position position_of(uint32_t node) const {
        return grid_->to_position(pos_of(node), dir_of(node));
    }

    [[nodiscard]] uint32_t to_node(uint32_t node, uint32_t action) const {
        ASSERT(0 < node && node < nodes_num(), "invalid node");
        ASSERT(action < ACTIONS_NUM, "invalid action");
        return fwd_[static_cast<size_t>(node) * ACTIONS_NUM + action];
    }
    [[nodiscard]] uint32_t to_node(uint32_t node, ActionType action) const {
        return to_node(node, static_cast<uint32_t>(action));
    }

    [[nodiscard]] uint32_t weight(uint32_t node, uint32_t action) const {
        ASSERT(0 < node && node < nodes_num(), "invalid node");
        ASSERT(action < ACTIONS_NUM, "invalid action");
        return weight_[static_cast<size_t>(node) * ACTIONS_NUM + action];
    }

    [[nodiscard]] const ReverseEdge *rev_begin(uint32_t node) const {
        return rev_data_.data() + rev_offset_[node];
    }
    [[nodiscard]] const ReverseEdge *rev_end(uint32_t node) const {
        return rev_data_.data() + rev_offset_[node + 1];
    }

    void set_weight(uint32_t node, uint32_t action, uint32_t value);
    void rebuild_reverse();

    [[nodiscard]] bool has_guidance() const { return !guide_.empty(); }

    [[nodiscard]] uint32_t guidance_weight(uint32_t node, uint32_t action) const {
        ASSERT(0 < node && node < nodes_num(), "invalid node");
        ASSERT(action < ACTIONS_NUM, "invalid action");
        ASSERT(!guide_.empty(), "graph has no guidance weights");
        return guide_[static_cast<size_t>(node) * ACTIONS_NUM + action];
    }
    [[nodiscard]] uint32_t guidance_weight(uint32_t node, ActionType action) const {
        return guidance_weight(node, static_cast<uint32_t>(action));
    }

    [[nodiscard]] uint32_t ranking_weight(uint32_t node, uint32_t action) const {
        return guide_.empty() ? weight(node, action)
                              : guidance_weight(node, action);
    }

    void init_guidance();
    void set_guidance_weight(uint32_t node, uint32_t action, uint32_t value);
    void clear_guidance();

private:
    void build_nodes();
    void build_edges();

    const Grid *grid_ = nullptr;
    const Kinematics *kin_ = nullptr;
    uint32_t k_ = 0;
    MotionModel model_ = MotionModel::PM;
    uint32_t dirs_ = 1;

    // pos_to_node_[pos * dirs_ + dir]
    std::vector<uint32_t> pos_to_node_;
    std::vector<uint32_t> node_to_pos_;
    std::vector<uint8_t> node_to_dir_;

    std::vector<uint32_t> fwd_;
    std::vector<uint32_t> weight_;
    std::vector<uint32_t> guide_;

    std::vector<uint32_t> rev_offset_;
    std::vector<ReverseEdge> rev_data_;
};
}// namespace lamapf
