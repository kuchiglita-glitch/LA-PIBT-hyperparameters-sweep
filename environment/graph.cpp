#include <environment/graph.hpp>

#include <utils/assert.hpp>
#include <string>

namespace lamapf {
Graph::Graph(const Grid &grid, const Kinematics &kin, uint32_t k)
    : grid_(&grid), kin_(&kin), k_(k), model_(kin.model()),
      dirs_(kin.uses_orientation() ? DIRECTIONS_NUM : 1) {
    VERIFY(grid.prepared_up_to() > k,
           "Grid::prepare(" + std::to_string(k) + ") must be called first");

    build_nodes();
    build_edges();
    rebuild_reverse();
}

void Graph::build_nodes() {
    const uint32_t cells = grid_->cells_num();

    pos_to_node_.assign(static_cast<size_t>(cells) * dirs_, 0);
    node_to_pos_.assign(1, 0);
    node_to_dir_.assign(1, 0);

    for (uint32_t pos = 1; pos < cells; pos++) {
        if (!grid_->is_free(pos, k_)) {
            continue;
        }
        for (uint32_t dir = 0; dir < dirs_; dir++) {
            uint32_t node = static_cast<uint32_t>(node_to_pos_.size());
            pos_to_node_[static_cast<size_t>(pos) * dirs_ + dir] = node;
            node_to_pos_.push_back(pos);
            node_to_dir_.push_back(static_cast<uint8_t>(dir));
        }
    }
}

void Graph::build_edges() {
    const uint32_t n = nodes_num();
    fwd_.assign(static_cast<size_t>(n) * ACTIONS_NUM, 0);
    weight_.assign(static_cast<size_t>(n) * ACTIONS_NUM, 0);

    for (uint32_t node = 1; node < n; node++) {
        Position from = position_of(node);
        for (ActionType action: kin_->actions()) {
            Position to = kin_->apply(from, action);
            if (!grid_->is_free(to, k_)) {
                continue;
            }
            uint32_t to_n = node_of(to);
            if (to_n == 0) {
                continue;
            }
            size_t slot = static_cast<size_t>(node) * ACTIONS_NUM +
                          static_cast<uint32_t>(action);
            fwd_[slot] = to_n;
            weight_[slot] = kin_->duration(action);
        }
    }
}

void Graph::rebuild_reverse() {
    const uint32_t n = nodes_num();

    std::vector<uint32_t> degree(n + 1, 0);
    for (uint32_t node = 1; node < n; node++) {
        for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
            uint32_t to = fwd_[static_cast<size_t>(node) * ACTIONS_NUM + action];
            if (to != 0) {
                degree[to]++;
            }
        }
    }

    rev_offset_.assign(n + 1, 0);
    for (uint32_t node = 1; node < n; node++) {
        rev_offset_[node + 1] = rev_offset_[node] + degree[node];
    }
    rev_data_.assign(rev_offset_[n], ReverseEdge{0, 0, 0});

    std::vector<uint32_t> cursor(rev_offset_.begin(), rev_offset_.end());
    for (uint32_t node = 1; node < n; node++) {
        for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
            size_t slot = static_cast<size_t>(node) * ACTIONS_NUM + action;
            uint32_t to = fwd_[slot];
            if (to == 0) {
                continue;
            }
            rev_data_[cursor[to]++] = ReverseEdge{node, action, weight_[slot]};
        }
    }
}

uint32_t Graph::node_of(uint32_t pos, uint8_t dir) const {
    if (pos == 0 || pos >= grid_->cells_num()) {
        return 0;
    }
    uint32_t d = dirs_ == 1 ? 0u : dir;
    ASSERT(d < dirs_, "invalid dir");
    return pos_to_node_[static_cast<size_t>(pos) * dirs_ + d];
}

uint32_t Graph::node_of(const Position &p) const {
    uint32_t pos = grid_->to_pos(p);
    return node_of(pos, p.dir);
}

void Graph::set_weight(uint32_t node, uint32_t action, uint32_t value) {
    ASSERT(0 < node && node < nodes_num(), "invalid node");
    ASSERT(action < ACTIONS_NUM, "invalid action");
    weight_[static_cast<size_t>(node) * ACTIONS_NUM + action] = value;
}

void Graph::init_guidance() { guide_ = weight_; }

void Graph::set_guidance_weight(uint32_t node, uint32_t action, uint32_t value) {
    ASSERT(0 < node && node < nodes_num(), "invalid node");
    ASSERT(action < ACTIONS_NUM, "invalid action");
    VERIFY(!guide_.empty(), "Graph::init_guidance() must be called first");
    guide_[static_cast<size_t>(node) * ACTIONS_NUM + action] = value;
}

void Graph::clear_guidance() {
    guide_.clear();
    guide_.shrink_to_fit();
}
}// namespace lamapf
