#include <algorithms/md_pibt/dependency.hpp>

#include <utils/assert.hpp>

#include <algorithm>

namespace lamapf {
const char *parent_selection_name(ParentSelection selection) {
    switch (selection) {
        case ParentSelection::LATEST: return "LATEST";
        case ParentSelection::EARLIEST: return "EARLIEST";
        default: return "RANDOM";
    }
}

void AgDG::assign(uint32_t agents_num) {
    edges_.clear();
    edges_.reserve(agents_num);

    children_.assign(agents_num, {});
    parents_.assign(agents_num, {});

    touched_.clear();
    touched_.reserve(agents_num);
    is_touched_.assign(agents_num, 0);

    visited_mark_.assign(agents_num, 0);
    visit_counter_ = 0;

    stack_.clear();
    edge_buffer_.clear();
}

void AgDG::touch(uint32_t agent) {
    ASSERT(agent < is_touched_.size(), "invalid agent");
    if (!is_touched_[agent]) {
        is_touched_[agent] = 1;
        touched_.push_back(agent);
    }
}

void AgDG::add_edge(uint32_t from, uint32_t to, EdgeType type) {
    ASSERT(from < children_.size(), "invalid from");
    ASSERT(to < parents_.size(), "invalid to");
    ASSERT(from != to, "self loop in dependency graph");

    for (uint32_t edge_id: children_[from]) {
        if (edges_[edge_id].to == to) {
            if (type == EdgeType::HARD) {
                edges_[edge_id].type = EdgeType::HARD;
            }
            return;
        }
    }

    uint32_t edge_id = static_cast<uint32_t>(edges_.size());
    edges_.push_back(Edge{from, to, type, true});

    children_[from].push_back(edge_id);
    parents_[to].push_back(edge_id);

    touch(from);
    touch(to);
}

void AgDG::erase_from(std::vector<uint32_t> &list, uint32_t edge_id) {
    auto it = std::find(list.begin(), list.end(), edge_id);
    if (it != list.end()) {
        list.erase(it);
    }
}

void AgDG::detach_edge(uint32_t edge_id) {
    ASSERT(edge_id < edges_.size(), "invalid edge id");
    Edge &edge = edges_[edge_id];
    if (!edge.alive) {
        return;
    }
    edge.alive = false;
    erase_from(children_[edge.from], edge_id);
    erase_from(parents_[edge.to], edge_id);
}

bool AgDG::has_parent(uint32_t agent) const {
    ASSERT(agent < parents_.size(), "invalid agent");
    return !parents_[agent].empty();
}

uint32_t AgDG::hard_parents_num(uint32_t agent) const {
    ASSERT(agent < parents_.size(), "invalid agent");
    uint32_t count = 0;
    for (uint32_t edge_id: parents_[agent]) {
        if (edges_[edge_id].type == EdgeType::HARD) {
            count++;
        }
    }
    return count;
}

void AgDG::get_all_parents(uint32_t agent, std::vector<uint32_t> &out) const {
    ASSERT(agent < parents_.size(), "invalid agent");
    out.clear();
    for (uint32_t edge_id: parents_[agent]) {
        out.push_back(edges_[edge_id].from);
    }
}

uint32_t AgDG::get_parent(ParentSelection selection, uint32_t agent,
                          uint64_t rand_value) const {
    ASSERT(agent < parents_.size(), "invalid agent");
    const auto &list = parents_[agent];
    if (list.empty()) {
        return NO_AGENT;
    }
    switch (selection) {
        case ParentSelection::LATEST:
            return edges_[list.back()].from;
        case ParentSelection::EARLIEST:
            return edges_[list.front()].from;
        case ParentSelection::RANDOM:
            return edges_[list[rand_value % list.size()]].from;
    }
    FAILED_ASSERT("unknown parent selection strategy");
    return NO_AGENT;
}

void AgDG::remove_dependency(uint32_t root, std::vector<uint32_t> &affected) {
    ASSERT(root < children_.size(), "invalid root");

    affected.clear();
    visit_counter_++;

    stack_.clear();
    stack_.push_back(root);
    visited_mark_[root] = visit_counter_;

    while (!stack_.empty()) {
        uint32_t agent = stack_.back();
        stack_.pop_back();
        affected.push_back(agent);

        edge_buffer_.assign(children_[agent].begin(), children_[agent].end());

        for (uint32_t edge_id: edge_buffer_) {
            const Edge &edge = edges_[edge_id];
            if (!edge.alive) {
                continue;
            }
            uint32_t child = edge.to;
            bool is_hard = (edge.type == EdgeType::HARD);

            detach_edge(edge_id);

            if (!is_hard) {
                continue;
            }
            if (visited_mark_[child] == visit_counter_) {
                continue;
            }
            visited_mark_[child] = visit_counter_;
            stack_.push_back(child);
        }
    }
}

void AgDG::convert_soft_to_hard(const std::vector<uint32_t> &agents) {
    for (uint32_t agent: agents) {
        ASSERT(agent < parents_.size(), "invalid agent");
        for (uint32_t edge_id: parents_[agent]) {
            if (edges_[edge_id].type == EdgeType::SOFT) {
                edges_[edge_id].type = EdgeType::HARD;
            }
        }
    }
}

void AgDG::clear() {
    for (uint32_t agent: touched_) {
        children_[agent].clear();
        parents_[agent].clear();
        is_touched_[agent] = 0;
    }
    touched_.clear();
    edges_.clear();
}
}// namespace lamapf
