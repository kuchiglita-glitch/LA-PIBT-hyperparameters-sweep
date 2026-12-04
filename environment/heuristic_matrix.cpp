#include <environment/heuristic_matrix.hpp>

#include <utils/assert.hpp>

#include <algorithm>
#include <queue>
#include <thread>
#include <functional>
#include <unordered_set>

namespace lamapf {
HeuristicMatrix::HeuristicMatrix(const Graph &graph, bool use_guidance)
    : graph_(&graph), use_guidance_(use_guidance) {
    VERIFY(!use_guidance || graph.has_guidance(),
           "guided heuristic requires guidance weights in the graph");
}

std::vector<uint32_t> HeuristicMatrix::build_row(uint32_t target_pos) const {
    ASSERT(graph_ != nullptr, "heuristic matrix is not bound to a graph");

    const uint32_t n = graph_->nodes_num();
    std::vector<uint32_t> dist(n, UNREACHABLE);

    using Item = std::pair<uint32_t, uint32_t>;// (dist, node)
    std::priority_queue<Item, std::vector<Item>, std::greater<>> heap;

    const uint32_t dirs = graph_->kinematics().uses_orientation() ? DIRECTIONS_NUM : 1;
    for (uint32_t dir = 0; dir < dirs; dir++) {
        uint32_t node = graph_->node_of(target_pos, static_cast<uint8_t>(dir));
        if (node != 0) {
            dist[node] = 0;
            heap.emplace(0u, node);
        }
    }

    while (!heap.empty()) {
        auto [d, node] = heap.top();
        heap.pop();
        if (d != dist[node]) {
            continue;
        }
        for (const Graph::ReverseEdge *it = graph_->rev_begin(node),
                                      *last = graph_->rev_end(node);
             it != last; ++it) {
            const uint32_t w = use_guidance_
                                       ? graph_->guidance_weight(it->from, it->action)
                                       : it->weight;
            uint32_t nd = d + w;
            if (nd < dist[it->from]) {
                dist[it->from] = nd;
                heap.emplace(nd, it->from);
            }
        }
    }

    return dist;
}

const std::vector<uint32_t> &HeuristicMatrix::row(uint32_t target_pos) const {
    {
        std::lock_guard<std::mutex> guard(mutex_);
        auto it = rows_.find(target_pos);
        if (it != rows_.end()) {
            return it->second;
        }
    }

    std::vector<uint32_t> fresh = build_row(target_pos);

    std::lock_guard<std::mutex> guard(mutex_);
    auto [it, inserted] = rows_.emplace(target_pos, std::move(fresh));
    (void) inserted;
    return it->second;
}

uint32_t HeuristicMatrix::get(uint32_t node, uint32_t target_pos) const {
    ASSERT(graph_ != nullptr, "heuristic matrix is not bound to a graph");
    ASSERT(0 < node && node < graph_->nodes_num(), "invalid node");
    return row(target_pos)[node];
}

void HeuristicMatrix::prepare(const std::vector<uint32_t> &target_positions,
                              uint32_t threads) {
    if (target_positions.empty()) {
        return;
    }
    if (threads == 0) {
        threads = std::max(1u, std::thread::hardware_concurrency());
    }
    threads = std::min<uint32_t>(threads, static_cast<uint32_t>(target_positions.size()));

    std::vector<std::thread> pool;
    pool.reserve(threads);
    for (uint32_t t = 0; t < threads; t++) {
        pool.emplace_back([&, t] {
            for (size_t i = t; i < target_positions.size(); i += threads) {
                row(target_positions[i]);
            }
        });
    }
    for (auto &thread: pool) {
        thread.join();
    }
}

uint32_t HeuristicMatrix::cached_rows() const {
    std::lock_guard<std::mutex> guard(mutex_);
    return static_cast<uint32_t>(rows_.size());
}

void HeuristicMatrix::retain(const std::vector<uint32_t> &keep_targets) {
    const std::unordered_set<uint32_t> keep(keep_targets.begin(), keep_targets.end());
    std::lock_guard<std::mutex> guard(mutex_);
    for (auto it = rows_.begin(); it != rows_.end();) {
        if (keep.count(it->first)) ++it;
        else it = rows_.erase(it);
    }
}

void HeuristicMatrix::clear() {
    std::lock_guard<std::mutex> guard(mutex_);
    rows_.clear();
}
}// namespace lamapf