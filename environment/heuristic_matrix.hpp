#pragma once

#include <environment/graph.hpp>

#include <cstdint>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace lamapf {

// Exact distances to a goal inside one agent's state graph.
// Rows are built lazily per target cell and cached; in LA a full
// matrix would be multiplied by the number of size classes and,
// in RM, by four orientations.
class HeuristicMatrix {
public:
    static constexpr uint32_t UNREACHABLE = static_cast<uint32_t>(-1);

    HeuristicMatrix() = default;
    explicit HeuristicMatrix(const Graph &graph, bool use_guidance = false);

    [[nodiscard]] bool uses_guidance() const { return use_guidance_; }

    [[nodiscard]] uint32_t get(uint32_t node, uint32_t target_pos) const;

    void prepare(const std::vector<uint32_t> &target_positions, uint32_t threads = 0);

    [[nodiscard]] uint32_t cached_rows() const;

    void clear();

private:
    const std::vector<uint32_t> &row(uint32_t target_pos) const;
    std::vector<uint32_t> build_row(uint32_t target_pos) const;

    const Graph *graph_ = nullptr;
    bool use_guidance_ = false;
    mutable std::mutex mutex_;
    mutable std::unordered_map<uint32_t, std::vector<uint32_t>> rows_;
};
}// namespace lamapf
