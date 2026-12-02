#pragma once

#include <environment/action.hpp>
#include <environment/grid.hpp>
#include <environment/position.hpp>

#include <array>
#include <cstdint>
#include <vector>

namespace lamapf {

// Footprint predicates. Bodies are squares B(v,k), so two agents overlap
// exactly when max(|drow|, |dcol|) <= k_a + k_b.
inline bool overlap(uint32_t pos_a, uint32_t k_a, uint32_t pos_b, uint32_t k_b,
                    const Grid &grid) {
    int32_t dr = grid.row_of(pos_a) - grid.row_of(pos_b);
    int32_t dc = grid.col_of(pos_a) - grid.col_of(pos_b);
    if (dr < 0) dr = -dr;
    if (dc < 0) dc = -dc;
    uint32_t dist = static_cast<uint32_t>(dr > dc ? dr : dc);
    return dist <= k_a + k_b;
}

inline bool overlap(const Position &a, uint32_t k_a, const Position &b, uint32_t k_b) {
    return a.chebyshev_to(b) <= k_a + k_b;
}

enum class ConflictModel : uint8_t {
    VERTEX_EDGE = 0,
    SWEPT = 1,
};

const char *conflict_model_name(ConflictModel model);

inline bool vertex_conflict(uint32_t pos_a, uint32_t k_a, uint32_t pos_b, uint32_t k_b,
                            const Grid &grid) {
    return overlap(pos_a, k_a, pos_b, k_b, grid);
}

inline bool edge_conflict(uint32_t from_a, uint32_t to_a, uint32_t k_a,
                          uint32_t from_b, uint32_t to_b, uint32_t k_b,
                          const Grid &grid) {
    return overlap(from_a, k_a, to_b, k_b, grid) &&
           overlap(to_a, k_a, from_b, k_b, grid);
}

inline bool swept_conflict(uint32_t from_a, uint32_t to_a, uint32_t k_a,
                           uint32_t from_b, uint32_t to_b, uint32_t k_b,
                           const Grid &grid) {
    return overlap(from_a, k_a, from_b, k_b, grid) ||
           overlap(from_a, k_a, to_b, k_b, grid) ||
           overlap(to_a, k_a, from_b, k_b, grid) ||
           overlap(to_a, k_a, to_b, k_b, grid);
}

bool step_conflict(ConflictModel model,
                   uint32_t from_a, uint32_t to_a, uint32_t k_a,
                   uint32_t from_b, uint32_t to_b, uint32_t k_b,
                   const Grid &grid);

using CellPath = std::array<uint32_t, MAX_HORIZON>;

class OccupancyTable {
public:
    static constexpr uint32_t NO_AGENT = static_cast<uint32_t>(-1);

    void init(const Grid &grid, uint32_t horizon);

    void set_base(const std::vector<uint32_t> &centers, const std::vector<uint32_t> &sizes);

    void reserve(uint32_t agent, uint32_t k, const CellPath &cells);
    void release(uint32_t agent, uint32_t k, const CellPath &cells);

    [[nodiscard]] uint32_t at(uint32_t cell, uint32_t layer) const {
        return table_[static_cast<size_t>(layer) * cells_num_ + cell];
    }

    [[nodiscard]] uint32_t horizon() const { return horizon_; }
    [[nodiscard]] uint32_t layers() const { return horizon_ + 1; }

    [[nodiscard]] bool planning_layers_empty() const;

    void clear_planning_layers();

private:
    [[nodiscard]] uint32_t &slot(uint32_t cell, uint32_t layer) {
        return table_[static_cast<size_t>(layer) * cells_num_ + cell];
    }

    const Grid *grid_ = nullptr;
    uint32_t cells_num_ = 0;
    uint32_t horizon_ = 0;
    std::vector<uint32_t> table_;
};
}// namespace lamapf
