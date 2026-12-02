#include <environment/collision.hpp>

#include <utils/assert.hpp>

namespace lamapf {
const char *conflict_model_name(ConflictModel model) {
    return model == ConflictModel::VERTEX_EDGE ? "VERTEX_EDGE" : "SWEPT";
}

bool step_conflict(ConflictModel model,
                   uint32_t from_a, uint32_t to_a, uint32_t k_a,
                   uint32_t from_b, uint32_t to_b, uint32_t k_b,
                   const Grid &grid) {
    if (model == ConflictModel::SWEPT) {
        return swept_conflict(from_a, to_a, k_a, from_b, to_b, k_b, grid);
    }
    if (overlap(to_a, k_a, to_b, k_b, grid)) {
        return true;
    }
    return edge_conflict(from_a, to_a, k_a, from_b, to_b, k_b, grid);
}

void OccupancyTable::init(const Grid &grid, uint32_t horizon) {
    VERIFY(horizon >= 1 && horizon <= MAX_HORIZON, "horizon out of range");
    grid_ = &grid;
    cells_num_ = grid.cells_num();
    horizon_ = horizon;
    table_.assign(static_cast<size_t>(cells_num_) * (horizon_ + 1), NO_AGENT);
}

void OccupancyTable::set_base(const std::vector<uint32_t> &centers,
                              const std::vector<uint32_t> &sizes) {
    ASSERT(grid_ != nullptr, "table is not initialised");
    ASSERT(centers.size() == sizes.size(), "centers/sizes size mismatch");

    for (uint32_t cell = 0; cell < cells_num_; cell++) {
        slot(cell, 0) = NO_AGENT;
    }

    for (uint32_t agent = 0; agent < centers.size(); agent++) {
        uint32_t pos = centers[agent];
        int32_t k = static_cast<int32_t>(sizes[agent]);
        int32_t row = grid_->row_of(pos);
        int32_t col = grid_->col_of(pos);
        for (int32_t dr = -k; dr <= k; dr++) {
            for (int32_t dc = -k; dc <= k; dc++) {
                uint32_t cell = grid_->to_pos(row + dr, col + dc);
                ASSERT(cell != 0, "agent footprint leaves the map");
                slot(cell, 0) = agent;
            }
        }
    }
}

void OccupancyTable::reserve(uint32_t agent, uint32_t k, const CellPath &cells) {
    ASSERT(grid_ != nullptr, "table is not initialised");
    const int32_t kk = static_cast<int32_t>(k);
    for (uint32_t d = 0; d < horizon_; d++) {
        uint32_t pos = cells[d];
        ASSERT(pos != 0, "reserving an invalid path");
        int32_t row = grid_->row_of(pos);
        int32_t col = grid_->col_of(pos);
        for (int32_t dr = -kk; dr <= kk; dr++) {
            for (int32_t dc = -kk; dc <= kk; dc++) {
                uint32_t cell = grid_->to_pos(row + dr, col + dc);
                ASSERT(cell != 0, "footprint leaves the map");
                uint32_t &s = slot(cell, d + 1);
                ASSERT(s == NO_AGENT || s == agent, "reserving an occupied cell");
                s = agent;
            }
        }
    }
}

void OccupancyTable::release(uint32_t agent, uint32_t k, const CellPath &cells) {
    ASSERT(grid_ != nullptr, "table is not initialised");
    const int32_t kk = static_cast<int32_t>(k);
    for (uint32_t d = 0; d < horizon_; d++) {
        uint32_t pos = cells[d];
        ASSERT(pos != 0, "releasing an invalid path");
        int32_t row = grid_->row_of(pos);
        int32_t col = grid_->col_of(pos);
        for (int32_t dr = -kk; dr <= kk; dr++) {
            for (int32_t dc = -kk; dc <= kk; dc++) {
                uint32_t cell = grid_->to_pos(row + dr, col + dc);
                uint32_t &s = slot(cell, d + 1);
                ASSERT(s == agent, "releasing a cell owned by another agent");
                s = NO_AGENT;
            }
        }
    }
}

bool OccupancyTable::planning_layers_empty() const {
    for (uint32_t layer = 1; layer <= horizon_; layer++) {
        for (uint32_t cell = 1; cell < cells_num_; cell++) {
            if (at(cell, layer) != NO_AGENT) {
                return false;
            }
        }
    }
    return true;
}

void OccupancyTable::clear_planning_layers() {
    for (uint32_t layer = 1; layer <= horizon_; layer++) {
        for (uint32_t cell = 0; cell < cells_num_; cell++) {
            slot(cell, layer) = NO_AGENT;
        }
    }
}
}// namespace lamapf
