#include <algorithms/common/reservation.hpp>

#include <algorithms/common/step_context.hpp>
#include <utils/assert.hpp>

namespace lamapf {
void ReservationTable::init(const Grid &grid, uint32_t agents_num, uint32_t horizon) {
    table_.init(grid, horizon);
    CellPath empty{};
    empty.fill(0);
    paths_.assign(agents_num, empty);
}

void ReservationTable::set_base(const std::vector<uint32_t> &centers,
                                const std::vector<uint32_t> &sizes) {
    table_.set_base(centers, sizes);
}

void ReservationTable::clear_planning_layers() {
    table_.clear_planning_layers();
}

void ReservationTable::reserve(uint32_t agent, uint32_t k, const CellPath &cells) {
    paths_[agent] = cells;
    table_.reserve(agent, k, cells);
}

void ReservationTable::release(uint32_t agent, uint32_t k) {
    table_.release(agent, k, paths_[agent]);
}

// ============================================================================

void ConflictScanner::assign(uint32_t agents_num) {
    mark_.assign(agents_num, 0);
    version_ = 0;
    buffer_.reserve(agents_num);
}

bool ConflictScanner::collect(const StepContext &ctx, const View *views,
                              uint32_t views_num, uint32_t agent,
                              const CellPath &cells, std::vector<uint32_t> &out,
                              uint32_t limit) {
    out.clear();
    version_++;

    const Grid &grid = ctx.grid();
    const uint32_t k = ctx.size_of(agent);
    const int32_t kk = static_cast<int32_t>(k);
    const uint32_t horizon = ctx.horizon();
    const bool swept = ctx.instance().conflict_model() == ConflictModel::SWEPT;

    auto add = [&](uint32_t other) -> bool {
        mark_[other] = version_;
        out.push_back(other);
        return out.size() <= limit;
    };

    auto fresh = [&](uint32_t other, const std::vector<uint8_t> *skip) -> bool {
        if (other == OccupancyTable::NO_AGENT || other == agent) return false;
        if (skip != nullptr && (*skip)[other] != 0) return false;
        return mark_[other] != version_;
    };

    for (uint32_t d = 0; d < horizon; d++) {
        const uint32_t pos = cells[d];
        ASSERT(pos != 0, "checking an invalid path");
        const int32_t row = grid.row_of(pos);
        const int32_t col = grid.col_of(pos);
        const uint32_t from_a = (d == 0) ? ctx.base_pos(agent) : cells[d - 1];

        for (int32_t dr = -kk; dr <= kk; dr++) {
            for (int32_t dc = -kk; dc <= kk; dc++) {
                uint32_t cell = grid.to_pos(row + dr, col + dc);
                ASSERT(cell != 0, "footprint leaves the map");

                for (uint32_t v = 0; v < views_num; v++) {
                    const View &view = views[v];

                    uint32_t owner = view.table->at(cell, d + 1);
                    if (fresh(owner, view.skip) && !add(owner)) {
                        return false;
                    }

                    uint32_t prev_owner = view.table->at(cell, d);
                    if (!fresh(prev_owner, view.skip)) {
                        continue;
                    }
                    if (swept) {
                        if (!add(prev_owner)) return false;
                        continue;
                    }
                    uint32_t from_b = ctx.cell_before(view.table->paths(), prev_owner, d);
                    uint32_t to_b = view.table->paths()[prev_owner][d];
                    if (to_b == 0) {
                        continue;
                    }
                    if (edge_conflict(from_a, pos, k, from_b, to_b,
                                      ctx.size_of(prev_owner), grid)) {
                        if (!add(prev_owner)) return false;
                    }
                }
            }
        }
    }
    return true;
}

uint32_t ConflictScanner::single(const StepContext &ctx,
                                 const ReservationTable &table, uint32_t agent,
                                 const CellPath &cells) {
    View view{&table, nullptr};
    if (!collect(ctx, &view, 1, agent, cells, buffer_, 1)) {
        return MULTI_AGENT;
    }
    if (buffer_.empty()) {
        return NO_AGENT;
    }
    return buffer_[0];
}

void ConflictScanner::collect_touching(const StepContext &ctx,
                                       const ReservationTable &table,
                                       uint32_t agent, const CellPath &cells,
                                       std::vector<uint32_t> &out,
                                       const std::vector<uint8_t> *require) {
    out.clear();
    version_++;

    const Grid &grid = ctx.grid();
    const int32_t kk = static_cast<int32_t>(ctx.size_of(agent));

    for (uint32_t d = 0; d < ctx.horizon(); d++) {
        uint32_t pos = cells[d];
        int32_t row = grid.row_of(pos);
        int32_t col = grid.col_of(pos);
        for (int32_t dr = -kk; dr <= kk; dr++) {
            for (int32_t dc = -kk; dc <= kk; dc++) {
                uint32_t cell = grid.to_pos(row + dr, col + dc);
                for (uint32_t layer: {d, d + 1}) {
                    uint32_t owner = table.at(cell, layer);
                    if (owner == OccupancyTable::NO_AGENT || owner == agent) continue;
                    if (require != nullptr && (*require)[owner] == 0) continue;
                    if (mark_[owner] == version_) continue;
                    mark_[owner] = version_;
                    out.push_back(owner);
                }
            }
        }
    }
}
}// namespace lamapf
