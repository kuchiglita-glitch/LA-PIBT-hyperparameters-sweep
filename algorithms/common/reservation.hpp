#pragma once

#include <algorithms/common/operations.hpp>
#include <environment/collision.hpp>
#include <environment/instance.hpp>

#include <vector>

namespace lamapf {
class StepContext;

// Cell and edge reservation table for one tick window.
class ReservationTable {
public:
    void init(const Grid &grid, uint32_t agents_num, uint32_t horizon);

    void set_base(const std::vector<uint32_t> &centers,
                  const std::vector<uint32_t> &sizes);
    void clear_planning_layers();

    void reserve(uint32_t agent, uint32_t k, const CellPath &cells);
    void release(uint32_t agent, uint32_t k);

    [[nodiscard]] const CellPath &path(uint32_t agent) const { return paths_[agent]; }
    [[nodiscard]] std::vector<CellPath> &paths() { return paths_; }
    [[nodiscard]] const std::vector<CellPath> &paths() const { return paths_; }

    [[nodiscard]] uint32_t at(uint32_t cell, uint32_t layer) const {
        return table_.at(cell, layer);
    }
    [[nodiscard]] const OccupancyTable &table() const { return table_; }

private:
    OccupancyTable table_;
    std::vector<CellPath> paths_;
};

class ConflictScanner {
public:
    struct View {
        const ReservationTable *table = nullptr;
        const std::vector<uint8_t> *skip = nullptr;
    };

    void assign(uint32_t agents_num);

    bool collect(const StepContext &ctx, const View *views, uint32_t views_num,
                 uint32_t agent, const CellPath &cells, std::vector<uint32_t> &out,
                 uint32_t limit);

    static constexpr uint32_t NO_AGENT = static_cast<uint32_t>(-1);
    static constexpr uint32_t MULTI_AGENT = static_cast<uint32_t>(-2);
    uint32_t single(const StepContext &ctx, const ReservationTable &table,
                    uint32_t agent, const CellPath &cells);

    void collect_touching(const StepContext &ctx, const ReservationTable &table,
                          uint32_t agent, const CellPath &cells,
                          std::vector<uint32_t> &out,
                          const std::vector<uint8_t> *require = nullptr);

    [[nodiscard]] const std::vector<uint32_t> &last() const { return buffer_; }
    [[nodiscard]] std::vector<uint32_t> &buffer() { return buffer_; }

private:
    std::vector<uint32_t> mark_;
    uint32_t version_ = 0;
    std::vector<uint32_t> buffer_;
};
}// namespace lamapf
