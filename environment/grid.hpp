#pragma once

#include <environment/map.hpp>
#include <environment/position.hpp>
#include <utils/assert.hpp>

#include <cstdint>
#include <vector>
#include <string>

namespace lamapf {

// Map plus erosions V^(k) = { v : B(v,k) subseteq V } and the connected
// components of G^(k). V^(0) equals V, so k = 0 is classical MAPF.
class Grid {
public:
    static constexpr uint32_t NO_COMPONENT = static_cast<uint32_t>(-1);

    Grid() = default;
    explicit Grid(Map map);

    [[nodiscard]] const Map &map() const { return map_; }
    [[nodiscard]] uint32_t rows() const { return map_.rows(); }
    [[nodiscard]] uint32_t cols() const { return map_.cols(); }
    [[nodiscard]] uint32_t cells_num() const { return map_.cells_num(); }

    [[nodiscard]] uint32_t to_pos(int32_t row, int32_t col) const {
        return map_.to_pos(row, col);
    }
    [[nodiscard]] uint32_t to_pos(const Position &p) const {
        return map_.to_pos(p.row, p.col);
    }
    [[nodiscard]] Position to_position(uint32_t pos, uint8_t dir = 0) const {
        return {map_.row_of(pos), map_.col_of(pos), dir};
    }
    [[nodiscard]] int32_t row_of(uint32_t pos) const { return map_.row_of(pos); }
    [[nodiscard]] int32_t col_of(uint32_t pos) const { return map_.col_of(pos); }

    void prepare(uint32_t k);

    [[nodiscard]] uint32_t prepared_up_to() const {
        return static_cast<uint32_t>(free_k_.size());
    }

    [[nodiscard]] bool is_free(uint32_t pos, uint32_t k) const {
        ASSERT(k < free_k_.size(), "size class " + std::to_string(k) + " not prepared");
        return pos < free_k_[k].size() && free_k_[k][pos] != 0;
    }

    [[nodiscard]] bool is_free(const Position &p, uint32_t k) const {
        uint32_t pos = to_pos(p);
        return pos != 0 && is_free(pos, k);
    }

    [[nodiscard]] uint32_t free_num(uint32_t k) const {
        ASSERT(k < free_num_k_.size(), "size class not prepared");
        return free_num_k_[k];
    }

    [[nodiscard]] uint32_t component(uint32_t pos, uint32_t k) const;

    [[nodiscard]] bool connected(uint32_t a, uint32_t b, uint32_t k) const {
        uint32_t ca = component(a, k);
        return ca != NO_COMPONENT && ca == component(b, k);
    }

    [[nodiscard]] uint32_t components_num(uint32_t k) const {
        ASSERT(k < components_num_k_.size(), "size class not prepared");
        return components_num_k_[k];
    }

    void footprint(uint32_t pos, uint32_t k, std::vector<uint32_t> &out) const;

private:
    void build_erosion(uint32_t k);
    void build_components(uint32_t k);

    Map map_;
    std::vector<uint32_t> obstacle_prefix_;

    std::vector<std::vector<uint8_t>> free_k_;
    std::vector<std::vector<uint32_t>> component_k_;
    std::vector<uint32_t> free_num_k_;
    std::vector<uint32_t> components_num_k_;

    [[nodiscard]] uint32_t obstacles_in_box(int32_t r0, int32_t c0,
                                            int32_t r1, int32_t c1) const;
};
}// namespace lamapf
