#include <environment/grid.hpp>

#include <utils/assert.hpp>

#include <vector>

namespace lamapf {
Grid::Grid(Map map) : map_(std::move(map)) {
    const int32_t rows = static_cast<int32_t>(map_.rows());
    const int32_t cols = static_cast<int32_t>(map_.cols());
    const uint32_t w = static_cast<uint32_t>(cols) + 1;

    obstacle_prefix_.assign(static_cast<size_t>(rows + 1) * w, 0);
    for (int32_t row = 0; row < rows; row++) {
        for (int32_t col = 0; col < cols; col++) {
            uint32_t blocked = map_.is_free(map_.to_pos(row, col)) ? 0u : 1u;
            obstacle_prefix_[static_cast<size_t>(row + 1) * w + (col + 1)] =
                    blocked +
                    obstacle_prefix_[static_cast<size_t>(row) * w + (col + 1)] +
                    obstacle_prefix_[static_cast<size_t>(row + 1) * w + col] -
                    obstacle_prefix_[static_cast<size_t>(row) * w + col];
        }
    }

    prepare(0);
}

uint32_t Grid::obstacles_in_box(int32_t r0, int32_t c0, int32_t r1, int32_t c1) const {
    const int32_t rows = static_cast<int32_t>(map_.rows());
    const int32_t cols = static_cast<int32_t>(map_.cols());
    const uint32_t w = static_cast<uint32_t>(cols) + 1;

    uint32_t outside = 0;
    {
        int64_t total = static_cast<int64_t>(r1 - r0 + 1) * (c1 - c0 + 1);
        int32_t cr0 = r0 < 0 ? 0 : r0;
        int32_t cc0 = c0 < 0 ? 0 : c0;
        int32_t cr1 = r1 >= rows ? rows - 1 : r1;
        int32_t cc1 = c1 >= cols ? cols - 1 : c1;
        int64_t inside = 0;
        if (cr0 <= cr1 && cc0 <= cc1) {
            inside = static_cast<int64_t>(cr1 - cr0 + 1) * (cc1 - cc0 + 1);
        }
        outside = static_cast<uint32_t>(total - inside);
        r0 = cr0;
        c0 = cc0;
        r1 = cr1;
        c1 = cc1;
        if (r0 > r1 || c0 > c1) {
            return outside;
        }
    }

    uint32_t blocked =
            obstacle_prefix_[static_cast<size_t>(r1 + 1) * w + (c1 + 1)] -
            obstacle_prefix_[static_cast<size_t>(r0) * w + (c1 + 1)] -
            obstacle_prefix_[static_cast<size_t>(r1 + 1) * w + c0] +
            obstacle_prefix_[static_cast<size_t>(r0) * w + c0];
    return blocked + outside;
}

void Grid::build_erosion(uint32_t k) {
    const int32_t rows = static_cast<int32_t>(map_.rows());
    const int32_t cols = static_cast<int32_t>(map_.cols());
    const int32_t kk = static_cast<int32_t>(k);

    std::vector<uint8_t> free_cells(map_.cells_num(), 0);
    uint32_t count = 0;

    for (int32_t row = 0; row < rows; row++) {
        for (int32_t col = 0; col < cols; col++) {
            if (obstacles_in_box(row - kk, col - kk, row + kk, col + kk) == 0) {
                free_cells[map_.to_pos(row, col)] = 1;
                count++;
            }
        }
    }

    free_k_[k] = std::move(free_cells);
    free_num_k_[k] = count;
}

void Grid::build_components(uint32_t k) {
    const auto &free_cells = free_k_[k];
    std::vector<uint32_t> comp(map_.cells_num(), NO_COMPONENT);
    std::vector<uint32_t> stack;
    uint32_t next_id = 0;

    for (uint32_t pos = 1; pos < map_.cells_num(); pos++) {
        if (!free_cells[pos] || comp[pos] != NO_COMPONENT) {
            continue;
        }
        uint32_t id = next_id++;
        stack.clear();
        stack.push_back(pos);
        comp[pos] = id;

        while (!stack.empty()) {
            uint32_t curr = stack.back();
            stack.pop_back();
            int32_t row = map_.row_of(curr);
            int32_t col = map_.col_of(curr);

            for (uint8_t dir = 0; dir < DIRECTIONS_NUM; dir++) {
                int32_t dr = 0, dc = 0;
                dir_delta(dir, dr, dc);
                uint32_t to = map_.to_pos(row + dr, col + dc);
                if (to != 0 && free_cells[to] && comp[to] == NO_COMPONENT) {
                    comp[to] = id;
                    stack.push_back(to);
                }
            }
        }
    }

    component_k_[k] = std::move(comp);
    components_num_k_[k] = next_id;
}

void Grid::prepare(uint32_t k) {
    if (k < free_k_.size() && !free_k_[k].empty()) {
        return;
    }
    if (k >= free_k_.size()) {
        free_k_.resize(k + 1);
        component_k_.resize(k + 1);
        free_num_k_.resize(k + 1, 0);
        components_num_k_.resize(k + 1, 0);
    }
    build_erosion(k);
    build_components(k);
}

uint32_t Grid::component(uint32_t pos, uint32_t k) const {
    ASSERT(k < component_k_.size(), "size class not prepared");
    if (pos >= component_k_[k].size()) {
        return NO_COMPONENT;
    }
    return component_k_[k][pos];
}

void Grid::footprint(uint32_t pos, uint32_t k, std::vector<uint32_t> &out) const {
    out.clear();
    int32_t row = map_.row_of(pos);
    int32_t col = map_.col_of(pos);
    int32_t kk = static_cast<int32_t>(k);
    for (int32_t dr = -kk; dr <= kk; dr++) {
        for (int32_t dc = -kk; dc <= kk; dc++) {
            uint32_t cell = map_.to_pos(row + dr, col + dc);
            if (cell != 0) {
                out.push_back(cell);
            }
        }
    }
}
}// namespace lamapf
