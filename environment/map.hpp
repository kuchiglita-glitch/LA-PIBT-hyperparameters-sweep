#pragma once

#include <cstdint>
#include <istream>
#include <string>
#include <vector>

namespace lamapf {

// MovingAI .map grid: free cells and obstacles, 1-based flat indexing.
class Map {
public:
    Map() = default;

    static Map from_file(const std::string &path);

    [[nodiscard]] uint32_t rows() const { return rows_; }
    [[nodiscard]] uint32_t cols() const { return cols_; }

    [[nodiscard]] uint32_t cells_num() const { return rows_ * cols_ + 1; }

    [[nodiscard]] uint32_t free_num() const { return free_num_; }

    [[nodiscard]] bool is_free(uint32_t pos) const {
        return pos < free_.size() && free_[pos];
    }

    [[nodiscard]] bool in_bounds(int32_t row, int32_t col) const {
        return 0 <= row && row < static_cast<int32_t>(rows_) &&
               0 <= col && col < static_cast<int32_t>(cols_);
    }

    [[nodiscard]] uint32_t to_pos(int32_t row, int32_t col) const {
        if (!in_bounds(row, col)) return 0;
        return static_cast<uint32_t>(row) * cols_ + static_cast<uint32_t>(col) + 1;
    }

    [[nodiscard]] int32_t row_of(uint32_t pos) const {
        return static_cast<int32_t>((pos - 1) / cols_);
    }
    [[nodiscard]] int32_t col_of(uint32_t pos) const {
        return static_cast<int32_t>((pos - 1) % cols_);
    }

    friend std::istream &operator>>(std::istream &input, Map &map);

private:
    uint32_t rows_ = 0;
    uint32_t cols_ = 0;
    uint32_t free_num_ = 0;
    std::vector<uint8_t> free_;
};
}// namespace lamapf
