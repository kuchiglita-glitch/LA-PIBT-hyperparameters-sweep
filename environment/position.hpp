#pragma once

#include <environment/action.hpp>

#include <cstdint>
#include <functional>

namespace lamapf {
struct Position {
    int32_t row = 0;
    int32_t col = 0;
    uint8_t dir = 0;

    Position() = default;
    Position(int32_t row, int32_t col, uint8_t dir = 0)
        : row(row), col(col), dir(dir) {}

    [[nodiscard]] Position shifted(int32_t d_row, int32_t d_col) const {
        return {row + d_row, col + d_col, dir};
    }

    [[nodiscard]] Position with_dir(uint8_t new_dir) const {
        return {row, col, new_dir};
    }

    [[nodiscard]] uint32_t chebyshev_to(const Position &other) const {
        int32_t dr = row > other.row ? row - other.row : other.row - row;
        int32_t dc = col > other.col ? col - other.col : other.col - col;
        return static_cast<uint32_t>(dr > dc ? dr : dc);
    }

    friend bool operator==(const Position &a, const Position &b) {
        return a.row == b.row && a.col == b.col && a.dir == b.dir;
    }
    friend bool operator!=(const Position &a, const Position &b) { return !(a == b); }
    friend bool operator<(const Position &a, const Position &b) {
        if (a.row != b.row) return a.row < b.row;
        if (a.col != b.col) return a.col < b.col;
        return a.dir < b.dir;
    }

    struct Hasher {
        uint64_t operator()(const Position &p) const {
            uint64_t h = static_cast<uint64_t>(static_cast<uint32_t>(p.row));
            h = h * 1000003u + static_cast<uint64_t>(static_cast<uint32_t>(p.col));
            h = h * 5u + p.dir;
            return h;
        }
    };
};
}// namespace lamapf
