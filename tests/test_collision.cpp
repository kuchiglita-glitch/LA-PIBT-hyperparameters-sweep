#include <environment/collision.hpp>
#include <environment/grid.hpp>

#include <cassert>
#include <iostream>
#include <set>
#include <sstream>
#include <utility>
#include <vector>

using namespace lamapf;

namespace {
Grid make_grid(uint32_t rows, uint32_t cols) {
    std::ostringstream text;
    text << "type octile\nheight " << rows << "\nwidth " << cols << "\nmap\n";
    for (uint32_t r = 0; r < rows; r++) {
        text << std::string(cols, '.') << '\n';
    }
    std::istringstream input(text.str());
    Map map;
    input >> map;
    return Grid(std::move(map));
}

std::set<std::pair<int32_t, int32_t>> footprint(const Grid &grid, uint32_t pos,
                                               uint32_t k) {
    std::set<std::pair<int32_t, int32_t>> cells;
    int32_t row = grid.row_of(pos);
    int32_t col = grid.col_of(pos);
    int32_t kk = static_cast<int32_t>(k);
    for (int32_t dr = -kk; dr <= kk; dr++) {
        for (int32_t dc = -kk; dc <= kk; dc++) {
            cells.insert({row + dr, col + dc});
        }
    }
    return cells;
}

bool footprints_intersect(const Grid &grid, uint32_t a, uint32_t ka,
                          uint32_t b, uint32_t kb) {
    auto fa = footprint(grid, a, ka);
    auto fb = footprint(grid, b, kb);
    for (const auto &cell: fa) {
        if (fb.count(cell)) return true;
    }
    return false;
}

void test_predicate_matches_footprints() {
    Grid grid = make_grid(15, 15);

    uint64_t checked = 0;
    for (uint32_t ka = 0; ka <= 3; ka++) {
        for (uint32_t kb = 0; kb <= 3; kb++) {
            for (uint32_t a = 1; a < grid.cells_num(); a++) {
                for (uint32_t b = 1; b < grid.cells_num(); b++) {
                    bool predicate = overlap(a, ka, b, kb, grid);
                    bool honest = footprints_intersect(grid, a, ka, b, kb);
                    assert(predicate == honest);
                    checked++;
                }
            }
        }
    }
    std::cout << "  predicate == footprint intersection on " << checked
              << " pairs: ok\n";
}

void test_reduces_to_classic() {
    Grid grid = make_grid(5, 5);

    uint32_t u = grid.to_pos(2, 2);
    uint32_t v = grid.to_pos(2, 3);

    assert(overlap(u, 0, u, 0, grid));
    assert(!overlap(u, 0, v, 0, grid));

    assert(edge_conflict(u, v, 0, v, u, 0, grid));
    uint32_t w = grid.to_pos(2, 4);
    assert(!edge_conflict(u, v, 0, v, w, 0, grid));
    assert(swept_conflict(u, v, 0, v, w, 0, grid));

    std::cout << "  k=0 reduces to classic vertex/swap: ok\n";
}

void test_large_agents_block_each_other() {
    Grid grid = make_grid(11, 11);

    uint32_t a = grid.to_pos(5, 5);
    for (int32_t d = 1; d <= 3; d++) {
        uint32_t b = grid.to_pos(5, 5 + d);
        bool expected = (static_cast<uint32_t>(d) <= 1 + 1);
        assert(overlap(a, 1, b, 1, grid) == expected);
    }

    uint32_t big = grid.to_pos(5, 5);
    uint32_t small = grid.to_pos(5, 7);
    assert(overlap(big, 2, small, 0, grid));
    assert(!overlap(big, 1, small, 0, grid));

    std::cout << "  large agents interact at distance k_i + k_j: ok\n";
}

void test_occupancy_table() {
    Grid grid = make_grid(11, 11);

    OccupancyTable table;
    table.init(grid, 2);

    std::vector<uint32_t> centers = {grid.to_pos(5, 2), grid.to_pos(5, 8)};
    std::vector<uint32_t> sizes = {1, 1};
    table.set_base(centers, sizes);

    CellPath path{};
    path.fill(0);
    path[0] = grid.to_pos(5, 3);
    path[1] = grid.to_pos(5, 4);

    table.reserve(0, 1, path);
    for (int32_t dr = -1; dr <= 1; dr++) {
        for (int32_t dc = -1; dc <= 1; dc++) {
            assert(table.at(grid.to_pos(5 + dr, 4 + dc), 2) == 0);
        }
    }
    assert(table.at(grid.to_pos(5, 6), 2) == OccupancyTable::NO_AGENT);

    table.release(0, 1, path);
    assert(table.planning_layers_empty());

    std::cout << "  occupancy table reserve/release: ok\n";
}
}// namespace

int main() {
    std::cout << "test_collision\n";
    test_predicate_matches_footprints();
    test_reduces_to_classic();
    test_large_agents_block_each_other();
    test_occupancy_table();
    std::cout << "test_collision: PASSED\n";
    return 0;
}
