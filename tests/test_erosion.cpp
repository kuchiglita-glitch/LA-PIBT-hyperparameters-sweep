#include <environment/grid.hpp>

#include <cassert>
#include <iostream>
#include <sstream>

using namespace lamapf;

namespace {
Map parse(const std::string &text) {
    std::istringstream input(text);
    Map map;
    input >> map;
    return map;
}

void test_open_field() {
    Map map = parse(
            "type octile\n"
            "height 7\n"
            "width 7\n"
            "map\n"
            ".......\n"
            ".......\n"
            ".......\n"
            ".......\n"
            ".......\n"
            ".......\n"
            ".......\n");

    Grid grid(map);
    for (uint32_t k = 0; k <= 3; k++) {
        grid.prepare(k);
        uint32_t side = 7 - 2 * k;
        uint32_t expected = side * side;
        assert(grid.free_num(k) == expected);
    }
    grid.prepare(4);
    assert(grid.free_num(4) == 0);
    std::cout << "  open field: ok\n";
}

void test_corridor_splits_components() {
    Map map = parse(
            "type octile\n"
            "height 5\n"
            "width 7\n"
            "map\n"
            "...@...\n"
            "...@...\n"
            ".......\n"
            "...@...\n"
            "...@...\n");

    Grid grid(map);
    grid.prepare(0);
    grid.prepare(1);

    uint32_t left = grid.to_pos(2, 1);
    uint32_t right = grid.to_pos(2, 5);

    assert(grid.is_free(left, 0));
    assert(grid.is_free(right, 0));
    assert(grid.connected(left, right, 0));
    assert(grid.components_num(0) == 1);

    assert(!grid.is_free(grid.to_pos(2, 3), 1));
    assert(grid.is_free(left, 1));
    assert(grid.is_free(right, 1));
    assert(!grid.connected(left, right, 1));
    assert(grid.components_num(1) == 2);

    std::cout << "  corridor splits components at k=1: ok\n";
}

void test_border() {
    Map map = parse(
            "type octile\n"
            "height 3\n"
            "width 3\n"
            "map\n"
            "...\n"
            "...\n"
            "...\n");

    Grid grid(map);
    grid.prepare(1);
    assert(grid.free_num(1) == 1);
    assert(grid.is_free(grid.to_pos(1, 1), 1));
    assert(!grid.is_free(grid.to_pos(0, 0), 1));
    std::cout << "  border handling: ok\n";
}

// V^(0) superset V^(1) superset ...
void test_nested() {
    Map map = parse(
            "type octile\n"
            "height 9\n"
            "width 9\n"
            "map\n"
            ".........\n"
            "..@......\n"
            ".........\n"
            ".....@...\n"
            ".........\n"
            ".........\n"
            "...@.....\n"
            ".........\n"
            ".........\n");

    Grid grid(map);
    for (uint32_t k = 0; k <= 3; k++) {
        grid.prepare(k);
    }
    for (uint32_t k = 1; k <= 3; k++) {
        for (uint32_t pos = 1; pos < grid.cells_num(); pos++) {
            if (grid.is_free(pos, k)) {
                assert(grid.is_free(pos, k - 1));
            }
        }
    }
    std::cout << "  nestedness V^(k) subset V^(k-1): ok\n";
}
}// namespace

int main() {
    std::cout << "test_erosion\n";
    test_open_field();
    test_corridor_splits_components();
    test_border();
    test_nested();
    std::cout << "test_erosion: PASSED\n";
    return 0;
}
