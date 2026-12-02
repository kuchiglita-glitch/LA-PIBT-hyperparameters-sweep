#include <algorithms/common/operations.hpp>
#include <environment/graph.hpp>
#include <environment/kinematics.hpp>

#include <cassert>
#include <iostream>
#include <sstream>
#include <utility>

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

void test_both_models_coexist() {
    PMKinematics pm;
    RMKinematics rm(1);

    assert(pm.model() == MotionModel::PM);
    assert(rm.model() == MotionModel::RM);
    assert(!pm.uses_orientation());
    assert(rm.uses_orientation());
    assert(pm.actions().size() == 5);
    assert(rm.actions().size() == 4);

    std::cout << "  PM and RM coexist: ok\n";
}

void test_rotation_keeps_cell() {
    RMKinematics rm(3);
    Position p(4, 4, 0);

    Position cw = rm.apply(p, ActionType::ROTATE_CW);
    assert(cw.row == p.row && cw.col == p.col);
    assert(cw.dir == 1);
    assert(rm.duration(ActionType::ROTATE_CW) == 3);

    Position q = p;
    for (int i = 0; i < 4; i++) {
        q = rm.apply(q, ActionType::ROTATE_CW);
    }
    assert(q == p);

    assert(rm.apply(Position(4, 4, 0), ActionType::FORWARD) == Position(4, 5, 0));
    assert(rm.apply(Position(4, 4, 1), ActionType::FORWARD) == Position(5, 4, 1));
    assert(rm.apply(Position(4, 4, 2), ActionType::FORWARD) == Position(4, 3, 2));
    assert(rm.apply(Position(4, 4, 3), ActionType::FORWARD) == Position(3, 4, 3));

    std::cout << "  rotation keeps the occupied cell: ok\n";
}

void test_graph_sizes() {
    Grid grid = make_grid(9, 9);
    grid.prepare(0);
    grid.prepare(1);

    PMKinematics pm;
    RMKinematics rm(1);

    Graph pm0(grid, pm, 0);
    Graph rm0(grid, rm, 0);
    Graph pm1(grid, pm, 1);

    assert(pm0.nodes_num() == grid.free_num(0) + 1);
    assert(rm0.nodes_num() == grid.free_num(0) * 4 + 1);
    assert(pm1.nodes_num() == grid.free_num(1) + 1);

    assert(grid.free_num(1) == 49);
    assert(grid.free_num(0) == 81);

    uint32_t corner = pm1.node_of(grid.to_pos(1, 1));
    assert(corner != 0);
    assert(pm1.to_node(corner, ActionType::NORTH) == 0);
    assert(pm1.to_node(corner, ActionType::WEST) == 0);
    assert(pm1.to_node(corner, ActionType::SOUTH) != 0);

    std::cout << "  graph sizes per model and size class: ok\n";
}

void test_operation_set() {
    PMKinematics pm;
    RMKinematics rm(1);

    OperationSet pm_ops(pm, 1);
    assert(pm_ops.size() == 5);
    assert(pm_ops.wait_id() == 0);
    assert(pm_ops[0][0] == ActionType::WAIT);
    assert(pm_ops.canonical_ids().size() == pm_ops.size());

    OperationSet rm_ops(rm, 3);
    assert(rm_ops.size() > 1);
    assert(rm_ops[0][0] == ActionType::WAIT);
    assert(!rm_ops.canonical_ids().empty());

    for (uint32_t id = 0; id < rm_ops.size(); id++) {
        uint32_t next = rm_ops.next(id);
        assert(next < rm_ops.size());
    }

    uint32_t moving = OperationSet::NO_OP;
    for (uint32_t id = 1; id < pm_ops.size(); id++) {
        if (pm_ops[id][0] != ActionType::WAIT) {
            moving = id;
            break;
        }
    }
    assert(moving != OperationSet::NO_OP);
    assert(pm_ops.swept_cells(moving, 0) == 1);
    assert(pm_ops.swept_cells(moving, 1) == 9);
    assert(pm_ops.swept_cells(moving, 2) == 25);

    std::cout << "  operation set: PM w=1 -> " << pm_ops.size()
              << " ops, RM w=3 -> " << rm_ops.size() << " ops: ok\n";
}

void test_operation_map() {
    Grid grid = make_grid(9, 9);
    grid.prepare(1);

    PMKinematics pm;
    Graph graph(grid, pm, 1);
    OperationSet ops(pm, 1);
    OperationMap omap(graph, ops);

    uint32_t centre = graph.node_of(grid.to_pos(4, 4));
    uint32_t corner = graph.node_of(grid.to_pos(1, 1));
    assert(centre != 0 && corner != 0);

    uint32_t ops_valid_centre = 0, ops_valid_corner = 0;
    for (uint32_t id = 0; id < ops.size(); id++) {
        ops_valid_centre += omap.valid(centre, id) ? 1 : 0;
        ops_valid_corner += omap.valid(corner, id) ? 1 : 0;
    }
    assert(ops_valid_centre == 5);
    assert(ops_valid_corner == 3);

    CellPath cells{};
    omap.fill_cells(centre, 0, cells);
    assert(cells[0] == grid.to_pos(4, 4));

    std::cout << "  operation map respects V^(k): ok\n";
}
}// namespace

int main() {
    std::cout << "test_kinematics\n";
    test_both_models_coexist();
    test_rotation_keeps_cell();
    test_graph_sizes();
    test_operation_set();
    test_operation_map();
    std::cout << "test_kinematics: PASSED\n";
    return 0;
}
