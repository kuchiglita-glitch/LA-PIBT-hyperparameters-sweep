// Push against a wall (RM): a high-priority agent wants the cell of a
// lower-priority agent standing at a wall. The pushed agent cannot continue
// in the pusher's direction (wall), but can step aside after a rotation.
// Expected: the pushed agent clears the cell and the pusher arrives.
#include <runner/planner_spec.hpp>
#include <runner/registry.hpp>
#include <environment/instance.hpp>
#include <environment/world.hpp>

#include <cassert>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <tuple>

using namespace lamapf;

namespace {
Map empty_map(uint32_t rows, uint32_t cols) {
    std::ostringstream text;
    text << "type octile\nheight " << rows << "\nwidth " << cols << "\nmap\n";
    for (uint32_t r = 0; r < rows; r++) {
        for (uint32_t c = 0; c < cols; c++) text << '.';
        text << '\n';
    }
    std::istringstream input(text.str());
    Map map;
    input >> map;
    return map;
}

struct Spec {
    int32_t row, col, goal_row, goal_col;
    uint8_t dir;// 0 E, 1 S, 2 W, 3 N
};

const char *DIRS = "ESWN";

// returns the step at which agent 0 reached its goal (0 = never)
uint32_t run(const char *label, uint32_t k, uint32_t side, uint32_t horizon,
             const std::vector<Spec> &specs, PlannerSpec spec, uint32_t max_steps, bool trace) {
    Map map = empty_map(side, side);
    Grid probe(map);
    probe.prepare(k);
    AgentSet agents;
    for (const Spec &s: specs) {
        Agent a;
        a.k = k;
        a.start = probe.to_pos(s.row, s.col);
        a.goal = probe.to_pos(s.goal_row, s.goal_col);
        a.start_dir = s.dir;
        agents.push_back(a);
    }
    InstanceConfig cfg;
    cfg.model = MotionModel::RM;
    cfg.task = TaskType::ONE_SHOT;
    cfg.horizon = horizon;
    Instance instance(std::move(map), std::move(agents), cfg);
    assert(instance.validate().ok);
    instance.warmup_heuristics();
    World world(instance);
    auto planner = make_planner(instance, spec);
    const Grid &g = instance.grid();
    uint32_t reached = 0;
    std::ostringstream log;
    for (uint32_t step = 0; step < max_steps; step++) {
        world.refresh_priorities(spec.common.priority);
        auto actions = planner->plan(world, deadline_in(2000));
        world.apply(actions);
        planner->on_step_end(world);
        if (trace) {
            log << "    t=" << step + 1;
            for (uint32_t r = 0; r < instance.agents_num(); r++) {
                log << "  " << char('A' + r) << "(" << g.row_of(world.pos(r)) << ","
                    << g.col_of(world.pos(r)) << "," << DIRS[world.dir(r)] << ")";
            }
            log << "\n";
        }
        if (reached == 0 && world.at_goal(0)) reached = step + 1;
        bool all = true;
        for (uint32_t r = 0; r < instance.agents_num(); r++) all &= world.at_goal(r);
        if (all) break;
    }
    std::cout << "  " << label << ": A at goal " << (reached ? "at t=" + std::to_string(reached) : "never")
              << "\n";
    if (trace && reached == 0) std::cout << log.str();
    return reached;
}
}// namespace

int main() {
    std::cout << "test_wall_push\n";
    // A (high priority) at (3,2) facing W wants (3,0); B at (3,0) faces the west wall,
    // its goal is in the opposite corner; (2,0) and (4,0) are free.
    struct Case {
        const char *name;
        uint32_t k, side;
        std::vector<Spec> specs;
    };
    const std::vector<Case> cases = {
            {"1x1: A two cells away, B faces the wall", 0, 7, {{3, 2, 3, 0, 2}, {3, 0, 0, 6, 2}}},
            {"1x1: A adjacent, B faces the wall", 0, 7, {{3, 1, 3, 0, 2}, {3, 0, 0, 6, 2}}},
            {"1x1: A adjacent, B faces A", 0, 7, {{3, 1, 3, 0, 2}, {3, 0, 0, 6, 0}}},
            {"3x3: A adjacent, B faces the wall", 1, 13, {{6, 4, 6, 1, 2}, {6, 1, 11, 11, 2}}},
            {"3x3: A one cell gap, B faces the wall", 1, 13, {{6, 5, 6, 1, 2}, {6, 1, 11, 11, 2}}},
            {"5x5: A adjacent, B faces the wall", 2, 17, {{8, 7, 8, 2, 2}, {8, 2, 14, 14, 2}}},
    };
    bool ok = true;
    for (bool reroot: {false, true}) {
    std::cout << (reroot ? "--reroot-failed=1 (must pass)\n" : "as in the papers (may fail)\n");
    for (const auto &[cname, k, side, specs]: cases) {
    std::cout << " " << cname << "\n";
    for (auto [kind, w, name]: {std::tuple{AlgoKind::PIBT, 1u, "PIBT"},
                                std::tuple{AlgoKind::EPIBT, 3u, "EPIBT w=3"},
                                std::tuple{AlgoKind::EPIBT, 4u, "EPIBT w=4"},
                                std::tuple{AlgoKind::MD_PIBT, 3u, "MD-PIBT w=3"},
                                std::tuple{AlgoKind::HET_PIBT, 1u, "HetPIBT"}}) {
        PlannerSpec spec;
        spec.algo = kind;
        spec.common.seed = 12345;
        spec.common.reroot_failed = reroot;
        const uint32_t t = run(name, k, side, w, specs, spec, 40, false);
        if (reroot) ok &= t != 0;
    }
    }
    }
    // what SQM (EPIBT_R + S) does after a failed push (all must reach the goal)
    std::cout << "EPIBT_R w=3 with yield rules (must pass)\n";
    struct Rule {
        const char *name;
        uint32_t boost, request, tabu;
    };
    for (const auto &[cname, k, side, specs]: cases) {
        std::cout << " " << cname << "\n";
        for (const Rule &rule: {Rule{"R", 0, 0, 0}, Rule{"R+boost1", 1, 0, 0}, Rule{"R+request3", 0, 3, 0},
                                Rule{"R+tabu3", 0, 0, 3}, Rule{"R+boost1+request3", 1, 3, 0}}) {
            PlannerSpec spec;
            spec.algo = AlgoKind::SQM;
            spec.sqm = SQMConfig::off();
            spec.common.seed = 12345;
            spec.sqm.yield_boost = rule.boost;
            spec.sqm.yield_request = rule.request;
            spec.sqm.push_tabu = rule.tabu;
            const uint32_t t = run(rule.name, k, side, 3, specs, spec, 40, false);
            ok &= t != 0;
        }
    }
    std::cout << (ok ? "test_wall_push: PASSED\n" : "test_wall_push: FAILED\n");
    return ok ? 0 : 1;
}
