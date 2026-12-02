// Idea S, boost. Two scenes, RM, w = 3, A and B are 3x3, the order is
// fixed: p_T > p_A > p_C > p_B (T is a top agent in a separate room: with the safe-top rule
// nobody is boosted above the top agent, so A must not be the top).
//
// "branch" (fig2_order): A wants the dead end where B stands; B can leave only down a side
//   branch where C stands. B cannot clear A's way within one operation. Without the boost
//   the failed nested push A -> B -> C still leaves a note (request) on C, so C clears B's
//   way on its own, two ticks later. Expected: EPIBT never, SQM earlier than SQM without boost.
// "through" (fig2b_above, PM): A stands at the fork and wants the dead end where B stands;
//   B's only way out is the fork, that is through A. Only an agent above A may push A, and
//   the request alone gives B no right to do it. The way out takes several ticks: A steps
//   down into the branch, B passes the fork, A comes back. The boost is renewed only by a
//   failed push; once A has stepped aside nobody fails, so with T_B = 1 the boost lapses
//   in the middle, A (now above B again) returns to the fork and pushes B back. Expected:
//   EPIBT, SQM without the boost and SQM (T_B = 1) never; SQM with T_B = 6 brings A home.
//   (In RM no T_B up to 10 solves it.)
//
// BOOST_TRACE=<file> writes every tick: scene,variant,t,agent,row,col,dir,boosted,failed
// (boosted / failed = how many agents were boosted / how many pushes failed in that tick).
#include <algorithms/epibt/epibt.hpp>
#include <runner/planner_spec.hpp>
#include <runner/registry.hpp>
#include <environment/instance.hpp>
#include <environment/world.hpp>

#include <cassert>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace lamapf;

namespace {
struct Spec {
    uint32_t k;
    int32_t row, col, goal_row, goal_col;
    uint8_t dir;// 0 E, 1 S, 2 W, 3 N
    int64_t priority;// smaller = more important
};

struct Scene {
    const char *name;
    std::vector<std::string> map;
    std::vector<Spec> specs;// T, A, B, C
    MotionModel model;
};

// corridor rows 3..5; branch cols 5..7 down from the corridor; a room cols 13..19 for T
const Scene BRANCH = {"branch",
                      {"@@@@@@@@@@@@@.......", "@@@@@@@@@@@@@.......", "@@@@@@@@@@@@@.......",
                       "........@@@@@.......", "........@@@@@.......", "........@@@@@.......",
                       "@@@@@...@@@@@.......", "@@@@@...@@@@@.......", "@@@@@...@@@@@.......",
                       "@@@@@...@@@@@.......", "@@@@@...@@@@@.......", "@@@@@...@@@@@.......",
                       "@@@@@...@@@@@.......", "@@@@@...@@@@@......."},
                      {{0, 0, 13, 13, 19, 0, 0}, {1, 4, 2, 4, 6, 0, 1}, {1, 4, 6, 4, 1, 0, 3},
                       {1, 7, 6, 7, 6, 3, 2}},
                      MotionModel::RM};
// corridor rows 3..5 up to col 11 (dead end); branch cols 5..7 down from the fork
const Scene THROUGH = {"through",
                       {"@@@@@@@@@@@@@.......", "@@@@@@@@@@@@@.......", "@@@@@@@@@@@@@.......",
                        "............@.......", "............@.......", "............@.......",
                        "@@@@@...@@@@@.......", "@@@@@...@@@@@.......", "@@@@@...@@@@@.......",
                        "@@@@@...@@@@@.......", "@@@@@...@@@@@.......", "@@@@@...@@@@@.......",
                        "@@@@@...@@@@@.......", "@@@@@...@@@@@......."},
                       {{0, 0, 13, 13, 19, 0, 0}, {1, 4, 6, 4, 10, 0, 1}, {1, 4, 10, 4, 1, 0, 3}},
                       MotionModel::PM};

Map make_map(const std::vector<std::string> &rows) {
    std::ostringstream text;
    text << "type octile\nheight " << rows.size() << "\nwidth " << rows[0].size() << "\nmap\n";
    for (const std::string &r: rows) text << r << '\n';
    std::istringstream input(text.str());
    Map map;
    input >> map;
    return map;
}

uint32_t run(const Scene &scene, const char *name, const PlannerSpec &spec, uint32_t steps,
             std::ostream *trace) {
    Map map = make_map(scene.map);
    Grid probe(map);
    probe.prepare(0);
    probe.prepare(1);
    AgentSet agents;
    for (const Spec &s: scene.specs) {
        Agent a;
        a.k = s.k;
        a.start = probe.to_pos(s.row, s.col);
        a.goal = probe.to_pos(s.goal_row, s.goal_col);
        a.start_dir = s.dir;
        agents.push_back(a);
    }
    InstanceConfig cfg;
    cfg.model = scene.model;
    cfg.task = TaskType::ONE_SHOT;
    cfg.horizon = 3;
    Instance instance(std::move(map), std::move(agents), cfg);
    assert(instance.validate().ok);
    instance.warmup_heuristics();
    World world(instance);
    auto planner = make_planner(instance, spec);
    const auto *epibt = dynamic_cast<const SQMPlanner *>(planner.get());
    const Grid &g = instance.grid();
    uint64_t boosted0 = 0, failed0 = 0;
    auto dump = [&](uint32_t t) {
        if (!trace) return;
        const uint64_t b = epibt ? epibt->stats().boosted : 0, f = epibt ? epibt->stats().failed_pushes : 0;
        for (uint32_t r = 0; r < instance.agents_num(); r++) {
            *trace << scene.name << ',' << name << ',' << t << ',' << "TABC"[r] << ',' << g.row_of(world.pos(r))
                   << ',' << g.col_of(world.pos(r)) << ',' << int(world.dir(r)) << ',' << b - boosted0 << ','
                   << f - failed0 << '\n';
        }
        boosted0 = b;
        failed0 = f;
    };
    dump(0);
    uint32_t reached = 0;
    for (uint32_t t = 1; t <= steps; t++) {
        world.refresh_priorities(spec.common.priority);
        // fixed order T > A > C > B; C keeps its priority at its goal
        for (uint32_t r = 0; r < scene.specs.size(); r++) {
            if (!world.at_goal(r) || r == 3) world.set_priority(r, scene.specs[r].priority);
        }
        auto actions = planner->plan(world, deadline_in(2000));
        world.apply(actions);
        planner->on_step_end(world);
        dump(t);
        if (!reached && world.at_goal(1)) reached = t;
    }
    std::cout << "  " << scene.name << " / " << name << ": A at goal "
              << (reached ? "at t=" + std::to_string(reached) : "never") << "\n";
    return reached;
}

PlannerSpec sqm(uint32_t boost) {
    PlannerSpec s;
    s.algo = AlgoKind::SQM;
    s.sqm = SQMConfig::off();
    s.common.seed = 12345;
    SQMConfig &c = s.sqm;
    c.yield_boost = boost;
    c.yield_request = 3;
    c.yield_safe_top = true;
    c.yield_graded = true;
    c.multi_push = 4;
    c.yield_escape = true;
    c.yield_hold = true;
    c.yield_gate = 4;
    return s;
}
}// namespace

int main() {
    std::cout << "test_boost_order\n";
    std::ofstream file;
    std::ostream *trace = nullptr;
    if (const char *path = std::getenv("BOOST_TRACE")) {
        file.open(path);
        file << "scene,variant,t,agent,row,col,dir,boosted,failed\n";
        trace = &file;
    }
    PlannerSpec epibt;
    epibt.algo = AlgoKind::EPIBT;
    epibt.common.seed = 12345;
    const uint32_t steps = 40;
    bool ok = true;
    {
        const uint32_t plain = run(BRANCH, "EPIBT", epibt, steps, trace);
        const uint32_t without = run(BRANCH, "SQM_no_boost", sqm(0), steps, trace);
        const uint32_t with = run(BRANCH, "SQM", sqm(1), steps, trace);
        ok &= plain == 0 && with != 0 && (without == 0 || with < without);
    }
    {
        const uint32_t plain = run(THROUGH, "EPIBT", epibt, steps, trace);
        const uint32_t without = run(THROUGH, "SQM_no_boost", sqm(0), steps, trace);
        const uint32_t with = run(THROUGH, "SQM", sqm(1), steps, trace);
        const uint32_t longer = run(THROUGH, "SQM_B6", sqm(6), steps, trace);
        ok &= plain == 0 && without == 0 && with == 0 && longer != 0;
        if (std::getenv("BOOST_SWEEP")) {
            for (uint32_t b: {2u, 3u, 4u, 5u, 10u}) {
                const std::string n = "SQM_B" + std::to_string(b);
                run(THROUGH, n.c_str(), sqm(b), steps, trace);
            }
        }
    }
    std::cout << (ok ? "test_boost_order: PASSED\n" : "test_boost_order: FAILED\n");
    return ok ? 0 : 1;
}
