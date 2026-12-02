#include <runner/planner_spec.hpp>
#include <runner/registry.hpp>
#include <environment/instance.hpp>
#include <environment/world.hpp>

#include <cassert>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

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
    uint32_t row, col, goal_row, goal_col;
};

struct Outcome {
    bool solved = false;
    uint32_t steps = 0;
    uint32_t at_goal = 0;
};

Outcome run(uint32_t rows, uint32_t cols, uint32_t k, uint32_t horizon,
            const std::vector<Spec> &specs, PlannerSpec spec, uint32_t max_steps) {
    Map map = empty_map(rows, cols);
    Grid probe(map);
    probe.prepare(k);

    AgentSet agents;
    for (const Spec &s: specs) {
        Agent a;
        a.k = k;
        a.start = probe.to_pos(static_cast<int32_t>(s.row), static_cast<int32_t>(s.col));
        a.goal = probe.to_pos(static_cast<int32_t>(s.goal_row), static_cast<int32_t>(s.goal_col));
        agents.push_back(a);
    }

    InstanceConfig cfg;
    cfg.model = MotionModel::PM;
    cfg.task = TaskType::ONE_SHOT;
    cfg.horizon = horizon;

    Instance instance(std::move(map), std::move(agents), cfg);
    assert(instance.validate().ok);
    instance.warmup_heuristics();

    World world(instance);
    auto planner_ptr = make_planner(instance, spec);
    Planner &planner = *planner_ptr;

    Outcome out;
    for (uint32_t step = 0; step < max_steps; step++) {
        world.refresh_priorities(spec.common.priority);
        auto actions = planner.plan(world, deadline_in(2000));
        world.apply(actions);
        planner.on_step_end(world);

        out.steps = step + 1;
        bool all = true;
        for (uint32_t r = 0; r < instance.agents_num(); r++) {
            if (!world.at_goal(r)) all = false;
        }
        if (all) {
            out.solved = true;
            break;
        }
    }
    for (uint32_t r = 0; r < instance.agents_num(); r++) {
        out.at_goal += world.at_goal(r) ? 1 : 0;
    }
    return out;
}

PlannerSpec defaults() {
    PlannerSpec spec;
    spec.algo = AlgoKind::EPIBT;
    spec.common.seed = 12345;
    return spec;
}

void expect_solved(const char *label, const Outcome &out) {
    std::cout << "  " << label << ": " << (out.solved ? "solved" : "NOT SOLVED")
              << " in " << out.steps << " steps\n";
    assert(out.solved);
}

void test_stay_on_goal() {
    Outcome out = run(24, 24, 1, 3,
                      {{4, 4, 4, 20}, {12, 12, 12, 12}}, defaults(), 200);
    expect_solved("stay-on-goal k=1", out);
}

void test_corner_yield() {
    Outcome out = run(24, 24, 1, 4, {{1, 1, 1, 10}, {1, 4, 2, 3}}, defaults(), 200);
    expect_solved("corner-yield k=1 w=4", out);
}

void test_tie_break_modes() {
    const std::vector<Spec> specs = {{10, 10, 10, 17}, {10, 14, 11, 11}};
    for (auto [mode, label]: {std::pair{TieBreak::RANDOM, "random"},
                              std::pair{TieBreak::ACTIVE_FIRST, "active"},
                              std::pair{TieBreak::PASSIVE_FIRST, "passive"}}) {
        PlannerSpec spec = defaults();
        spec.common.tie_break = mode;
        Outcome out = run(24, 24, 1, 4, specs, spec, 300);
        std::cout << "  tie-break " << label << ": "
                  << (out.solved ? "solved" : "not solved") << " in " << out.steps
                  << " steps\n";
    }
}

void test_convoy_open_case() {
    Outcome out = run(24, 24, 1, 4, {{10, 22, 10, 22}, {14, 22, 4, 22}}, defaults(), 300);
    std::cout << "  convoy k=1 (OPEN CASE): "
              << (out.solved ? "solved" : "not solved") << ", "
              << out.at_goal << "/2 at goal after " << out.steps << " steps\n";
    if (!out.solved) {
        std::cout << "      ожидаемо: вытолкнутый агент отступает вдоль коридора,\n"
                     "      а не в сторону.\n";
    }
}
}// namespace

int main() {
    std::cout << "test_yield\n";
    test_stay_on_goal();
    test_corner_yield();
    test_tie_break_modes();
    test_convoy_open_case();
    std::cout << "test_yield: PASSED\n";
    return 0;
}
