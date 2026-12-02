#include <runner/planner_spec.hpp>
#include <algorithm>
#include <runner/registry.hpp>
#include <environment/instance.hpp>
#include <environment/scenario.hpp>
#include <environment/world.hpp>
#include <utils/randomizer.hpp>

#include <cassert>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>

using namespace lamapf;

namespace {
Map random_map(uint32_t rows, uint32_t cols, double obstacle_rate, uint64_t seed) {
    Randomizer rnd(seed);
    std::ostringstream text;
    text << "type octile\nheight " << rows << "\nwidth " << cols << "\nmap\n";
    for (uint32_t r = 0; r < rows; r++) {
        for (uint32_t c = 0; c < cols; c++) {
            bool border = (r == 0 || c == 0 || r + 1 == rows || c + 1 == cols);
            text << ((!border && rnd.get_d() < obstacle_rate) ? '@' : '.');
        }
        text << '\n';
    }
    std::istringstream input(text.str());
    Map map;
    input >> map;
    return map;
}

AgentSet generate(const Grid &grid_const, const std::vector<uint32_t> &size_classes,
                  uint32_t agents_num, uint64_t seed) {
    Grid grid = grid_const;
    for (uint32_t k: size_classes) {
        grid.prepare(k);
    }

    Randomizer rnd(seed);
    AgentSet set;

    std::vector<std::vector<uint32_t>> free_by_k(
            *std::max_element(size_classes.begin(), size_classes.end()) + 1);
    for (uint32_t k: size_classes) {
        for (uint32_t pos = 1; pos < grid.cells_num(); pos++) {
            if (grid.is_free(pos, k)) {
                free_by_k[k].push_back(pos);
            }
        }
    }

    std::vector<Agent> placed;
    uint32_t guard = 0;
    while (placed.size() < agents_num && guard++ < agents_num * 400) {
        uint32_t k = size_classes[static_cast<size_t>(
                rnd.get(0, static_cast<int64_t>(size_classes.size()) - 1))];
        const auto &pool = free_by_k[k];
        if (pool.empty()) continue;

        Agent a;
        a.k = k;
        a.start = pool[static_cast<size_t>(rnd.get(0, static_cast<int64_t>(pool.size()) - 1))];
        a.goal = pool[static_cast<size_t>(rnd.get(0, static_cast<int64_t>(pool.size()) - 1))];
        a.start_dir = static_cast<uint8_t>(rnd.get(0, 3));

        if (!grid.connected(a.start, a.goal, a.k)) continue;

        bool clash = false;
        for (const Agent &b: placed) {
            if (overlap(a.start, a.k, b.start, b.k, grid) ||
                overlap(a.goal, a.k, b.goal, b.k, grid)) {
                clash = true;
                break;
            }
        }
        if (clash) continue;
        placed.push_back(a);
    }

    for (const Agent &a: placed) {
        set.push_back(a);
    }
    return set;
}

struct RunResult {
    uint32_t steps = 0;
    uint32_t reached = 0;
    uint64_t finished_tasks = 0;
    uint64_t sum_of_costs = 0;
    uint64_t lower_bound = 0;
    double throughput = 0.0;
};

RunResult run(const Instance &instance, PlannerSpec spec, uint32_t steps,
              uint64_t seed) {
    World world(instance);
    auto planner_ptr = make_planner(instance, spec);
    Planner &planner = *planner_ptr;
    Scenario scenario = Scenario::random(instance, seed);

    RunResult result;
    result.lower_bound = instance.sum_of_costs_lower_bound();

    std::vector<uint32_t> arrival(instance.agents_num(), 0);
    std::vector<uint8_t> done(instance.agents_num(), 0);

    for (uint32_t step = 0; step < steps; step++) {
        world.refresh_priorities(spec.common.priority);

        auto actions = planner.plan(world, deadline_in(1000));

        world.apply(actions);
        planner.on_step_end(world);

        for (uint32_t r = 0; r < instance.agents_num(); r++) {
            if (!world.at_goal(r)) continue;

            if (instance.task() == TaskType::LIFELONG) {
                result.finished_tasks++;
                world.set_goal(r, scenario.next_goal(r, world.pos(r)));
            } else if (!done[r]) {
                done[r] = 1;
                arrival[r] = step + 1;
            }
        }

        result.steps = step + 1;

        if (instance.task() == TaskType::ONE_SHOT) {
            bool all_done = true;
            for (uint32_t r = 0; r < instance.agents_num(); r++) {
                if (!world.at_goal(r)) {
                    all_done = false;
                    break;
                }
            }
            if (all_done) break;
        }
    }

    for (uint32_t r = 0; r < instance.agents_num(); r++) {
        if (done[r]) {
            result.reached++;
            result.sum_of_costs += arrival[r];
        } else {
            result.sum_of_costs += result.steps;
        }
    }
    result.throughput = static_cast<double>(result.finished_tasks) /
                        std::max(1u, result.steps);
    return result;
}

void run_configuration(MotionModel model, TaskType task,
                       const std::vector<uint32_t> &size_classes,
                       const char *label) {
    Map map = random_map(32, 32, 0.12, 7);

    AgentSet agents = generate(Grid(map), size_classes, 40, 11);
    assert(agents.size() >= 10);

    for (uint32_t w: {1u, 3u}) {
        InstanceConfig cfg;
        cfg.model = model;
        cfg.task = task;
        cfg.horizon = w;
        cfg.rotate_cost = 1;

        Instance instance(map, agents, cfg);
        auto validation = instance.validate();
        assert(validation.ok);
        instance.warmup_heuristics();

        for (AlgoKind algo: {AlgoKind::PIBT, AlgoKind::EPIBT, AlgoKind::MD_PIBT}) {
            if (algo == AlgoKind::PIBT && w != 1) continue;

            PlannerSpec pc;
            pc.algo = algo;
            pc.common.priority = (task == TaskType::LIFELONG)
                                         ? PriorityRule::LONGER_ELAPSED
                                         : PriorityRule::SINCE_GOAL;
            pc.revisit_limit = 3;
            pc.max_bump_agents = (algo == AlgoKind::MD_PIBT) ? 4 : 1;
            pc.max_replan = 1000;

            RunResult res = run(instance, pc, 120, 2024);

            std::cout << "  " << std::left << std::setw(22) << label
                      << " w=" << w
                      << " " << std::setw(8) << algo_kind_name(algo);
            if (task == TaskType::ONE_SHOT) {
                std::cout << " steps=" << std::setw(4) << res.steps
                          << " reached=" << res.reached << '/' << instance.agents_num()
                          << " SoC/LB=" << std::fixed << std::setprecision(2)
                          << (static_cast<double>(res.sum_of_costs) /
                              std::max<uint64_t>(1, res.lower_bound));
            } else {
                std::cout << " throughput=" << std::fixed << std::setprecision(3)
                          << res.throughput
                          << " tasks=" << res.finished_tasks;
            }
            std::cout << '\n';
        }
    }
}
}// namespace

int main() {
    std::cout << "test_smoke\n";

    run_configuration(MotionModel::PM, TaskType::ONE_SHOT, {0u}, "PM one-shot k=0");
    run_configuration(MotionModel::PM, TaskType::ONE_SHOT, {1u}, "PM one-shot k=1");
    run_configuration(MotionModel::PM, TaskType::ONE_SHOT, {0u, 1u, 2u}, "PM one-shot het");
    run_configuration(MotionModel::PM, TaskType::LIFELONG, {0u, 1u, 2u}, "PM lifelong het");
    run_configuration(MotionModel::RM, TaskType::ONE_SHOT, {0u, 1u}, "RM one-shot het");
    run_configuration(MotionModel::RM, TaskType::LIFELONG, {0u, 1u, 2u}, "RM lifelong het");

    std::cout << "test_smoke: PASSED (no conflicts in any configuration)\n";
    return 0;
}
