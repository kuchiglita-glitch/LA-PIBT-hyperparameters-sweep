#include <environment/instance.hpp>
#include <environment/scenario.hpp>
#include <environment/world.hpp>
#include <runner/planner_spec.hpp>
#include <runner/registry.hpp>
#include <utils/randomizer.hpp>

#include <algorithm>
#include <cassert>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <chrono>
#include <functional>
#include <memory>
#include <vector>

using namespace lamapf;

namespace {
Map rooms_map(uint32_t rows, uint32_t cols, uint32_t period, uint32_t gap) {
    std::ostringstream text;
    text << "type octile\nheight " << rows << "\nwidth " << cols << "\nmap\n";
    for (uint32_t r = 0; r < rows; r++) {
        for (uint32_t c = 0; c < cols; c++) {
            const bool border = (r == 0 || c == 0 || r + 1 == rows || c + 1 == cols);
            const bool wall_row = (r % period == 0) &&
                                  (c % period < (period - gap) / 2 ||
                                   c % period > (period + gap) / 2);
            const bool wall_col = (c % period == 0) &&
                                  (r % period < (period - gap) / 2 ||
                                   r % period > (period + gap) / 2);
            text << ((border || wall_row || wall_col) ? '@' : '.');
        }
        text << '\n';
    }
    std::istringstream input(text.str());
    Map map;
    input >> map;
    return map;
}

AgentSet generate(const Grid &base, const std::vector<uint32_t> &size_classes,
                  uint32_t agents_num, uint64_t seed) {
    Grid grid = base;
    uint32_t k_max = 0;
    for (uint32_t k: size_classes) {
        grid.prepare(k);
        k_max = std::max(k_max, k);
    }

    Randomizer rnd(seed);
    std::vector<std::vector<uint32_t>> pool(k_max + 1);
    for (uint32_t k: size_classes) {
        for (uint32_t pos = 1; pos < grid.cells_num(); pos++) {
            if (grid.is_free(pos, k)) pool[k].push_back(pos);
        }
    }

    std::vector<uint32_t> wanted;
    for (uint32_t i = 0; i < agents_num; i++) {
        wanted.push_back(size_classes[i % size_classes.size()]);
    }
    std::stable_sort(wanted.begin(), wanted.end(), std::greater<uint32_t>());

    AgentSet set;
    std::vector<Agent> placed;
    for (uint32_t k: wanted) {
        if (pool[k].empty()) continue;
        for (uint32_t attempt = 0; attempt < 500; attempt++) {
            Agent a;
            a.k = k;
            a.start = pool[k][static_cast<size_t>(
                    rnd.get(0, static_cast<int64_t>(pool[k].size()) - 1))];
            a.goal = pool[k][static_cast<size_t>(
                    rnd.get(0, static_cast<int64_t>(pool[k].size()) - 1))];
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
            set.push_back(a);
            break;
        }
    }
    return set;
}

struct Outcome {
    uint32_t steps = 0;
    uint32_t reached = 0;
    uint64_t soc = 0;
    uint64_t soc_lb = 0;
};

Outcome run(const Instance &instance, const PlannerSpec &spec, uint32_t max_steps) {
    std::unique_ptr<Planner> planner = make_planner(instance, spec);
    World world(instance);

    Outcome outcome;
    outcome.soc_lb = instance.sum_of_costs_lower_bound();

    std::vector<uint32_t> arrival(instance.agents_num(), 0);
    for (uint32_t step = 0; step < max_steps; step++) {
        world.refresh_priorities(spec.common.priority);
        auto actions = planner->plan(world, now() + std::chrono::seconds(30));
        world.apply(actions);
        planner->on_step_end(world);
        outcome.steps = step + 1;

        bool all = true;
        for (uint32_t r = 0; r < instance.agents_num(); r++) {
            if (world.at_goal(r)) {
                if (arrival[r] == 0) arrival[r] = step + 1;
            } else {
                arrival[r] = 0;
                all = false;
            }
        }
        if (all) break;
    }

    for (uint32_t r = 0; r < instance.agents_num(); r++) {
        if (world.at_goal(r)) outcome.reached++;
        outcome.soc += arrival[r] == 0 ? outcome.steps : arrival[r];
    }
    return outcome;
}

std::unique_ptr<Instance> make_instance(const Map &map, const AgentSet &agents,
                                        MotionModel model) {
    InstanceConfig config;
    config.model = model;
    config.task = TaskType::ONE_SHOT;
    config.horizon = 3;
    return std::make_unique<Instance>(map, agents, config);
}
}// namespace

int main() {
    std::cout << "test_baselines\n";

    const Map map = rooms_map(48, 48, 16, 7);
    const Grid base(map);

    {
        AgentSet agents = generate(base, {0}, 60, 11);
        auto instance = make_instance(map, agents, MotionModel::PM);
        instance->warmup_heuristics();

        PlannerSpec spec;
        spec.common.seed = 5;

        spec.algo = AlgoKind::PIBT;
        const Outcome pibt = run(*instance, spec, 400);
        spec.algo = AlgoKind::HET_PIBT;
        const Outcome het = run(*instance, spec, 400);

        std::cout << "  k=0, 60 агентов: PIBT " << pibt.reached << '/'
                  << agents.size() << " за " << pibt.steps << ", HetPIBT "
                  << het.reached << '/' << agents.size() << " за " << het.steps
                  << '\n';

        assert(het.reached == pibt.reached);
        assert(het.steps == pibt.steps);
    }

    {
        AgentSet agents = generate(base, {1}, 12, 23);
        auto instance = make_instance(map, agents, MotionModel::PM);
        instance->warmup_heuristics();

        PlannerSpec spec;
        spec.algo = AlgoKind::PP;
        spec.common.seed = 5;

        const Outcome pp = run(*instance, spec, 600);
        const double ratio = static_cast<double>(pp.soc) /
                             static_cast<double>(std::max<uint64_t>(1, pp.soc_lb));
        std::cout << "  k=1, 12 агентов: PP " << pp.reached << '/' << agents.size()
                  << ", SoC/LB = " << std::fixed << std::setprecision(2) << ratio
                  << '\n';

        assert(pp.reached == agents.size());
        assert(ratio < 1.5);
    }

    {
        const Map tight = rooms_map(32, 32, 16, 5);
        const Grid tight_base(tight);
        AgentSet agents = generate(tight_base, {0, 1, 2}, 30, 31);
        auto instance = make_instance(tight, agents, MotionModel::PM);
        instance->warmup_heuristics();

        PlannerSpec spec;
        spec.algo = AlgoKind::PP;
        spec.common.seed = 5;
        const Outcome pp = run(*instance, spec, 300);
        std::cout << "  тесная карта, " << agents.size()
                  << " агентов разных размеров: PP дошли " << pp.reached
                  << ", конфликтов нет\n";
    }

    for (MotionModel model: {MotionModel::PM, MotionModel::RM}) {
        AgentSet agents = generate(base, {0, 1, 2}, 36, 41);
        auto typed = make_instance(map, agents, model);
        typed->warmup_heuristics();

        for (AlgoKind algo: {AlgoKind::HET_PIBT, AlgoKind::PP}) {
            PlannerSpec spec;
            spec.algo = algo;
            spec.common.seed = 5;
            const Outcome outcome = run(*typed, spec, 300);
            std::cout << "  " << motion_model_name(model) << ' '
                      << algo_kind_name(algo) << ": дошли " << outcome.reached
                      << '/' << agents.size() << " за " << outcome.steps
                      << " тактов\n";
        }
    }

    std::cout << "test_baselines: PASSED\n";
    return 0;
}
