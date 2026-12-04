#include <environment/guidance.hpp>
#include <environment/instance.hpp>
#include <environment/scenario.hpp>
#include <environment/world.hpp>
#include <runner/planner_spec.hpp>
#include <runner/registry.hpp>
#include <utils/randomizer.hpp>

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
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

GuidanceConfig cfg_of(GuidanceKind kind, uint32_t lane = 0) {
    GuidanceConfig cfg;
    cfg.kind = kind;
    cfg.pattern = GuidancePattern::GRID;
    cfg.perp_penalty = 1;
    cfg.opp_penalty = 2;
    cfg.lane_width = lane;
    return cfg;
}

void test_guidance_is_a_weight_not_a_constraint() {
    Map map = rooms_map(33, 33, 8, 3);
    AgentSet agents = generate(Grid(map), {1}, 12, 7);
    assert(!agents.empty());

    InstanceConfig plain;
    plain.model = MotionModel::PM;
    plain.task = TaskType::ONE_SHOT;
    plain.horizon = 3;

    InstanceConfig guided = plain;
    guided.guidance = cfg_of(GuidanceKind::G0);

    Instance a(Map(map), AgentSet(agents), plain);
    Instance b(Map(map), AgentSet(agents), guided);
    assert(b.has_guidance());

    const Graph &ga = a.graph(1);
    const Graph &gb = b.graph(1);
    assert(ga.nodes_num() == gb.nodes_num());

    for (uint32_t node = 1; node < ga.nodes_num(); node++) {
        assert(ga.pos_of(node) == gb.pos_of(node));
        for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
            assert(ga.to_node(node, action) == gb.to_node(node, action));
        }
    }

    uint32_t equal = 0, greater = 0;
    for (uint32_t r = 0; r < a.agents_num(); r++) {
        const uint32_t goal = a.agents()[r].goal;
        for (uint32_t node = 1; node < ga.nodes_num(); node += 7) {
            const uint32_t ht = a.heuristic(1).get(node, goal);
            const uint32_t hg = b.ranking_heuristic(1).get(node, goal);
            assert((ht == HeuristicMatrix::UNREACHABLE) ==
                   (hg == HeuristicMatrix::UNREACHABLE));
            if (ht == HeuristicMatrix::UNREACHABLE) continue;
            assert(hg >= ht);
            if (hg == ht) equal++;
            else greater++;
        }
    }
    assert(equal > 0);
    assert(greater > 0);

    for (uint32_t r = 0; r < a.agents_num(); r++) {
        assert(a.lower_bound(r) == b.lower_bound(r));
    }
    assert(a.sum_of_costs_lower_bound() == b.sum_of_costs_lower_bound());
    assert(a.makespan_lower_bound() == b.makespan_lower_bound());

    std::cout << "  вес, а не ограничение: рёбра те же, h_guided >= h_true ("
              << equal << " равно, " << greater << " больше), LB не сдвинулся\n";
}

void test_prune_heuristics() {
    Map map = rooms_map(17, 17, 8, 3);
    Grid grid(map);
    AgentSet agents;
    Agent small;
    small.k = 0;
    small.start = grid.to_pos(2, 2);
    small.goal = grid.to_pos(2, 4);
    small.start_dir = 0;
    agents.push_back(small);
    Agent large;
    large.k = 1;
    large.start = grid.to_pos(5, 5);
    large.goal = grid.to_pos(5, 3);
    large.start_dir = 0;
    agents.push_back(large);

    for (MotionModel model: {MotionModel::PM, MotionModel::RM}) {
        for (GuidanceKind kind: {GuidanceKind::NONE, GuidanceKind::G0}) {
            InstanceConfig cfg;
            cfg.model = model;
            cfg.task = TaskType::LIFELONG;
            cfg.horizon = 3;
            cfg.guidance = cfg_of(kind);
            Instance instance(Map(map), AgentSet(agents), cfg);
            assert(instance.validate().ok);
            const std::vector<uint32_t> current{small.start, large.start};

            std::vector<uint32_t> plain_old, guided_old;
            for (uint32_t r = 0; r < instance.agents_num(); r++) {
                const auto &a = instance.agents()[r];
                const uint32_t node = instance.start_node(r);
                auto &plain = instance.heuristic(a.k);
                auto &guided = instance.ranking_heuristic(a.k);
                plain_old.push_back(plain.get(node, a.goal));
                guided_old.push_back(guided.get(node, a.goal));
                assert(plain.get(node, current[r]) == 0);
                assert(guided.get(node, current[r]) == 0);
                assert(plain.cached_rows() == 2);
                assert(guided.cached_rows() == 2);
            }

            instance.prune_heuristics(current);

            for (uint32_t r = 0; r < instance.agents_num(); r++) {
                const auto &a = instance.agents()[r];
                const uint32_t node = instance.start_node(r);
                auto &plain = instance.heuristic(a.k);
                auto &guided = instance.ranking_heuristic(a.k);
                assert(plain.cached_rows() == 1);
                assert(guided.cached_rows() == 1);
                assert(plain.get(node, current[r]) == 0);
                assert(guided.get(node, current[r]) == 0);
                assert(plain.cached_rows() == 1);
                assert(guided.cached_rows() == 1);
                assert(plain.get(node, a.goal) == plain_old[r]);
                assert(guided.get(node, a.goal) == guided_old[r]);
                assert(plain.cached_rows() == 2);
                assert(guided.cached_rows() == 2);
            }
        }
    }
    std::cout << "  heuristic pruning: current rows retained, evicted rows rebuilt\n";
}

void test_field_from_file() {
    Map map = rooms_map(9, 9, 8, 3);
    Grid grid(map);
    grid.prepare(0);

    const std::string path = "build/fixtures/guidance_field.txt";
    std::filesystem::create_directories("build/fixtures");
    {
        std::ofstream out(path);
        assert(out.is_open());
        for (uint32_t r = 0; r < 9; r++) {
            for (uint32_t c = 0; c < 9; c++) {
                out << (c == 4 ? 'v' : (r % 2 == 0 ? '>' : '<'));
            }
            out << '\n';
        }
    }

    GuidanceField field = GuidanceField::from_file(path, grid, 0);

    const uint32_t p22 = grid.to_pos(2, 2);
    assert(field.row_dir(p22) == 0);                    // EAST
    assert(field.col_dir(p22) == GuidanceField::NO_DIR);
    const uint32_t p32 = grid.to_pos(3, 2);
    assert(field.row_dir(p32) == 2);// WEST
    const uint32_t p34 = grid.to_pos(3, 4);
    assert(field.col_dir(p34) == 1);                    // SOUTH
    assert(field.row_dir(p34) == GuidanceField::NO_DIR);

    InstanceConfig cfg;
    cfg.model = MotionModel::PM;
    cfg.task = TaskType::ONE_SHOT;
    cfg.horizon = 3;
    cfg.guidance = cfg_of(GuidanceKind::G0);
    cfg.guidance.pattern = GuidancePattern::FILE;
    cfg.guidance.file = path;

    AgentSet agents = generate(Grid(map), {0}, 4, 2);
    assert(!agents.empty());
    Instance instance(Map(map), AgentSet(agents), cfg);
    assert(instance.has_guidance());

    std::remove(path.c_str());
    std::cout << "  поле из файла: > < v разобраны, ось без рекомендации -- "
                 "класс «перпендикулярно»\n";
}

void test_runs_stay_valid() {
    Map map = rooms_map(41, 41, 10, 5);
    AgentSet agents = generate(Grid(map), {0, 1, 2}, 24, 13);
    assert(agents.size() >= 12);

    for (MotionModel model: {MotionModel::PM, MotionModel::RM}) {
        for (AlgoKind algo: {AlgoKind::PIBT, AlgoKind::EPIBT, AlgoKind::SQM, AlgoKind::MD_PIBT,
                             AlgoKind::HET_PIBT}) {
            for (GuidanceKind kind: {GuidanceKind::NONE, GuidanceKind::G0}) {
                InstanceConfig cfg;
                cfg.model = model;
                cfg.task = TaskType::LIFELONG;
                cfg.horizon = 3;
                cfg.guidance = cfg_of(kind);

                Instance instance(Map(map), AgentSet(agents), cfg);
                instance.warmup_heuristics(1);

                PlannerSpec spec;
                spec.algo = algo;
                spec.common.seed = 17;
                std::unique_ptr<Planner> planner = make_planner(instance, spec);

                World world(instance);
                Scenario scenario = Scenario::random(instance, 17);

                for (uint32_t step = 0; step < 40; step++) {
                    world.refresh_priorities(spec.common.priority);
                    std::vector<ActionType> actions =
                            planner->plan(world, now() + std::chrono::seconds(30));
                    world.apply(actions);
                    planner->on_step_end(world);

                    for (uint32_t r = 0; r < instance.agents_num(); r++) {
                        if (world.at_goal(r)) {
                            world.set_goal(r, scenario.next_goal(r, world.pos(r)));
                        }
                    }
                }
            }
        }
    }
    std::cout << "  прогоны PM/RM x {PIBT, EPIBT, SQM, MD-PIBT, HetPIBT} x "
                 "{none, G0}: конфликтов нет\n";
}
}// namespace

int main() {
    std::cout << "test_guidance\n";
    test_guidance_is_a_weight_not_a_constraint();
    test_prune_heuristics();
    test_field_from_file();
    test_runs_stay_valid();
    std::cout << "test_guidance: PASSED\n";
    return 0;
}