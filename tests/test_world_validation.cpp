#include <environment/world.hpp>
#include <environment/collision.hpp>
#include <cassert>
#include <iostream>
#include <random>
#include <sstream>
#include <vector>

using namespace lamapf;

namespace {
Map make_map() {
    std::ostringstream s;
    s << "type octile\nheight 13\nwidth 13\nmap\n";
    for (int r = 0; r < 13; ++r) s << std::string(13, '.') << '\n';
    Map map;
    std::istringstream input(s.str());
    input >> map;
    return map;
}

// Independent reference matching the original order and conflict precedence.
bool reference(const World &w, const std::vector<ActionType> &actions,
               std::vector<World::Conflict> &out) {
    const auto &grid = w.instance().grid();
    const auto model = w.instance().conflict_model();
    const uint32_t n = w.agents_num();
    std::vector<uint32_t> to(n);
    for (uint32_t r = 0; r < n; ++r) {
        const uint32_t next = w.simulate(r, actions[r]);
        if (!next) {
            out.push_back({r, r, w.time(), World::ConflictKind::VERTEX});
            to[r] = w.pos(r);
        } else to[r] = w.instance().graph_of_agent(r).pos_of(next);
    }
    for (uint32_t i = 0; i < n; ++i) {
        for (uint32_t j = i + 1; j < n; ++j) {
            const uint32_t ki = w.size_of(i), kj = w.size_of(j);
            if (overlap(to[i], ki, to[j], kj, grid))
                out.push_back({i, j, w.time(), World::ConflictKind::VERTEX});
            else if (edge_conflict(w.pos(i), to[i], ki, w.pos(j), to[j], kj, grid))
                out.push_back({i, j, w.time(), World::ConflictKind::EDGE});
            else if (model == ConflictModel::SWEPT &&
                     swept_conflict(w.pos(i), to[i], ki, w.pos(j), to[j], kj, grid))
                out.push_back({i, j, w.time(), World::ConflictKind::FOLLOWER});
        }
    }
    return out.empty();
}

void compare(const World &w, const std::vector<ActionType> &actions) {
    std::vector<World::Conflict> expected, actual;
    const bool ok = reference(w, actions, expected);
    assert(w.validate(actions) == ok);
    assert(w.validate(actions, &actual) == ok);
    assert(expected.size() == actual.size());
    for (size_t i = 0; i < expected.size(); ++i) {
        assert(expected[i].a == actual[i].a && expected[i].b == actual[i].b);
        assert(expected[i].kind == actual[i].kind && expected[i].timestep == actual[i].timestep);
    }
}

void exercise(MotionModel model, ConflictModel conflict) {
    Map map = make_map();
    Grid grid(map);
    std::mt19937 rng(42);
    for (uint32_t k = 0; k <= 2; ++k) grid.prepare(k);
    for (int trial = 0; trial < 20; ++trial) {
        AgentSet agents;
        for (uint32_t i = 0; i < 10; ++i) {
            Agent a{};
            a.k = trial % 2 == 0 ? 0 : (i < 2 ? i + 1 : 0);
            a.start_dir = static_cast<uint8_t>(rng() % 4);
            bool placed = false;
            for (int t = 0; t < 1000 && !placed; ++t) {
                a.start = grid.to_pos(rng() % 13, rng() % 13);
                if (!grid.is_free(a.start, a.k)) continue;
                placed = true;
                for (uint32_t j = 0; j < agents.size(); ++j)
                    if (overlap(a.start, a.k, agents[j].start, agents[j].k, grid)) placed = false;
            }
            assert(placed);
            a.goal = a.start;
            agents.push_back(a);
        }
        InstanceConfig cfg;
        cfg.model = model;
        cfg.conflict = conflict;
        cfg.task = TaskType::LIFELONG;
        Instance instance(Map(map), AgentSet(agents), cfg);
        World w(instance);
        const auto &choices = instance.kinematics().actions();
        for (int t = 0; t < 200; ++t) {
            std::vector<ActionType> actions(w.agents_num());
            for (auto &a : actions) a = choices[rng() % choices.size()];
            compare(w, actions);
            if (w.validate(actions)) w.apply(actions);
        }
    }
}

void directed_cases(ConflictModel conflict) {
    Map map = make_map();
    Grid grid(map);
    AgentSet agents;
    for (int col : {0, 1, 2}) {
        Agent a{};
        a.k = 0;
        a.start = a.goal = grid.to_pos(0, col);
        agents.push_back(a);
    }
    InstanceConfig cfg;
    cfg.model = MotionModel::PM;
    cfg.conflict = conflict;
    cfg.task = TaskType::LIFELONG;
    Instance instance(Map(map), AgentSet(agents), cfg);
    World w(instance);
    for (ActionType a : instance.kinematics().actions())
        for (ActionType b : instance.kinematics().actions())
            for (ActionType c : instance.kinematics().actions())
                compare(w, {a, b, c});
}
}

int main() {
    for (auto conflict : {ConflictModel::VERTEX_EDGE, ConflictModel::SWEPT}) {
        directed_cases(conflict);
        for (auto model : {MotionModel::PM, MotionModel::RM}) exercise(model, conflict);
    }
    std::cout << "test_world_validation: PASSED\n";
}