#include <environment/instance.hpp>
#include <environment/world.hpp>

#include <cassert>
#include <iostream>
#include <sstream>
#include <vector>

using namespace lamapf;

namespace {
Map open_map() {
    std::ostringstream text;
    text << "type octile\nheight 12\nwidth 12\nmap\n";
    for (int r = 0; r < 12; r++) {
        for (int c = 0; c < 12; c++) {
            text << ((r == 0 || c == 0 || r == 11 || c == 11) ? '@' : '.');
        }
        text << '\n';
    }
    std::istringstream input(text.str());
    Map map;
    input >> map;
    return map;
}

void test_size_rules() {
    Map map = open_map();
    Grid grid(map);
    grid.prepare(2);
    AgentSet agents;
    Agent small, big;
    small.k = 0;
    small.start = grid.to_pos(2, 2);
    small.goal = grid.to_pos(9, 9);
    big.k = 2;
    big.start = grid.to_pos(5, 8);
    big.goal = grid.to_pos(8, 3);
    agents.push_back(small);
    agents.push_back(big);
    InstanceConfig cfg;
    cfg.model = MotionModel::PM;
    cfg.task = TaskType::LIFELONG;
    cfg.horizon = 1;
    Instance instance(Map(map), AgentSet(agents), cfg);
    World world(instance);

    // lambda = 0 is sg exactly
    world.refresh_priorities(PriorityRule::SINCE_GOAL);
    const int64_t sg0 = world.priority(0), sg1 = world.priority(1);
    world.set_size_bias(0);
    world.refresh_priorities(PriorityRule::SIZE_BIAS);
    assert(world.priority(0) == sg0 && world.priority(1) == sg1);

    // lambda > 0: same waiting time, the small agent is more important
    world.set_size_bias(30);
    world.refresh_priorities(PriorityRule::SIZE_BIAS);
    assert(world.priority(0) < world.priority(1));
    assert(world.priority(1) - world.priority(0) == 30 * 2);

    // priorities track since_goal: the gap stays lambda * k while both wait
    std::vector<ActionType> wait{ActionType::WAIT, ActionType::WAIT};
    for (int t = 0; t < 61; t++) world.apply(wait);
    world.refresh_priorities(PriorityRule::SIZE_BIAS);
    assert(world.priority(0) ==
           World::SINCE_GOAL_BASE - static_cast<int64_t>(world.since_goal(0)));
    assert(world.priority(1) - world.priority(0) == 60);

    // tiers: one tier per class, sg inside
    world.refresh_priorities(PriorityRule::TIER_SMALL_FIRST);
    assert(world.priority(0) < world.priority(1));
    world.refresh_priorities(PriorityRule::TIER_LARGE_FIRST);
    assert(world.priority(1) < world.priority(0));
    std::cout << "  size-bias: lambda = 0 совпадает с sg, при lambda > 0 разница ровно "
                 "lambda * k; ярусы упорядочивают классы\n";
}
}// namespace

int main() {
    std::cout << "test_priority\n";
    test_size_rules();
    std::cout << "test_priority: PASSED\n";
    return 0;
}
