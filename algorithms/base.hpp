#pragma once

#include <algorithms/common/push_log.hpp>
#include <environment/action.hpp>
#include <environment/world.hpp>
#include <utils/time.hpp>

#include <string>
#include <vector>

namespace lamapf {

// The only contract between algorithms and the environment: plan() reads the
// World and returns one action per agent; World::apply() validates it.
// State carried between ticks lives in the planner and is advanced in
// on_step_end().
class Planner {
public:
    virtual ~Planner() = default;

    [[nodiscard]] virtual std::string name() const = 0;

    virtual std::vector<ActionType> plan(const World &world, TimePoint deadline) = 0;

    virtual void on_step_end(const World &world) { (void) world; }

    virtual void reset() {}

    [[nodiscard]] virtual bool last_call_timed_out() const { return false; }

    [[nodiscard]] virtual std::string stats_string() const { return {}; }

    // failed pushes and their streaks (EPIBT, SQM); nullptr if not tracked
    [[nodiscard]] virtual const PushLog *push_log() const { return nullptr; }
};
}// namespace lamapf
