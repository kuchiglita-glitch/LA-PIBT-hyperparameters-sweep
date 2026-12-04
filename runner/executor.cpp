#include <runner/executor.hpp>

#include <utils/assert.hpp>
#include <utils/time.hpp>

#include <algorithm>

namespace lamapf {
Executor::Executor(const Instance &instance, Planner &planner, Scenario &scenario,
                   const ExperimentConfig &config)
    : instance_(instance), planner_(planner), scenario_(scenario), config_(config),
      world_(instance) {
    uint32_t n = instance.agents_num();
    before_.assign(n, 0);
    goals_.assign(n, 0);
    reached_.assign(n, 0);
    world_.set_size_bias(config.planner.common.size_bias);
    world_.set_priority_age(config.planner.common.priority_age);
}

uint32_t Executor::resolve_max_steps() const {
    if (config_.max_steps > 0) return config_.max_steps;

    uint64_t lb = std::max<uint32_t>(1, instance_.makespan_lower_bound());
    uint64_t steps = lb * std::max(1u, config_.steps_multiplier);
    return static_cast<uint32_t>(std::min<uint64_t>(steps, 1'000'000));
}

Executor::Result Executor::run(MetricSet *metrics, Recorder *recorder) {
    const uint32_t n = instance_.agents_num();
    const uint32_t max_steps = resolve_max_steps();

    world_.reset();
    planner_.reset();

    if (metrics) metrics->on_run_start(instance_, world_);

    Result result;
    Timer wall;

    for (uint32_t step = 0; step < max_steps; step++) {
        Timer tick_timer;
        world_.refresh_priorities(config_.planner.common.priority);

        before_ = world_.positions();
        for (uint32_t r = 0; r < n; r++) {
            goals_[r] = world_.goal(r);
            reached_[r] = 0;
        }

        Timer plan_timer;
        std::vector<ActionType> actions =
                planner_.plan(world_, deadline_in(config_.step_budget_ms));
        double plan_seconds = plan_timer.seconds();
        double tick_seconds = tick_timer.seconds();

        world_.apply(actions);
        planner_.on_step_end(world_);

        for (uint32_t r = 0; r < n; r++) {
            if (!world_.at_goal(r)) continue;
            if (on_goal_reached(r)) {
                reached_[r] = 1;
                result.finished_tasks++;
            }
        }

        StepRecord record;
        record.timestep = step;
        record.positions_before = &before_;
        record.actions = &actions;
        record.positions_after = &world_.positions();
        record.reached_goal = &reached_;
        record.goals = &goals_;
        record.plan_seconds = plan_seconds;
        record.tick_seconds = tick_seconds;
        record.planner_timed_out = planner_.last_call_timed_out();
        record.blocked_goal_area = world_.blocked_goal_area();

        if (record.planner_timed_out) result.timeouts++;
        if (metrics) metrics->on_step(record);
        if (recorder) recorder->on_step(record, instance_);

        result.steps = step + 1;

        // The goals may have changed above. Prune after all readers have
        // finished, outside the existing planner/tick timing measurements.
        if (config_.prune_heuristics_every > 0 &&
            result.steps % config_.prune_heuristics_every == 0) {
            std::vector<uint32_t> current(n);
            for (uint32_t r = 0; r < n; r++) current[r] = world_.goal(r);
            instance_.prune_heuristics(current);
        }

        if (config_.stop_when_solved && should_stop()) {
            result.solved = true;
            break;
        }
    }

    if (!result.solved) result.solved = should_stop();

    result.wall_seconds = wall.seconds();
    if (metrics) metrics->on_run_end(world_);
    return result;
}

// ----------------------------------------------------------------------------

bool OneShotExecutor::on_goal_reached(uint32_t agent) {
    (void) agent;
    return false;
}

bool OneShotExecutor::should_stop() const {
    for (uint32_t r = 0; r < instance_.agents_num(); r++) {
        if (!world_.at_goal(r)) return false;
    }
    return true;
}

// ----------------------------------------------------------------------------

bool LifelongExecutor::on_goal_reached(uint32_t agent) {
    world_.set_goal(agent, scenario_.next_goal(agent, world_.pos(agent)));
    return true;
}

// ----------------------------------------------------------------------------

std::unique_ptr<Executor> make_executor(const Instance &instance, Planner &planner,
                                        Scenario &scenario,
                                        const ExperimentConfig &config) {
    if (config.task == TaskType::LIFELONG) {
        return std::make_unique<LifelongExecutor>(instance, planner, scenario, config);
    }
    return std::make_unique<OneShotExecutor>(instance, planner, scenario, config);
}
}// namespace lamapf