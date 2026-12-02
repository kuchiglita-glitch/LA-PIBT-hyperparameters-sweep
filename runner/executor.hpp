#pragma once

#include <algorithms/base.hpp>
#include <environment/scenario.hpp>
#include <environment/world.hpp>
#include <metrics/base.hpp>
#include <runner/config.hpp>
#include <runner/io.hpp>

#include <memory>
#include <vector>

namespace lamapf {

// Drives one run: per-tick budget, metric collection, trajectory recording.
// One-shot and lifelong differ only in what happens when an agent reaches
// its goal.
class Executor {
public:
    struct Result {
        uint32_t steps = 0;
        bool solved = false;
        uint64_t finished_tasks = 0;
        uint32_t timeouts = 0;
        double wall_seconds = 0.0;
    };

    Executor(const Instance &instance, Planner &planner, Scenario &scenario,
             const ExperimentConfig &config);
    virtual ~Executor() = default;

    Result run(MetricSet *metrics, Recorder *recorder);

    [[nodiscard]] const World &world() const { return world_; }

protected:
    virtual bool on_goal_reached(uint32_t agent) = 0;

    virtual bool should_stop() const = 0;

    const Instance &instance_;
    Planner &planner_;
    Scenario &scenario_;
    const ExperimentConfig &config_;
    World world_;

private:
    [[nodiscard]] uint32_t resolve_max_steps() const;

    std::vector<uint32_t> before_, goals_;
    std::vector<uint8_t> reached_;
};

class OneShotExecutor final : public Executor {
public:
    using Executor::Executor;

protected:
    bool on_goal_reached(uint32_t agent) override;
    [[nodiscard]] bool should_stop() const override;
};

class LifelongExecutor final : public Executor {
public:
    using Executor::Executor;

protected:
    bool on_goal_reached(uint32_t agent) override;
    [[nodiscard]] bool should_stop() const override { return false; }
};

std::unique_ptr<Executor> make_executor(const Instance &instance, Planner &planner,
                                        Scenario &scenario,
                                        const ExperimentConfig &config);
}// namespace lamapf
