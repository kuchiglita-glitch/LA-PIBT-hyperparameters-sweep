#pragma once

#include <environment/action.hpp>
#include <environment/instance.hpp>
#include <environment/world.hpp>

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace lamapf {
struct StepRecord {
    uint32_t timestep = 0;

    const std::vector<uint32_t> *positions_before = nullptr;
    const std::vector<ActionType> *actions = nullptr;
    const std::vector<uint32_t> *positions_after = nullptr;

    const std::vector<uint8_t> *reached_goal = nullptr;
    const std::vector<uint32_t> *goals = nullptr;

    double plan_seconds = 0.0;
    // priorities + heuristic rows + planner: the whole decision of one tick
    double tick_seconds = 0.0;
    bool planner_timed_out = false;

    uint64_t blocked_goal_area = 0;
};

// One metric fed per tick from the executor.
class Metric {
public:
    virtual ~Metric() = default;

    [[nodiscard]] virtual std::string name() const = 0;
    [[nodiscard]] virtual bool applicable(TaskType task) const = 0;

    virtual void on_run_start(const Instance &instance, const World &world) {
        (void) instance;
        (void) world;
    }
    virtual void on_step(const StepRecord &step) { (void) step; }
    virtual void on_run_end(const World &world) { (void) world; }

    [[nodiscard]] virtual std::vector<std::pair<std::string, double>> values() const = 0;
};

class MetricSet {
public:
    void add(std::unique_ptr<Metric> metric);

    void keep_applicable(TaskType task);

    void on_run_start(const Instance &instance, const World &world);
    void on_step(const StepRecord &step);
    void on_run_end(const World &world);

    [[nodiscard]] std::vector<std::pair<std::string, double>> values() const;
    [[nodiscard]] std::string to_string() const;
    [[nodiscard]] uint32_t size() const { return static_cast<uint32_t>(metrics_.size()); }

private:
    std::vector<std::unique_ptr<Metric>> metrics_;
};

// window: ticks between throughput checkpoints (tasks_t<T>, plan_ms_w<T>)
MetricSet make_default_metrics(uint32_t window = 1000);

// --extra-metrics=1: per-class throughput/waits and whole-tick decision time.
void add_extra_metrics(MetricSet &set);
}// namespace lamapf
