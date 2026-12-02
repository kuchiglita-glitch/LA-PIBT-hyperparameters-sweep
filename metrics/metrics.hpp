#pragma once

#include <metrics/base.hpp>

#include <vector>
#include <string>

namespace lamapf {
class SumOfCostsMetric final : public Metric {
public:
    [[nodiscard]] std::string name() const override { return "soc"; }
    [[nodiscard]] bool applicable(TaskType task) const override {
        return task == TaskType::ONE_SHOT;
    }
    void on_run_start(const Instance &instance, const World &world) override;
    void on_step(const StepRecord &step) override;
    void on_run_end(const World &world) override;
    [[nodiscard]] std::vector<std::pair<std::string, double>> values() const override;

    [[nodiscard]] uint64_t sum_of_costs() const { return soc_; }
    [[nodiscard]] uint32_t reached() const { return reached_; }

private:
    uint32_t n_ = 0;
    uint32_t steps_ = 0;
    std::vector<uint32_t> last_not_at_goal_;
    std::vector<uint8_t> ever_reached_;
    uint64_t soc_ = 0;
    uint32_t reached_ = 0;
};

// ============================================================================
// one-shot: makespan = max_i T_i.
// ============================================================================
class MakespanMetric final : public Metric {
public:
    [[nodiscard]] std::string name() const override { return "makespan"; }
    [[nodiscard]] bool applicable(TaskType task) const override {
        return task == TaskType::ONE_SHOT;
    }
    void on_run_start(const Instance &instance, const World &world) override;
    void on_step(const StepRecord &step) override;
    void on_run_end(const World &world) override;
    [[nodiscard]] std::vector<std::pair<std::string, double>> values() const override;

    [[nodiscard]] uint32_t makespan() const { return makespan_; }

private:
    uint32_t n_ = 0;
    uint32_t steps_ = 0;
    std::vector<uint32_t> last_not_at_goal_;
    uint32_t makespan_ = 0;
};

class ThroughputMetric final : public Metric {
public:
    explicit ThroughputMetric(uint32_t window = 1000) : window_(window ? window : 1000) {}
    [[nodiscard]] std::string name() const override { return "throughput"; }
    [[nodiscard]] bool applicable(TaskType task) const override {
        return task == TaskType::LIFELONG;
    }
    void on_run_start(const Instance &instance, const World &world) override;
    void on_step(const StepRecord &step) override;
    [[nodiscard]] std::vector<std::pair<std::string, double>> values() const override;

    [[nodiscard]] uint64_t finished_tasks() const { return finished_; }

private:
    uint64_t finished_ = 0;
    uint32_t steps_ = 0;
    uint32_t agents_ = 0;
    // every window_ ticks and at the last tick: (tick T, tasks finished in [0, T),
    // planner seconds summed over the window that ends at T)
    uint32_t window_ = 1000;
    double window_plan_ = 0.0;
    struct Checkpoint {
        uint32_t tick;
        uint64_t tasks;
        double plan_seconds;
        uint32_t ticks;
    };
    std::vector<Checkpoint> checkpoints_;
};

class RuntimeMetric final : public Metric {
public:
    [[nodiscard]] std::string name() const override { return "runtime"; }
    [[nodiscard]] bool applicable(TaskType task) const override {
        (void) task;
        return true;
    }
    void on_step(const StepRecord &step) override;
    [[nodiscard]] std::vector<std::pair<std::string, double>> values() const override;

private:
    std::vector<double> samples_;
    uint32_t timeouts_ = 0;
};

class SuboptimalityMetric final : public Metric {
public:
    [[nodiscard]] std::string name() const override { return "suboptimality"; }
    [[nodiscard]] bool applicable(TaskType task) const override {
        return task == TaskType::ONE_SHOT;
    }
    void on_run_start(const Instance &instance, const World &world) override;
    void on_step(const StepRecord &step) override;
    void on_run_end(const World &world) override;
    [[nodiscard]] std::vector<std::pair<std::string, double>> values() const override;

private:
    SumOfCostsMetric soc_;
    MakespanMetric makespan_;
    uint64_t soc_lb_ = 0;
    uint32_t makespan_lb_ = 0;
};

class CongestionMetric final : public Metric {
public:
    [[nodiscard]] std::string name() const override { return "congestion"; }
    [[nodiscard]] bool applicable(TaskType task) const override {
        (void) task;
        return true;
    }
    void on_run_start(const Instance &instance, const World &world) override;
    void on_step(const StepRecord &step) override;
    [[nodiscard]] std::vector<std::pair<std::string, double>> values() const override;

private:
    uint32_t n_ = 0;
    uint32_t steps_ = 0;
    uint64_t free_cells_ = 1;
    uint64_t waits_off_goal_ = 0;
    uint64_t actions_ = 0;
    uint64_t blocked_area_sum_ = 0;
};
// ============================================================================
// Opt-in (--extra-metrics=1): per size class and the whole-tick decision time.
// ============================================================================
class ClassMetric final : public Metric {
public:
    static constexpr uint32_t CLASSES = 4;

    [[nodiscard]] std::string name() const override { return "class"; }
    [[nodiscard]] bool applicable(TaskType task) const override {
        return task == TaskType::LIFELONG;
    }
    void on_run_start(const Instance &instance, const World &world) override;
    void on_step(const StepRecord &step) override;
    [[nodiscard]] std::vector<std::pair<std::string, double>> values() const override;

private:
    std::vector<uint32_t> class_of_;
    uint64_t agents_[CLASSES] = {};
    uint64_t finished_[CLASSES] = {};
    uint64_t waits_[CLASSES] = {};
    uint32_t steps_ = 0;
};

class TickTimeMetric final : public Metric {
public:
    [[nodiscard]] std::string name() const override { return "tick"; }
    [[nodiscard]] bool applicable(TaskType task) const override {
        (void) task;
        return true;
    }
    void on_step(const StepRecord &step) override;
    [[nodiscard]] std::vector<std::pair<std::string, double>> values() const override;

private:
    std::vector<double> samples_;
};
}// namespace lamapf
