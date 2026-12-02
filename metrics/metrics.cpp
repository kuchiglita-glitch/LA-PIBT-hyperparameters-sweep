#include <metrics/metrics.hpp>

#include <utils/assert.hpp>

#include <algorithm>
#include <numeric>
#include <string>

namespace lamapf {
namespace {
bool at_goal_after(const StepRecord &step, uint32_t r) {
    return (*step.positions_after)[r] == (*step.goals)[r];
}
}// namespace

// ----------------------------------------------------------------------------
// SumOfCostsMetric
// ----------------------------------------------------------------------------

void SumOfCostsMetric::on_run_start(const Instance &instance, const World &world) {
    (void) world;
    n_ = instance.agents_num();
    steps_ = 0;
    last_not_at_goal_.assign(n_, 0);
    ever_reached_.assign(n_, 0);
    soc_ = 0;
    reached_ = 0;
}

void SumOfCostsMetric::on_step(const StepRecord &step) {
    steps_ = step.timestep + 1;
    for (uint32_t r = 0; r < n_; r++) {
        if (at_goal_after(step, r)) {
            ever_reached_[r] = 1;
        } else {
            last_not_at_goal_[r] = steps_;
            ever_reached_[r] = 0;
        }
    }
}

void SumOfCostsMetric::on_run_end(const World &world) {
    (void) world;
    soc_ = 0;
    reached_ = 0;
    for (uint32_t r = 0; r < n_; r++) {
        soc_ += last_not_at_goal_[r];
        reached_ += ever_reached_[r];
    }
}

std::vector<std::pair<std::string, double>> SumOfCostsMetric::values() const {
    return {{"soc", static_cast<double>(soc_)},
            {"reached_agents", static_cast<double>(reached_)},
            {"steps", static_cast<double>(steps_)}};
}

// ----------------------------------------------------------------------------
// MakespanMetric
// ----------------------------------------------------------------------------

void MakespanMetric::on_run_start(const Instance &instance, const World &world) {
    (void) world;
    n_ = instance.agents_num();
    steps_ = 0;
    last_not_at_goal_.assign(n_, 0);
    makespan_ = 0;
}

void MakespanMetric::on_step(const StepRecord &step) {
    steps_ = step.timestep + 1;
    for (uint32_t r = 0; r < n_; r++) {
        if (!at_goal_after(step, r)) {
            last_not_at_goal_[r] = steps_;
        }
    }
}

void MakespanMetric::on_run_end(const World &world) {
    (void) world;
    makespan_ = 0;
    for (uint32_t r = 0; r < n_; r++) {
        makespan_ = std::max(makespan_, last_not_at_goal_[r]);
    }
}

std::vector<std::pair<std::string, double>> MakespanMetric::values() const {
    return {{"makespan", static_cast<double>(makespan_)}};
}

// ----------------------------------------------------------------------------
// ThroughputMetric
// ----------------------------------------------------------------------------

void ThroughputMetric::on_run_start(const Instance &instance, const World &world) {
    (void) world;
    finished_ = 0;
    steps_ = 0;
    agents_ = instance.agents_num();
    window_plan_ = 0.0;
    checkpoints_.clear();
}

void ThroughputMetric::on_step(const StepRecord &step) {
    steps_ = step.timestep + 1;
    for (uint8_t flag: *step.reached_goal) {
        finished_ += flag ? 1u : 0u;
    }
    window_plan_ += step.plan_seconds;
    // after tick index t (0-based), steps_ = t + 1 ticks are done: tasks of ticks [0, steps_)
    if (steps_ % window_ == 0) {
        checkpoints_.push_back({steps_, finished_, window_plan_, window_});
        window_plan_ = 0.0;
    }
}

std::vector<std::pair<std::string, double>> ThroughputMetric::values() const {
    double steps = static_cast<double>(std::max(1u, steps_));
    std::vector<std::pair<std::string, double>> out = {
            {"throughput", static_cast<double>(finished_) / steps},
            {"finished_tasks", static_cast<double>(finished_)},
            {"throughput_per_agent",
             static_cast<double>(finished_) / steps /
                     static_cast<double>(std::max(1u, agents_))},
            {"steps", static_cast<double>(steps_)},
            {"window", static_cast<double>(window_)}};
    std::vector<Checkpoint> cps = checkpoints_;
    // the last, shorter window (steps not a multiple of the window)
    if (steps_ % window_ != 0) cps.push_back({steps_, finished_, window_plan_, steps_ % window_});
    // tasks_t<T> = tasks finished in ticks [0, T); plan_ms_w<T> = mean planner time per tick
    // over the window that ends at T. Window [A, B): tasks_t<B> - tasks_t<A>.
    for (const Checkpoint &c: cps) {
        out.emplace_back("tasks_t" + std::to_string(c.tick), static_cast<double>(c.tasks));
        out.emplace_back("plan_ms_w" + std::to_string(c.tick),
                         c.plan_seconds / static_cast<double>(std::max(1u, c.ticks)) * 1e3);
    }
    return out;
}

// ----------------------------------------------------------------------------
// RuntimeMetric
// ----------------------------------------------------------------------------

void RuntimeMetric::on_step(const StepRecord &step) {
    samples_.push_back(step.plan_seconds);
    timeouts_ += step.planner_timed_out ? 1u : 0u;
}

std::vector<std::pair<std::string, double>> RuntimeMetric::values() const {
    if (samples_.empty()) {
        return {{"plan_ms_mean", 0.0},
                {"plan_ms_max", 0.0},
                {"plan_ms_p99", 0.0},
                {"plan_timeouts", 0.0}};
    }
    double total = std::accumulate(samples_.begin(), samples_.end(), 0.0);
    std::vector<double> sorted(samples_);
    std::sort(sorted.begin(), sorted.end());
    size_t p99_idx = static_cast<size_t>(
            static_cast<double>(sorted.size() - 1) * 0.99);
    return {{"plan_ms_mean", total / static_cast<double>(samples_.size()) * 1e3},
            {"plan_ms_max", sorted.back() * 1e3},
            {"plan_ms_p99", sorted[p99_idx] * 1e3},
            {"plan_timeouts", static_cast<double>(timeouts_)}};
}

// ----------------------------------------------------------------------------
// SuboptimalityMetric
// ----------------------------------------------------------------------------

void SuboptimalityMetric::on_run_start(const Instance &instance, const World &world) {
    soc_.on_run_start(instance, world);
    makespan_.on_run_start(instance, world);
    soc_lb_ = instance.sum_of_costs_lower_bound();
    makespan_lb_ = instance.makespan_lower_bound();
}

void SuboptimalityMetric::on_step(const StepRecord &step) {
    soc_.on_step(step);
    makespan_.on_step(step);
}

void SuboptimalityMetric::on_run_end(const World &world) {
    soc_.on_run_end(world);
    makespan_.on_run_end(world);
}

std::vector<std::pair<std::string, double>> SuboptimalityMetric::values() const {
    double soc_lb = static_cast<double>(std::max<uint64_t>(1, soc_lb_));
    double ms_lb = static_cast<double>(std::max<uint32_t>(1, makespan_lb_));
    return {{"soc_lb", static_cast<double>(soc_lb_)},
            {"makespan_lb", static_cast<double>(makespan_lb_)},
            {"soc_ratio", static_cast<double>(soc_.sum_of_costs()) / soc_lb},
            {"makespan_ratio", static_cast<double>(makespan_.makespan()) / ms_lb}};
}

// ----------------------------------------------------------------------------
// CongestionMetric
// ----------------------------------------------------------------------------

void CongestionMetric::on_run_start(const Instance &instance, const World &world) {
    (void) world;
    n_ = instance.agents_num();
    steps_ = 0;
    free_cells_ = std::max<uint32_t>(1, instance.grid().map().free_num());
    waits_off_goal_ = 0;
    actions_ = 0;
    blocked_area_sum_ = 0;
}

void CongestionMetric::on_step(const StepRecord &step) {
    steps_ = step.timestep + 1;
    blocked_area_sum_ += step.blocked_goal_area;
    for (uint32_t r = 0; r < n_; r++) {
        actions_++;
        bool stayed = (*step.positions_before)[r] == (*step.positions_after)[r];
        if (stayed && !at_goal_after(step, r)) {
            waits_off_goal_++;
        }
    }
}

std::vector<std::pair<std::string, double>> CongestionMetric::values() const {
    double steps = static_cast<double>(std::max(1u, steps_));
    double acts = static_cast<double>(std::max<uint64_t>(1, actions_));
    double mean_blocked = static_cast<double>(blocked_area_sum_) / steps;
    return {{"wait_prop", static_cast<double>(waits_off_goal_) / acts},
            {"blocked_area_mean", mean_blocked},
            {"blocked_area_frac", mean_blocked / static_cast<double>(free_cells_)}};
}
// ----------------------------------------------------------------------------
// ClassMetric
// ----------------------------------------------------------------------------

void ClassMetric::on_run_start(const Instance &instance, const World &world) {
    (void) world;
    class_of_.assign(instance.agents_num(), 0);
    for (uint32_t c = 0; c < CLASSES; c++) {
        agents_[c] = finished_[c] = waits_[c] = 0;
    }
    for (uint32_t r = 0; r < instance.agents_num(); r++) {
        const uint32_t k = std::min(instance.agents()[r].k, CLASSES - 1);
        class_of_[r] = k;
        agents_[k]++;
    }
    steps_ = 0;
}

void ClassMetric::on_step(const StepRecord &step) {
    steps_ = step.timestep + 1;
    for (uint32_t r = 0; r < class_of_.size(); r++) {
        const uint32_t k = class_of_[r];
        if ((*step.reached_goal)[r]) finished_[k]++;
        bool stayed = (*step.positions_before)[r] == (*step.positions_after)[r];
        if (stayed && !at_goal_after(step, r)) waits_[k]++;
    }
}

std::vector<std::pair<std::string, double>> ClassMetric::values() const {
    std::vector<std::pair<std::string, double>> out;
    const double steps = static_cast<double>(std::max(1u, steps_));
    for (uint32_t c = 0; c < CLASSES; c++) {
        const std::string tag = "_k" + std::to_string(c);
        const double acts = static_cast<double>(agents_[c]) * steps;
        out.emplace_back("agents" + tag, static_cast<double>(agents_[c]));
        out.emplace_back("throughput" + tag, static_cast<double>(finished_[c]) / steps);
        out.emplace_back("wait_prop" + tag,
                         acts > 0 ? static_cast<double>(waits_[c]) / acts : 0.0);
    }
    return out;
}

// ----------------------------------------------------------------------------
// TickTimeMetric
// ----------------------------------------------------------------------------

void TickTimeMetric::on_step(const StepRecord &step) {
    samples_.push_back(step.tick_seconds);
}

std::vector<std::pair<std::string, double>> TickTimeMetric::values() const {
    if (samples_.empty()) {
        return {{"tick_ms_mean", 0.0}, {"tick_ms_p99", 0.0}, {"tick_ms_max", 0.0}};
    }
    double total = std::accumulate(samples_.begin(), samples_.end(), 0.0);
    std::vector<double> sorted(samples_);
    std::sort(sorted.begin(), sorted.end());
    size_t p99 = static_cast<size_t>(static_cast<double>(sorted.size() - 1) * 0.99);
    return {{"tick_ms_mean", total / static_cast<double>(samples_.size()) * 1e3},
            {"tick_ms_p99", sorted[p99] * 1e3},
            {"tick_ms_max", sorted.back() * 1e3}};
}
}// namespace lamapf
