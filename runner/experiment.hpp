#pragma once

#include <algorithms/common/push_log.hpp>
#include <runner/config.hpp>

#include <string>
#include <utility>
#include <vector>

namespace lamapf {
struct RunResult {
    TaskType task = TaskType::ONE_SHOT;
    bool solved = false;
    uint32_t steps = 0;
    uint32_t agents = 0;
    uint64_t finished_tasks = 0;
    uint32_t timeouts = 0;
    double wall_seconds = 0.0;

    std::vector<std::pair<std::string, double>> metrics;
    std::string metrics_text;
    std::string planner_stats;
    std::string push_stats;// JSON object, empty if the planner does not track pushes
    std::string instance_description;

    [[nodiscard]] double metric(const std::string &name) const;

    [[nodiscard]] std::vector<std::pair<std::string, std::string>> csv_row(
            const ExperimentConfig &config) const;

    [[nodiscard]] std::string summary() const;
};

// failed pushes and streaks of failed pushes per pusher class, as a JSON object
std::string push_stats_json(const PushLog &log);

RunResult run_experiment(const ExperimentConfig &config);
}// namespace lamapf
