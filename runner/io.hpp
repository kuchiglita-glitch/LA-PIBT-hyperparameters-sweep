#pragma once

#include <environment/instance.hpp>
#include <environment/world.hpp>
#include <metrics/base.hpp>
#include <runner/config.hpp>

#include <fstream>
#include <string>
#include <vector>

namespace lamapf {

// Writes meta.json; with trajectories also map.json, agents.json, trajectories.jsonl.
class Recorder {
public:
    Recorder() = default;
    ~Recorder();

    void open(const std::string &dir, bool record_trajectories);

    [[nodiscard]] bool enabled() const { return enabled_; }

    void write_map(const Instance &instance);
    void write_agents(const Instance &instance);
    void on_step(const StepRecord &step, const Instance &instance);
    void write_meta(const ExperimentConfig &config, const Instance &instance,
                    const std::vector<std::pair<std::string, double>> &metrics,
                    const std::string &planner_stats, const std::string &push_stats,
                    double wall_seconds,
                    bool solved, uint32_t steps);

    static void append_csv(const std::string &path,
                           const std::vector<std::pair<std::string, std::string>> &row);

private:
    bool enabled_ = false;
    bool trajectories_ = false;
    std::string dir_;
    std::ofstream traj_;
};
}// namespace lamapf
