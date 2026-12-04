#pragma once

#include <environment/instance.hpp>
#include <environment/robot.hpp>
#include <runner/planner_spec.hpp>

#include <string>
#include <vector>

namespace lamapf {

// Everything that defines one run: instance, planner, execution, output.
struct ExperimentConfig {
    std::string map_path;
    std::string scen_path;
    std::string goals_path;
    uint32_t num_agents = 0;
    uint32_t default_k = 0;
    AgentSet::SizeColumn size_column = AgentSet::SizeColumn::SIDE_LENGTH;
    AgentSet::EvenSidePolicy even_policy = AgentSet::EvenSidePolicy::REJECT;

    MotionModel model = MotionModel::PM;
    TaskType task = TaskType::ONE_SHOT;
    ConflictModel conflict = ConflictModel::VERTEX_EDGE;
    uint32_t rotate_cost = 1;
    uint32_t horizon = 3;

    // ---- guidance ----
    GuidanceConfig guidance;
    bool dump_guidance = false;

    PlannerSpec planner;

    uint32_t max_steps = 0;
    uint32_t steps_multiplier = 10;
    uint32_t step_budget_ms = 1000;
    uint32_t prune_heuristics_every = 0; // 0 disables periodic eviction
    uint64_t seed = 0;
    bool stop_when_solved = true;

    std::string output_dir;
    bool record_trajectories = false;
    bool extra_metrics = false;
    // ticks between throughput checkpoints in meta.json
    uint32_t window = 1000;
    bool verbose = true;

    [[nodiscard]] std::string resolved_output_dir() const;

    [[nodiscard]] InstanceConfig instance_config() const;
    [[nodiscard]] AgentSet::ScenFormat scen_format() const;
    [[nodiscard]] std::string describe() const;

    static ExperimentConfig from_args(int argc, char **argv);
    static std::string usage();
};

void apply_option(ExperimentConfig &config, const std::string &key,
                  const std::string &value);
}// namespace lamapf