#include <runner/experiment.hpp>

#include <benchmarks/loader.hpp>
#include <metrics/base.hpp>
#include <runner/executor.hpp>
#include <runner/io.hpp>
#include <runner/registry.hpp>
#include <utils/assert.hpp>

#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <limits>
#include <memory>

namespace lamapf {
double RunResult::metric(const std::string &name) const {
    for (const auto &pair: metrics) {
        if (pair.first == name) return pair.second;
    }
    return std::numeric_limits<double>::quiet_NaN();
}

std::vector<std::pair<std::string, std::string>> RunResult::csv_row(
        const ExperimentConfig &config) const {
    auto num = [](double value) {
        std::ostringstream out;
        out << std::setprecision(6) << value;
        return out.str();
    };

    std::vector<std::pair<std::string, std::string>> row;
    row.emplace_back("map", config.map_path);
    row.emplace_back("scen", config.scen_path);
    row.emplace_back("model", motion_model_name(config.model));
    row.emplace_back("task", task_type_name(config.task));
    row.emplace_back("algo", algo_kind_name(config.planner.algo));
    row.emplace_back("priority", priority_rule_name(config.planner.common.priority));
    row.emplace_back("horizon", std::to_string(config.horizon));
    row.emplace_back("bump", std::to_string(config.planner.max_bump_agents));
    row.emplace_back("revisit", std::to_string(config.planner.revisit_limit));
    row.emplace_back("commit", std::to_string(config.planner.commit_steps));
    row.emplace_back("size_scaling", size_scaling_name(config.planner.common.size_scaling));
    row.emplace_back("guidance", guidance_kind_name(config.guidance.kind));
    row.emplace_back("guidance_pattern",
                     config.guidance.enabled()
                             ? guidance_pattern_name(config.guidance.pattern)
                             : "-");
    row.emplace_back("guidance_perp", std::to_string(config.guidance.perp_penalty));
    row.emplace_back("guidance_opp", std::to_string(config.guidance.opp_penalty));
    row.emplace_back("budget_ms", std::to_string(config.step_budget_ms));
    row.emplace_back("seed", std::to_string(config.seed));
    row.emplace_back("agents", std::to_string(agents));
    row.emplace_back("solved", solved ? "1" : "0");
    row.emplace_back("steps", std::to_string(steps));
    row.emplace_back("finished_tasks", std::to_string(finished_tasks));
    row.emplace_back("timeouts", std::to_string(timeouts));
    row.emplace_back("wall_seconds", num(wall_seconds));
    for (const auto &pair: metrics) {
        row.emplace_back(pair.first, num(pair.second));
    }
    return row;
}

std::string RunResult::summary() const {
    std::ostringstream out;
    if (task == TaskType::LIFELONG) {
        out << finished_tasks << " tasks in " << steps << " steps";
    } else {
        out << (solved ? "solved" : "not solved") << " in " << steps << " steps";
    }
    if (timeouts > 0) out << ", " << timeouts << " planner timeouts";
    out << ", " << std::fixed << std::setprecision(2) << wall_seconds << " s wall";
    return out.str();
}

std::string push_stats_json(const PushLog &log) {
    const PushLog::Summary sum = log.summary();
    std::ostringstream out;
    out << "{\"failed_pushes\": " << sum.failed_pushes << ", \"failed_pairs\": " << sum.failed_pairs
        << ", \"repeated_pairs\": " << sum.repeated_pairs << ", \"max_streak\": " << sum.max_streak
        << ", \"streaks\": {";
    bool first_k = true;
    for (const auto &by_k: sum.streaks) {
        out << (first_k ? "" : ", ") << "\"k" << by_k.first << "\": {";
        first_k = false;
        bool first = true;
        for (const auto &len: by_k.second) {
            out << (first ? "" : ", ") << '"' << len.first << "\": " << len.second;
            first = false;
        }
        out << '}';
    }
    out << "}}";
    return out.str();
}

RunResult run_experiment(const ExperimentConfig &config) {
    std::unique_ptr<Instance> owned = load_instance_or_die(
            config.map_path, config.scen_path, config.instance_config(), config.scen_format());
    const Instance &instance = *owned;

    if (config.verbose) {
        std::cout << instance.describe() << '\n';
        if (!instance.guidance_report().empty()) {
            std::cout << instance.guidance_report() << '\n';
        }
        if (config.guidance.enabled() && !instance.has_guidance()) {
            std::cout << "! guidance=" << guidance_kind_name(config.guidance.kind)
                      << " не дал ни одного штрафа: прогон эквивалентен "
                         "guidance=none\n";
        }
    }

    instance.warmup_heuristics();

    Scenario scenario =
            config.goals_path.empty()
                    ? Scenario::random(instance, config.seed)
                    : Scenario::from_file(config.goals_path, instance);

    std::unique_ptr<Planner> planner = make_planner(instance, config);

    MetricSet metrics = make_default_metrics(config.window);
    if (config.extra_metrics) add_extra_metrics(metrics);
    metrics.keep_applicable(config.task);

    Recorder recorder;
    recorder.open(config.resolved_output_dir(), config.record_trajectories);
    if (recorder.enabled()) {
        // map and agents are only needed to replay trajectories
        if (config.record_trajectories) {
            recorder.write_map(instance);
            recorder.write_agents(instance);
        }
        if (config.dump_guidance) {
            instance.dump_guidance(config.resolved_output_dir());
        }
    }

    std::unique_ptr<Executor> executor =
            make_executor(instance, *planner, scenario, config);
    Executor::Result raw = executor->run(&metrics, &recorder);

    RunResult result;
    result.task = config.task;
    result.solved = raw.solved;
    result.steps = raw.steps;
    result.agents = instance.agents_num();
    result.finished_tasks = raw.finished_tasks;
    result.timeouts = raw.timeouts;
    result.wall_seconds = raw.wall_seconds;
    result.metrics = metrics.values();
    result.planner_stats = planner->stats_string();
    if (planner->push_log() != nullptr) result.push_stats = push_stats_json(*planner->push_log());
    result.metrics_text = metrics.to_string();
    result.instance_description = instance.describe();

    if (recorder.enabled()) {
        recorder.write_meta(config, instance, result.metrics, result.planner_stats,
                            result.push_stats, result.wall_seconds, result.solved, result.steps);
    }

    return result;
}
}// namespace lamapf
