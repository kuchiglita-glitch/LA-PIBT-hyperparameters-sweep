#include <runner/experiment.hpp>
#include <runner/io.hpp>

#include <iostream>
#include <string>

using namespace lamapf;

int main(int argc, char **argv) {
    ExperimentConfig config = ExperimentConfig::from_args(argc, argv);

    std::string csv_path;
    for (int i = 1; i < argc; i++) {
        std::string arg = argv[i];
        if (arg.rfind("--csv=", 0) == 0) csv_path = arg.substr(6);
    }

    std::cout << config.describe() << "\n\n";

    RunResult result = run_experiment(config);

    std::cout << result.summary() << "\n\n" << result.metrics_text << '\n';
    if (!result.planner_stats.empty()) {
        std::cout << "planner: " << result.planner_stats << '\n';
    }

    if (!csv_path.empty()) {
        Recorder::append_csv(csv_path, result.csv_row(config));
    }

    return (config.task == TaskType::ONE_SHOT && !result.solved) ? 1 : 0;
}
