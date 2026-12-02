#include <runner/io.hpp>

#include <utils/assert.hpp>

#include <filesystem>
#include <iomanip>
#include <sstream>

namespace lamapf {
namespace {
std::string json_escape(const std::string &text) {
    std::string out;
    for (char c: text) {
        if (c == '"' || c == '\\') {
            out += '\\';
            out += c;
        } else if (c == '\n') {
            out += "\\n";
        } else {
            out += c;
        }
    }
    return out;
}
}// namespace

Recorder::~Recorder() {
    if (traj_.is_open()) {
        traj_.close();
    }
}

void Recorder::open(const std::string &dir, bool record_trajectories) {
    if (dir.empty()) {
        enabled_ = false;
        return;
    }
    std::filesystem::create_directories(dir);
    dir_ = dir;
    enabled_ = true;
    trajectories_ = record_trajectories;

    if (trajectories_) {
        traj_.open(dir_ + "/trajectories.jsonl");
        VERIFY(traj_.is_open(), "cannot open " + dir_ + "/trajectories.jsonl");
    }
}

void Recorder::write_map(const Instance &instance) {
    if (!enabled_) return;

    const Grid &grid = instance.grid();
    std::ofstream out(dir_ + "/map.json");
    VERIFY(out.is_open(), "cannot write map.json");

    out << "{\n  \"rows\": " << grid.rows() << ",\n  \"cols\": " << grid.cols()
        << ",\n  \"layout\": [\n";
    for (uint32_t r = 0; r < grid.rows(); r++) {
        out << "    \"";
        for (uint32_t c = 0; c < grid.cols(); c++) {
            uint32_t pos = grid.to_pos(static_cast<int32_t>(r), static_cast<int32_t>(c));
            out << (grid.map().is_free(pos) ? '.' : '@');
        }
        out << '"' << (r + 1 == grid.rows() ? "" : ",") << '\n';
    }
    out << "  ],\n";

    out << "  \"free_by_k\": {\n";
    const auto &classes = instance.size_classes();
    for (uint32_t i = 0; i < classes.size(); i++) {
        uint32_t k = classes[i];
        out << "    \"" << k << "\": [\n";
        for (uint32_t r = 0; r < grid.rows(); r++) {
            out << "      \"";
            for (uint32_t c = 0; c < grid.cols(); c++) {
                uint32_t pos = grid.to_pos(static_cast<int32_t>(r), static_cast<int32_t>(c));
                out << (grid.is_free(pos, k) ? '.' : '@');
            }
            out << '"' << (r + 1 == grid.rows() ? "" : ",") << '\n';
        }
        out << "    ]" << (i + 1 == classes.size() ? "" : ",") << '\n';
    }
    out << "  }\n}\n";
}

void Recorder::write_agents(const Instance &instance) {
    if (!enabled_) return;

    const Grid &grid = instance.grid();
    std::ofstream out(dir_ + "/agents.json");
    VERIFY(out.is_open(), "cannot write agents.json");

    out << "[\n";
    for (uint32_t r = 0; r < instance.agents_num(); r++) {
        const Agent &a = instance.agents()[r];
        out << "  {\"id\": " << r << ", \"k\": " << a.k
            << ", \"side\": " << a.side()
            << ", \"start\": [" << grid.row_of(a.start) << ", " << grid.col_of(a.start)
            << "], \"goal\": [" << grid.row_of(a.goal) << ", " << grid.col_of(a.goal)
            << "], \"dir\": " << static_cast<uint32_t>(a.start_dir) << "}"
            << (r + 1 == instance.agents_num() ? "" : ",") << '\n';
    }
    out << "]\n";
}

void Recorder::on_step(const StepRecord &step, const Instance &instance) {
    if (!enabled_ || !trajectories_) return;

    const Grid &grid = instance.grid();
    traj_ << "{\"t\": " << step.timestep << ", \"pos\": [";
    const auto &pos = *step.positions_after;
    for (uint32_t r = 0; r < pos.size(); r++) {
        if (r) traj_ << ", ";
        traj_ << '[' << grid.row_of(pos[r]) << ", " << grid.col_of(pos[r]) << ']';
    }
    traj_ << ']';
    if (step.goals != nullptr) {
        // goals in force during this tick (before reassignment)
        traj_ << ", \"goal\": [";
        const auto &goals = *step.goals;
        for (uint32_t r = 0; r < goals.size(); r++) {
            if (r) traj_ << ", ";
            traj_ << '[' << grid.row_of(goals[r]) << ", " << grid.col_of(goals[r]) << ']';
        }
        traj_ << ']';
    }
    traj_ << ", \"act\": \"";
    for (ActionType a: *step.actions) {
        traj_ << action_to_char(a);
    }
    traj_ << "\", \"plan_ms\": " << std::fixed << std::setprecision(3)
          << step.plan_seconds * 1e3
          << ", \"blocked_area\": " << step.blocked_goal_area << "}\n";
}

void Recorder::write_meta(const ExperimentConfig &config, const Instance &instance,
                          const std::vector<std::pair<std::string, double>> &metrics,
                          const std::string &planner_stats, const std::string &push_stats,
                          double wall_seconds,
                          bool solved, uint32_t steps) {
    if (!enabled_) return;

    std::ofstream out(dir_ + "/meta.json");
    VERIFY(out.is_open(), "cannot write meta.json");

    out << std::fixed << std::setprecision(6);
    out << "{\n";
    out << "  \"config\": \"" << json_escape(config.describe()) << "\",\n";
    out << "  \"instance\": \"" << json_escape(instance.describe()) << "\",\n";
    out << "  \"map\": \"" << json_escape(config.map_path) << "\",\n";
    out << "  \"scen\": \"" << json_escape(config.scen_path) << "\",\n";
    out << "  \"model\": \"" << motion_model_name(config.model) << "\",\n";
    out << "  \"task\": \"" << task_type_name(config.task) << "\",\n";
    out << "  \"algo\": \"" << algo_kind_name(config.planner.algo) << "\",\n";
    out << "  \"guidance\": \"" << guidance_kind_name(config.guidance.kind) << "\",\n";
    out << "  \"guidance_active\": " << (instance.has_guidance() ? "true" : "false")
        << ",\n";
    out << "  \"guidance_report\": \"" << json_escape(instance.guidance_report())
        << "\",\n";
    out << "  \"agents\": " << instance.agents_num() << ",\n";
    out << "  \"horizon\": " << instance.horizon() << ",\n";
    out << "  \"seed\": " << config.seed << ",\n";
    out << "  \"solved\": " << (solved ? "true" : "false") << ",\n";
    out << "  \"steps\": " << steps << ",\n";
    out << "  \"wall_seconds\": " << wall_seconds << ",\n";
    out << "  \"planner_stats\": \"" << json_escape(planner_stats) << "\",\n";
    if (!push_stats.empty()) out << "  \"push_stats\": " << push_stats << ",\n";
    out << "  \"metrics\": {\n";
    for (uint32_t i = 0; i < metrics.size(); i++) {
        out << "    \"" << metrics[i].first << "\": " << metrics[i].second
            << (i + 1 == metrics.size() ? "" : ",") << '\n';
    }
    out << "  }\n}\n";
}

void Recorder::append_csv(const std::string &path,
                          const std::vector<std::pair<std::string, std::string>> &row) {
    if (path.empty()) return;

    std::filesystem::path file(path);
    if (file.has_parent_path()) {
        std::filesystem::create_directories(file.parent_path());
    }

    bool exists = std::filesystem::exists(file) &&
                  std::filesystem::file_size(file) > 0;

    std::ofstream out(path, std::ios::app);
    VERIFY(out.is_open(), "cannot append to " + path);

    if (!exists) {
        for (uint32_t i = 0; i < row.size(); i++) {
            if (i) out << ',';
            out << row[i].first;
        }
        out << '\n';
    }
    for (uint32_t i = 0; i < row.size(); i++) {
        if (i) out << ',';
        out << row[i].second;
    }
    out << '\n';
}
}// namespace lamapf
