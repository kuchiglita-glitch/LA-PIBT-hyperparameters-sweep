#pragma once

#include <environment/collision.hpp>
#include <environment/graph.hpp>
#include <environment/grid.hpp>
#include <environment/guidance.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/kinematics.hpp>
#include <environment/robot.hpp>

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace lamapf {
enum class TaskType : uint8_t {
    ONE_SHOT = 0,
    LIFELONG = 1,
};

const char *task_type_name(TaskType type);
TaskType task_type_from_string(const std::string &str);

struct InstanceConfig {
    MotionModel model = MotionModel::PM;
    TaskType task = TaskType::ONE_SHOT;
    ConflictModel conflict = ConflictModel::VERTEX_EDGE;

    uint32_t rotate_cost = 1;

    uint32_t horizon = 1;

    GuidanceConfig guidance;

    [[nodiscard]] std::string describe() const;
};

// Problem instance plus everything derived from it: eroded grid, kinematics,
// and one Graph + HeuristicMatrix per size class present in the instance.
// Non-movable on purpose: the graphs hold pointers into this object.
class Instance {
public:
    Instance(Map map, AgentSet agents, InstanceConfig config);

    Instance(const Instance &) = delete;
    Instance &operator=(const Instance &) = delete;
    Instance(Instance &&) = delete;
    Instance &operator=(Instance &&) = delete;

    [[nodiscard]] const Grid &grid() const { return grid_; }
    [[nodiscard]] const Kinematics &kinematics() const { return *kin_; }
    [[nodiscard]] const AgentSet &agents() const { return agents_; }
    [[nodiscard]] const InstanceConfig &config() const { return config_; }

    [[nodiscard]] uint32_t agents_num() const { return agents_.size(); }
    [[nodiscard]] MotionModel model() const { return config_.model; }
    [[nodiscard]] TaskType task() const { return config_.task; }
    [[nodiscard]] ConflictModel conflict_model() const { return config_.conflict; }

    [[nodiscard]] uint32_t horizon() const { return horizon_; }

    [[nodiscard]] const Graph &graph(uint32_t k) const;
    [[nodiscard]] const Graph &graph_of_agent(uint32_t agent) const {
        return graph(agents_[agent].k);
    }

    [[nodiscard]] HeuristicMatrix &heuristic(uint32_t k) const;
    [[nodiscard]] HeuristicMatrix &heuristic_of_agent(uint32_t agent) const {
        return heuristic(agents_[agent].k);
    }

    [[nodiscard]] HeuristicMatrix &ranking_heuristic(uint32_t k) const;
    [[nodiscard]] HeuristicMatrix &ranking_heuristic_of_agent(uint32_t agent) const {
        return ranking_heuristic(agents_[agent].k);
    }

    [[nodiscard]] const GuidanceConfig &guidance() const { return config_.guidance; }
    [[nodiscard]] bool has_guidance() const { return !guided_.empty(); }

    [[nodiscard]] const GuidanceField *guidance_field(uint32_t k) const;
    [[nodiscard]] const std::string &guidance_report() const { return guidance_report_; }

    void dump_guidance(const std::string &dir) const;

    [[nodiscard]] const std::vector<uint32_t> &size_classes() const { return size_classes_; }

    [[nodiscard]] uint32_t start_node(uint32_t agent) const;

    [[nodiscard]] uint32_t lower_bound(uint32_t agent) const;
    [[nodiscard]] uint64_t sum_of_costs_lower_bound() const;
    [[nodiscard]] uint32_t makespan_lower_bound() const;

    void warmup_heuristics(uint32_t threads = 0) const;

    // Keep only current goals, separately for each size class.
    // Requires a quiescent heuristic cache (no concurrent readers).
    void prune_heuristics(const std::vector<uint32_t> &goals) const;

    [[nodiscard]] AgentSet::Validation validate() const { return agents_.validate(grid_); }

    [[nodiscard]] std::string describe() const;

    static std::unique_ptr<Instance> from_files(const std::string &map_path,
                                                const std::string &scen_path,
                                                InstanceConfig config,
                                                const AgentSet::ScenFormat &format);

private:
    Grid grid_;
    AgentSet agents_;
    InstanceConfig config_;
    std::unique_ptr<Kinematics> kin_;
    uint32_t horizon_ = 1;

    std::vector<uint32_t> size_classes_;
    std::vector<std::unique_ptr<Graph>> graphs_;
    std::vector<std::unique_ptr<HeuristicMatrix>> heuristics_;
    std::vector<std::unique_ptr<HeuristicMatrix>> guided_;
    std::vector<std::unique_ptr<GuidanceField>> fields_;
    std::string guidance_report_;
};
}// namespace lamapf