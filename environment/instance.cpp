#include <environment/instance.hpp>

#include <utils/assert.hpp>

#include <algorithm>
#include <sstream>

namespace lamapf {
const char *task_type_name(TaskType type) {
    return type == TaskType::ONE_SHOT ? "ONE_SHOT" : "LIFELONG";
}

TaskType task_type_from_string(const std::string &str) {
    if (str == "ONE_SHOT" || str == "one_shot" || str == "oneshot") {
        return TaskType::ONE_SHOT;
    }
    if (str == "LIFELONG" || str == "lifelong") {
        return TaskType::LIFELONG;
    }
    FAILED_ASSERT("unknown task type: " + str);
    return TaskType::ONE_SHOT;
}

std::string InstanceConfig::describe() const {
    std::ostringstream out;
    out << motion_model_name(model) << '/' << task_type_name(task)
        << ", conflict=" << conflict_model_name(conflict)
        << ", w=" << horizon;
    if (model == MotionModel::RM) {
        out << ", T_rot=" << rotate_cost;
    }
    if (guidance.enabled()) out << ", " << guidance.describe();
    return out.str();
}

Instance::Instance(Map map, AgentSet agents, InstanceConfig config)
    : grid_(std::move(map)), agents_(std::move(agents)), config_(config) {
    VERIFY(config_.horizon >= 1 && config_.horizon <= MAX_HORIZON,
           "horizon must be in [1, MAX_HORIZON]");

    kin_ = make_kinematics(config_.model, config_.rotate_cost);

    horizon_ = std::max(config_.horizon, kin_->pibt_horizon());
    VERIFY(horizon_ <= MAX_HORIZON, "effective horizon exceeds MAX_HORIZON");

    size_classes_ = agents_.size_classes();
    uint32_t k_max = agents_.max_size_class();

    graphs_.resize(k_max + 1);
    heuristics_.resize(k_max + 1);

    for (uint32_t k: size_classes_) {
        grid_.prepare(k);
        graphs_[k] = std::make_unique<Graph>(grid_, *kin_, k);
        heuristics_[k] = std::make_unique<HeuristicMatrix>(*graphs_[k]);
    }

    if (!config_.guidance.enabled()) {
        return;
    }

    grid_.prepare(0);

    fields_.resize(k_max + 1);
    guided_.resize(k_max + 1);

    std::ostringstream report;
    report << config_.guidance.describe();

    const GuidanceConfig &guidance = config_.guidance;
    for (uint32_t k: size_classes_) {
        fields_[k] = std::make_unique<GuidanceField>(make_guidance_field(grid_, k, guidance));

        const GuidanceStats stats =
                apply_guidance(*graphs_[k], *fields_[k], guidance, k);
        report << "\n  k=" << k << ": " << stats.describe();

        if (graphs_[k]->has_guidance()) {
            guided_[k] = std::make_unique<HeuristicMatrix>(*graphs_[k], true);
        } else {
            report << " -- без штрафов, guidance не активен";
        }
    }
    guidance_report_ = report.str();

    bool any = false;
    for (const auto &matrix: guided_) {
        if (matrix != nullptr) any = true;
    }
    if (!any) guided_.clear();
}

const Graph &Instance::graph(uint32_t k) const {
    VERIFY(k < graphs_.size() && graphs_[k] != nullptr,
           "no graph for size class " + std::to_string(k) +
                   " (no agent of that size in the instance)");
    return *graphs_[k];
}

HeuristicMatrix &Instance::heuristic(uint32_t k) const {
    VERIFY(k < heuristics_.size() && heuristics_[k] != nullptr,
           "no heuristic for size class " + std::to_string(k));
    return *heuristics_[k];
}

HeuristicMatrix &Instance::ranking_heuristic(uint32_t k) const {
    if (k < guided_.size() && guided_[k] != nullptr) {
        return *guided_[k];
    }
    return heuristic(k);
}

const GuidanceField *Instance::guidance_field(uint32_t k) const {
    if (k < fields_.size() && fields_[k] != nullptr) return fields_[k].get();
    return nullptr;
}

void Instance::dump_guidance(const std::string &dir) const {
    if (fields_.empty() || dir.empty()) return;
    for (uint32_t k: size_classes_) {
        const GuidanceField *field = guidance_field(k);
        if (field == nullptr || field->empty()) continue;
        field->dump(dir + "/guidance_k" + std::to_string(k) + ".txt", grid_, k);
    }
}

uint32_t Instance::start_node(uint32_t agent) const {
    const Agent &a = agents_[agent];
    uint32_t node = graph(a.k).node_of(a.start, a.start_dir);
    VERIFY(node != 0,
           "agent " + std::to_string(agent) + " starts outside V^(" +
                   std::to_string(a.k) + ")");
    return node;
}

uint32_t Instance::lower_bound(uint32_t agent) const {
    const Agent &a = agents_[agent];
    return heuristic(a.k).get(start_node(agent), a.goal);
}

uint64_t Instance::sum_of_costs_lower_bound() const {
    uint64_t total = 0;
    for (uint32_t r = 0; r < agents_num(); r++) {
        uint32_t lb = lower_bound(r);
        VERIFY(lb != HeuristicMatrix::UNREACHABLE,
               "agent " + std::to_string(r) + " cannot reach its goal");
        total += lb;
    }
    return total;
}

uint32_t Instance::makespan_lower_bound() const {
    uint32_t best = 0;
    for (uint32_t r = 0; r < agents_num(); r++) {
        uint32_t lb = lower_bound(r);
        VERIFY(lb != HeuristicMatrix::UNREACHABLE,
               "agent " + std::to_string(r) + " cannot reach its goal");
        best = std::max(best, lb);
    }
    return best;
}

void Instance::warmup_heuristics(uint32_t threads) const {
    for (uint32_t k: size_classes_) {
        std::vector<uint32_t> targets;
        for (uint32_t r = 0; r < agents_num(); r++) {
            if (agents_[r].k == k) {
                targets.push_back(agents_[r].goal);
            }
        }
        std::sort(targets.begin(), targets.end());
        targets.erase(std::unique(targets.begin(), targets.end()), targets.end());
        heuristic(k).prepare(targets, threads);
        if (k < guided_.size() && guided_[k] != nullptr) {
            guided_[k]->prepare(targets, threads);
        }
    }
}

void Instance::prune_heuristics(const std::vector<uint32_t> &goals) const {
    VERIFY(goals.size() == agents_num(), "expected one current goal per agent");
    for (uint32_t k: size_classes_) {
        std::vector<uint32_t> keep;
        for (uint32_t r = 0; r < agents_num(); r++) {
            if (agents_[r].k == k) keep.push_back(goals[r]);
        }
        heuristic(k).retain(keep);
        if (k < guided_.size() && guided_[k] != nullptr) {
            guided_[k]->retain(keep);
        }
    }
}

std::string Instance::describe() const {
    std::ostringstream out;
    out << "Instance{" << grid_.rows() << 'x' << grid_.cols()
        << ", free=" << grid_.map().free_num()
        << ", agents=" << agents_num()
        << ", " << config_.describe()
        << ", w_eff=" << horizon_
        << ", k in {";
    for (uint32_t i = 0; i < size_classes_.size(); i++) {
        if (i) out << ',';
        out << size_classes_[i];
    }
    out << "}, rho=" << agents_.size_ratio()
        << ", occ=" << agents_.occupancy(grid_) << "}";
    return out.str();
}

std::unique_ptr<Instance> Instance::from_files(const std::string &map_path,
                                               const std::string &scen_path,
                                               InstanceConfig config,
                                               const AgentSet::ScenFormat &format) {
    Map map = Map::from_file(map_path);
    Grid probe(map);
    AgentSet agents = AgentSet::from_scen(scen_path, probe, format);
    return std::make_unique<Instance>(std::move(map), std::move(agents), config);
}
}// namespace lamapf