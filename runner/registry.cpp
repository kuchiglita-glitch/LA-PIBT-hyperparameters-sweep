#include <runner/registry.hpp>

#include <algorithms/epibt/epibt.hpp>
#include <algorithms/hetpibt/hetpibt.hpp>
#include <algorithms/md_pibt/md_pibt.hpp>
#include <algorithms/pibt/pibt.hpp>
#include <algorithms/pp/pp.hpp>
#include <algorithms/sqm/sqm.hpp>
#include <utils/assert.hpp>

namespace lamapf {
std::unique_ptr<Planner> make_planner(const Instance &instance,
                                      const ExperimentConfig &config) {
    PlannerSpec spec = config.planner;
    spec.common.seed = config.seed;
    return make_planner(instance, spec);
}

std::unique_ptr<Planner> make_planner(const Instance &instance,
                                      const PlannerSpec &spec) {
    switch (spec.algo) {
        case AlgoKind::PIBT:
        case AlgoKind::PIBT_R:
            return std::make_unique<PIBTPlanner>(instance, spec.as_pibt());
        case AlgoKind::EPIBT:
        case AlgoKind::EPIBT_R:
            return std::make_unique<EPIBTPlanner>(instance, spec.as_epibt());
        case AlgoKind::MD_PIBT:
        case AlgoKind::MD_PIBT_R:
            return std::make_unique<MDPIBTPlanner>(instance, spec.as_md());
        case AlgoKind::SQM:
            return std::make_unique<SQMPlanner>(instance, spec.as_sqm());
        case AlgoKind::HET_PIBT:
            return std::make_unique<HetPIBTPlanner>(instance, spec.as_hetpibt());
        case AlgoKind::PP:
            return std::make_unique<PPPlanner>(instance, spec.as_pp());
    }
    FAILED_ASSERT("unknown algorithm");
    return nullptr;
}

std::vector<std::string> available_planners() {
    return {"PIBT", "EPIBT", "MD_PIBT", "HET_PIBT", "PP", "PIBT_R", "EPIBT_R", "MD_PIBT_R", "SQM"};
}
}// namespace lamapf
