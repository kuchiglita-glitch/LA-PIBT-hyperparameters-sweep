#include <runner/planner_spec.hpp>

#include <utils/assert.hpp>

namespace lamapf {
const char *algo_kind_name(AlgoKind kind) {
    switch (kind) {
        case AlgoKind::PIBT: return "PIBT";
        case AlgoKind::EPIBT: return "EPIBT";
        case AlgoKind::MD_PIBT: return "MD_PIBT";
        case AlgoKind::HET_PIBT: return "HET_PIBT";
        case AlgoKind::PP: return "PP";
        case AlgoKind::PIBT_R: return "PIBT_R";
        case AlgoKind::EPIBT_R: return "EPIBT_R";
        case AlgoKind::MD_PIBT_R: return "MD_PIBT_R";
        case AlgoKind::SQM: return "SQM";
    }
    return "EPIBT";
}

AlgoKind algo_kind_from_string(const std::string &str) {
    if (str == "PIBT" || str == "pibt") return AlgoKind::PIBT;
    if (str == "EPIBT" || str == "epibt") return AlgoKind::EPIBT;
    if (str == "MD_PIBT" || str == "MD-PIBT" || str == "md_pibt" ||
        str == "md-pibt") {
        return AlgoKind::MD_PIBT;
    }
    if (str == "HET_PIBT" || str == "HetPIBT" || str == "HET-PIBT" ||
        str == "hetpibt" || str == "het_pibt" || str == "het-pibt") {
        return AlgoKind::HET_PIBT;
    }
    if (str == "PP" || str == "pp") return AlgoKind::PP;
    if (str == "PIBT_R" || str == "PIBT-R" || str == "pibt_r" || str == "pibt-r") return AlgoKind::PIBT_R;
    if (str == "EPIBT_R" || str == "EPIBT-R" || str == "epibt_r" || str == "epibt-r") return AlgoKind::EPIBT_R;
    if (str == "MD_PIBT_R" || str == "MD-PIBT-R" || str == "md_pibt_r" || str == "md-pibt-r") {
        return AlgoKind::MD_PIBT_R;
    }
    if (str == "SQM" || str == "sqm") return AlgoKind::SQM;
    FAILED_ASSERT("unknown algorithm: " + str +
                  " (PIBT, EPIBT, MD_PIBT, HET_PIBT, PP, PIBT_R, EPIBT_R, MD_PIBT_R, SQM)");
    return AlgoKind::EPIBT;
}

PIBTConfig PlannerSpec::as_pibt() const {
    PIBTConfig cfg;
    cfg.common = common;
    if (algo == AlgoKind::PIBT_R) cfg.common.reroot_failed = true;
    cfg.yield_sideways = yield_sideways;
    return cfg;
}

EPIBTConfig PlannerSpec::as_epibt() const {
    EPIBTConfig cfg;
    cfg.common = common;
    if (algo == AlgoKind::EPIBT_R) cfg.common.reroot_failed = true;
    cfg.revisit_limit = revisit_limit;
    cfg.revisit_inc_on_backtrack = revisit_inc_on_backtrack;
    cfg.include_wait_operation = include_wait_operation;
    cfg.commit_steps = commit_steps;
    cfg.yield_sideways = yield_sideways;
    cfg.repush_accepted = repush_accepted;
    return cfg;
}

SQMConfig PlannerSpec::as_sqm() const {
    SQMConfig cfg = sqm;
    cfg.common = common;
    if (!reroot_set) cfg.common.reroot_failed = true;
    cfg.revisit_limit = revisit_limit;
    cfg.revisit_inc_on_backtrack = revisit_inc_on_backtrack;
    cfg.include_wait_operation = include_wait_operation;
    cfg.commit_steps = commit_steps;
    cfg.yield_sideways = yield_sideways;
    cfg.repush_accepted = repush_accepted;
    return cfg;
}

MDPIBTConfig PlannerSpec::as_md() const {
    MDPIBTConfig cfg;
    cfg.common = common;
    if (algo == AlgoKind::MD_PIBT_R) cfg.common.reroot_failed = true;
    cfg.max_bump_agents = max_bump_agents;
    cfg.max_replan = max_replan;
    cfg.find_path_mode = find_path_mode;
    cfg.soft_fail_parent = soft_fail_parent;
    cfg.hard_fail_parent = hard_fail_parent;
    cfg.queue_as_stack = queue_as_stack;
    cfg.add_soft_edges = add_soft_edges;
    cfg.allow_replan_l2h = allow_replan_l2h;
    cfg.allow_multiple_hard_fail = allow_multiple_hard_fail;
    cfg.attempt_budget_factor = attempt_budget_factor;
    cfg.include_wait_operation = include_wait_operation || true;
    cfg.commit_steps = commit_steps;
    return cfg;
}

HetPIBTConfig PlannerSpec::as_hetpibt() const {
    HetPIBTConfig cfg;
    cfg.common = common;
    cfg.base_depth = het_base_depth;
    cfg.scale_depth_by_size = het_scale_depth;
    cfg.single_blocker_only = het_single_blocker;
    cfg.max_blockers = max_bump_agents;
    cfg.max_candidates = het_candidates;
    cfg.max_chain = het_max_chain;
    cfg.attempt_budget_factor = attempt_budget_factor;
    return cfg;
}

PPConfig PlannerSpec::as_pp() const {
    PPConfig cfg;
    cfg.common = common;
    cfg.max_horizon = pp_max_horizon;
    cfg.horizon_factor = pp_horizon_factor;
    cfg.restarts = pp_restarts;
    cfg.replan_period = pp_replan_period;
    return cfg;
}

std::string PlannerSpec::describe() const {
    switch (algo) {
        case AlgoKind::PIBT: return as_pibt().describe();
        case AlgoKind::EPIBT: return as_epibt().describe();
        case AlgoKind::MD_PIBT: return as_md().describe();
        case AlgoKind::HET_PIBT: return as_hetpibt().describe();
        case AlgoKind::PP: return as_pp().describe();
        case AlgoKind::PIBT_R: return as_pibt().describe();
        case AlgoKind::EPIBT_R: return as_epibt().describe();
        case AlgoKind::MD_PIBT_R: return as_md().describe();
        case AlgoKind::SQM: return as_sqm().describe();
    }
    return {};
}
}// namespace lamapf
