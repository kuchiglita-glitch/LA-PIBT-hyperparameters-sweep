#pragma once

#include <algorithms/epibt/epibt.hpp>
#include <algorithms/hetpibt/hetpibt.hpp>
#include <algorithms/md_pibt/md_pibt.hpp>
#include <algorithms/pibt/pibt.hpp>
#include <algorithms/pp/pp.hpp>
#include <algorithms/sqm/sqm.hpp>

#include <string>

namespace lamapf {
enum class AlgoKind : uint8_t {
    PIBT = 0,
    EPIBT = 1,
    MD_PIBT = 2,
    HET_PIBT = 3,
    PP = 4,
    // the same planners with the changed core: an agent that was pushed
    // and could not make way still gets its own root call (CommonConfig::reroot_failed)
    PIBT_R = 5,
    EPIBT_R = 6,
    MD_PIBT_R = 7,
    // EPIBT_R + S + Q + M (algorithms/sqm)
    SQM = 8,
};

const char *algo_kind_name(AlgoKind kind);
AlgoKind algo_kind_from_string(const std::string &str);

// Planner selection and its parameters. Flags that do not apply to the
// chosen algorithm are ignored.
struct PlannerSpec {
    AlgoKind algo = AlgoKind::EPIBT;
    CommonConfig common;

    // EPIBT
    uint32_t revisit_limit = 3;
    bool revisit_inc_on_backtrack = false;

    // MD-PIBT
    uint32_t max_bump_agents = 4;
    uint32_t max_replan = 1000;
    FindPathMode find_path_mode = FindPathMode::EPIBT;
    ParentSelection soft_fail_parent = ParentSelection::LATEST;
    ParentSelection hard_fail_parent = ParentSelection::LATEST;
    bool queue_as_stack = true;
    bool add_soft_edges = true;
    bool allow_replan_l2h = true;
    bool allow_multiple_hard_fail = false;
    uint64_t attempt_budget_factor = 4;

    bool include_wait_operation = false;
    uint32_t commit_steps = 1;

    bool yield_sideways = true;
    bool repush_accepted = false;

    // SQM: S, Q, M settings (the EPIBT part comes from the fields above)
    SQMConfig sqm;
    // SQM runs with reroot_failed (EPIBT_R) unless --reroot-failed is given
    bool reroot_set = false;

    // HetPIBT
    uint32_t het_base_depth = 0;
    bool het_scale_depth = true;
    bool het_single_blocker = true;
    uint32_t het_candidates = 16;
    uint32_t het_max_chain = 16;

    // PP
    uint32_t pp_max_horizon = 0;
    uint32_t pp_horizon_factor = 4;
    uint32_t pp_restarts = 0;
    uint32_t pp_replan_period = 0;

    [[nodiscard]] PIBTConfig as_pibt() const;
    [[nodiscard]] EPIBTConfig as_epibt() const;
    [[nodiscard]] SQMConfig as_sqm() const;
    [[nodiscard]] MDPIBTConfig as_md() const;
    [[nodiscard]] HetPIBTConfig as_hetpibt() const;
    [[nodiscard]] PPConfig as_pp() const;

    [[nodiscard]] std::string describe() const;
};
}// namespace lamapf
