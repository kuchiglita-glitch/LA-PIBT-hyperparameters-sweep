// Small instances behind the theory of the paper (part II): what the lemmas predict and
// where they break. Every check is an exact expectation, positive or negative.
//   II.2  Lemma 3: k = 0, commit = w, the top agent gets its next cell within w ticks
//   II.5  Lemma 15: k = 1, w >= E = 2k+2, the papers' push succeeds (within w ticks)
//   II.5  Lemma 16: k = 1, w < E, the papers' EPIBT freezes the pushed agent forever;
//         EPIBT_R lets it leave (its goal is elsewhere)
//   II.4  Counterexample 14: L-shaped corridor, B (3x3) parked at its goal in the corner,
//         w < E: EPIBT, EPIBT_R and RB1Q3 all deadlock; w = E: all pass
//   II.4  Counterexample 12: corridor of width 6, A 5x5, two 1x1 at their goals across
//         the corridor: every single-push variant deadlocks (any forward move of A hits
//         both); with --multi-push A gets through
//   Graded request (--yield-graded) resolves counterexample 14 at w = 3 (lemma 17)
//   --repush-accepted (hit_k <- 0 on success, as in the paper) keeps counterexample 12 as is
//   Counterexample 12h (homogeneous): A (3x3) leaves a corridor of width 3 into a room, two
//         3x3 at their goals stand across the exit; only --multi-push-same gets A through
#include <runner/planner_spec.hpp>
#include <runner/registry.hpp>
#include <environment/instance.hpp>
#include <environment/world.hpp>

#include <cassert>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace lamapf;

namespace {
Map make_map(const std::vector<std::string> &rows) {
    std::ostringstream text;
    text << "type octile\nheight " << rows.size() << "\nwidth " << rows[0].size() << "\nmap\n";
    for (const auto &r: rows) text << r << '\n';
    std::istringstream input(text.str());
    Map map;
    input >> map;
    return map;
}

std::vector<std::string> empty_rows(uint32_t rows, uint32_t cols) {
    return std::vector<std::string>(rows, std::string(cols, '.'));
}

struct Spec {
    uint32_t k;
    int32_t row, col, goal_row, goal_col;
    uint8_t dir;// 0 E, 1 S, 2 W, 3 N
};

enum Variant { PAPER, REROOT, RB1Q3, SAFE, GRADED, MULTI, FULL, SAME };

const char *variant_name(Variant v) {
    switch (v) {
        case PAPER: return "EPIBT";
        case REROOT: return "EPIBT_R";
        case RB1Q3: return "RB1Q3";
        case SAFE: return "RB1Q3*";
        case GRADED: return "RB1Q3*+Q+";
        case MULTI: return "RB1Q3*+Q++MP";
        case SAME: return "SQM+ +multi-push-same";
        default: return "SQM+gate+escape+hold";
    }
}

// step at which agent 0 is at its goal (0 = never within max_steps)
uint32_t run(const std::vector<std::string> &rows, const std::vector<Spec> &specs, Variant v,
             uint32_t w, uint32_t commit, uint32_t max_steps, bool repush = false) {
    Map map = make_map(rows);
    AgentSet agents;
    for (const Spec &s: specs) {
        Grid probe(map);
        probe.prepare(s.k);
        Agent a;
        a.k = s.k;
        a.start = probe.to_pos(s.row, s.col);
        a.goal = probe.to_pos(s.goal_row, s.goal_col);
        a.start_dir = s.dir;
        agents.push_back(a);
    }
    InstanceConfig cfg;
    cfg.model = MotionModel::RM;
    cfg.task = TaskType::ONE_SHOT;
    cfg.horizon = w;
    Instance instance(std::move(map), std::move(agents), cfg);
    assert(instance.validate().ok);
    instance.warmup_heuristics();
    World world(instance);
    PlannerSpec spec;
    spec.algo = v == PAPER ? AlgoKind::EPIBT : AlgoKind::SQM;
    spec.sqm = SQMConfig::off();
    spec.common.seed = 12345;
    spec.commit_steps = commit;
    spec.revisit_limit = 1000;// L = infinity in the lemmas
    spec.include_wait_operation = true;// W^w is in the operation set (assumption A4)
    if (v != PAPER && v != REROOT) {
        spec.sqm.yield_boost = 1;
        spec.sqm.yield_request = 3;
    }
    const bool full = v == FULL || v == SAME;
    spec.sqm.yield_safe_top = v == SAFE || v == GRADED || v == MULTI || full;
    spec.sqm.yield_graded = v == GRADED || v == MULTI || full;
    spec.sqm.multi_push = v == MULTI || full ? 4 : 0;
    spec.sqm.multi_push_same = v == SAME;
    spec.sqm.yield_gate = full ? 4 : 0;
    spec.sqm.yield_escape = full;
    spec.sqm.yield_hold = full;
    spec.repush_accepted = repush;
    auto planner = make_planner(instance, spec);
    for (uint32_t step = 0; step < max_steps; step++) {
        world.refresh_priorities(spec.common.priority);
        world.apply(planner->plan(world, deadline_in(2000)));
        planner->on_step_end(world);
        if (world.at_goal(0)) return step + 1;
    }
    return 0;
}

bool ok = true;

void expect(const std::string &what, uint32_t got, bool want_reach, uint32_t bound) {
    const bool pass = want_reach ? (got != 0 && got <= bound) : got == 0;
    std::cout << "  " << (pass ? "ok   " : "FAIL ") << what << ": A at goal "
              << (got ? "at t=" + std::to_string(got) : "never") << ", expected "
              << (want_reach ? "by t=" + std::to_string(bound) : "never") << "\n";
    ok &= pass;
}
}// namespace

int main() {
    std::cout << "test_theory\n";
    const uint32_t H = 120;// "never" = not within H ticks (commit runs repeat each cycle)

    // A (top) wants v* one cell west; B stands in front of A against the west wall.
    // B's escape needs 1 rotation + (2k+1) forward moves: E = 2k+2.
    std::cout << "wall push, commit = w (Lemmas 3, 15, 16)\n";
    for (uint32_t k: {0u, 1u}) {
        const uint32_t side = 4 * k + 9, r = side / 2;
        const int32_t bc = static_cast<int32_t>(k), ac = static_cast<int32_t>(3 * k + 1);
        const int32_t far = static_cast<int32_t>(side - 1 - k);
        const std::vector<Spec> specs = {{k, (int32_t) r, ac, (int32_t) r, ac - 1, 2},
                                         {k, (int32_t) r, bc, far, far, 2}};
        for (uint32_t w: {3u, 4u}) {
            if (k == 0 && w == 4) continue;
            const bool fits = w >= 2 * k + 2;
            for (Variant v: {PAPER, REROOT, RB1Q3, SAFE, GRADED, MULTI, FULL}) {
                const uint32_t t = run(empty_rows(side, side), specs, v, w, w, H);
                const std::string what = std::to_string(2 * k + 1) + "x" + std::to_string(2 * k + 1) +
                                         " w=" + std::to_string(w) + " " + variant_name(v);
                if (fits) expect(what, t, true, w);          // Lemmas 3 and 15
                else if (v == PAPER) expect(what, t, false, 0);// Lemma 16: freeze
                else expect(what, t, true, 2 * w);           // B leaves for its own goal
            }
        }
    }

    // Counterexample 14: L-shaped 3-wide corridor, B (3x3) parked at its goal in the corner.
    std::cout << "L-corridor, B parked at its goal in the corner (counterexample 14)\n";
    {
        std::vector<std::string> m(20, std::string(20, '@'));
        for (int r = 0; r <= 6; r++)
            for (int c = 0; c < 20; c++) m[r][c] = '.';
        for (int r = 7; r <= 12; r++)
            for (int c = 10; c <= 12; c++) m[r][c] = '.';
        for (int r = 10; r <= 12; r++)
            for (int c = 0; c <= 12; c++) m[r][c] = '.';
        const std::vector<Spec> specs = {{1, 11, 3, 2, 11, 0}, {1, 11, 11, 11, 11, 2}};
        for (uint32_t w: {3u, 4u}) {
            for (Variant v: {PAPER, REROOT, RB1Q3, SAFE, GRADED, MULTI, FULL}) {
                const uint32_t t = run(m, specs, v, w, 1, 300);
                // graded request (Q+) moves B out along the open axis: lemma 17
                expect("w=" + std::to_string(w) + " " + variant_name(v), t, w >= 4 || v == GRADED || v == MULTI || v == FULL, 300);
            }
        }
    }

    // Counterexample 12: mixed sizes. Corridor 6 rows high, A (5x5) heads east, two 1x1 agents
    // sit at their goals in rows 1 and 4 of the same column. Any forward move of A into that
    // column overlaps both, so |getUsed| = 2 and the move is never tried.
    std::cout << "corridor of width 6, 5x5 against two 1x1 at their goals (counterexample 12)\n";
    {
        const std::vector<Spec> specs = {{2, 2, 3, 2, 26, 0}, {0, 1, 15, 1, 15, 0}, {0, 4, 15, 4, 15, 0}};
        for (Variant v: {PAPER, REROOT, RB1Q3, SAFE, GRADED, MULTI, FULL}) {
            const uint32_t t = run(empty_rows(6, 30), specs, v, 3, 1, 300);
            // only multi-push can move both 1x1 at once
            expect(std::string("w=3 ") + variant_name(v), t, v == MULTI || v == FULL, 300);
        }
        // the papers' hit semantics (accepted agents can be pushed again) changes nothing here
        for (Variant v: {PAPER, MULTI}) {
            const uint32_t t = run(empty_rows(6, 30), specs, v, 3, 1, 300, true);
            expect(std::string("w=3 repush ") + variant_name(v), t, v == MULTI, 300);
        }
    }

    // Counterexample 12h: homogeneous. Corridor rows 5-7 (G^(1) is a path there) opens into a
    // room at column 10. B1 (rows 3-5) and B2 (rows 7-9), both 3x3 at their goals, stand across
    // the exit at column 12. A cannot change rows inside the corridor, so every move of A out of
    // it overlaps both: |getUsed| = 2 with agents of A's own size.
    std::cout << "corridor exit, 3x3 against two 3x3 at their goals (counterexample 12h)\n";
    {
        std::vector<std::string> m(13, std::string(26, '.'));
        for (int r = 0; r < 13; r++)
            for (int c = 0; c < 10; c++)
                if (r < 5 || r > 7) m[r][c] = '@';
        const std::vector<Spec> specs = {{1, 6, 2, 6, 22, 0}, {1, 4, 12, 4, 12, 0}, {1, 8, 12, 8, 12, 0}};
        for (Variant v: {PAPER, REROOT, RB1Q3, SAFE, GRADED, MULTI, FULL, SAME}) {
            const uint32_t t = run(m, specs, v, 3, 1, 300);
            expect(std::string("w=3 ") + variant_name(v), t, v == SAME, 300);
        }
    }

    std::cout << (ok ? "test_theory: PASSED\n" : "test_theory: FAILED\n");
    return ok ? 0 : 1;
}
