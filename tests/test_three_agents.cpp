// Three agents of one size (homogeneous, k in {1, 2}) on open rectangles: does SQM+ with the
// same-size multi-push and notes on every blocker reach both goals of the agents?
// Part 1 (exact): the 5x5 corridor exit of counterexample 12h, where the two blockers need
//   more than w = 3 moves to clear: only the variant with notes on every blocker passes.
// Part 2 (random): rectangle 12..20 x 12..20, one-shot, commit = w = 3, H ticks. Reports how
//   many instances every variant solves, and among them those where A was blocked by two
//   agents at once (multi-push tried). The test fails only on part 1.
#include <runner/planner_spec.hpp>
#include <algorithm>
#include <runner/registry.hpp>
#include <environment/instance.hpp>
#include <environment/world.hpp>

#include <cstdlib>
#include <iostream>
#include <random>
#include <regex>
#include <sstream>
#include <string>
#include <vector>
#include <cmath>

using namespace lamapf;

namespace {
enum Variant { FULL, SAME, NOTES };
const char *name(Variant v) {
    switch (v) {
        case FULL: return "SQM+";
        case SAME: return "SQM+ +same";
        default: return "SQM+ +same +notes";
    }
}

Map make_map(const std::vector<std::string> &rows) {
    std::ostringstream text;
    text << "type octile\nheight " << rows.size() << "\nwidth " << rows[0].size() << "\nmap\n";
    for (const auto &r: rows) text << r << '\n';
    std::istringstream input(text.str());
    Map map;
    input >> map;
    return map;
}

struct Spec {
    uint32_t k;
    int32_t r, c, gr, gc;
    uint8_t dir;
};

bool overlap(int32_t r1, int32_t c1, uint32_t k1, int32_t r2, int32_t c2, uint32_t k2) {
    const int32_t s = static_cast<int32_t>(k1 + k2);
    return std::abs(r1 - r2) <= s && std::abs(c1 - c2) <= s;
}

struct Result {
    bool all = false;  // every agent stood on its goal at some tick
    uint32_t first = 0;// tick at which agent 0 reached its goal first (0 = never)
    bool multi = false;// a multi-push was tried
    bool valid = true; // starts and goals free, connected, not overlapping
};

Result solve(const std::vector<std::string> &rows, const std::vector<Spec> &specs, Variant v, uint32_t H,
             uint64_t seed) {
    Map map = make_map(rows);
    AgentSet agents;
    for (const Spec &s: specs) {
        Grid probe(map);
        probe.prepare(s.k);
        Agent a;
        a.k = s.k;
        a.start = probe.to_pos(s.r, s.c);
        a.goal = probe.to_pos(s.gr, s.gc);
        a.start_dir = s.dir;
        agents.push_back(a);
    }
    InstanceConfig cfg;
    cfg.model = MotionModel::RM;
    cfg.task = TaskType::ONE_SHOT;
    cfg.horizon = 3;
    Instance instance(std::move(map), std::move(agents), cfg);
    Result res;
    if (!instance.validate().ok) {
        res.valid = false;
        return res;
    }
    instance.warmup_heuristics();
    World world(instance);
    PlannerSpec spec;
    spec.algo = AlgoKind::SQM;
    spec.sqm = SQMConfig::off();
    spec.common.seed = seed;
    spec.commit_steps = 3;
    spec.revisit_limit = 1000;
    spec.include_wait_operation = true;
    spec.sqm.yield_boost = 1;
    spec.sqm.yield_request = 3;
    spec.sqm.yield_safe_top = true;
    spec.sqm.yield_graded = true;
    spec.sqm.multi_push = 4;
    spec.sqm.yield_gate = 4;
    spec.sqm.yield_escape = true;
    spec.sqm.yield_hold = true;
    spec.sqm.multi_push_same = v != FULL;
    spec.sqm.multi_push_notes = v == NOTES;
    auto planner = make_planner(instance, spec);
    std::vector<bool> reached(specs.size(), false);
    for (uint32_t step = 0; step < H; step++) {
        world.refresh_priorities(spec.common.priority);
        world.apply(planner->plan(world, deadline_in(2000)));
        planner->on_step_end(world);
        bool all = true;
        for (uint32_t i = 0; i < specs.size(); i++) {
            reached[i] = reached[i] || world.at_goal(i);
            all = all && reached[i];
        }
        if (reached[0] && res.first == 0) res.first = step + 1;
        if (all) {
            res.all = true;
            break;
        }
    }
    static const std::regex re("multi_pushes=(\\d+)");
    std::smatch m;
    const std::string stats = planner->stats_string();
    res.multi = std::regex_search(stats, m, re) && std::stoul(m[1]) > 0;
    return res;
}

bool pairwise_free(const std::vector<Spec> &s, bool goals) {
    for (size_t i = 0; i < s.size(); i++)
        for (size_t j = i + 1; j < s.size(); j++)
            if (goals ? overlap(s[i].gr, s[i].gc, s[i].k, s[j].gr, s[j].gc, s[j].k)
                      : overlap(s[i].r, s[i].c, s[i].k, s[j].r, s[j].c, s[j].k))
                return false;
    return true;
}

// The escape condition (Esc) of the theorem for an open rectangle and sizes (ka, kb): for
// every position s of A, every unit step s -> v and every position b of B that blocks it
// (bodies overlap at v, not at s), B can reach a position clear of v without ever
// overlapping A's body at s.
bool escape_condition(uint32_t rows, uint32_t cols, uint32_t ka, uint32_t kb) {
    const int32_t R = static_cast<int32_t>(rows), C = static_cast<int32_t>(cols);
    const int32_t sum = static_cast<int32_t>(ka + kb);
    auto valid = [&](int32_t r, int32_t c, uint32_t k) {
        return r >= static_cast<int32_t>(k) && c >= static_cast<int32_t>(k) && r < R - static_cast<int32_t>(k) &&
               c < C - static_cast<int32_t>(k);
    };
    std::vector<int32_t> dist(rows * cols), queue;
    const int32_t dr[4] = {1, -1, 0, 0}, dc[4] = {0, 0, 1, -1};
    for (int32_t sr = 0; sr < R; sr++) for (int32_t sc = 0; sc < C; sc++) {
        if (!valid(sr, sc, ka)) continue;
        for (int d = 0; d < 4; d++) {
            const int32_t vr = sr + dr[d], vc = sc + dc[d];
            if (!valid(vr, vc, ka)) continue;
            for (int32_t br = 0; br < R; br++) for (int32_t bc = 0; bc < C; bc++) {
                if (!valid(br, bc, kb)) continue;
                if (!overlap(br, bc, kb, vr, vc, ka) || overlap(br, bc, kb, sr, sc, ka)) continue;
                std::fill(dist.begin(), dist.end(), -1);
                queue.assign(1, br * C + bc);
                dist[br * C + bc] = 0;
                bool found = false;
                for (size_t h = 0; h < queue.size() && !found; h++) {
                    const int32_t r = queue[h] / C, c = queue[h] % C;
                    if (!overlap(r, c, kb, vr, vc, ka)) found = true;
                    for (int e = 0; e < 4 && !found; e++) {
                        const int32_t nr = r + dr[e], nc = c + dc[e];
                        if (!valid(nr, nc, kb) || dist[nr * C + nc] >= 0 || overlap(nr, nc, kb, sr, sc, ka)) continue;
                        dist[nr * C + nc] = dist[queue[h]] + 1;
                        queue.push_back(nr * C + nc);
                    }
                }
                if (!found) return false;
            }
        }
    }
    (void) sum;
    return true;
}

std::vector<Spec> random_specs(std::mt19937 &rng, uint32_t rows, uint32_t cols, uint32_t k, uint32_t n = 3) {
    std::uniform_int_distribution<int32_t> rr(k, rows - 1 - k), cc(k, cols - 1 - k);
    std::uniform_int_distribution<int> dd(0, 3);
    std::vector<Spec> s(n);
    do {
        for (auto &x: s) x = {k, rr(rng), cc(rng), 0, 0, static_cast<uint8_t>(dd(rng))};
    } while (!pairwise_free(s, false));
    do {
        for (auto &x: s) x.gr = rr(rng), x.gc = cc(rng);
    } while (!pairwise_free(s, true));
    return s;
}

bool valid_instance(const std::vector<std::string> &rows, const std::vector<Spec> &specs) {
    Map map = make_map(rows);
    Grid g(map);
    g.prepare(specs[0].k);
    for (const Spec &s: specs) {
        const auto a = g.to_pos(s.r, s.c), b = g.to_pos(s.gr, s.gc);
        if (!g.is_free(a, s.k) || !g.is_free(b, s.k) || !g.connected(a, b, s.k)) return false;
    }
    return true;
}

// open rectangle with a few wall blocks: corridors and pockets of width ~ 2k+1
std::vector<std::string> random_walls(std::mt19937 &rng, uint32_t rows, uint32_t cols, uint32_t k) {
    std::vector<std::string> m(rows, std::string(cols, '.'));
    std::uniform_int_distribution<uint32_t> nb(2, 5), len(2, 2 * k + 6), thick(1, 3);
    const uint32_t blocks = nb(rng);
    for (uint32_t b = 0; b < blocks; b++) {
        uint32_t h = thick(rng), w = len(rng);
        if (rng() & 1) std::swap(h, w);
        std::uniform_int_distribution<uint32_t> r0(0, rows - std::min(rows, h)), c0(0, cols - std::min(cols, w));
        const uint32_t r = r0(rng), c = c0(rng);
        for (uint32_t i = r; i < std::min(rows, r + h); i++)
            for (uint32_t j = c; j < std::min(cols, c + w); j++) m[i][j] = '@';
    }
    return m;
}
}// namespace

int main() {
    std::cout << "test_three_agents\n";
    bool ok = true;

    // Part 1. Corridor rows 6-10 (5 wide: G^(2) is a path) opens into a room at column 12.
    // B1 (rows 4-8) and B2 (rows 9-13), both 5x5 at their goals facing east, stand across the
    // exit. Any move of A out of the corridor overlaps both. B1 must go up to row <= 3,
    // B2 down to row >= 13: one rotation and 3 or 2 moves, E > w for B1.
    {
        std::vector<std::string> m(18, std::string(34, '.'));
        for (int r = 0; r < 18; r++)
            for (int c = 0; c < 12; c++)
                if (r < 6 || r > 10) m[r][c] = '@';
        // b2dir = 0: B2 faces east, its escape (1 rotation + 2 moves) fits in w = 3;
        // b2dir = 2: B2 faces west, 2 rotations + 2 moves > w, so both blockers need notes
        for (uint8_t b2dir: {uint8_t(0), uint8_t(2)}) {
            const std::vector<Spec> specs = {{2, 8, 3, 8, 30, 0}, {2, 6, 15, 6, 15, 0}, {2, 11, 15, 11, 15, b2dir}};
            std::cout << "corridor exit, 5x5 against two 5x5 at their goals, B2 faces "
                      << (b2dir ? "west" : "east") << "\n";
            for (Variant v: {FULL, SAME, NOTES}) {
                const Result r = solve(m, specs, v, 400, 12345);
                std::cout << "  " << name(v) << ": A at goal "
                          << (r.first ? "at t=" + std::to_string(r.first) : "never") << ", all three "
                          << (r.all ? "yes" : "no") << "\n";
                if (v == NOTES && !r.first) ok = false;
            }
        }
    }

    // Part 2. Random homogeneous instances.
    const uint32_t N = std::getenv("N") ? std::atoi(std::getenv("N")) : 600, H = 3000;
    for (uint32_t k: {1u, 2u}) {
        std::cout << "random open rectangles, three " << 2 * k + 1 << "x" << 2 * k + 1 << ", " << N << " instances\n";
        for (Variant v: {FULL, SAME, NOTES}) {
            std::mt19937 rng(2026 + k);
            std::uniform_int_distribution<uint32_t> side(12, 20);
            uint32_t solved = 0, multi = 0, multi_solved = 0, esc = 0, esc_solved = 0, esc_multi = 0,
                     esc_multi_solved = 0;
            for (uint32_t i = 0; i < N; i++) {
                const uint32_t rows = side(rng), cols = side(rng);
                const auto specs = random_specs(rng, rows, cols, k);
                const Result r = solve(std::vector<std::string>(rows, std::string(cols, '.')), specs, v, H, 1000 + i);
                const bool cond = escape_condition(rows, cols, k, k);
                const bool done = r.all || !r.valid;
                solved += done;
                multi += r.multi;
                multi_solved += r.multi && done;
                esc += cond;
                esc_solved += cond && done;
                esc_multi += cond && r.multi;
                esc_multi_solved += cond && r.multi && done;
                if (cond && !done && std::getenv("SHOW"))
                    std::cout << "    missed with (Esc): " << rows << "x" << cols << " seed " << 1000 + i
                              << (r.multi ? " (multi)" : "") << "\n";
            }
            std::cout << "  " << name(v) << ": " << solved << "/" << N << " all reached; with multi-push tried "
                      << multi_solved << "/" << multi << "; rectangles with (Esc): " << esc_solved << "/" << esc
                      << ", of them with multi-push " << esc_multi_solved << "/" << esc_multi << "\n";
        }
    }
    // Part 3. Rectangles 14..24 with wall blocks, 3..5 agents of one size: denser and with
    // corridors, where blocking by two agents and chains both happen.
    for (uint32_t k: {1u, 2u}) {
        std::cout << "rectangles with walls, 3-5 agents " << 2 * k + 1 << "x" << 2 * k + 1 << ", " << N
                  << " instances (valid only)\n";
        for (Variant v: {FULL, SAME, NOTES}) {
            std::mt19937 rng(4040 + k);
            std::uniform_int_distribution<uint32_t> side(14, 24), na(3, 5);
            uint32_t valid = 0, solved = 0, multi = 0, multi_solved = 0;
            for (uint32_t i = 0; i < N; i++) {
                const uint32_t rows = side(rng), cols = side(rng), n = na(rng);
                const auto m = random_walls(rng, rows, cols, k);
                auto specs = random_specs(rng, rows, cols, k, n);
                for (int t = 0; t < 200 && !valid_instance(m, specs); t++) specs = random_specs(rng, rows, cols, k, n);
                const Result r = solve(m, specs, v, H, 3000 + i);
                if (!r.valid) continue;
                valid++;
                solved += r.all;
                if (!r.all && v == NOTES && std::getenv("SHOW")) {
                    std::cout << "    missed " << i << (r.multi ? " (multi)" : "") << " A " << (r.first ? "reached" : "not") << "\n";
                    for (const auto &row: m) std::cout << "      " << row << "\n";
                    for (const auto &x: specs)
                        std::cout << "      (" << x.r << "," << x.c << ")->(" << x.gr << "," << x.gc << ") dir " << int(x.dir) << "\n";
                }
                multi += r.multi;
                multi_solved += r.multi && r.all;
            }
            std::cout << "  " << name(v) << ": " << solved << "/" << valid << " all reached; with multi-push tried "
                      << multi_solved << "/" << multi << "\n";
        }
    }

    std::cout << (ok ? "test_three_agents: PASSED\n" : "test_three_agents: FAILED\n");
    return ok ? 0 : 1;
}
