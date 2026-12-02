// Two agents of any sizes on open rectangles (two-agent theorem of the paper): with gate,
// escape distance and hold, every agent reaches its goal; EPIBT of the paper does not.
// Random instances: rectangle 12..20 x 12..20, sizes k in {0,1,2}, one-shot, commit = w = 3.
// "reached" = the agent stood on its goal at some tick within H ticks (reachability, as in
// PIBT and EPIBT). The test fails if the full variant misses an instance whose rectangle
// meets the escape condition (Esc) for both orders of the two sizes.
#include <runner/planner_spec.hpp>
#include <algorithm>
#include <runner/registry.hpp>
#include <environment/instance.hpp>
#include <environment/world.hpp>

#include <cstdlib>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>
#include <cmath>

using namespace lamapf;

namespace {
enum Variant { PAPER, REROOT, GRADED, FULL };
const char *name(Variant v) {
    switch (v) {
        case PAPER: return "EPIBT";
        case REROOT: return "EPIBT_R";
        case GRADED: return "SQ";
        default: return "SQM+gate+escape+hold";
    }
}

Map open_map(uint32_t rows, uint32_t cols) {
    std::ostringstream text;
    text << "type octile\nheight " << rows << "\nwidth " << cols << "\nmap\n";
    for (uint32_t r = 0; r < rows; r++) text << std::string(cols, '.') << '\n';
    std::istringstream input(text.str());
    Map map;
    input >> map;
    return map;
}

struct Case {
    uint32_t rows, cols, k[2];
    int32_t sr[2], sc[2], gr[2], gc[2];
    uint8_t dir[2];
};

bool overlap(int32_t r1, int32_t c1, uint32_t k1, int32_t r2, int32_t c2, uint32_t k2) {
    const int32_t s = static_cast<int32_t>(k1 + k2);
    return std::abs(r1 - r2) <= s && std::abs(c1 - c2) <= s;
}

Case random_case(std::mt19937 &rng) {
    std::uniform_int_distribution<uint32_t> side(12, 20), kd(0, 2), dd(0, 3);
    Case c{};
    c.rows = side(rng);
    c.cols = side(rng);
    for (int i = 0; i < 2; i++) c.k[i] = kd(rng), c.dir[i] = static_cast<uint8_t>(dd(rng));
    auto place = [&](uint32_t k, int32_t &r, int32_t &col) {
        std::uniform_int_distribution<int32_t> rr(k, c.rows - 1 - k), cc(k, c.cols - 1 - k);
        r = rr(rng);
        col = cc(rng);
    };
    do {
        place(c.k[0], c.sr[0], c.sc[0]);
        place(c.k[1], c.sr[1], c.sc[1]);
    } while (overlap(c.sr[0], c.sc[0], c.k[0], c.sr[1], c.sc[1], c.k[1]));
    do {
        place(c.k[0], c.gr[0], c.gc[0]);
        place(c.k[1], c.gr[1], c.gc[1]);
    } while (overlap(c.gr[0], c.gc[0], c.k[0], c.gr[1], c.gc[1], c.k[1]));
    return c;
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

// both agents reached their goals at some tick within H
bool solve(const Case &c, Variant v, uint32_t H, uint64_t seed, bool trace = false) {
    Map map = open_map(c.rows, c.cols);
    AgentSet agents;
    for (int i = 0; i < 2; i++) {
        Grid probe(map);
        probe.prepare(c.k[i]);
        Agent a;
        a.k = c.k[i];
        a.start = probe.to_pos(c.sr[i], c.sc[i]);
        a.goal = probe.to_pos(c.gr[i], c.gc[i]);
        a.start_dir = c.dir[i];
        agents.push_back(a);
    }
    InstanceConfig cfg;
    cfg.model = MotionModel::RM;
    cfg.task = TaskType::ONE_SHOT;
    cfg.horizon = 3;
    Instance instance(std::move(map), std::move(agents), cfg);
    if (!instance.validate().ok) return true;// skipped
    instance.warmup_heuristics();
    World world(instance);
    PlannerSpec spec;
    spec.algo = v == PAPER ? AlgoKind::EPIBT : AlgoKind::SQM;
    spec.sqm = SQMConfig::off();
    spec.common.seed = seed;
    spec.commit_steps = 3;
    spec.revisit_limit = 1000;
    spec.include_wait_operation = true;
    if (v == GRADED || v == FULL) {
        spec.sqm.yield_boost = 1;
        spec.sqm.yield_request = 3;
        spec.sqm.yield_safe_top = true;
        spec.sqm.yield_graded = true;
    }
    if (v == FULL) {
        spec.sqm.multi_push = 4;
        spec.sqm.yield_gate = 4;
        spec.sqm.yield_escape = true;
        spec.sqm.yield_hold = true;
    }
    auto planner = make_planner(instance, spec);
    bool reached[2] = {false, false};
    for (uint32_t step = 0; step < H; step++) {
        world.refresh_priorities(spec.common.priority);
        world.apply(planner->plan(world, deadline_in(2000)));
        planner->on_step_end(world);
        for (uint32_t i = 0; i < 2; i++) reached[i] |= world.at_goal(i);
        if (trace && step < 90) {
            std::cout << "t=" << step + 1;
            for (uint32_t i = 0; i < 2; i++)
                std::cout << "  " << i << ":(" << world.position(i).row << "," << world.position(i).col << ")"
                          << (reached[i] ? "*" : "");
            std::cout << "\n";
        }
        if (reached[0] && reached[1]) return true;
    }
    return false;
}
}// namespace

int main() {
    std::cout << "test_two_agents\n";
    const uint32_t N = 2000, H = 3000;
    bool ok = true;
    for (Variant v: {PAPER, REROOT, GRADED, FULL}) {
        std::mt19937 rng(2026);
        uint32_t solved = 0, esc = 0, esc_solved = 0;
        for (uint32_t i = 0; i < N; i++) {
            const Case c = random_case(rng);
            const bool done = solve(c, v, H, 1000 + i);
            const bool cond = escape_condition(c.rows, c.cols, c.k[0], c.k[1]) &&
                              escape_condition(c.rows, c.cols, c.k[1], c.k[0]);
            solved += done;
            esc += cond;
            esc_solved += cond && done;
            if (!done && v == FULL && cond) ok = false;
            if (!done && v == FULL) {
                std::cout << "    missed: " << c.rows << "x" << c.cols;
                for (int j = 0; j < 2; j++)
                    std::cout << " | k=" << c.k[j] << " (" << c.sr[j] << "," << c.sc[j] << ")->(" << c.gr[j]
                              << "," << c.gc[j] << ") dir " << int(c.dir[j]);
                std::cout << " seed " << 1000 + i << (cond ? " (Esc holds!)" : " (Esc fails)") << "\n";
                if (std::getenv("TRACE")) solve(c, v, H, 1000 + i, true);
            }
        }
        std::cout << "  " << name(v) << ": " << solved << "/" << N << " instances, both agents reached; "
                  << esc_solved << "/" << esc << " of those meeting (Esc)\n";
    }
    std::cout << (ok ? "test_two_agents: PASSED\n" : "test_two_agents: FAILED\n");
    return ok ? 0 : 1;
}
