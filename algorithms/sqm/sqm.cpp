#include <algorithms/sqm/sqm.hpp>

#include <functional>

#include <utils/assert.hpp>

#include <algorithm>
#include <cstdlib>
#include <sstream>
#include <cmath>

namespace lamapf {
std::string SQMConfig::describe() const {
    std::ostringstream out;
    out << "SQM{" << common.describe() << ", L=" << revisit_limit;
    if (revisit_inc_on_backtrack) out << "+inc";
    if (include_wait_operation) out << ", wait_op";
    if (commit_steps != 1) out << ", commit=" << commit_steps;
    if (!yield_sideways) out << ", no_yield_sideways";
    if (repush_accepted) out << ", repush_accepted";
    out << ", T_B=" << yield_boost << ", T_R=" << yield_request;
    if (push_tabu > 0) out << ", push_tabu=" << push_tabu;
    if (yield_safe_top) out << ", safe_top";
    if (yield_graded) out << ", graded";
    if (yield_escape) out << ", escape";
    if (yield_hold) out << ", hold";
    out << ", gate=" << static_cast<int>(yield_gate) << ", M=" << multi_push;
    if (multi_push_same) out << ", multi_push_same";
    if (multi_push_notes) out << ", multi_push_notes";
    out << '}';
    return out.str();
}

std::string SQMPlanner::Stats::describe() const {
    std::ostringstream out;
    out << "roots=" << root_calls << " attempts=" << attempts
        << " backtracks=" << backtracks << " timeouts=" << timeouts
        << " inherited_repairs=" << inherited_repairs;
    if (reroots > 0) out << " reroots=" << reroots;
    if (failed_pushes > 0) out << " failed_pushes=" << failed_pushes;
    if (boosted > 0) out << " boosted=" << boosted;
    if (requests_served > 0) out << " requests=" << requests_served;
    if (tabu_skips > 0) out << " tabu_skips=" << tabu_skips;
    if (multi_pushes > 0) out << " multi_pushes=" << multi_pushes << " multi_push_fails=" << multi_push_fails;
    if (gated > 0) out << " gated=" << gated;
    if (holds > 0) out << " holds=" << holds;
    if (escape_bfs > 0) out << " escape_bfs=" << escape_bfs;
    return out.str();
}

// ============================================================================

SQMPlanner::SQMPlanner(const Instance &instance, SQMConfig config)
    : config_(config), ctx_(instance, instance.horizon(), config.common),
      n_(instance.agents_num()) {
    scanner_.assign(n_);
    table_.init(instance.grid(), n_, ctx_.horizon());

    inherited_.assign(n_, ctx_.wait_op());
    desires_.assign(n_, ctx_.wait_op());
    chosen_.assign(n_, ctx_.wait_op());
    visited_.assign(n_, 0);
    visited_num_.assign(n_, 0);
    curr_visited_.assign(n_, 0);
    accepted_.assign(n_, 0);
    notes_.assign(n_, YieldNote{});
    escape_maps_.assign(n_, EscapeMap{});
    tabu_target_.assign(n_, UINT32_MAX);
    tabu_until_.assign(n_, 0);
    rank_.assign(n_, 0);
    in_order_.assign(n_, 0);
    in_table_.assign(n_, 0);
    rollback_seen_.assign(n_, 0);
}

std::string SQMPlanner::name() const {
    return config_.describe();
}

void SQMPlanner::reset() {
    std::fill(inherited_.begin(), inherited_.end(), ctx_.wait_op());
    std::fill(chosen_.begin(), chosen_.end(), ctx_.wait_op());
    visit_version_ = 0;
    commit_left_ = 0;
    tick_ = 0;
    std::fill(notes_.begin(), notes_.end(), YieldNote{});
    std::fill(tabu_target_.begin(), tabu_target_.end(), UINT32_MAX);
    stats_ = Stats{};
    push_log_ = PushLog{};
    timed_out_ = false;
}

void SQMPlanner::reserve_op(uint32_t agent, uint32_t op) {
    ctx_.fill_cells(agent, op, cells_buffer2_);
    tab_reserve(agent, cells_buffer2_);
}

void SQMPlanner::tab_reserve(uint32_t agent, const CellPath &cells) {
    table_.reserve(agent, ctx_.size_of(agent), cells);
    in_table_[agent] = 1;
}

void SQMPlanner::tab_release(uint32_t agent) {
    table_.release(agent, ctx_.size_of(agent));
    in_table_[agent] = 0;
}

// remember the state of an agent before it is changed (multi-push rollback)
void SQMPlanner::journal(uint32_t agent) {
    journal_.push_back({agent, desires_[agent], in_table_[agent]});
}

// undo every change since journal position mark: each touched agent gets back the
// operation and table state of its first entry after mark
void SQMPlanner::rollback(size_t mark, uint32_t keep_on_stack) {
    std::vector<JournalEntry> first;
    for (size_t i = mark; i < journal_.size(); i++) {
        const JournalEntry &e = journal_[i];
        if (rollback_seen_[e.agent] == rollback_version_ + 1) continue;
        rollback_seen_[e.agent] = rollback_version_ + 1;
        first.push_back(e);
    }
    rollback_version_++;
    for (const JournalEntry &e: first) {
        if (in_table_[e.agent]) tab_release(e.agent);
    }
    for (const JournalEntry &e: first) {
        desires_[e.agent] = e.op;
        if (e.in_table) reserve_op(e.agent, e.op);
        if (e.agent != keep_on_stack) {
            accepted_[e.agent] = 0;
            curr_visited_[e.agent] = 0;
        }
    }
    journal_.resize(mark);
}

uint32_t SQMPlanner::escape_length(uint32_t pusher, uint32_t pushed, uint32_t target, bool with_agents) {
    const Grid &grid = ctx_.grid();
    const int32_t ka = static_cast<int32_t>(ctx_.size_of(pusher));
    const int32_t kb = static_cast<int32_t>(ctx_.size_of(pushed));
    const int32_t sum = ka + kb;// overlap iff Chebyshev distance <= sum
    const int32_t yr = grid.row_of(target), yc = grid.col_of(target);
    const uint32_t spos = ctx_.base_pos(pusher);
    const int32_t sr = grid.row_of(spos), sc = grid.col_of(spos);
    const uint32_t bpos = ctx_.base_pos(pushed);
    const int32_t br = grid.row_of(bpos), bc = grid.col_of(bpos);
    auto clear = [&](int32_t r, int32_t c) { return std::max(std::abs(r - yr), std::abs(c - yc)) > sum; };
    if (clear(br, bc)) return 0;
    const int32_t radius = 2 * (sum + 1) + static_cast<int32_t>(ctx_.horizon()) + 2;
    const int32_t r0 = br - radius, c0 = bc - radius, side = 2 * radius + 1;
    const int32_t rows = static_cast<int32_t>(grid.rows()), cols = static_cast<int32_t>(grid.cols());
    auto open = [&](int32_t r, int32_t c) {
        if (r < 0 || c < 0 || r >= rows || c >= cols) return false;
        if (std::max(std::abs(r - sr), std::abs(c - sc)) <= sum) return false;// pusher's body
        if (!grid.is_free(grid.to_pos(r, c), static_cast<uint32_t>(kb))) return false;
        if (with_agents) {
            for (int32_t dr = -kb; dr <= kb; dr++) {
                for (int32_t dc = -kb; dc <= kb; dc++) {
                    const uint32_t o = table_.at(grid.to_pos(r + dr, c + dc), 0);
                    if (o != OccupancyTable::NO_AGENT && o != pushed && o != pusher) return false;
                }
            }
        }
        return true;
    };
    std::vector<uint16_t> dist(static_cast<size_t>(side) * side, UINT16_MAX);
    bfs_queue_.clear();
    const int32_t start = radius * side + radius;
    dist[start] = 0;
    bfs_queue_.push_back(start);
    for (size_t h = 0; h < bfs_queue_.size(); h++) {
        const int32_t id = bfs_queue_[h], i = id / side, j = id % side;
        static const int32_t dr[4] = {1, -1, 0, 0}, dc[4] = {0, 0, 1, -1};
        for (int d = 0; d < 4; d++) {
            const int32_t ni = i + dr[d], nj = j + dc[d];
            if (ni < 0 || nj < 0 || ni >= side || nj >= side) continue;
            const int32_t nid = ni * side + nj;
            if (dist[nid] != UINT16_MAX || !open(r0 + ni, c0 + nj)) continue;
            dist[nid] = static_cast<uint16_t>(dist[id] + 1);
            if (clear(r0 + ni, c0 + nj)) return dist[nid];
            bfs_queue_.push_back(nid);
        }
    }
    return UINT32_MAX;
}

bool SQMPlanner::note_failed_push(uint32_t pusher, uint32_t pushed, uint32_t target) {
    stats_.failed_pushes++;
    push_log_.failed(pusher, pushed, ctx_.size_of(pusher));
    const SQMConfig &cc = config_;
    const uint32_t rot = ctx_.instance().model() == MotionModel::RM ? 2 : 0;
    if (cc.yield_gate == 1) {
        // escape length of the pushed agent (worst case): k_A + k_B + 1 moves (+2 rotations)
        if (ctx_.size_of(pusher) + ctx_.size_of(pushed) + 1 + rot <= ctx_.horizon()) {
            stats_.gated++;
            return false;
        }
    } else if (cc.yield_gate == 2 || cc.yield_gate == 3) {
        // measured escape: more time helps only when w < E < infinity
        const uint32_t e = escape_length(pusher, pushed, target, cc.yield_gate == 3);
        if (e == UINT32_MAX || e + (e > 0 ? rot : 0) <= ctx_.horizon()) {
            stats_.gated++;
            return false;
        }
    }
    YieldNote &n = notes_[pushed];
    // keep the note of the highest-priority pusher among the live ones
    const bool live = n.pusher != UINT32_MAX && (n.boost_until > tick_ || n.request_until > tick_);
    if (live && n.pusher < n_ && rank_of(n.pusher) < rank_of(pusher)) return false;
    n.pusher = pusher;
    n.target = target;
    n.pusher_k = ctx_.size_of(pusher);
    n.boost_until = cc.yield_boost > 0 ? tick_ + 1 + cc.yield_boost : 0;
    n.request_until = cc.yield_request > 0 ? tick_ + 1 + cc.yield_request : 0;
    if (cc.push_tabu > 0) {
        tabu_target_[pusher] = pushed;
        tabu_until_[pusher] = tick_ + 1 + cc.push_tabu;
    }
    return true;
}

// The operation ends with the agent's footprint clear of the pusher's target footprint.
bool SQMPlanner::clears_request(uint32_t agent, uint32_t op) const {
    const YieldNote &n = notes_[agent];
    const Grid &grid = ctx_.grid();
    const uint32_t *nodes = ctx_.omap_of(agent).nodes(ctx_.base_node(agent), op);
    const uint32_t tail = ctx_.instance().graph_of_agent(agent).pos_of(nodes[ctx_.horizon() - 1]);
    const int32_t need = static_cast<int32_t>(n.pusher_k + ctx_.size_of(agent));
    return std::abs(grid.row_of(tail) - grid.row_of(n.target)) > need ||
           std::abs(grid.col_of(tail) - grid.col_of(n.target)) > need;
}

// clearance deficit w.r.t. the pusher's target, per axis: moves still needed along rows
// and along columns. Key = (smaller, larger) lexicographically: clear operations first
// (smaller = 0), then those closer to clear; the larger part breaks ties, so moving along
// the open axis wins over standing when the short axis is blocked by a wall.
uint32_t SQMPlanner::request_deficit(uint32_t agent, uint32_t op) const {
    const YieldNote &n = notes_[agent];
    const Grid &grid = ctx_.grid();
    const uint32_t *nodes = ctx_.omap_of(agent).nodes(ctx_.base_node(agent), op);
    const uint32_t tail = ctx_.instance().graph_of_agent(agent).pos_of(nodes[ctx_.horizon() - 1]);
    const int32_t need = static_cast<int32_t>(n.pusher_k + ctx_.size_of(agent)) + 1;
    const int32_t dr = std::max(0, need - std::abs(grid.row_of(tail) - grid.row_of(n.target)));
    const int32_t dc = std::max(0, need - std::abs(grid.col_of(tail) - grid.col_of(n.target)));
    return static_cast<uint32_t>(std::min(dr, dc)) * 1024u + static_cast<uint32_t>(std::max(dr, dc));
}

uint32_t SQMPlanner::escape_dist(uint32_t agent, uint32_t pos) {
    const YieldNote &n = notes_[agent];
    const Grid &grid = ctx_.grid();
    const int32_t kb = static_cast<int32_t>(ctx_.size_of(agent));
    const int32_t sum = static_cast<int32_t>(n.pusher_k) + kb;// overlap iff dist <= sum
    EscapeMap &m = escape_maps_[agent];
    const uint32_t spos_now = ctx_.base_pos(n.pusher);
    // the note can change within a tick (several failed pushes): key the cache on it
    if (m.tick != tick_ || m.target != n.target || m.pusher_pos != spos_now || m.pusher_k != n.pusher_k) {
        stats_.escape_bfs++;
        m.tick = tick_;
        m.target = n.target;
        m.pusher_pos = spos_now;
        m.pusher_k = n.pusher_k;
        const int32_t radius = 2 * (sum + 1) + static_cast<int32_t>(ctx_.horizon()) + 2;
        const int32_t yr = grid.row_of(n.target), yc = grid.col_of(n.target);
        const uint32_t spos = ctx_.base_pos(n.pusher);
        const int32_t sr = grid.row_of(spos), sc = grid.col_of(spos);
        m.row0 = yr - radius;
        m.col0 = yc - radius;
        m.side = 2 * radius + 1;
        m.dist.assign(static_cast<size_t>(m.side) * m.side, UINT16_MAX);
        const int32_t rows = static_cast<int32_t>(grid.rows()), cols = static_cast<int32_t>(grid.cols());
        auto open = [&](int32_t r, int32_t c) {
            if (r < 0 || c < 0 || r >= rows || c >= cols) return false;
            if (std::max(std::abs(r - sr), std::abs(c - sc)) <= sum) return false;// pusher's body
            return grid.is_free(grid.to_pos(r, c), static_cast<uint32_t>(kb));
        };
        bfs_queue_.clear();
        for (int32_t i = 0; i < m.side; i++) {
            for (int32_t j = 0; j < m.side; j++) {
                const int32_t r = m.row0 + i, c = m.col0 + j;
                if (!open(r, c)) continue;
                if (std::max(std::abs(r - yr), std::abs(c - yc)) > sum) {
                    m.dist[i * m.side + j] = 0;
                    bfs_queue_.push_back(i * m.side + j);
                }
            }
        }
        for (size_t h = 0; h < bfs_queue_.size(); h++) {
            const int32_t id = bfs_queue_[h], i = id / m.side, j = id % m.side;
            static const int32_t dr[4] = {1, -1, 0, 0}, dc[4] = {0, 0, 1, -1};
            for (int d = 0; d < 4; d++) {
                const int32_t ni = i + dr[d], nj = j + dc[d];
                if (ni < 0 || nj < 0 || ni >= m.side || nj >= m.side) continue;
                const int32_t nid = ni * m.side + nj;
                if (m.dist[nid] != UINT16_MAX || !open(m.row0 + ni, m.col0 + nj)) continue;
                m.dist[nid] = static_cast<uint16_t>(m.dist[id] + 1);
                bfs_queue_.push_back(nid);
            }
        }
    }
    const int32_t i = grid.row_of(pos) - m.row0, j = grid.col_of(pos) - m.col0;
    if (i < 0 || j < 0 || i >= m.side || j >= m.side) return 0;// outside the window: clear
    return std::min<uint32_t>(m.dist[i * m.side + j], 1023u);
}

bool SQMPlanner::is_sideways(uint32_t agent, uint32_t op) const {
    if (!push_active_) return false;

    const Grid &grid = ctx_.grid();
    const int32_t from_row = grid.row_of(push_from_), from_col = grid.col_of(push_from_);
    const int32_t d_row = grid.row_of(push_to_) - from_row;
    const int32_t d_col = grid.col_of(push_to_) - from_col;
    if (d_row == 0 && d_col == 0) return false;

    const uint32_t *nodes = ctx_.omap_of(agent).nodes(ctx_.base_node(agent), op);
    const uint32_t tail =
            ctx_.instance().graph_of_agent(agent).pos_of(nodes[ctx_.horizon() - 1]);

    const int32_t need = static_cast<int32_t>(push_k_ + ctx_.size_of(agent) + 1);
    if (std::abs(d_row) >= std::abs(d_col)) {
        return std::abs(grid.col_of(tail) - from_col) >= need;
    }
    return std::abs(grid.row_of(tail) - from_row) >= need;
}

SQMPlanner::RetType SQMPlanner::build(uint32_t agent) {
    if ((recursion_counter_ & 3u) == 0 && now() >= deadline_) {
        timed_out_ = true;
        return RetType::REJECTED;
    }

    if (visited_[agent] != visit_version_) {
        visited_num_[agent] = 0;
    }
    visited_num_[agent]++;
    visited_[agent] = visit_version_;
    curr_visited_[agent] = visit_version_;
    stats_.attempts++;

    const uint32_t old_desired = desires_[agent];
    const uint32_t revisit = std::max(1u, config_.revisit_limit);

    const bool two_pass = config_.yield_sideways && push_active_;

    // yield request: operations that clear the pusher's target come first (stable)
    const auto &cands0 = ctx_.candidates(agent);
    const std::vector<uint32_t> *cands = &cands0;
    std::vector<uint32_t> reordered;
    const SQMConfig &cc = config_;
    if (notes_[agent].request_until > tick_ && !(cc.yield_safe_top && agent == top_agent_)) {
        stats_.requests_served++;
        reordered.reserve(cands0.size());
        if (cc.yield_graded) {
            reordered = cands0;
            std::vector<std::pair<uint32_t, uint32_t>> keyed;
            keyed.reserve(cands0.size());
            for (uint32_t op: cands0) {
                uint32_t key = request_deficit(agent, op);
                if (cc.yield_escape) {
                    const uint32_t *nodes = ctx_.omap_of(agent).nodes(ctx_.base_node(agent), op);
                    const uint32_t tail =
                            ctx_.instance().graph_of_agent(agent).pos_of(nodes[ctx_.horizon() - 1]);
                    key += escape_dist(agent, tail) << 20;
                }
                keyed.push_back({key, op});
            }
            std::stable_sort(keyed.begin(), keyed.end(),
                             [](const auto &a, const auto &b) { return a.first < b.first; });
            for (size_t i = 0; i < keyed.size(); i++) reordered[i] = keyed[i].second;
        } else {
            for (uint32_t op: cands0) if (clears_request(agent, op)) reordered.push_back(op);
            for (uint32_t op: cands0) if (!clears_request(agent, op)) reordered.push_back(op);
        }
        cands = &reordered;
    }

    // hold: after a failed push with E > w the top agent takes only operations that stay
    // in place or bring it closer, so the pushed agent's escape target stays fixed
    bool hold = false;
    const bool may_hold = cc.yield_hold && agent == top_agent_ && world_ != nullptr;
    const uint32_t rot = ctx_.instance().model() == MotionModel::RM ? 2 : 0;
    uint32_t h_now = 0;
    if (may_hold) {
        h_now = ctx_.instance().heuristic_of_agent(agent).get(ctx_.base_node(agent), world_->goal(agent));
    }

    for (uint32_t pass = two_pass ? 0u : 1u; pass < 2; pass++) {
        for (uint32_t op: *cands) {
            if (pass == 0 && !is_sideways(agent, op)) continue;
            if (pass == 1 && two_pass && is_sideways(agent, op)) continue;
            if (hold) {
                const uint32_t *nodes = ctx_.omap_of(agent).nodes(ctx_.base_node(agent), op);
                const uint32_t end = nodes[ctx_.horizon() - 1];
                const bool moves = ctx_.instance().graph_of_agent(agent).pos_of(end) != ctx_.base_pos(agent);
                if (moves && ctx_.instance().heuristic_of_agent(agent).get(end, world_->goal(agent)) >= h_now) {
                    continue;
                }
            }

            ctx_.fill_cells(agent, op, cells_buffer_);
            uint32_t other = scanner_.single(ctx_, table_, agent, cells_buffer_);

            if (other == ConflictScanner::NO_AGENT) {
                journal(agent);
                desires_[agent] = op;
                tab_reserve(agent, cells_buffer_);
                accepted_[agent] = visit_version_;
                if (cc.repush_accepted) curr_visited_[agent] = 0;
                return RetType::ACCEPTED;
            }
            if (other == ConflictScanner::MULTI_AGENT) {
                if (cc.multi_push == 0) continue;
                const RetType res = try_multi_push(agent, op, old_desired, revisit);
                if (res == RetType::ACCEPTED || res == RetType::REJECTED) return res;
                // hold after a failed multi-push: every blocker needs more than w and can escape
                if (cc.multi_push_notes && may_hold && !multi_failed_.empty()) {
                    bool all = true;
                    for (uint32_t o: multi_failed_) {
                        all = all && (cc.yield_gate == 4 || ctx_.size_of(agent) + ctx_.size_of(o) + 1 + rot > ctx_.horizon()) &&
                              notes_[o].pusher == agent && escape_dist(o, ctx_.base_pos(o)) < 1023u;
                    }
                    if (all) {
                        if (!hold) stats_.holds++;
                        hold = true;
                    }
                }
                continue;
            }

            if (curr_visited_[other] == visit_version_) continue;
            // a blocker that is not in the table is a child of a multi-push that is still
            // waiting for its turn: it is seen only through its current position (layer 0) and
            // will be planned by that multi-push, so it cannot be pushed from here
            if (!in_table_[other]) continue;
            if (visited_[other] == visit_version_ && visited_num_[other] >= revisit) {
                continue;
            }
            if (rank_of(other) <= root_rank_) continue;
            if (tabu_target_[agent] == other && tabu_until_[agent] > tick_) {
                stats_.tabu_skips++;
                continue;
            }

            journal(other);
            tab_release(other);
            journal(agent);
            desires_[agent] = op;
            tab_reserve(agent, cells_buffer_);
            // the target is read before the recursion: build() reuses cells_buffer_
            const uint32_t target = cells_buffer_[ctx_.horizon() - 1];

            const bool saved_active = push_active_;
            const uint32_t saved_from = push_from_, saved_to = push_to_,
                           saved_k = push_k_;
            push_active_ = true;
            push_from_ = ctx_.base_pos(agent);
            push_to_ = cells_buffer_[ctx_.horizon() - 1];
            push_k_ = ctx_.size_of(agent);

            recursion_counter_++;
            RetType res = build(other);

            push_active_ = saved_active;
            push_from_ = saved_from;
            push_to_ = saved_to;
            push_k_ = saved_k;

            if (res == RetType::ACCEPTED) {
                accepted_[agent] = visit_version_;
                if (cc.repush_accepted) curr_visited_[agent] = 0;
                return res;
            }
            if (res == RetType::REJECTED) {
                tab_release(agent);
                reserve_op(other, desires_[other]);
                desires_[agent] = old_desired;
                return res;
            }

            stats_.backtracks++;
            tab_release(agent);
            reserve_op(other, desires_[other]);
            const bool noted = note_failed_push(agent, other, target);
            // hold only while the pushed agent has somewhere to go: with no escape at all,
            // holding would freeze both (the escape condition of the theorem fails here)
            // gate 4: no size condition anywhere; hold whenever the note is ours and the
            // pushed agent has an escape
            const bool needs_time = cc.yield_gate == 4 || cc.yield_gate == 2 || cc.yield_gate == 3
                                            ? noted
                                            : ctx_.size_of(agent) + ctx_.size_of(other) + 1 + rot > ctx_.horizon();
            if (may_hold && needs_time &&
                notes_[other].pusher == agent && escape_dist(other, ctx_.base_pos(other)) < 1023u) {
                if (!hold) stats_.holds++;
                hold = true;
            }

            if (config_.revisit_inc_on_backtrack) {
                visited_num_[agent]++;
            }
        }
    }

    desires_[agent] = old_desired;
    curr_visited_[agent] = 0;
    return RetType::FAILED;
}

// Push all agents in the way at once (each strictly smaller than the pusher). Children
// are planned one after another; if any fails, everything done since is rolled back.
SQMPlanner::RetType SQMPlanner::try_multi_push(uint32_t agent, uint32_t op,
                                                   uint32_t old_desired, uint32_t revisit) {
    const SQMConfig &cc = config_;
    ConflictScanner::View view{&table_, nullptr};
    std::vector<uint32_t> others;
    multi_failed_.clear();
    if (!scanner_.collect(ctx_, &view, 1, agent, cells_buffer_, others, cc.multi_push)) {
        return RetType::FAILED;
    }
    const uint32_t k = ctx_.size_of(agent);
    for (uint32_t o: others) {
        // an agent of the pusher's size only when its escape does not fit in one operation,
        // E = 2k + 1 (+2 rotations in RM) > w, as for notes: for point agents E = 3 = w and
        // EPIBT's single push is kept (theorem 3)
        const uint32_t rot = ctx_.instance().model() == MotionModel::RM ? 2 : 0;
        if (ctx_.size_of(o) > k ||
            (ctx_.size_of(o) == k && (!cc.multi_push_same || 2 * k + 1 + rot <= ctx_.horizon()))) {
            return RetType::FAILED;
        }
        if (curr_visited_[o] == visit_version_) return RetType::FAILED;
        if (!in_table_[o]) return RetType::FAILED;// waiting child of an outer multi-push
        if (visited_[o] == visit_version_ && visited_num_[o] >= revisit) return RetType::FAILED;
        if (rank_of(o) <= root_rank_) return RetType::FAILED;
    }
    stats_.multi_pushes++;
    const uint32_t target = cells_buffer_[ctx_.horizon() - 1];
    const CellPath cells = cells_buffer_;
    const size_t mark = journal_.size();
    for (uint32_t o: others) {
        journal(o);
        tab_release(o);
    }
    journal(agent);
    desires_[agent] = op;
    tab_reserve(agent, cells);

    const bool saved_active = push_active_;
    const uint32_t saved_from = push_from_, saved_to = push_to_, saved_k = push_k_;
    push_active_ = true;
    push_from_ = ctx_.base_pos(agent);
    push_to_ = target;
    push_k_ = k;

    RetType result = RetType::ACCEPTED;
    uint32_t failed_child = UINT32_MAX;
    for (uint32_t o: others) {
        recursion_counter_++;
        const RetType res = build(o);
        if (res == RetType::ACCEPTED) continue;
        result = res;
        failed_child = o;
        break;
    }
    push_active_ = saved_active;
    push_from_ = saved_from;
    push_to_ = saved_to;
    push_k_ = saved_k;

    if (result == RetType::ACCEPTED) {
        accepted_[agent] = visit_version_;
        if (cc.repush_accepted) curr_visited_[agent] = 0;
        return result;
    }
    // the agent itself was not in the table before (its first journal entry says so)
    rollback(mark, agent);
    desires_[agent] = old_desired;
    if (result == RetType::REJECTED) return result;
    stats_.backtracks++;
    stats_.multi_push_fails++;
    note_failed_push(agent, failed_child, target);
    // notes on every blocker only when all are of the pusher's size (theorem 5b); pushes of
    // smaller agents keep a single note: in mixes notes on many 1x1 cost throughput
    bool same_size = cc.multi_push_notes;
    for (uint32_t o: others) same_size = same_size && ctx_.size_of(o) == k;
    if (same_size) {
        for (uint32_t o: others) {
            if (o != failed_child) note_failed_push(agent, o, target);
        }
        multi_failed_ = others;
    }
    return RetType::FAILED;
}

void SQMPlanner::build_root(uint32_t agent) {
    stats_.root_calls++;
    recursion_counter_ = 0;
    root_rank_ = rank_of(agent);
    push_active_ = false;

    journal_.clear();
    tab_release(agent);
    if (build(agent) != RetType::ACCEPTED) {
        reserve_op(agent, desires_[agent]);
    }
}

// ============================================================================
// Planner
// ============================================================================

std::vector<ActionType> SQMPlanner::plan(const World &world, TimePoint deadline) {
    timed_out_ = false;
    deadline_ = deadline;
    world_ = &world;

    CandidatePolicy policy;
    policy.canonical_only = false;
    policy.include_wait_operation = config_.include_wait_operation;

    const bool replan = (commit_left_ == 0);
    commit_left_ = replan ? (config_.commit_steps - 1) : (commit_left_ - 1);

    ctx_.begin_step(world, policy, /*need_candidates=*/replan);

    InheritRepair repair;
    repair_inherited(ctx_, scanner_, table_, inherited_, repair);
    stats_.inherited_repairs += repair.repairs;
    desires_ = inherited_;
    std::fill(in_table_.begin(), in_table_.end(), 1);// repair_inherited reserved everyone

    if (!replan) {
        chosen_ = desires_;
    } else {
        visit_version_++;
        tick_++;
        push_log_.begin_tick();
        reroots_this_tick_ = 0;
        // order: the papers' priority order; with yield_boost an agent whose push failed
        // recently plans right before its pusher (p_B = p_A + eps)
        order_.clear();
        std::fill(in_order_.begin(), in_order_.end(), 0);
        const bool boost = config_.yield_boost > 0;
        std::vector<std::vector<uint32_t>> before;
        top_agent_ = ctx_.order().empty() ? UINT32_MAX : ctx_.order()[0];
        const bool safe_top = config_.yield_safe_top;
        if (boost) {
            before.assign(n_, {});
            for (uint32_t r = 0; r < n_; r++) {
                if (notes_[r].boost_until > tick_ && notes_[r].pusher < n_ &&
                    !(safe_top && notes_[r].pusher == top_agent_)) {
                    before[notes_[r].pusher].push_back(r);
                }
            }
        }
        std::function<void(uint32_t)> add = [&](uint32_t r) {
            if (in_order_[r]) return;
            in_order_[r] = 1;// marks before recursion: breaks boost cycles
            if (boost) {
                for (uint32_t b: before[r]) {
                    if (!in_order_[b]) stats_.boosted++;
                    add(b);
                }
            }
            order_.push_back(r);
        };
        for (uint32_t r: ctx_.order()) add(r);
        for (uint32_t i = 0; i < order_.size(); i++) rank_[order_[i]] = i;

        const uint32_t limit = ctx_.config().reroot_limit;
        for (uint32_t r: order_) {
            if (now() >= deadline) {
                timed_out_ = true;
                stats_.timeouts++;
                break;
            }
            if (visited_[r] != visit_version_) {
                build_root(r);
            } else if (ctx_.config().reroot_failed && accepted_[r] != visit_version_ &&
                       (limit == 0 || reroots_this_tick_ < limit)) {
                // pushed, could not make way: its previous plan is still reserved;
                // build_root releases it and lets the agent choose for itself
                stats_.reroots++;
                reroots_this_tick_++;
                build_root(r);
            }
        }
        chosen_ = desires_;
    }

    std::vector<ActionType> actions(n_);
    for (uint32_t r = 0; r < n_; r++) {
        actions[r] = ctx_.first_action(chosen_[r]);
    }
    return actions;
}

void SQMPlanner::on_step_end(const World &world) {
    (void) world;
    for (uint32_t r = 0; r < n_; r++) {
        inherited_[r] = ctx_.next_op(chosen_[r]);
    }
}
}// namespace lamapf
