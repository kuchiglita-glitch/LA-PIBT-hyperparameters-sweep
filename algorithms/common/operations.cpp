#include <algorithms/common/operations.hpp>

#include <utils/assert.hpp>

#include <algorithm>
#include <map>
#include <numeric>
#include <set>
#include <sstream>

namespace lamapf {
std::string operation_to_string(const Operation &op, uint32_t horizon) {
    std::string out;
    for (uint32_t d = 0; d < horizon; d++) {
        out += action_to_char(op[d]);
    }
    return out;
}

namespace {
struct UniqueKey {
    uint8_t final_dir = 0;
    std::array<std::pair<int32_t, int32_t>, MAX_HORIZON> cells{};

    bool operator<(const UniqueKey &other) const {
        if (final_dir != other.final_dir) return final_dir < other.final_dir;
        return cells < other.cells;
    }
};

bool is_useful(const Operation &op, uint32_t horizon, const Kinematics &kin) {
    if (!kin.uses_orientation()) {
        return true;
    }

    auto is_rot = [](ActionType a) {
        return a == ActionType::ROTATE_CW || a == ActionType::ROTATE_CCW;
    };

    for (int32_t i = static_cast<int32_t>(horizon) - 1;
         i >= 0 && op[i] != ActionType::FORWARD; i--) {
        if (is_rot(op[i])) {
            return false;
        }
    }

    for (uint32_t i = 0; i < horizon; i++) {
        for (uint32_t j = i + 1; j < horizon && op[j] != ActionType::FORWARD; j++) {
            if (is_rot(op[i]) && is_rot(op[j]) && op[i] != op[j]) {
                return false;
            }
        }
    }

    for (uint32_t i = 0; i < horizon; i++) {
        for (uint32_t j = i + 1; j < horizon && op[j] != ActionType::FORWARD; j++) {
            for (uint32_t t = j + 1; t < horizon && op[t] != ActionType::FORWARD; t++) {
                if (is_rot(op[i]) && op[i] == op[j] && op[j] == op[t]) {
                    return false;
                }
            }
        }
    }

    return true;
}

int64_t operation_cost(const Operation &op, uint32_t horizon, const Kinematics &kin) {
    int64_t score = 0;
    const int64_t wait_w = 3;
    const int64_t rot_w = 2;
    for (uint32_t d = 0; d < horizon; d++) {
        int64_t lateness = static_cast<int64_t>(horizon - d);
        if (kin.is_translation(op[d])) {
            score += (lateness + 1) * 10;
        } else if (op[d] == ActionType::WAIT) {
            score -= lateness * wait_w;
        } else {
            score -= lateness * rot_w;
        }
    }
    for (uint32_t d = 0; d + 1 < horizon; d++) {
        if (op[d] == op[d + 1]) {
            score += 1;
        }
    }
    return score;
}

bool check_canonical(const Operation &op, uint32_t horizon, const Kinematics &kin) {
    uint32_t translations = 0;
    bool seen_wait_after_move = false;
    for (uint32_t d = 0; d < horizon; d++) {
        if (kin.is_translation(op[d])) {
            if (seen_wait_after_move) {
                return false;
            }
            translations++;
        } else if (op[d] == ActionType::WAIT) {
            if (translations > 0) {
                seen_wait_after_move = true;
            }
        } else {
            if (translations > 0) {
                return false;
            }
        }
    }
    return translations <= 1;
}
}// namespace

OperationSet::OperationSet(const Kinematics &kin, uint32_t horizon)
    : horizon_(horizon) {
    VERIFY(horizon >= 1 && horizon <= MAX_HORIZON, "horizon out of range");
    generate(kin);
    finalise(kin);
}

void OperationSet::generate(const Kinematics &kin) {
    const auto &actions = kin.actions();

    std::vector<Operation> pool;
    Operation current;
    current.fill(ActionType::WAIT);

    std::vector<uint32_t> index(horizon_, 0);
    while (true) {
        for (uint32_t d = 0; d < horizon_; d++) {
            current[d] = actions[index[d]];
        }
        if (is_useful(current, horizon_, kin)) {
            pool.push_back(current);
        }

        uint32_t d = 0;
        for (; d < horizon_; d++) {
            index[d]++;
            if (index[d] < actions.size()) {
                break;
            }
            index[d] = 0;
        }
        if (d == horizon_) {
            break;
        }
    }

    std::stable_sort(pool.begin(), pool.end(),
                     [&](const Operation &a, const Operation &b) {
                         return operation_cost(a, horizon_, kin) <
                                operation_cost(b, horizon_, kin);
                     });

    Operation wait_op;
    wait_op.fill(ActionType::WAIT);
    pool.erase(std::remove_if(pool.begin(), pool.end(),
                              [&](const Operation &op) {
                                  for (uint32_t d = 0; d < horizon_; d++) {
                                      if (op[d] != ActionType::WAIT) return false;
                                  }
                                  return true;
                              }),
               pool.end());
    pool.insert(pool.begin(), wait_op);

    std::set<UniqueKey> seen;
    for (const Operation &op: pool) {
        UniqueKey key;
        Position p(0, 0, 0);
        bool broken = false;
        for (uint32_t d = 0; d < horizon_; d++) {
            p = kin.apply(p, op[d]);
            key.cells[d] = {p.row, p.col};
            if (p.row < -static_cast<int32_t>(MAX_HORIZON) ||
                p.row > static_cast<int32_t>(MAX_HORIZON) ||
                p.col < -static_cast<int32_t>(MAX_HORIZON) ||
                p.col > static_cast<int32_t>(MAX_HORIZON)) {
                broken = true;
                break;
            }
        }
        if (broken) {
            continue;
        }
        key.final_dir = p.dir;
        if (seen.insert(key).second) {
            ops_.push_back(op);
            rel_row_.emplace_back();
            rel_col_.emplace_back();
            auto &rr = rel_row_.back();
            auto &rc = rel_col_.back();
            rr.fill(0);
            rc.fill(0);
            for (uint32_t d = 0; d < horizon_; d++) {
                rr[d] = key.cells[d].first;
                rc[d] = key.cells[d].second;
            }
        }
    }

    VERIFY(!ops_.empty(), "operation set is empty");

    // tie-break orders of the EPIBT paper: lexicographic over the actions of the operation,
    // move < rotation < wait (FRW) or move < wait < rotation (FWR); rank 0 = most preferred
    for (int wait_second = 0; wait_second < 2; wait_second++) {
        auto key = [&](ActionType a) {
            if (kin.is_translation(a)) return 0;
            if (a == ActionType::WAIT) return wait_second ? 1 : 2;
            return wait_second ? 2 : 1;
        };
        std::vector<uint32_t> ids(ops_.size());
        std::iota(ids.begin(), ids.end(), 0u);
        std::stable_sort(ids.begin(), ids.end(), [&](uint32_t a, uint32_t b) {
            for (uint32_t d = 0; d < horizon_; d++) {
                int ka = key(ops_[a][d]), kb = key(ops_[b][d]);
                if (ka != kb) return ka < kb;
            }
            return false;
        });
        std::vector<uint32_t> &rank = wait_second ? fwr_rank_ : frw_rank_;
        rank.assign(ops_.size(), 0);
        for (uint32_t i = 0; i < ids.size(); i++) rank[ids[i]] = i;
    }
}

void OperationSet::finalise(const Kinematics &kin) {
    const uint32_t n = size();

    depth_.assign(n, 0);
    canonical_flag_.assign(n, 0);
    next_.assign(n, 0);

    std::map<std::string, uint32_t> by_code;
    for (uint32_t id = 0; id < n; id++) {
        by_code[operation_to_string(ops_[id], horizon_)] = id;
    }
    // generate() keeps one operation per (cells, final heading); a shifted operation dropped
    // there (RM, w >= 5: RwRFw and RRwFw sweep the same cells) maps to the kept one
    auto key_of = [&](const Operation &op) {
        UniqueKey key;
        Position p(0, 0, 0);
        for (uint32_t d = 0; d < horizon_; d++) {
            p = kin.apply(p, op[d]);
            key.cells[d] = {p.row, p.col};
        }
        key.final_dir = p.dir;
        return key;
    };
    std::map<UniqueKey, uint32_t> by_key;
    for (uint32_t id = 0; id < n; id++) {
        by_key.emplace(key_of(ops_[id]), id);
    }

    for (uint32_t id = 0; id < n; id++) {
        uint32_t d = horizon_;
        while (d > 0 && ops_[id][d - 1] == ActionType::WAIT) {
            d--;
        }
        depth_[id] = d;

        if (check_canonical(ops_[id], horizon_, kin)) {
            canonical_flag_[id] = 1;
            canonical_.push_back(id);
        }

        Operation shifted;
        shifted.fill(ActionType::WAIT);
        for (uint32_t i = 0; i + 1 < horizon_; i++) {
            shifted[i] = ops_[id][i + 1];
        }
        auto it = by_code.find(operation_to_string(shifted, horizon_));
        if (it != by_code.end()) {
            next_[id] = it->second;
            continue;
        }
        auto same = by_key.find(key_of(shifted));
        VERIFY(same != by_key.end(),
               "shifted operation " + operation_to_string(shifted, horizon_) +
                       " is missing from the set");
        next_[id] = same->second;
    }

    VERIFY(!canonical_.empty(), "no canonical operations: vanilla PIBT impossible");
}

uint32_t OperationSet::swept_cells(uint32_t id, uint32_t k) const {
    ASSERT(id < ops_.size(), "invalid operation id");
    std::set<std::pair<int32_t, int32_t>> cells;
    const int32_t kk = static_cast<int32_t>(k);
    for (uint32_t d = 0; d < horizon_; d++) {
        for (int32_t dr = -kk; dr <= kk; dr++) {
            for (int32_t dc = -kk; dc <= kk; dc++) {
                cells.insert({rel_row_[id][d] + dr, rel_col_[id][d] + dc});
            }
        }
    }
    return static_cast<uint32_t>(cells.size());
}

std::string OperationSet::describe() const {
    std::ostringstream out;
    out << "OperationSet{w=" << horizon_ << ", n=" << size()
        << ", canonical=" << canonical_.size() << "}\n";
    for (uint32_t id = 0; id < size() && id < 64; id++) {
        out << "  " << id << ": " << operation_to_string(ops_[id], horizon_)
            << " depth=" << depth_[id] << " next=" << next_[id]
            << (canonical_flag_[id] ? " canonical" : "") << '\n';
    }
    if (size() > 64) {
        out << "  ... " << (size() - 64) << " more\n";
    }
    return out.str();
}

// ----------------------------------------------------------------------------

OperationMap::OperationMap(const Graph &graph, const OperationSet &ops)
    : graph_(&graph), nodes_num_(graph.nodes_num()), ops_num_(ops.size()),
      horizon_(ops.horizon()) {
    paths_.assign(static_cast<size_t>(nodes_num_) * ops_num_ * horizon_, 0u);

    std::vector<uint32_t> path(horizon_, 0);
    for (uint32_t node = 1; node < nodes_num_; node++) {
        for (uint32_t op = 0; op < ops_num_; op++) {
            uint32_t curr = node;
            bool ok = true;
            for (uint32_t d = 0; d < horizon_; d++) {
                uint32_t to = graph.to_node(curr, ops[op][d]);
                if (to == 0) {
                    ok = false;
                    break;
                }
                path[d] = to;
                curr = to;
            }
            if (!ok) {
                continue;
            }
            size_t base = (static_cast<size_t>(node) * ops_num_ + op) * horizon_;
            for (uint32_t d = 0; d < horizon_; d++) {
                paths_[base + d] = path[d];
            }
        }
    }
}

void OperationMap::fill_cells(uint32_t node, uint32_t op, CellPath &out) const {
    const uint32_t *path = nodes(node, op);
    out.fill(0);
    for (uint32_t d = 0; d < horizon_; d++) {
        ASSERT(path[d] != 0, "filling cells of an invalid operation");
        out[d] = graph_->pos_of(path[d]);
    }
}

uint64_t OperationMap::memory_bytes() const {
    return static_cast<uint64_t>(paths_.size()) * sizeof(uint32_t);
}
}// namespace lamapf
