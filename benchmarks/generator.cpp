#include <benchmarks/generator.hpp>

#include <environment/collision.hpp>
#include <utils/assert.hpp>

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <functional>

namespace lamapf {
// ============================================================================
// GeneratorReport
// ============================================================================

std::string GeneratorReport::describe() const {
    std::ostringstream out;
    out << std::fixed << std::setprecision(3);
    out << "placed " << placed << '/' << requested << " agents"
        << ", rho=" << size_ratio << ", occ=" << occupancy << ", by k: {";
    for (uint32_t i = 0; i < placed_by_k.size(); i++) {
        if (i) out << ", ";
        out << placed_by_k[i].k << ':' << placed_by_k[i].count;
    }
    out << '}';
    if (!empty_size_classes.empty()) {
        out << "; V^(k) is EMPTY for k in {";
        for (uint32_t i = 0; i < empty_size_classes.size(); i++) {
            if (i) out << ',';
            out << empty_size_classes[i];
        }
        out << "} -- the map has no room for an agent of that size";
    }
    if (placed < requested) {
        out << "; the shortfall means the map ran out of space: lower the agent "
               "count, the sizes, or the target occupancy";
    }
    return out.str();
}

// ============================================================================
// InstanceGenerator
// ============================================================================

InstanceGenerator::InstanceGenerator(Map map) : grid_(std::move(map)) {}

const std::vector<uint32_t> &InstanceGenerator::pool(uint32_t k) {
    if (k < pools_.size() && !pools_[k].empty()) {
        return pools_[k];
    }
    if (k >= pools_.size()) {
        pools_.resize(k + 1);
    }
    grid_.prepare(k);

    uint32_t main_component = Grid::NO_COMPONENT;
    if (largest_component_only_) {
        std::vector<uint32_t> sizes(grid_.components_num(k), 0);
        for (uint32_t pos = 1; pos < grid_.cells_num(); pos++) {
            if (grid_.is_free(pos, k)) sizes[grid_.component(pos, k)]++;
        }
        if (!sizes.empty()) {
            main_component = static_cast<uint32_t>(
                    std::max_element(sizes.begin(), sizes.end()) - sizes.begin());
        }
    }

    auto &list = pools_[k];
    list.clear();
    for (uint32_t pos = 1; pos < grid_.cells_num(); pos++) {
        if (!grid_.is_free(pos, k)) continue;
        if (main_component != Grid::NO_COMPONENT &&
            grid_.component(pos, k) != main_component) {
            continue;
        }
        list.push_back(pos);
    }
    std::shuffle(list.begin(), list.end(), rnd_.generator);
    return list;
}

bool InstanceGenerator::footprint_free(const std::vector<uint32_t> &owner,
                                      uint32_t v, uint32_t k) const {
    const int32_t kk = static_cast<int32_t>(k);
    const int32_t row = grid_.row_of(v);
    const int32_t col = grid_.col_of(v);
    for (int32_t dr = -kk; dr <= kk; dr++) {
        for (int32_t dc = -kk; dc <= kk; dc++) {
            uint32_t cell = grid_.to_pos(row + dr, col + dc);
            if (cell == 0 || owner[cell] != NO_OWNER) {
                return false;
            }
        }
    }
    return true;
}

void InstanceGenerator::paint(std::vector<uint32_t> &owner, uint32_t v, uint32_t k,
                              uint32_t id) {
    const int32_t kk = static_cast<int32_t>(k);
    const int32_t row = grid_.row_of(v);
    const int32_t col = grid_.col_of(v);
    for (int32_t dr = -kk; dr <= kk; dr++) {
        for (int32_t dc = -kk; dc <= kk; dc++) {
            uint32_t cell = grid_.to_pos(row + dr, col + dc);
            ASSERT(cell != 0, "painting outside the map");
            owner[cell] = id;
        }
    }
}

AgentSet InstanceGenerator::sample(const GeneratorConfig &config,
                                   GeneratorReport &report) {
    rnd_ = Randomizer(config.seed);
    pools_.clear();
    largest_component_only_ = config.largest_component_only;

    std::vector<uint32_t> wanted;
    if (!config.quotas.empty()) {
        for (const auto &quota: config.quotas) {
            for (uint32_t i = 0; i < quota.count; i++) {
                wanted.push_back(quota.k);
            }
        }
    } else if (config.num_agents > 0) {
        VERIFY(!config.size_mix.empty(), "size_mix must not be empty");
        for (uint32_t i = 0; i < config.num_agents; i++) {
            wanted.push_back(config.size_mix[i % config.size_mix.size()]);
        }
    } else if (config.target_occupancy > 0.0) {
        VERIFY(!config.size_mix.empty(), "size_mix must not be empty");
        const double free_cells =
                static_cast<double>(std::max<uint32_t>(1, grid_.map().free_num()));
        double area = 0.0;
        uint32_t i = 0;
        while (area / free_cells < config.target_occupancy) {
            uint32_t k = config.size_mix[i % config.size_mix.size()];
            wanted.push_back(k);
            double side = static_cast<double>(2 * k + 1);
            area += side * side;
            i++;
            VERIFY(i < 1000000u, "target occupancy is unreachable");
        }
    } else {
        FAILED_ASSERT("generator needs quotas, num_agents or target_occupancy");
    }

    std::stable_sort(wanted.begin(), wanted.end(), std::greater<uint32_t>());

    report = GeneratorReport{};
    report.requested = static_cast<uint32_t>(wanted.size());

    {
        std::vector<uint32_t> classes(wanted);
        classes.erase(std::unique(classes.begin(), classes.end()), classes.end());
        for (uint32_t k: classes) {
            if (pool(k).empty()) {
                report.empty_size_classes.push_back(k);
            }
        }
    }

    std::vector<uint32_t> start_owner(grid_.cells_num(), NO_OWNER);
    std::vector<uint32_t> goal_owner(grid_.cells_num(), NO_OWNER);

    AgentSet set;
    std::vector<uint32_t> counts;

    for (uint32_t k: wanted) {
        const auto &candidates = pool(k);
        if (candidates.empty()) {
            continue;
        }

        bool placed = false;
        for (uint32_t attempt = 0; attempt < config.attempts_per_agent && !placed;
             attempt++) {
            uint32_t start = candidates[static_cast<size_t>(
                    rnd_.get(0, static_cast<int64_t>(candidates.size()) - 1))];
            if (!footprint_free(start_owner, start, k)) {
                continue;
            }

            for (uint32_t g_try = 0; g_try < config.attempts_per_agent; g_try++) {
                uint32_t goal = candidates[static_cast<size_t>(
                        rnd_.get(0, static_cast<int64_t>(candidates.size()) - 1))];
                if (config.distinct_start_goal && goal == start) {
                    continue;
                }
                if (!footprint_free(goal_owner, goal, k)) {
                    continue;
                }
                if (config.require_connected && !grid_.connected(start, goal, k)) {
                    continue;
                }

                Agent agent;
                agent.k = k;
                agent.start = start;
                agent.goal = goal;
                agent.start_dir = static_cast<uint8_t>(rnd_.get(0, 3));

                uint32_t id = set.size();
                paint(start_owner, start, k, id);
                paint(goal_owner, goal, k, id);
                set.push_back(agent);

                if (k >= counts.size()) {
                    counts.resize(k + 1, 0);
                }
                counts[k]++;
                placed = true;
                break;
            }
        }
    }

    report.placed = set.size();
    report.size_ratio = set.size_ratio();
    report.occupancy = set.occupancy(grid_);
    for (uint32_t k = 0; k < counts.size(); k++) {
        if (counts[k] > 0) {
            report.placed_by_k.push_back(SizeQuota{k, counts[k]});
        }
    }

    return set;
}

std::vector<std::vector<uint32_t>> InstanceGenerator::sample_goal_sequences(
        const AgentSet &agents, uint32_t length, uint64_t seed) {
    Randomizer rnd(seed);
    std::vector<std::vector<uint32_t>> out(agents.size());

    for (uint32_t r = 0; r < agents.size(); r++) {
        const Agent &agent = agents[r];
        const auto &candidates = pool(agent.k);
        VERIFY(!candidates.empty(),
               "V^(" + std::to_string(agent.k) + ") is empty: cannot build a goal "
                                                 "sequence for agent " +
                       std::to_string(r));

        out[r].reserve(length);
        uint32_t from = agent.goal;
        for (uint32_t i = 0; i < length; i++) {
            uint32_t next = from;
            for (uint32_t attempt = 0; attempt < 2000; attempt++) {
                uint32_t candidate = candidates[static_cast<size_t>(
                        rnd.get(0, static_cast<int64_t>(candidates.size()) - 1))];
                if (candidate != from && grid_.connected(from, candidate, agent.k)) {
                    next = candidate;
                    break;
                }
            }
            if (next == from) {
                break;
            }
            out[r].push_back(next);
            from = next;
        }
        VERIFY(!out[r].empty(),
               "agent " + std::to_string(r) +
                       " has no alternative goal in its component of G^(k): the "
                       "instance cannot be used for lifelong");
    }
    return out;
}

void InstanceGenerator::write_goal_sequences(
        const std::string &path,
        const std::vector<std::vector<uint32_t>> &sequences) const {
    std::ofstream out(path);
    VERIFY(out.is_open(), "cannot write goal sequence file: " + path);
    out << "# one line per agent: row col row col ...\n";
    for (const auto &sequence: sequences) {
        for (uint32_t i = 0; i < sequence.size(); i++) {
            if (i) out << ' ';
            out << grid_.row_of(sequence[i]) << ' ' << grid_.col_of(sequence[i]);
        }
        out << '\n';
    }
}

const char *synthetic_map_kind_name(SyntheticMapKind kind) {
    switch (kind) {
        case SyntheticMapKind::RANDOM: return "random";
        case SyntheticMapKind::ROOMS: return "rooms";
        default: return "warehouse";
    }
}

SyntheticMapKind synthetic_map_kind_from_string(const std::string &str) {
    if (str == "random") return SyntheticMapKind::RANDOM;
    if (str == "rooms") return SyntheticMapKind::ROOMS;
    if (str == "warehouse") return SyntheticMapKind::WAREHOUSE;
    FAILED_ASSERT("unknown synthetic map kind: " + str);
    return SyntheticMapKind::RANDOM;
}

namespace {
std::vector<std::string> build_layout(const SyntheticMapConfig &config) {
    const uint32_t rows = config.rows;
    const uint32_t cols = config.cols;
    Randomizer rnd(config.seed);

    std::vector<std::string> layout(rows, std::string(cols, '.'));

    auto is_border = [&](uint32_t r, uint32_t c) {
        return r == 0 || c == 0 || r + 1 == rows || c + 1 == cols;
    };
    for (uint32_t r = 0; r < rows; r++) {
        for (uint32_t c = 0; c < cols; c++) {
            if (is_border(r, c)) layout[r][c] = '@';
        }
    }

    if (config.kind == SyntheticMapKind::RANDOM) {
        for (uint32_t r = 1; r + 1 < rows; r++) {
            for (uint32_t c = 1; c + 1 < cols; c++) {
                if (rnd.get_d() < config.obstacle_rate) {
                    layout[r][c] = '@';
                }
            }
        }
        return layout;
    }

    if (config.kind == SyntheticMapKind::ROOMS) {
        const uint32_t period = config.room_size + 1;

        for (uint32_t r = 1; r + 1 < rows; r++) {
            for (uint32_t c = 1; c + 1 < cols; c++) {
                if (r % period == 0 || c % period == 0) {
                    layout[r][c] = '@';
                }
            }
        }

        for (uint32_t c = period; c + 1 < cols; c += period) {
            for (uint32_t r0 = 0; r0 + 1 < rows; r0 += period) {
                uint32_t centre = r0 + period / 2;
                for (uint32_t w = 0; w < config.corridor_width; w++) {
                    uint32_t r = centre + w - config.corridor_width / 2;
                    if (r >= 1 && r + 1 < rows && r % period != 0) {
                        layout[r][c] = '.';
                    }
                }
            }
        }

        for (uint32_t r = period; r + 1 < rows; r += period) {
            for (uint32_t c0 = 0; c0 + 1 < cols; c0 += period) {
                uint32_t centre = c0 + period / 2;
                for (uint32_t w = 0; w < config.corridor_width; w++) {
                    uint32_t c = centre + w - config.corridor_width / 2;
                    if (c >= 1 && c + 1 < cols && c % period != 0) {
                        layout[r][c] = '.';
                    }
                }
            }
        }
        return layout;
    }

    const uint32_t period_r = config.block_rows + config.corridor_width;
    const uint32_t period_c = config.block_cols + config.corridor_width;
    for (uint32_t r = 1; r + 1 < rows; r++) {
        for (uint32_t c = 1; c + 1 < cols; c++) {
            bool block_r = (r % period_r) < config.block_rows;
            bool block_c = (c % period_c) < config.block_cols;
            if (block_r && block_c) layout[r][c] = '@';
        }
    }
    return layout;
}
}// namespace

Map generate_map(const SyntheticMapConfig &config) {
    VERIFY(config.rows >= 3 && config.cols >= 3, "map is too small");
    auto layout = build_layout(config);

    std::ostringstream text;
    text << "type octile\nheight " << config.rows << "\nwidth " << config.cols
         << "\nmap\n";
    for (const auto &row: layout) {
        text << row << '\n';
    }

    std::istringstream input(text.str());
    Map map;
    input >> map;
    return map;
}

void write_map(const std::string &path, const Map &map) {
    std::ofstream out(path);
    VERIFY(out.is_open(), "cannot write map file: " + path);
    out << "type octile\nheight " << map.rows() << "\nwidth " << map.cols()
        << "\nmap\n";
    for (uint32_t r = 0; r < map.rows(); r++) {
        for (uint32_t c = 0; c < map.cols(); c++) {
            out << (map.is_free(map.to_pos(static_cast<int32_t>(r),
                                           static_cast<int32_t>(c)))
                            ? '.'
                            : '@');
        }
        out << '\n';
    }
}
}// namespace lamapf
