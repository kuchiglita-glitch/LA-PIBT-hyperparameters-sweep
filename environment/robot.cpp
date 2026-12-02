#include <environment/robot.hpp>

#include <environment/collision.hpp>
#include <utils/assert.hpp>

#include <algorithm>
#include <limits>
#include <fstream>
#include <sstream>

namespace lamapf {
namespace {
std::vector<std::string> split_ws(const std::string &line) {
    std::vector<std::string> out;
    std::istringstream stream(line);
    std::string token;
    while (stream >> token) {
        out.push_back(token);
    }
    return out;
}
}// namespace

std::vector<uint32_t> AgentSet::size_classes() const {
    std::vector<uint32_t> out;
    for (const auto &agent: agents_) {
        out.push_back(agent.k);
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

uint32_t AgentSet::max_size_class() const {
    uint32_t best = 0;
    for (const auto &agent: agents_) {
        best = std::max(best, agent.k);
    }
    return best;
}

uint32_t AgentSet::min_size_class() const {
    if (agents_.empty()) {
        return 0;
    }
    uint32_t best = agents_.front().k;
    for (const auto &agent: agents_) {
        best = std::min(best, agent.k);
    }
    return best;
}

double AgentSet::size_ratio() const {
    if (agents_.empty()) {
        return 1.0;
    }
    return static_cast<double>(2 * max_size_class() + 1) /
           static_cast<double>(2 * min_size_class() + 1);
}

double AgentSet::occupancy(const Grid &grid) const {
    uint64_t area = 0;
    for (const auto &agent: agents_) {
        area += agent.area();
    }
    uint32_t free_cells = grid.map().free_num();
    if (free_cells == 0) {
        return 0.0;
    }
    return static_cast<double>(area) / static_cast<double>(free_cells);
}

AgentSet AgentSet::from_scen(const std::string &path, const Grid &grid,
                             const ScenFormat &format) {
    std::ifstream input(path);
    VERIFY(input.is_open(), "cannot open scen file: " + path);

    AgentSet set;
    std::string line;
    format.rounded_up = 0;

    std::streampos begin = input.tellg();
    std::getline(input, line);
    if (line.rfind("version", 0) != 0) {
        input.clear();
        input.seekg(begin);
    }

    const uint32_t limit = (format.num_agents == 0)
                                   ? std::numeric_limits<uint32_t>::max()
                                   : format.num_agents;

    uint32_t line_no = 0;
    while (set.size() < limit && std::getline(input, line)) {
        line_no++;
        if (line.empty() || line[0] == '#') {
            continue;
        }
        auto parts = split_ws(line);
        if (parts.size() < 8) {
            continue;
        }

        // MovingAI: parts[4]=sx(col) parts[5]=sy(row) parts[6]=gx parts[7]=gy
        int32_t s_col = std::stoi(parts[4]);
        int32_t s_row = std::stoi(parts[5]);
        int32_t g_col = std::stoi(parts[6]);
        int32_t g_row = std::stoi(parts[7]);

        Agent agent;
        int32_t anchor_shift = 0;

        if (format.size_column == SizeColumn::ABSENT || parts.size() < 10) {
            agent.k = format.default_k;
        } else if (format.size_column == SizeColumn::RADIUS) {
            agent.k = static_cast<uint32_t>(std::stoul(parts[9]));
        } else {
            uint32_t side = static_cast<uint32_t>(std::stoul(parts[9]));
            VERIFY(side >= 1, "side length must be at least 1 in " + path +
                                      " line " + std::to_string(line_no));
            if (side % 2 == 0) {
                VERIFY(format.even_policy == EvenSidePolicy::ROUND_UP,
                       "scen " + path + " line " + std::to_string(line_no) +
                               " has even side length " + std::to_string(side) +
                               ". A centred (2k+1)x(2k+1) agent cannot have an "
                               "even side: its centre would fall on a cell "
                               "boundary. Either regenerate the scenario with "
                               "odd sides, or pass even_policy=ROUND_UP to "
                               "inflate the agent to " +
                               std::to_string(side + 1) + " (conservative, so "
                               "the instance stays solvable but is not the same "
                               "instance any more).");
                side += 1;
                format.rounded_up++;
            }
            agent.k = (side - 1) / 2;
            anchor_shift = static_cast<int32_t>(agent.k);
        }

        agent.start_dir = (parts.size() >= 11)
                                  ? static_cast<uint8_t>(std::stoul(parts[10]) & 3u)
                                  : 0u;
        agent.start = grid.to_pos(s_row + anchor_shift, s_col + anchor_shift);
        agent.goal = grid.to_pos(g_row + anchor_shift, g_col + anchor_shift);

        VERIFY(agent.start != 0 && agent.goal != 0,
               "scen line refers to a cell outside the map: " + line);

        set.push_back(agent);
    }

    return set;
}

void AgentSet::to_scen(const std::string &path, const Grid &grid,
                       const std::string &map_name) const {
    std::ofstream out(path);
    VERIFY(out.is_open(), "cannot write scen file: " + path);

    out << "version 1\n";
    out << "# format: native (col 9 = radius k, anchor = centre)\n";
    for (uint32_t i = 0; i < agents_.size(); i++) {
        const Agent &a = agents_[i];
        out << i << '\t' << map_name << '\t' << grid.cols() << '\t' << grid.rows()
            << '\t' << grid.col_of(a.start) << '\t' << grid.row_of(a.start)
            << '\t' << grid.col_of(a.goal) << '\t' << grid.row_of(a.goal)
            << '\t' << 0
            << '\t' << a.k
            << '\t' << static_cast<uint32_t>(a.start_dir) << '\n';
    }
}

AgentSet::Validation AgentSet::validate(const Grid &grid) const {
    Validation v;

    for (uint32_t i = 0; i < agents_.size(); i++) {
        const Agent &a = agents_[i];
        VERIFY(grid.prepared_up_to() > a.k,
               "Grid::prepare(" + std::to_string(a.k) + ") must be called before validate");

        if (!grid.is_free(a.start, a.k)) {
            v.start_not_free.push_back(i);
            continue;
        }
        if (!grid.is_free(a.goal, a.k)) {
            v.goal_not_free.push_back(i);
            continue;
        }
        if (!grid.connected(a.start, a.goal, a.k)) {
            v.disconnected.push_back(i);
        }
    }

    for (uint32_t i = 0; i < agents_.size(); i++) {
        for (uint32_t j = i + 1; j < agents_.size(); j++) {
            const Agent &a = agents_[i];
            const Agent &b = agents_[j];
            if (overlap(a.start, a.k, b.start, b.k, grid)) {
                v.start_overlaps.emplace_back(i, j);
            }
            if (overlap(a.goal, a.k, b.goal, b.k, grid)) {
                v.goal_overlaps.emplace_back(i, j);
            }
        }
    }

    v.ok = v.start_not_free.empty() && v.goal_not_free.empty() &&
           v.disconnected.empty() && v.start_overlaps.empty() &&
           v.goal_overlaps.empty();
    return v;
}

std::string AgentSet::Validation::report() const {
    if (ok) {
        return "instance is well-posed";
    }
    std::ostringstream out;
    auto dump = [&](const char *label, const std::vector<uint32_t> &list) {
        if (list.empty()) return;
        out << "  " << label << " (" << list.size() << "):";
        for (uint32_t i = 0; i < list.size() && i < 10; i++) {
            out << ' ' << list[i];
        }
        if (list.size() > 10) out << " ...";
        out << '\n';
    };
    auto dump_pairs = [&](const char *label,
                          const std::vector<std::pair<uint32_t, uint32_t>> &list) {
        if (list.empty()) return;
        out << "  " << label << " (" << list.size() << "):";
        for (uint32_t i = 0; i < list.size() && i < 10; i++) {
            out << " (" << list[i].first << ',' << list[i].second << ')';
        }
        if (list.size() > 10) out << " ...";
        out << '\n';
    };

    out << "instance is NOT well-posed\n";
    dump("start outside V^(k)", start_not_free);
    dump("goal outside V^(k)", goal_not_free);
    dump("start and goal in different components of G^(k)", disconnected);
    dump_pairs("overlapping starts", start_overlaps);
    dump_pairs("overlapping goals", goal_overlaps);
    return out.str();
}
}// namespace lamapf
