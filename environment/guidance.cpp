#include <environment/guidance.hpp>

#include <utils/assert.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace lamapf {
const char *guidance_kind_name(GuidanceKind kind) {
    return kind == GuidanceKind::G0 ? "G0" : "NONE";
}

const char *guidance_kind_tag(GuidanceKind kind) {
    return kind == GuidanceKind::G0 ? "G0" : "off";
}

GuidanceKind guidance_kind_from_string(const std::string &str) {
    if (str == "none" || str == "NONE" || str == "off" || str == "0") return GuidanceKind::NONE;
    if (str == "G0" || str == "g0") return GuidanceKind::G0;
    FAILED_ASSERT("unknown guidance: " + str + " (expected none|G0)");
    return GuidanceKind::NONE;
}

const char *guidance_pattern_name(GuidancePattern pattern) {
    return pattern == GuidancePattern::GRID ? "GRID" : "FILE";
}

GuidancePattern guidance_pattern_from_string(const std::string &str) {
    if (str == "grid" || str == "GRID") return GuidancePattern::GRID;
    if (str == "file" || str == "FILE") return GuidancePattern::FILE;
    FAILED_ASSERT("unknown guidance pattern: " + str + " (expected grid|file)");
    return GuidancePattern::GRID;
}

// ============================================================================
// GuidanceConfig
// ============================================================================

void GuidanceConfig::penalties_for(uint32_t k, uint32_t &perp, uint32_t &opp) const {
    (void) k;
    perp = perp_penalty;
    opp = opp_penalty;
}

uint32_t GuidanceConfig::lane_for(uint32_t k) const {
    (void) k;
    return lane_width != 0 ? lane_width : 1u;
}

std::string GuidanceConfig::describe() const {
    if (!enabled()) return "guidance=off";
    std::ostringstream out;
    out << "guidance=" << guidance_kind_name(kind)
        << '/' << guidance_pattern_name(pattern);
    if (pattern == GuidancePattern::FILE) out << '(' << file << ')';
    out << ", perp=" << perp_penalty << ", opp=" << opp_penalty;
    if (lane_width != 0) out << ", lane=" << lane_width;
    if (affect_priorities) out << ", priorities=guided";
    return out.str();
}

// ============================================================================
// GuidanceField
// ============================================================================

GuidanceField::GuidanceField(uint32_t cells)
    : row_(cells, NO_DIR), col_(cells, NO_DIR) {}

void GuidanceField::set_row(uint32_t pos, uint8_t dir) {
    ASSERT(pos < row_.size(), "guidance: pos out of range");
    ASSERT(dir == NO_DIR || (dir & 1u) == 0u, "guidance: row dir must be E or W");
    row_[pos] = dir;
}

void GuidanceField::set_col(uint32_t pos, uint8_t dir) {
    ASSERT(pos < col_.size(), "guidance: pos out of range");
    ASSERT(dir == NO_DIR || (dir & 1u) == 1u, "guidance: col dir must be S or N");
    col_[pos] = dir;
}

uint32_t GuidanceField::oriented_cells() const {
    uint32_t total = 0;
    for (uint32_t pos = 0; pos < row_.size(); pos++) {
        if (row_[pos] != NO_DIR || col_[pos] != NO_DIR) total++;
    }
    return total;
}

GuidanceField GuidanceField::grid_pattern(const Grid &grid, uint32_t k,
                                          uint32_t lane) {
    VERIFY(lane >= 1, "guidance lane width must be at least 1");
    VERIFY(grid.prepared_up_to() > k,
           "guidance: Grid::prepare(" + std::to_string(k) + ") must be called first");

    GuidanceField field(grid.cells_num());

    for (uint32_t pos = 1; pos < grid.cells_num(); pos++) {
        if (!grid.is_free(pos, k)) continue;

        const int32_t row = grid.row_of(pos);
        const int32_t col = grid.col_of(pos);

        const uint32_t row_lane = static_cast<uint32_t>(row) / lane;
        const uint32_t col_lane = static_cast<uint32_t>(col) / lane;

        field.set_row(pos, (row_lane % 2 == 0) ? 0u : 2u);// E : W
        field.set_col(pos, (col_lane % 2 == 0) ? 1u : 3u);// S : N
    }
    return field;
}

GuidanceField GuidanceField::from_file(const std::string &path, const Grid &grid,
                                       uint32_t k) {
    VERIFY(grid.prepared_up_to() > k,
           "guidance: Grid::prepare(" + std::to_string(k) + ") must be called first");

    std::ifstream input(path);
    VERIFY(input.is_open(), "cannot open guidance map: " + path);

    GuidanceField field(grid.cells_num());

    std::string line;
    uint32_t row = 0;
    uint32_t parsed = 0;
    while (std::getline(input, line) && row < grid.rows()) {
        if (!line.empty() && (line[0] == '#' ||
                              line.rfind("type", 0) == 0 ||
                              line.rfind("height", 0) == 0 ||
                              line.rfind("width", 0) == 0 ||
                              line.rfind("map", 0) == 0)) {
            continue;
        }
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) {
            line.pop_back();
        }
        for (uint32_t col = 0; col < grid.cols() && col < line.size(); col++) {
            const uint32_t pos = grid.to_pos(static_cast<int32_t>(row),
                                             static_cast<int32_t>(col));
            if (pos == 0 || !grid.is_free(pos, k)) continue;
            switch (line[col]) {
                case '>': field.set_row(pos, 0); parsed++; break;// EAST
                case 'v':
                case 'V': field.set_col(pos, 1); parsed++; break;// SOUTH
                case '<': field.set_row(pos, 2); parsed++; break;// WEST
                case '^': field.set_col(pos, 3); parsed++; break;// NORTH
                default: break;
            }
        }
        row++;
    }

    VERIFY(parsed > 0,
           "guidance map " + path +
                   " не задала ни одной рекомендации внутри V^(" +
                   std::to_string(k) +
                   "): проверьте размер файла и символы (> v < ^)");
    return field;
}

void GuidanceField::dump(const std::string &path, const Grid &grid,
                         uint32_t k) const {
    std::filesystem::path file(path);
    if (file.has_parent_path()) {
        std::filesystem::create_directories(file.parent_path());
    }
    std::ofstream out(path);
    VERIFY(out.is_open(), "cannot write guidance dump: " + path);

    out << "# guidance field, k = " << k << ", " << grid.rows() << 'x'
        << grid.cols() << ", клеток с рекомендацией: " << oriented_cells() << '\n';
    out << "# Две оси печатаются отдельными блоками: совмещённая картинка не\n"
           "# различала бы варианты (на уличной сетке заданы обе оси сразу, и\n"
           "# любой единый символ скрыл бы сами направления).\n"
           "# . -- клетка V^(k) без рекомендации по этой оси, @ -- вне V^(k)\n";

    for (int axis = 0; axis < 2; axis++) {
        out << (axis == 0 ? "\n[row-axis: > east, < west]\n"
                          : "\n[col-axis: v south, ^ north]\n");
        for (uint32_t r = 0; r < grid.rows(); r++) {
            for (uint32_t c = 0; c < grid.cols(); c++) {
                const uint32_t pos = grid.to_pos(static_cast<int32_t>(r),
                                                 static_cast<int32_t>(c));
                if (pos == 0 || !grid.is_free(pos, k)) {
                    out << '@';
                    continue;
                }
                const uint8_t d = axis == 0 ? row_dir(pos) : col_dir(pos);
                if (d == 0) out << '>';
                else if (d == 1) out << 'v';
                else if (d == 2) out << '<';
                else if (d == 3) out << '^';
                else out << '.';
            }
            out << '\n';
        }
    }
}

// ============================================================================

GuidanceField make_guidance_field(const Grid &grid, uint32_t k,
                                  const GuidanceConfig &config) {
    if (!config.enabled()) return {};
    // G0: one field on V^(0) for every class
    const uint32_t lane = config.lane_for(k);
    switch (config.pattern) {
        case GuidancePattern::GRID:
            return GuidanceField::grid_pattern(grid, 0u, lane);
        case GuidancePattern::FILE:
            VERIFY(!config.file.empty(),
                   "--guidance-pattern=file требует --guidance-file=PATH");
            return GuidanceField::from_file(config.file, grid, 0u);
    }
    return {};
}

namespace {
uint8_t translation_dir(MotionModel model, ActionType action, uint8_t node_dir) {
    if (model == MotionModel::PM) {
        switch (action) {
            case ActionType::EAST: return 0;
            case ActionType::SOUTH: return 1;
            case ActionType::WEST: return 2;
            case ActionType::NORTH: return 3;
            default: return GuidanceField::NO_DIR;
        }
    }
    return action == ActionType::FORWARD ? node_dir : GuidanceField::NO_DIR;
}
}// namespace

std::string GuidanceStats::describe() const {
    std::ostringstream out;
    out << "oriented_cells=" << oriented_cells;
    out << ", penalised=" << penalised << '/' << edges;
    if (penalised > 0) {
        out << " (perp=" << perp << ", opp=" << opp
            << ", mean_penalty="
            << (static_cast<double>(penalty_total) / penalised) << ')';
    }
    return out.str();
}

GuidanceStats apply_guidance(Graph &graph, const GuidanceField &field,
                             const GuidanceConfig &config, uint32_t k) {
    GuidanceStats stats;
    if (!config.enabled() || field.empty()) {
        graph.clear_guidance();
        return stats;
    }

    uint32_t perp_penalty = 0, opp_penalty = 0;
    config.penalties_for(k, perp_penalty, opp_penalty);

    graph.init_guidance();

    const MotionModel model = graph.model();
    const uint32_t n = graph.nodes_num();
    stats.oriented_cells = field.oriented_cells();

    for (uint32_t node = 1; node < n; node++) {
        const uint32_t pos = graph.pos_of(node);
        const uint8_t node_dir = graph.dir_of(node);

        for (uint32_t action = 0; action < ACTIONS_NUM; action++) {
            if (graph.to_node(node, action) == 0) continue;
            stats.edges++;

            const uint8_t d = translation_dir(
                    model, static_cast<ActionType>(action), node_dir);
            if (d == GuidanceField::NO_DIR) continue;

            uint32_t penalty = 0;
            const uint8_t rec = field.recommended_for(pos, d);
            if (rec == GuidanceField::NO_DIR) {
                penalty = perp_penalty;
                if (penalty > 0) stats.perp++;
            } else if (rec != d) {
                penalty = opp_penalty;
                if (penalty > 0) stats.opp++;
            }

            if (penalty == 0) continue;
            stats.penalised++;
            stats.penalty_total += penalty;
            graph.set_guidance_weight(node, action,
                                      graph.weight(node, action) + penalty);
        }
    }

    if (stats.penalised == 0) {
        graph.clear_guidance();
    }
    return stats;
}
}// namespace lamapf
