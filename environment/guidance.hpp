#pragma once

#include <environment/graph.hpp>
#include <environment/grid.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace lamapf {
// Guidance graph of EPIBT: one direction field on V^(0), shared by all size classes,
// penalties do not depend on k (literal port of EPIBT). NONE leaves every hot path intact.
enum class GuidanceKind : uint8_t {
    NONE = 0,
    G0 = 1,
};

const char *guidance_kind_name(GuidanceKind kind);
const char *guidance_kind_tag(GuidanceKind kind);
GuidanceKind guidance_kind_from_string(const std::string &str);

enum class GuidancePattern : uint8_t {
    GRID = 0,
    FILE = 1,
};

const char *guidance_pattern_name(GuidancePattern pattern);
GuidancePattern guidance_pattern_from_string(const std::string &str);

struct GuidanceConfig {
    GuidanceKind kind = GuidanceKind::NONE;
    GuidancePattern pattern = GuidancePattern::GRID;
    std::string file;

    uint32_t perp_penalty = 1;
    uint32_t opp_penalty = 2;

    uint32_t lane_width = 0;// 0: lane of width 1

    bool affect_priorities = false;

    [[nodiscard]] bool enabled() const { return kind != GuidanceKind::NONE; }
    [[nodiscard]] const char *tag() const { return guidance_kind_tag(kind); }
    [[nodiscard]] std::string describe() const;

    void penalties_for(uint32_t k, uint32_t &perp, uint32_t &opp) const;
    [[nodiscard]] uint32_t lane_for(uint32_t k) const;
};

class GuidanceField {
public:
    static constexpr uint8_t NO_DIR = 0xff;

    GuidanceField() = default;
    explicit GuidanceField(uint32_t cells);

    [[nodiscard]] uint32_t cells() const { return static_cast<uint32_t>(row_.size()); }
    [[nodiscard]] bool empty() const { return row_.empty(); }

    [[nodiscard]] uint8_t row_dir(uint32_t pos) const {
        return pos < row_.size() ? row_[pos] : NO_DIR;
    }
    [[nodiscard]] uint8_t col_dir(uint32_t pos) const {
        return pos < col_.size() ? col_[pos] : NO_DIR;
    }

    void set_row(uint32_t pos, uint8_t dir);
    void set_col(uint32_t pos, uint8_t dir);

    [[nodiscard]] uint8_t recommended_for(uint32_t pos, uint8_t dir) const {
        return (dir & 1u) ? col_dir(pos) : row_dir(pos);
    }

    [[nodiscard]] uint32_t oriented_cells() const;

    void dump(const std::string &path, const Grid &grid, uint32_t k) const;

    static GuidanceField grid_pattern(const Grid &grid, uint32_t k, uint32_t lane);

    static GuidanceField from_file(const std::string &path, const Grid &grid,
                                   uint32_t k);

private:
    std::vector<uint8_t> row_, col_;
};

GuidanceField make_guidance_field(const Grid &grid, uint32_t k,
                                  const GuidanceConfig &config);

struct GuidanceStats {
    uint32_t edges = 0;
    uint32_t penalised = 0;
    uint64_t penalty_total = 0;
    uint32_t oriented_cells = 0;
    uint32_t perp = 0, opp = 0;

    [[nodiscard]] std::string describe() const;
};

GuidanceStats apply_guidance(Graph &graph, const GuidanceField &field,
                             const GuidanceConfig &config, uint32_t k);
}// namespace lamapf
