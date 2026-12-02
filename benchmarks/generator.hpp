#pragma once

#include <environment/grid.hpp>
#include <environment/robot.hpp>
#include <utils/randomizer.hpp>

#include <string>
#include <vector>

namespace lamapf {
struct SizeQuota {
    uint32_t k = 0;
    uint32_t count = 0;
};

struct GeneratorConfig {
    uint64_t seed = 0;

    std::vector<SizeQuota> quotas;

    uint32_t num_agents = 0;
    std::vector<uint32_t> size_mix{0};

    double target_occupancy = 0.0;

    uint32_t attempts_per_agent = 400;
    bool require_connected = true;

    bool distinct_start_goal = true;

    // Starts and goals only in the largest component of G^(k). Without it an
    // agent placed in a small piece of V^(k) cycles through goals a few cells
    // apart and dominates the throughput of its size class.
    bool largest_component_only = false;
};

struct GeneratorReport {
    uint32_t requested = 0;
    uint32_t placed = 0;
    double size_ratio = 1.0;
    double occupancy = 0.0;
    std::vector<SizeQuota> placed_by_k;
    std::vector<uint32_t> empty_size_classes;

    [[nodiscard]] std::string describe() const;
};

// Random instance generator: places largest agents first, checks that start
// and goal lie in the same component of G^(k).
class InstanceGenerator {
public:
    static constexpr uint32_t NO_OWNER = static_cast<uint32_t>(-1);

    explicit InstanceGenerator(Map map);

    [[nodiscard]] const Grid &grid() const { return grid_; }

    AgentSet sample(const GeneratorConfig &config, GeneratorReport &report);

    [[nodiscard]] std::vector<std::vector<uint32_t>> sample_goal_sequences(
            const AgentSet &agents, uint32_t length, uint64_t seed);

    void write_goal_sequences(const std::string &path,
                              const std::vector<std::vector<uint32_t>> &sequences) const;

private:
    const std::vector<uint32_t> &pool(uint32_t k);

    [[nodiscard]] bool footprint_free(const std::vector<uint32_t> &owner,
                                      uint32_t v, uint32_t k) const;
    void paint(std::vector<uint32_t> &owner, uint32_t v, uint32_t k, uint32_t id);

    Grid grid_;
    Randomizer rnd_;
    std::vector<std::vector<uint32_t>> pools_;
    bool largest_component_only_ = false;
};

enum class SyntheticMapKind : uint8_t {
    RANDOM = 0,
    ROOMS = 1,
    WAREHOUSE = 2,
};

const char *synthetic_map_kind_name(SyntheticMapKind kind);
SyntheticMapKind synthetic_map_kind_from_string(const std::string &str);

struct SyntheticMapConfig {
    SyntheticMapKind kind = SyntheticMapKind::RANDOM;
    uint32_t rows = 64;
    uint32_t cols = 64;
    double obstacle_rate = 0.10;// RANDOM
    uint32_t room_size = 8;
    uint32_t corridor_width = 3;
    uint32_t block_rows = 2;
    uint32_t block_cols = 5;
    uint64_t seed = 0;
};

Map generate_map(const SyntheticMapConfig &config);

void write_map(const std::string &path, const Map &map);
}// namespace lamapf
