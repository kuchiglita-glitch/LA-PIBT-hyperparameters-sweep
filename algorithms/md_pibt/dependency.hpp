#pragma once

#include <cstdint>
#include <vector>

namespace lamapf {
enum class ParentSelection : uint8_t {
    LATEST = 0,
    EARLIEST = 1,
    RANDOM = 2,
};

const char *parent_selection_name(ParentSelection selection);

class AgDG {
public:
    static constexpr uint32_t NO_AGENT = static_cast<uint32_t>(-1);

    enum class EdgeType : uint8_t {
        HARD = 0,
        SOFT = 1,
    };

    AgDG() = default;

    void assign(uint32_t agents_num);

    void add_edge(uint32_t from, uint32_t to, EdgeType type);

    [[nodiscard]] bool has_parent(uint32_t agent) const;
    [[nodiscard]] uint32_t hard_parents_num(uint32_t agent) const;

    void get_all_parents(uint32_t agent, std::vector<uint32_t> &out) const;

    [[nodiscard]] uint32_t get_parent(ParentSelection selection, uint32_t agent,
                                      uint64_t rand_value) const;

    void remove_dependency(uint32_t root, std::vector<uint32_t> &affected);

    void convert_soft_to_hard(const std::vector<uint32_t> &agents);

    void clear();

    [[nodiscard]] const std::vector<uint32_t> &touched_agents() const { return touched_; }
    [[nodiscard]] uint32_t edges_num() const {
        return static_cast<uint32_t>(edges_.size());
    }

private:
    struct Edge {
        uint32_t from;
        uint32_t to;
        EdgeType type;
        bool alive;
    };

    void touch(uint32_t agent);
    void detach_edge(uint32_t edge_id);
    static void erase_from(std::vector<uint32_t> &list, uint32_t edge_id);

    std::vector<Edge> edges_;
    std::vector<std::vector<uint32_t>> children_;
    std::vector<std::vector<uint32_t>> parents_;

    std::vector<uint32_t> touched_;
    std::vector<uint8_t> is_touched_;

    std::vector<uint32_t> stack_;
    std::vector<uint32_t> edge_buffer_;
    std::vector<uint32_t> visited_mark_;
    uint32_t visit_counter_ = 0;
};
}// namespace lamapf
