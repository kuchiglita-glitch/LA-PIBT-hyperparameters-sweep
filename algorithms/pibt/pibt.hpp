#pragma once

#include <algorithms/base.hpp>
#include <algorithms/common/reservation.hpp>
#include <algorithms/common/step_context.hpp>

#include <memory>
#include <string>
#include <vector>

namespace lamapf {
struct PIBTConfig {
    CommonConfig common;

    bool yield_sideways = true;

    [[nodiscard]] std::string describe() const;
};

// PIBT with priority inheritance and backtracking, one cell step per tick.
class PIBTPlanner final : public Planner {
public:
    struct Stats {
        uint64_t root_calls = 0;
        uint64_t attempts = 0;
        uint64_t timeouts = 0;
        uint64_t reroots = 0;

        [[nodiscard]] std::string describe() const;
    };

    PIBTPlanner(const Instance &instance, PIBTConfig config);

    [[nodiscard]] std::string name() const override;
    std::vector<ActionType> plan(const World &world, TimePoint deadline) override;
    void on_step_end(const World &world) override;
    void reset() override;
    [[nodiscard]] bool last_call_timed_out() const override { return timed_out_; }
    [[nodiscard]] std::string stats_string() const override { return stats_.describe(); }

    [[nodiscard]] const Stats &stats() const { return stats_; }
    [[nodiscard]] uint64_t memory_bytes() const { return ctx_.memory_bytes(); }

private:
    enum class RetType { FAILED, ACCEPTED, REJECTED };

    RetType build(uint32_t agent);
    void build_root(uint32_t agent);
    [[nodiscard]] bool is_sideways(uint32_t agent, uint32_t op) const;

    PIBTConfig config_;
    StepContext ctx_;
    ConflictScanner scanner_;
    ReservationTable table_;

    uint32_t n_ = 0;

    std::vector<uint32_t> desires_;
    std::vector<uint32_t> visited_;
    std::vector<uint32_t> accepted_;// visit_version_ when the agent's build was accepted
    uint32_t visit_version_ = 0;
    uint32_t root_rank_ = 0;

    bool push_active_ = false;
    uint32_t push_from_ = 0, push_to_ = 0, push_k_ = 0;

    CellPath cells_buffer_{};
    uint64_t recursion_counter_ = 0;
    TimePoint deadline_{};

    Stats stats_;
    bool timed_out_ = false;
};
}// namespace lamapf
