#include <algorithms/common/inherit.hpp>

#include <utils/assert.hpp>

namespace lamapf {
namespace {
bool find_conflict(const StepContext &ctx, ConflictScanner &scanner,
                   ReservationTable &table, const std::vector<uint32_t> &inherited,
                   uint32_t &out_a, uint32_t &out_b) {
    const uint32_t n = ctx.agents_num();
    CellPath cells{};

    for (uint32_t r = 0; r < n; r++) {
        ctx.fill_cells(r, inherited[r], cells);
        table.paths()[r] = cells;
    }

    table.clear_planning_layers();
    table.set_base(ctx.base_positions(), ctx.sizes());

    const ConflictScanner::View view{&table, nullptr};
    std::vector<uint32_t> &buffer = scanner.buffer();

    for (uint32_t i = 0; i < n; i++) {
        uint32_t r = ctx.order()[i];
        scanner.collect(ctx, &view, 1, r, table.path(r), buffer, 1);
        if (!buffer.empty()) {
            out_a = r;
            out_b = buffer[0];
            return true;
        }
        table.reserve(r, ctx.size_of(r), table.path(r));
    }
    return false;
}
}// namespace

void repair_inherited(const StepContext &ctx, ConflictScanner &scanner,
                      ReservationTable &table, std::vector<uint32_t> &inherited,
                      InheritRepair &stats) {
    const uint32_t n = ctx.agents_num();
    const uint32_t wait = ctx.wait_op();

    for (uint32_t r = 0; r < n; r++) {
        if (!ctx.op_valid(r, inherited[r])) {
            if (inherited[r] != wait) {
                stats.repairs++;
            }
            inherited[r] = wait;
        }
    }

    uint32_t a = 0, b = 0, guard = 0;
    while (find_conflict(ctx, scanner, table, inherited, a, b)) {
        VERIFY(guard++ <= n, "inherited-path repair does not converge");

        bool a_moves = inherited[a] != wait;
        bool b_moves = inherited[b] != wait;
        VERIFY(a_moves || b_moves,
               "two waiting agents conflict: the current configuration is invalid");

        uint32_t victim;
        if (a_moves && b_moves) {
            victim = ctx.rank(a) > ctx.rank(b) ? a : b;
        } else {
            victim = a_moves ? a : b;
        }
        inherited[victim] = wait;
        stats.repairs++;
    }
}
}// namespace lamapf
