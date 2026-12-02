#pragma once

#include <algorithms/common/reservation.hpp>
#include <algorithms/common/step_context.hpp>

#include <vector>

namespace lamapf {
struct InheritRepair {
    uint32_t repairs = 0;
};

void repair_inherited(const StepContext &ctx, ConflictScanner &scanner,
                      ReservationTable &table, std::vector<uint32_t> &inherited,
                      InheritRepair &stats);
}// namespace lamapf
