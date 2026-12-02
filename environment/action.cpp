#include <environment/action.hpp>

#include <utils/assert.hpp>

#include <array>
#include <string>

namespace lamapf {
namespace {
constexpr std::array<const char *, ACTIONS_NUM> NAMES = {
        "EAST", "SOUTH", "WEST", "NORTH", "FORWARD", "ROTATE_CW", "ROTATE_CCW", "WAIT"};

constexpr std::array<char, ACTIONS_NUM> CHARS = {
        'E', 'S', 'W', 'N', 'F', 'R', 'C', 'w'};
}// namespace

const char *action_name(ActionType action) {
    uint32_t i = static_cast<uint32_t>(action);
    ASSERT(i < ACTIONS_NUM, "invalid action");
    return NAMES[i];
}

char action_to_char(ActionType action) {
    uint32_t i = static_cast<uint32_t>(action);
    ASSERT(i < ACTIONS_NUM, "invalid action");
    return CHARS[i];
}

ActionType char_to_action(char symbol) {
    for (uint32_t i = 0; i < ACTIONS_NUM; i++) {
        if (CHARS[i] == symbol) {
            return static_cast<ActionType>(i);
        }
    }
    FAILED_ASSERT(std::string("invalid action char: ") + symbol);
    return ActionType::WAIT;
}

void dir_delta(uint8_t dir, int32_t &d_row, int32_t &d_col) {
    ASSERT(dir < DIRECTIONS_NUM, "invalid dir");
    switch (dir) {
        case 0: d_row = 0;  d_col = 1;  return;// EAST
        case 1: d_row = 1;  d_col = 0;  return;// SOUTH
        case 2: d_row = 0;  d_col = -1; return;// WEST
        default: d_row = -1; d_col = 0; return;// NORTH
    }
}
}// namespace lamapf
