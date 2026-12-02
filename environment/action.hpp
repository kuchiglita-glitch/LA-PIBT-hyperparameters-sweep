#pragma once

#include <cstdint>

namespace lamapf {

// Action set shared by both motion models; Kinematics picks the subset.
// PM uses EAST..NORTH + WAIT, RM uses FORWARD, rotations and WAIT.
enum class ActionType : uint8_t {
    EAST = 0,
    SOUTH = 1,
    WEST = 2,
    NORTH = 3,
    FORWARD = 4,
    ROTATE_CW = 5,
    ROTATE_CCW = 6,
    WAIT = 7,
    COUNT = 8,
};

constexpr uint32_t ACTIONS_NUM = static_cast<uint32_t>(ActionType::COUNT);
constexpr uint32_t DIRECTIONS_NUM = 4;

constexpr uint32_t MAX_HORIZON = 8;

const char *action_name(ActionType action);
char action_to_char(ActionType action);
ActionType char_to_action(char symbol);

void dir_delta(uint8_t dir, int32_t &d_row, int32_t &d_col);

inline uint8_t rotate_cw(uint8_t dir) { return static_cast<uint8_t>((dir + 1) & 3); }
inline uint8_t rotate_ccw(uint8_t dir) { return static_cast<uint8_t>((dir + 3) & 3); }
}// namespace lamapf
