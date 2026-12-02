#include <environment/kinematics.hpp>

#include <utils/assert.hpp>

#include <algorithm>
#include <string>

namespace lamapf {
const char *motion_model_name(MotionModel model) {
    return model == MotionModel::PM ? "PM" : "RM";
}

MotionModel motion_model_from_string(const std::string &str) {
    if (str == "PM" || str == "pm") return MotionModel::PM;
    if (str == "RM" || str == "rm") return MotionModel::RM;
    FAILED_ASSERT("unknown motion model: " + str);
    return MotionModel::PM;
}

bool Kinematics::has_action(ActionType a) const {
    const auto &list = actions();
    return std::find(list.begin(), list.end(), a) != list.end();
}

// ----------------------------------------------------------------------------
// PM
// ----------------------------------------------------------------------------

PMKinematics::PMKinematics()
    : actions_{ActionType::EAST, ActionType::SOUTH, ActionType::WEST,
               ActionType::NORTH, ActionType::WAIT} {}

Position PMKinematics::apply(const Position &from, ActionType a) const {
    if (a == ActionType::WAIT) {
        return from;
    }
    uint32_t idx = static_cast<uint32_t>(a);
    ASSERT(idx < DIRECTIONS_NUM, "PM supports only EAST/SOUTH/WEST/NORTH/WAIT");
    int32_t dr = 0, dc = 0;
    dir_delta(static_cast<uint8_t>(idx), dr, dc);
    return from.shifted(dr, dc);
}

uint32_t PMKinematics::duration(ActionType a) const {
    ASSERT(has_action(a), "action is not in PM model");
    (void) a;
    return 1;
}

bool PMKinematics::is_translation(ActionType a) const {
    return a != ActionType::WAIT;
}

// ----------------------------------------------------------------------------
// RM
// ----------------------------------------------------------------------------

RMKinematics::RMKinematics(uint32_t rotate_cost)
    : actions_{ActionType::FORWARD, ActionType::ROTATE_CW,
               ActionType::ROTATE_CCW, ActionType::WAIT},
      rotate_cost_(rotate_cost) {
    VERIFY(rotate_cost >= 1, "rotate cost must be at least 1 timestep");
}

Position RMKinematics::apply(const Position &from, ActionType a) const {
    switch (a) {
        case ActionType::FORWARD: {
            int32_t dr = 0, dc = 0;
            dir_delta(from.dir, dr, dc);
            return from.shifted(dr, dc);
        }
        case ActionType::ROTATE_CW:
            return from.with_dir(rotate_cw(from.dir));
        case ActionType::ROTATE_CCW:
            return from.with_dir(rotate_ccw(from.dir));
        case ActionType::WAIT:
            return from;
        default:
            FAILED_ASSERT("action is not in RM model");
            return from;
    }
}

uint32_t RMKinematics::duration(ActionType a) const {
    if (a == ActionType::ROTATE_CW || a == ActionType::ROTATE_CCW) {
        return rotate_cost_;
    }
    ASSERT(has_action(a), "action is not in RM model");
    return 1;
}

bool RMKinematics::is_translation(ActionType a) const {
    return a == ActionType::FORWARD;
}

// ----------------------------------------------------------------------------

std::unique_ptr<Kinematics> make_kinematics(MotionModel model, uint32_t rotate_cost) {
    if (model == MotionModel::PM) {
        return std::make_unique<PMKinematics>();
    }
    return std::make_unique<RMKinematics>(rotate_cost);
}
}// namespace lamapf
