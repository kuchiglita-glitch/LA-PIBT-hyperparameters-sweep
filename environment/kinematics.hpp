#pragma once

#include <environment/action.hpp>
#include <environment/position.hpp>

#include <memory>
#include <vector>
#include <string>

namespace lamapf {
enum class MotionModel : uint8_t {
    PM = 0,
    RM = 1,
};

const char *motion_model_name(MotionModel model);
MotionModel motion_model_from_string(const std::string &str);

// Motion model: which actions exist, where they lead, how long they take.
// Traversability is not here -- it depends on k and lives in Grid::is_free.
class Kinematics {
public:
    virtual ~Kinematics() = default;

    [[nodiscard]] virtual MotionModel model() const = 0;

    [[nodiscard]] virtual const std::vector<ActionType> &actions() const = 0;

    [[nodiscard]] virtual bool uses_orientation() const = 0;

    [[nodiscard]] virtual Position apply(const Position &from, ActionType a) const = 0;

    [[nodiscard]] virtual uint32_t duration(ActionType a) const = 0;

    [[nodiscard]] virtual bool is_translation(ActionType a) const = 0;

    [[nodiscard]] virtual uint32_t pibt_horizon() const = 0;

    [[nodiscard]] bool has_action(ActionType a) const;
};

// Pebble motion: omnidirectional, no orientation.
class PMKinematics final : public Kinematics {
public:
    PMKinematics();

    [[nodiscard]] MotionModel model() const override { return MotionModel::PM; }
    [[nodiscard]] const std::vector<ActionType> &actions() const override { return actions_; }
    [[nodiscard]] bool uses_orientation() const override { return false; }
    [[nodiscard]] Position apply(const Position &from, ActionType a) const override;
    [[nodiscard]] uint32_t duration(ActionType a) const override;
    [[nodiscard]] bool is_translation(ActionType a) const override;
    [[nodiscard]] uint32_t pibt_horizon() const override { return 1; }

private:
    std::vector<ActionType> actions_;
};

// Rotation motion: orientation plus explicit in-place rotations.
class RMKinematics final : public Kinematics {
public:
    explicit RMKinematics(uint32_t rotate_cost = 1);

    [[nodiscard]] MotionModel model() const override { return MotionModel::RM; }
    [[nodiscard]] const std::vector<ActionType> &actions() const override { return actions_; }
    [[nodiscard]] bool uses_orientation() const override { return true; }
    [[nodiscard]] Position apply(const Position &from, ActionType a) const override;
    [[nodiscard]] uint32_t duration(ActionType a) const override;
    [[nodiscard]] bool is_translation(ActionType a) const override;
    [[nodiscard]] uint32_t pibt_horizon() const override { return 3; }

    [[nodiscard]] uint32_t rotate_cost() const { return rotate_cost_; }

private:
    std::vector<ActionType> actions_;
    uint32_t rotate_cost_;
};

std::unique_ptr<Kinematics> make_kinematics(MotionModel model, uint32_t rotate_cost = 1);
}// namespace lamapf
