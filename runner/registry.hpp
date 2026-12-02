#pragma once

#include <algorithms/base.hpp>
#include <environment/instance.hpp>
#include <runner/config.hpp>

#include <memory>
#include <string>
#include <vector>

namespace lamapf {
std::unique_ptr<Planner> make_planner(const Instance &instance,
                                      const PlannerSpec &spec);

std::unique_ptr<Planner> make_planner(const Instance &instance,
                                      const ExperimentConfig &config);

std::vector<std::string> available_planners();
}// namespace lamapf
