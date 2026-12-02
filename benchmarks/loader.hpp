#pragma once

#include <environment/instance.hpp>
#include <environment/robot.hpp>

#include <memory>
#include <string>
#include <vector>

namespace lamapf {
struct LoadedInstance {
    std::unique_ptr<Instance> instance;
    AgentSet::Validation validation;
    uint32_t rounded_up_agents = 0;
};

AgentSet::SizeColumn detect_scen_format(const std::string &scen_path,
                                        AgentSet::SizeColumn fallback);

LoadedInstance load_instance(const std::string &map_path,
                             const std::string &scen_path,
                             const InstanceConfig &config,
                             const AgentSet::ScenFormat &format);

std::unique_ptr<Instance> load_instance_or_die(const std::string &map_path,
                                               const std::string &scen_path,
                                               const InstanceConfig &config,
                                               const AgentSet::ScenFormat &format);

}// namespace lamapf
