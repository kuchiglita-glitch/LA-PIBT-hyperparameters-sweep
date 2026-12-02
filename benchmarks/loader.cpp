#include <benchmarks/loader.hpp>

#include <utils/assert.hpp>

#include <fstream>
#include <iostream>

namespace lamapf {
AgentSet::SizeColumn detect_scen_format(const std::string &scen_path,
                                        AgentSet::SizeColumn fallback) {
    std::ifstream input(scen_path);
    VERIFY(input.is_open(), "cannot open scen file: " + scen_path);

    std::string line;
    for (uint32_t i = 0; i < 8 && std::getline(input, line); i++) {
        if (line.find("format: native") != std::string::npos) {
            return AgentSet::SizeColumn::RADIUS;
        }
        if (line.find("format: mdpibt") != std::string::npos) {
            return AgentSet::SizeColumn::SIDE_LENGTH;
        }
    }
    return fallback;
}

LoadedInstance load_instance(const std::string &map_path,
                             const std::string &scen_path,
                             const InstanceConfig &config,
                             const AgentSet::ScenFormat &format) {
    AgentSet::ScenFormat resolved = format;
    resolved.size_column = detect_scen_format(scen_path, format.size_column);

    std::unique_ptr<Instance> instance =
            Instance::from_files(map_path, scen_path, config, resolved);
    AgentSet::Validation validation = instance->validate();

    return LoadedInstance{std::move(instance), std::move(validation),
                          resolved.rounded_up};
}

std::unique_ptr<Instance> load_instance_or_die(const std::string &map_path,
                                               const std::string &scen_path,
                                               const InstanceConfig &config,
                                               const AgentSet::ScenFormat &format) {
    LoadedInstance loaded = load_instance(map_path, scen_path, config, format);

    if (loaded.rounded_up_agents > 0) {
        std::cerr << "warning: " << loaded.rounded_up_agents
                  << " agents had an even side length and were inflated by one "
                     "cell. This is NOT the same instance as the original -- the "
                     "agents are strictly larger.\n";
    }

    VERIFY(loaded.validation.ok,
           "instance " + scen_path + " on map " + map_path +
                   " is not well-posed:\n" + loaded.validation.report());

    return std::move(loaded.instance);
}

}// namespace lamapf
