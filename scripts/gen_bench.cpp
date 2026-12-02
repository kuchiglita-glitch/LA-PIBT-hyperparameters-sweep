#include <benchmarks/generator.hpp>
#include <environment/map.hpp>
#include <utils/assert.hpp>

#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace lamapf;

namespace {
std::vector<std::string> split(const std::string &text, char sep) {
    std::vector<std::string> parts;
    std::string item;
    std::istringstream input(text);
    while (std::getline(input, item, sep)) {
        if (!item.empty()) parts.push_back(item);
    }
    return parts;
}

uint32_t parse_u32(const std::string &value) {
    return static_cast<uint32_t>(std::stoul(value));
}

std::vector<SizeQuota> parse_quotas(const std::string &text) {
    std::vector<SizeQuota> quotas;
    for (const std::string &item: split(text, ',')) {
        auto colon = item.find(':');
        VERIFY(colon != std::string::npos,
               "expected k:count in --quotas, got: " + item);
        SizeQuota quota;
        quota.k = parse_u32(item.substr(0, colon));
        quota.count = parse_u32(item.substr(colon + 1));
        quotas.push_back(quota);
    }
    return quotas;
}

const char *usage() {
    return R"(usage: gen_bench (--map=FILE | --generate=KIND) --out-scen=FILE [options]

источник карты
  --map=FILE                 готовая .map MovingAI
  --generate=random|rooms|warehouse
                             синтетическая карта
  --rows=N --cols=N
  --obstacles=P              random: доля препятствий
  --room-size=N              rooms: сторона комнаты
  --corridor=N               rooms/warehouse: ширина проходов.
                             Она и решает, какие размеры карта пропускает:
                             агент размера k проходит при corridor >= 2k+1.
  --block-rows=N --block-cols=N
                             warehouse: размер блока стеллажей
  --out-map=FILE             куда записать сгенерированную карту

состав агентов (взаимоисключающие способы)
  --quotas=k:count,...       точные квоты по классам размера
  --agents=N --size-mix=k,k,...
                             N агентов, классы по кругу из size-mix
  --occupancy=P --size-mix=k,k,...
                             набирать, пока sum (2k+1)^2 / |V| < P.
                             Для LA это правильная мера загруженности:
                             200 агентов 5x5 и 200 агентов 1x1 -- это
                             совершенно разная теснота.

прочее
  --seed=S
  --attempts=N               попыток размещения на агента
  --no-connected             не требовать связности старта и цели (отладка)
  --largest-component=0|1    старты и цели только в наибольшей компоненте G^(k)
  --out-scen=FILE            сценарий (формат NATIVE: столбец 9 = k, якорь = центр)
  --goals=LEN                длина последовательности целей для lifelong
  --out-goals=FILE           куда записать последовательности целей
)";
}
}// namespace

int main(int argc, char **argv) {
    if (argc == 1) {
        std::cout << usage();
        return 0;
    }

    std::string map_path, out_map, out_scen, out_goals, generate_kind;
    SyntheticMapConfig synth;
    GeneratorConfig gen;
    gen.size_mix.clear();
    uint32_t goals_length = 0;

    for (int i = 1; i < argc; i++) {
        std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            std::cout << usage();
            return 0;
        }
        if (arg == "--no-connected") {
            gen.require_connected = false;
            continue;
        }
        VERIFY(arg.rfind("--", 0) == 0, "expected --key=value, got: " + arg);
        auto eq = arg.find('=');
        VERIFY(eq != std::string::npos, "expected --key=value, got: " + arg);
        std::string key = arg.substr(2, eq - 2);
        std::string value = arg.substr(eq + 1);

        if (key == "map") map_path = value;
        else if (key == "generate") generate_kind = value;
        else if (key == "rows") synth.rows = parse_u32(value);
        else if (key == "cols") synth.cols = parse_u32(value);
        else if (key == "obstacles") synth.obstacle_rate = std::stod(value);
        else if (key == "room-size") synth.room_size = parse_u32(value);
        else if (key == "corridor") synth.corridor_width = parse_u32(value);
        else if (key == "block-rows") synth.block_rows = parse_u32(value);
        else if (key == "block-cols") synth.block_cols = parse_u32(value);
        else if (key == "out-map") out_map = value;
        else if (key == "quotas") gen.quotas = parse_quotas(value);
        else if (key == "agents") gen.num_agents = parse_u32(value);
        else if (key == "occupancy") gen.target_occupancy = std::stod(value);
        else if (key == "size-mix") {
            gen.size_mix.clear();
            for (const std::string &item: split(value, ',')) {
                gen.size_mix.push_back(parse_u32(item));
            }
        }
        else if (key == "seed") gen.seed = std::stoull(value);
        else if (key == "attempts") gen.attempts_per_agent = parse_u32(value);
        else if (key == "largest-component") {
            gen.largest_component_only = (value != "0" && value != "false");
        }
        else if (key == "out-scen") out_scen = value;
        else if (key == "goals") goals_length = parse_u32(value);
        else if (key == "out-goals") out_goals = value;
        else FAILED_ASSERT("unknown option --" + key + "\n\n" + usage());
    }

    VERIFY(!map_path.empty() || !generate_kind.empty(),
           "either --map or --generate is required\n\n" + std::string(usage()));
    VERIFY(!out_scen.empty(), "--out-scen is required\n\n" + std::string(usage()));
    if (gen.size_mix.empty()) gen.size_mix.push_back(0);

    Map map;
    if (!generate_kind.empty()) {
        synth.kind = synthetic_map_kind_from_string(generate_kind);
        synth.seed = gen.seed;
        map = generate_map(synth);
        std::cout << "generated " << synthetic_map_kind_name(synth.kind) << " map "
                  << map.rows() << 'x' << map.cols() << '\n';
        if (!out_map.empty()) {
            write_map(out_map, map);
            std::cout << "wrote " << out_map << '\n';
        }
    } else {
        map = Map::from_file(map_path);
        std::cout << "loaded " << map_path << ' ' << map.rows() << 'x' << map.cols()
                  << '\n';
    }

    InstanceGenerator generator(std::move(map));
    GeneratorReport report;
    AgentSet agents = generator.sample(gen, report);

    std::cout << '\n' << report.describe() << '\n';

    VERIFY(report.placed > 0,
           "placed no agents at all: check that V^(k) is non-empty for the "
           "requested sizes (corridors must be at least 2k+1 wide)");

    AgentSet::Validation validation = agents.validate(generator.grid());
    VERIFY(validation.ok, "generated instance is not well-posed:\n" + validation.report());

    std::string map_name = out_map.empty() ? map_path : out_map;
    agents.to_scen(out_scen, generator.grid(), map_name);
    std::cout << "wrote " << out_scen << " (" << report.placed << " agents)\n";

    if (goals_length > 0) {
        VERIFY(!out_goals.empty(), "--goals requires --out-goals");
        auto sequences =
                generator.sample_goal_sequences(agents, goals_length, gen.seed + 1);
        generator.write_goal_sequences(out_goals, sequences);
        std::cout << "wrote " << out_goals << " (" << goals_length
                  << " goals per agent)\n";
    }

    return 0;
}
