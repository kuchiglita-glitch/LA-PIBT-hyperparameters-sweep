#include <runner/config.hpp>

#include <utils/assert.hpp>

#include <sstream>
#include <string>
#include <unordered_map>

namespace lamapf {
InstanceConfig ExperimentConfig::instance_config() const {
    InstanceConfig cfg;
    cfg.model = model;
    cfg.task = task;
    cfg.conflict = conflict;
    cfg.rotate_cost = rotate_cost;
    cfg.horizon = horizon;
    cfg.guidance = guidance;
    return cfg;
}

std::string ExperimentConfig::resolved_output_dir() const {
    return output_dir;
}

AgentSet::ScenFormat ExperimentConfig::scen_format() const {
    AgentSet::ScenFormat format;
    format.size_column = size_column;
    format.even_policy = even_policy;
    format.default_k = default_k;
    format.num_agents = num_agents;
    return format;
}

std::string ExperimentConfig::describe() const {
    std::ostringstream out;
    out << instance_config().describe() << " | " << planner.describe()
        << " | budget=" << step_budget_ms << "ms";
    if (guidance.enabled()) out << " | " << guidance.describe();
    if (prune_heuristics_every > 0) out << " | prune-heuristics=" << prune_heuristics_every;
    out << " seed=" << seed;
    return out.str();
}

namespace {
bool parse_bool(const std::string &value) {
    if (value == "1" || value == "true" || value == "on" || value == "yes") return true;
    if (value == "0" || value == "false" || value == "off" || value == "no") return false;
    FAILED_ASSERT("cannot parse boolean: " + value);
    return false;
}

uint32_t parse_u32(const std::string &value) {
    return static_cast<uint32_t>(std::stoul(value));
}

ParentSelection parse_parent(const std::string &value) {
    if (value == "latest" || value == "LATEST") return ParentSelection::LATEST;
    if (value == "earliest" || value == "EARLIEST") return ParentSelection::EARLIEST;
    if (value == "random" || value == "RANDOM") return ParentSelection::RANDOM;
    FAILED_ASSERT("unknown parent selection: " + value);
    return ParentSelection::LATEST;
}

PriorityRule parse_priority(const std::string &value) {
    if (value == "sd" || value == "shorter_distance") return PriorityRule::SHORTER_DISTANCE;
    if (value == "let" || value == "longer_elapsed") return PriorityRule::LONGER_ELAPSED;
    if (value == "area" || value == "larger_agent") return PriorityRule::LARGER_AGENT;
    if (value == "sg" || value == "since_goal") return PriorityRule::SINCE_GOAL;
    if (value == "tier-large" || value == "tier_large_first") return PriorityRule::TIER_LARGE_FIRST;
    if (value == "tier-small" || value == "tier_small_first") return PriorityRule::TIER_SMALL_FIRST;
    if (value == "size-bias" || value == "size_bias") return PriorityRule::SIZE_BIAS;
    if (value == "sd-aged" || value == "sd_aged") return PriorityRule::SD_AGED;
    if (value == "sg-dist" || value == "sg_dist") return PriorityRule::SG_DIST;
    FAILED_ASSERT("unknown priority rule: " + value);
    return PriorityRule::SHORTER_DISTANCE;
}
}// namespace

std::string ExperimentConfig::usage() {
    return R"(usage: run_one --map=FILE --scen=FILE [options]

instance
  --map=FILE                 .map MovingAI
  --scen=FILE                .scen (расширенный, см. README)
  --goals=FILE               последовательности целей для lifelong
  --agents=N                 сколько агентов читать (0 = все)
  --default-k=K              размер, если в .scen нет столбца размера
  --size-column=side|radius|none
                             side   -- столбец = длина стороны, якорь = левый
                                       верхний угол (формат MD-PIBT)
                             radius -- столбец = k, якорь = центр (наш)
  --even-policy=reject|round-up
                             что делать с чётной стороной, которую
                             центрированная модель выразить не может
  --model=PM|RM
  --task=one_shot|lifelong
  --conflict=vertex_edge|swept
  --rotate-cost=T            T_rot, только для RM
  --horizon=W                w, горизонт мульти-действенных операций

guidance
  --guidance=none|G0         none -- без поля; G0 -- одно поле на V^(0), общее для
                             всех размеров, штрафы от k не зависят (порт EPIBT)
  --guidance-pattern=grid|file
                             grid -- чередующиеся односторонние полосы (set_grid EPIBT);
                             file -- карта символов > v < ^ . @
  --guidance-file=PATH       поле для --guidance-pattern=file
  --guidance-perp=N          штраф за движение по оси без рекомендации (1)
  --guidance-opp=N           штраф за движение против рекомендации (2)
  --guidance-lane=N          ширина полосы (0 = 1)
  --guidance-priority=0|1    считать ли приоритеты по guidance-эвристике (0)
  --guidance-dump=0|1        выгрузить поле направлений рядом с результатом

planner
  --algo=PIBT|EPIBT|MD_PIBT|HET_PIBT|PP|PIBT_R|EPIBT_R|MD_PIBT_R|SQM
                             SQM = EPIBT_R + S + Q + M (algorithms/sqm)
                             *_R -- то же ядро с повторным ходом вытолкнутого агента
                             (--reroot-failed=1); без _R -- как в статьях (бейзлайн)
  --priority=sg|sd|let|area|tier-large|tier-small|size-bias|sd-aged|sg-dist
                             sg  -- важность растёт со времени с последнего
                                    попадания на цель (PIBT)
                             sd  -- ближе к цели важнее (EPIBT)
                             sg-dist -- как в скриптах MD-PIBT: sg, а до первой цели
                                    ещё + расстояние до цели в начале
                             let -- дольше идёт к текущей цели важнее
                             area -- крупный агент важнее
                             tier-large / tier-small -- ярусы по размеру, внутри sg
                             size-bias -- sg со сдвигом lambda * k (--size-bias=L)
                             sd-aged -- sd, но не бывший на цели T тактов важнее
                                    всех (--priority-age=T)
  --size-bias=L              lambda для size-bias (включает это правило)
  --priority-age=T           T для sd-aged (включает это правило)
  --tie-break=random|active|frw|fwr|passive
                             frw, fwr: лексикографически по действиям операции, как в EPIBT
                             (ход < поворот < ожидание / ход < ожидание < поворот);
                             active: больше и раньше ходов (взвешенно), passive: обратный
                             равенство операций по расстоянию: random (PIBT),
                             active (EPIBT), passive
  --rank-at-goal=0|1         one-shot: стоящий на цели ранжирует операции по расстоянию
                             (официальные скрипты), а не по номеру операции (EPIBT)
  --rank-tail=0|1            ранжировать по расстоянию конца операции, затем «ушёл с
                             цели» (официальные скрипты)
  --leaving-goal-penalty=0|1
  --wait-op=0|1              операция «только ожидание» в кандидатах
  --commit=N                 сколько тактов исполнять до перепланирования
  --size-scaling=none|linear лимиты в зависимости от размера агента
  --reroot-failed=0|1        агент, которого толкнули и он не смог уступить, всё равно
                             получает свой ход в очереди (в статьях -- нет; у SQM -- да)
  --reroot-limit=N           EPIBT, SQM: не больше N повторных корней за такт (0 = без предела)

EPIBT, SQM
  --revisit=R                L, лимит посещений агента за такт
  --revisit-inc=0|1          неудачный толчок тоже считается посещением толкающего
  --yield-sideways=0|1       вытолкнутый сначала пробует операции поперёк толчка (1)
  --repush-accepted=0|1      агента, уже получившего операцию, можно толкнуть ещё раз
                             в том же такте (hit_k <- 0, как в официальном скрипте)

SQM (по умолчанию -- алгоритм статьи)
  --yield-boost=T            T_B: после неудачного толчка A->B агент B T тактов ходит
                             сразу перед A (1)
  --yield-request=T          T_R: T тактов B предпочитает операции, освобождающие цель A (3)
  --yield-safe-top=0|1       подъём не ставит агента раньше верхнего, просьба на
                             верхнего не действует (1)
  --yield-graded=0|1         просьба упорядочивает операции B по остатку ухода (1)
  --yield-escape=0|1         Q: просьба сортирует операции по точному расстоянию ухода (1)
  --yield-hold=0|1           верхний агент стоит, пока вытолкнутый уходит (1)
  --yield-gate=0|1|2|3|4     когда пишется запись: 0 -- всегда; 1 -- если
                             k1 + k2 + 1 (+2 в RM) > w; 2, 3 -- по измеренному E;
                             4 -- всегда, удержание при любой записи верхнего (4)
  --push-tabu=T              T тактов A не толкает B повторно (0)
  --multi-push=M             M: толкать до M агентов сразу, если все меньше (4)
  --multi-push-same=0|1      толкать и агентов своего размера (k >= 1)
  --multi-push-notes=0|1     неудачный мультитолчок своего размера ставит запись всем

MD-PIBT
  --bump=C                   сколько агентов можно задеть
  --max-replan=R
  --find-path-mode=EPIBT|PIBT
  --sf-parent=latest|earliest|random
  --hf-parent=latest|earliest|random
  --queue=stack|fifo
  --soft-edges=0|1
  --replan-l2h=0|1
  --multi-hard-fail=0|1

HetPIBT
  --het-depth=D              базовая глубина просмотра (0 = у кинематики)
  --het-scale-depth=0|1      умножать глубину на отношение размеров
  --het-single-blocker=0|1   наследовать только от одного блокирующего
  --het-candidates=N         сколько позиций рассматривать на агента
  --het-chain=N              предел длины цепочки наследования

PP
  --pp-horizon=T             предел длины плана (0 = pp-horizon-factor * LB)
  --pp-horizon-factor=F
  --pp-restarts=N            перезапуски со случайным порядком приоритетов
  --pp-replan=N              период полного перепланирования (0 = по событию)

execution
  --steps=N                  0 = steps-multiplier * makespan_lb
  --prune-heuristics=N       раз в N тактов оставлять в кэше только текущие цели
                             (0 = не очищать; для длинных lifelong-прогонов)
  --steps-multiplier=M
  --budget-ms=MS             бюджет планировщика на такт
  --seed=S
  --stop-when-solved=0|1

output
  --out=DIR                  meta.json: метрики прогона и неудачные толчки
  --record-trajectories=0|1  ещё trajectories.jsonl, map.json, agents.json (для replay)
  --extra-metrics=0|1        throughput и число агентов по классам размера
  --window=N                 тактов между контрольными точками: tasks_t<T>, plan_ms_w<T> (1000)
                             (throughput_k0..k3, agents_k0..k3) и время такта tick_ms_*
  --quiet
)";
}

void apply_option(ExperimentConfig &cfg, const std::string &key,
                  const std::string &value) {
    {
        if (key == "map") cfg.map_path = value;
        else if (key == "scen") cfg.scen_path = value;
        else if (key == "goals") cfg.goals_path = value;
        else if (key == "agents") cfg.num_agents = parse_u32(value);
        else if (key == "default-k") cfg.default_k = parse_u32(value);
        else if (key == "size-column") {
            if (value == "side") cfg.size_column = AgentSet::SizeColumn::SIDE_LENGTH;
            else if (value == "radius") cfg.size_column = AgentSet::SizeColumn::RADIUS;
            else if (value == "none") cfg.size_column = AgentSet::SizeColumn::ABSENT;
            else FAILED_ASSERT("unknown size-column: " + value);
        } else if (key == "even-policy") {
            if (value == "reject") cfg.even_policy = AgentSet::EvenSidePolicy::REJECT;
            else if (value == "round-up") cfg.even_policy = AgentSet::EvenSidePolicy::ROUND_UP;
            else FAILED_ASSERT("unknown even-policy: " + value);
        }
        else if (key == "model") cfg.model = motion_model_from_string(value);
        else if (key == "task") cfg.task = task_type_from_string(value);
        else if (key == "conflict") {
            if (value == "vertex_edge") cfg.conflict = ConflictModel::VERTEX_EDGE;
            else if (value == "swept") cfg.conflict = ConflictModel::SWEPT;
            else FAILED_ASSERT("unknown conflict model: " + value);
        }
        else if (key == "rotate-cost") cfg.rotate_cost = parse_u32(value);
        else if (key == "horizon") cfg.horizon = parse_u32(value);

        else if (key == "guidance") cfg.guidance.kind = guidance_kind_from_string(value);
        else if (key == "guidance-pattern") {
            cfg.guidance.pattern = guidance_pattern_from_string(value);
        }
        else if (key == "guidance-file") {
            cfg.guidance.file = value;
            cfg.guidance.pattern = GuidancePattern::FILE;
        }
        else if (key == "guidance-perp") cfg.guidance.perp_penalty = parse_u32(value);
        else if (key == "guidance-opp") cfg.guidance.opp_penalty = parse_u32(value);
        else if (key == "guidance-lane") cfg.guidance.lane_width = parse_u32(value);
        else if (key == "guidance-priority") {
            cfg.guidance.affect_priorities = parse_bool(value);
        }
        else if (key == "guidance-dump") cfg.dump_guidance = parse_bool(value);

        else if (key == "algo") cfg.planner.algo = algo_kind_from_string(value);
        else if (key == "priority") cfg.planner.common.priority = parse_priority(value);
        else if (key == "revisit") cfg.planner.revisit_limit = parse_u32(value);
        else if (key == "revisit-inc") cfg.planner.revisit_inc_on_backtrack = parse_bool(value);
        else if (key == "bump") cfg.planner.max_bump_agents = parse_u32(value);
        else if (key == "max-replan") cfg.planner.max_replan = parse_u32(value);
        else if (key == "find-path-mode") {
            if (value == "EPIBT" || value == "epibt") cfg.planner.find_path_mode = FindPathMode::EPIBT;
            else if (value == "PIBT" || value == "pibt") cfg.planner.find_path_mode = FindPathMode::PIBT;
            else FAILED_ASSERT("unknown find-path-mode: " + value);
        }
        else if (key == "tie-break") cfg.planner.common.tie_break = tie_break_from_string(value);
        else if (key == "reroot-failed") {
            cfg.planner.common.reroot_failed = parse_bool(value);
            cfg.planner.reroot_set = true;
        }
        else if (key == "reroot-limit") cfg.planner.common.reroot_limit = parse_u32(value);
        else if (key == "yield-boost") cfg.planner.sqm.yield_boost = parse_u32(value);
        else if (key == "yield-request") cfg.planner.sqm.yield_request = parse_u32(value);
        else if (key == "push-tabu") cfg.planner.sqm.push_tabu = parse_u32(value);
        else if (key == "yield-safe-top") cfg.planner.sqm.yield_safe_top = parse_bool(value);
        else if (key == "yield-graded") cfg.planner.sqm.yield_graded = parse_bool(value);
        else if (key == "multi-push") cfg.planner.sqm.multi_push = parse_u32(value);
        else if (key == "multi-push-same") cfg.planner.sqm.multi_push_same = parse_bool(value);
        else if (key == "multi-push-notes") cfg.planner.sqm.multi_push_notes = parse_bool(value);
        else if (key == "repush-accepted") cfg.planner.repush_accepted = parse_bool(value);
        else if (key == "yield-gate") cfg.planner.sqm.yield_gate = static_cast<uint8_t>(parse_u32(value));
        else if (key == "yield-escape") cfg.planner.sqm.yield_escape = parse_bool(value);
        else if (key == "yield-hold") cfg.planner.sqm.yield_hold = parse_bool(value);
        else if (key == "priority-age") {
            cfg.planner.common.priority_age = std::stoll(value);
            cfg.planner.common.priority = PriorityRule::SD_AGED;
        }
        else if (key == "size-bias") {
            cfg.planner.common.size_bias = std::stoll(value);
            cfg.planner.common.priority = PriorityRule::SIZE_BIAS;
        }
        else if (key == "sf-parent") cfg.planner.soft_fail_parent = parse_parent(value);
        else if (key == "hf-parent") cfg.planner.hard_fail_parent = parse_parent(value);
        else if (key == "queue") {
            if (value == "stack") cfg.planner.queue_as_stack = true;
            else if (value == "fifo") cfg.planner.queue_as_stack = false;
            else FAILED_ASSERT("unknown queue order: " + value);
        }
        else if (key == "soft-edges") cfg.planner.add_soft_edges = parse_bool(value);
        else if (key == "replan-l2h") cfg.planner.allow_replan_l2h = parse_bool(value);
        else if (key == "multi-hard-fail") cfg.planner.allow_multiple_hard_fail = parse_bool(value);
        else if (key == "wait-op") cfg.planner.include_wait_operation = parse_bool(value);
        else if (key == "commit") cfg.planner.commit_steps = parse_u32(value);
        else if (key == "leaving-goal-penalty") cfg.planner.common.penalise_leaving_goal = parse_bool(value);
        else if (key == "rank-at-goal") cfg.planner.common.rank_at_goal = parse_bool(value);
        else if (key == "rank-tail") cfg.planner.common.rank_tail = parse_bool(value);
        else if (key == "yield-sideways") cfg.planner.yield_sideways = parse_bool(value);
        else if (key == "het-depth") cfg.planner.het_base_depth = parse_u32(value);
        else if (key == "het-scale-depth") cfg.planner.het_scale_depth = parse_bool(value);
        else if (key == "het-single-blocker") cfg.planner.het_single_blocker = parse_bool(value);
        else if (key == "het-candidates") cfg.planner.het_candidates = parse_u32(value);
        else if (key == "het-chain") cfg.planner.het_max_chain = parse_u32(value);
        else if (key == "pp-horizon") cfg.planner.pp_max_horizon = parse_u32(value);
        else if (key == "pp-horizon-factor") cfg.planner.pp_horizon_factor = parse_u32(value);
        else if (key == "pp-restarts") cfg.planner.pp_restarts = parse_u32(value);
        else if (key == "pp-replan") cfg.planner.pp_replan_period = parse_u32(value);
        else if (key == "size-scaling") {
            if (value == "none") cfg.planner.common.size_scaling = SizeScaling::NONE;
            else if (value == "linear") cfg.planner.common.size_scaling = SizeScaling::LINEAR;
            else FAILED_ASSERT("unknown size-scaling: " + value);
        }

        else if (key == "steps") cfg.max_steps = parse_u32(value);
        else if (key == "prune-heuristics") cfg.prune_heuristics_every = parse_u32(value);
        else if (key == "steps-multiplier") cfg.steps_multiplier = parse_u32(value);
        else if (key == "budget-ms") cfg.step_budget_ms = parse_u32(value);
        else if (key == "seed") cfg.seed = std::stoull(value);
        else if (key == "stop-when-solved") cfg.stop_when_solved = parse_bool(value);

        else if (key == "out") cfg.output_dir = value;
        else if (key == "record-trajectories") cfg.record_trajectories = parse_bool(value);
        else if (key == "extra-metrics") cfg.extra_metrics = parse_bool(value);
        else if (key == "window") cfg.window = static_cast<uint32_t>(std::stoul(value));

        else FAILED_ASSERT("unknown option --" + key + "\n\n" +
                           ExperimentConfig::usage());
    }
}

ExperimentConfig ExperimentConfig::from_args(int argc, char **argv) {
    ExperimentConfig cfg;

    for (int i = 1; i < argc; i++) {
        std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            FAILED_ASSERT(usage());
        }
        if (arg == "--quiet") {
            cfg.verbose = false;
            continue;
        }
        VERIFY(arg.rfind("--", 0) == 0, "expected --key=value, got: " + arg);

        auto eq = arg.find('=');
        VERIFY(eq != std::string::npos, "expected --key=value, got: " + arg);
        apply_option(cfg, arg.substr(2, eq - 2), arg.substr(eq + 1));
    }

    cfg.planner.common.seed = cfg.seed;
    VERIFY(!cfg.map_path.empty(), "--map is required\n\n" + usage());
    VERIFY(!cfg.scen_path.empty(), "--scen is required\n\n" + usage());
    VERIFY(cfg.planner.commit_steps >= 1, "--commit must be at least 1");
    VERIFY(!cfg.guidance.enabled() ||
                   cfg.guidance.pattern != GuidancePattern::FILE ||
                   !cfg.guidance.file.empty(),
           "--guidance-pattern=file требует --guidance-file=PATH");
    VERIFY(!cfg.guidance.enabled() ||
                   cfg.guidance.perp_penalty + cfg.guidance.opp_penalty > 0,
           "--guidance=" + std::string(guidance_kind_name(cfg.guidance.kind)) +
                   " с нулевыми --guidance-perp и --guidance-opp не отличается "
                   "от --guidance=none");

    return cfg;
}
}// namespace lamapf