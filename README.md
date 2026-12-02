# la_mapf — семейство PIBT для агентов большого размера (LA-MAPF)

Квадратные агенты `(2k+1)×(2k+1)`, `k ∈ {0, 1, 2, …}`, модели движения PM и RM, задачи
one-shot и lifelong. В репозитории — бейзлайны (PIBT, EPIBT, MD-PIBT, HetPIBT, PP) и наш
алгоритм **SQM** = EPIBT_R + S (память о неудачных толчках) + Q (порядок по расстоянию
ухода) + M (мультитолчок агентов меньшего размера).

## Содержание

1. [Постановка](#1-постановка)
2. [Структура](#2-структура)
3. [Сборка](#3-сборка)
4. [Сценарии](#4-сценарии)
5. [Запуск](#5-запуск)
6. [Алгоритмы и гиперпараметры](#6-алгоритмы-и-гиперпараметры)
7. [Метрики и результаты](#7-метрики-и-результаты)
8. [EPIBT и официальный скрипт](#8-epibt-и-официальный-скрипт)

## 1. Постановка

Карта — сетка MovingAI (`.map`): клетка свободна (`.`) или занята (`@`), `V` — свободные
клетки. Агент класса `k` занимает квадрат `B(v, k)` — клетки на расстоянии `≤ k` от
центра `v` по Чебышёву. Стоять он может только в `V^(k) = { v : B(v, k) ⊆ V }` (эрозия
карты, `environment/grid.hpp`).

Два агента пересекаются, если `max(|Δrow|, |Δcol|) ≤ k_i + k_j`. Проверяются вершинные
и рёберные конфликты футпринтов; `--conflict=swept` добавляет заметаемую область
(`environment/collision.hpp`).

| модель | действия | состояние |
|---|---|---|
| PM | EAST, SOUTH, WEST, NORTH, WAIT | клетка |
| RM | FORWARD, ROTATE_CW, ROTATE_CCW, WAIT | клетка + ориентация |

Поворот квадрата не меняет занятые клетки, поэтому модель конфликтов у PM и RM общая.

- **one-shot** — одна цель на агента, прогон заканчивается, когда все на целях;
- **lifelong** — дошедший агент сразу получает новую случайную цель из своей компоненты.

Эвристика — точные расстояния в графе своего класса (`G^(k)`, в RM ещё × 4 ориентации),
строки считаются лениво (`environment/heuristic_matrix.hpp`).

## 2. Структура

```
algorithms/
  base.hpp            интерфейс Planner: plan(world) -> действия
  common/             операции длины w, таблица резервирования, StepContext (приоритеты,
                      кандидаты), наследование плана, PushLog (неудачные толчки)
  pibt/               PIBT
  epibt/              EPIBT (бейзлайн, см. раздел 8)
  sqm/                SQM = EPIBT_R + S + Q + M
  md_pibt/            MD-PIBT
  hetpibt/            HetPIBT
  pp/                 приоритетное планирование (бейзлайн)
environment/          карта, эрозия, кинематика PM/RM, граф, эвристика, конфликты,
                      мир (позиции, цели, приоритеты), guidance G0
metrics/              throughput, время такта, ожидания, one-shot soc/makespan
benchmarks/           загрузка .scen, генератор синтетических карт и сценариев (gen_bench)
runner/               разбор флагов, исполнитель тактов, запись meta.json
scripts/              run_one.cpp (один прогон), gen_bench.cpp
tests/                юнит- и сценарные тесты (make test)
tools/                Python: сценарии, прогоны, сбор результатов, графики
  make_scenarios.py   сценарии рядом с картами (homo / hetero)
  make_paper_scen.py  смеси 1x1 + 5x5 из статьи MD-PIBT (one-shot)
  check_scenarios.py  независимая проверка сценариев; test_scenarios.py — её мутанты
  run.py              прогоны: варианты x карты x сценарии x сиды, results.csv, summary.md
  collect.py          results.csv из любого каталога прогонов (+ throughput по окнам)
  plot.py             графики: по окнам, от числа агентов, throughput–время, отношения
  capacity.py         сколько агентов размера k максимум помещается на карту
  official/           официальные мультиразмерные скрипты MD-PIBT (EPIBT, MD-PIBT) и обёртка
visualization/        карта, метрики, replay траекторий
maps/                 карты .map (сценарии генерируются, в репозиторий не входят)
experiments/          файлы аргументов для tools/run.py (@файл)
```

## 3. Сборка

Нужны `g++` с C++17 (или clang), `make` (или CMake ≥ 3.16), Python 3 с `numpy`, `scipy`,
`matplotlib` (`pip install -r tools/requirements.txt`).

```
make -j            # build/run_one, build/gen_bench, тесты; release -O2
make test          # все тесты по порядку
make debug         # ASan + UBSan в build/debug/
make help
```

или `cmake -B build && cmake --build build -j`.

## 4. Сценарии

Сценарии не хранятся в репозитории: генерация детерминирована (сид в имени файла), файлы
восстанавливаются побайтно.

```
make scenarios                                  # 3 карты, сиды 1-10, homo и hetero
python3 tools/make_scenarios.py --maps empty-64-64,brc202d-la --seeds 1-25
python3 tools/make_scenarios.py --maps warehouse-la --kind homo \
    --n1 50,100,150,200,250,300,350,400,450,500 --n2 20,40,60,80,100,120,140,160,180,200 --seeds 1-5
python3 tools/make_scenarios.py --counts        # только число агентов, без файлов
python3 tools/make_paper_scen.py                # one-shot смеси статьи MD-PIBT
make scenarios-check                            # проверка: Python + загрузка в C++
```

Раскладка:

```
maps/<map>/scen/homo/<map>-k<k>-n<NNNN>-s<seed>.scen     один класс k, NNNN агентов
maps/<map>/scen/hetero/<map>-mix-occ<NNN>-s<seed>.scen   1x1, 3x3, 5x5 равной площади, занятость NNN/1000
maps/<map>/scen/paper/<map>-mix-S<SSSS>-s<seed>.scen     1x1 + 5x5 (make_paper_scen.py)
maps/<map>/scen/manifest.csv
```

По умолчанию: homo — `k0`: 500…4500 шаг 500, `k1`: 50…450 шаг 50, `k2`: 20…180 шаг 20;
hetero — занятость 0.025, 0.05, …, 0.25. Старты и цели — в наибольшей компоненте `V^(k)`,
футпринты стартов не пересекаются между собой, как и футпринты целей.

Вместимость карт — `python3 tools/capacity.py`: максимум агентов класса `k` с попарно
непересекающимися футпринтами, центры в наибольшей компоненте `V^(k)` (точно, MILP; все
значения ниже доказанно оптимальны). `rsa` — сколько набирает случайная расстановка до
насыщения: генератор (случайный) больше этого не поставит.

| карта | \|V\| | 1x1 | 3x3 max (rsa) | 5x5 max (rsa) |
|---|---|---|---|---|
| brc202d-la | 16841 | 16841 | 1684 (≈1189) | 530 (≈359) |
| random-128-128-10-la | 14744 | 14744 | 1391 (≈993) | 400 (≈278) |
| warehouse-la | 12766 | 12766 | 1040 (≈821) | 487 (≈338) |
| empty-64-64 | 4096 | 4096 | 441 (≈302) | 144 (≈97) |
| room-128-128-la | 14828 | 14828 | 1604 (≈1084) | 576 (≈348) |

Формат — родной (`# format: native`): столбцы id, карта, ширина, высота, `x_s`, `y_s`,
`x_g`, `y_g`, 0, `k`, начальное направление (RM); координаты — центр агента. Формат
MD-PIBT (сторона квадрата, якорь — левый верхний угол) читается через
`--size-column=side`.

## 5. Запуск

Один прогон:

```
build/run_one --map=maps/warehouse-la/warehouse-la.map \
    --scen=maps/warehouse-la/scen/hetero/warehouse-la-mix-occ100-s1.scen \
    --model=RM --task=lifelong --steps=1000 --budget-ms=1000 --seed=1 \
    --algo=SQM --horizon=3 --revisit=10 --tie-break=active --priority=sd --out=runs/x
build/run_one --help         # все флаги
```

Пишется только `runs/x/meta.json` (конфигурация, метрики, неудачные толчки). Пошаговый
лог — лишь с `--record-trajectories=1` (`trajectories.jsonl`, `map.json`, `agents.json`
для `visualization/replay.py`).

Серия прогонов (готовые прогоны пропускаются, прерванная серия продолжается):

```
python3 tools/run.py --preset EPIBT,SQM,MDPIBT --model RM \
    --maps warehouse-la,random-128-128-10-la,room-128-128-la \
    --scens mix-occ100,k1-n0300,k2-n0120 --seeds 1-25 --steps 1000 --jobs 8 --out runs/main
python3 tools/run.py --variant "E5=--algo=EPIBT --horizon=5 --revisit=100 --revisit-inc=1" \
    --variant "SQM_B3=--algo=SQM --yield-boost=3" --maps warehouse-la --scens mix-occ200 --seeds 1-5
python3 tools/run.py --grid "E=--algo=EPIBT --horizon={3,4,5} --tie-break={random,active}" \
    --grid "S=--algo=SQM --horizon={3,4} --revisit={10,100}" \
    --maps warehouse-la,brc202d-la --scens k1-n0300 --seeds 1-3 --steps 3000 --out runs/tune
python3 tools/run.py @experiments/example.args   # аргументы из файла, по одному на строку
python3 tools/run.py --list-presets
```

`--grid` раскрывает каждое `{a,b,…}` во все комбинации: `E_3_random`, `E_3_active`, …
`--window=W` (1000) — шаг контрольных точек throughput.

Графики (`<csv dir>/plots/`, фильтры `--variants`, `--maps`, `--scens`, `--model`):

```
python3 tools/plot.py windows runs/main/results.csv    # throughput в окнах [A,B) и [0,B)
python3 tools/plot.py ratio   runs/main/results.csv --ref EPIBT --variants EPIBT,SQM
python3 tools/plot.py pareto  runs/main/results.csv    # throughput от времени планировщика
python3 tools/plot.py scaling runs/main/results.csv    # throughput и время от числа агентов
```

Карта, эрозии и replay (нужен `--record-trajectories=1`) — `visualization/`.

Результат: `<out>/<model>/<map>/<scen>/<variant>/s<seed>/{meta.json,cmd.txt}` (только
метрики, без пошагового лога), сводка `<out>/results.csv` (строка на прогон) и
`<out>/summary.md` (средние по сидам; по каждому окну throughput и отношение к `--ref`,
по умолчанию к первому варианту). Флаги варианта идут после общих (`--horizon`, `--priority`, …) и
перекрывают их.

One-shot со скриптами MD-PIBT (Python, медленно):

```
python3 tools/official/run_official.py --algo epibt --map maps/empty-64-64/empty-64-64.map \
    --scen maps/empty-64-64/scen/paper/empty-64-64-mix-S0100-s1.scen --seed 1 --out runs/official/e1
```

## 6. Алгоритмы и гиперпараметры

| `--algo` | что |
|---|---|
| `PIBT` | PIBT, операции длины 1 |
| `EPIBT` | PIBT над операциями длины `w` (`algorithms/epibt`) |
| `SQM` | EPIBT_R + S + Q + M (`algorithms/sqm`) |
| `MD_PIBT` | MD-PIBT |
| `HET_PIBT` | HetPIBT |
| `PP` | приоритетное планирование |
| `*_R` | то же с `--reroot-failed=1`: вытолкнутый и не уступивший агент всё равно получает свой корневой вызов |

Общие флаги: `--horizon=w`, `--priority=sd|sg|sg-dist|…`, `--tie-break=…`,
`--rank-tail`, `--rank-at-goal`, `--wait-op`, `--commit`, `--guidance=none|G0`.

`--tie-break` — порядок операций с равным расстоянием до цели:

| значение | порядок |
|---|---|
| `random` | случайный (RND статьи EPIBT) |
| `frw` | лексикографически по действиям: ход < поворот < ожидание (FRW статьи) |
| `fwr` | ход < ожидание < поворот (FWR статьи) |
| `active` | наш: больше ходов и раньше (взвешенная сумма), затем повороты, ожидания |
| `passive` | обратный `active` (для сравнения, плохой) |

В PM поворотов нет: `frw` = `fwr`.

EPIBT и SQM: `--revisit=L`, `--revisit-inc` (неудачный толчок тоже считается посещением),
`--yield-sideways` (вытолкнутый сначала пробует операции поперёк толчка, по умолчанию 1),
`--repush-accepted`.

SQM (по умолчанию — версия статьи):

| флаг | смысл | по умолчанию |
|---|---|---|
| `--yield-boost=T_B` | после неудачного толчка A→B агент B `T_B` тактов планирует сразу перед A | 1 |
| `--yield-request=T_R` | `T_R` тактов B предпочитает операции, освобождающие цель A | 3 |
| `--yield-graded`, `--yield-escape` | Q: порядок операций B по остатку ухода и точному расстоянию ухода (BFS) | 1, 1 |
| `--yield-hold` | верхний агент стоит, пока вытолкнутый уходит | 1 |
| `--yield-safe-top` | подъём не ставит агента выше верхнего | 1 |
| `--yield-gate` | когда пишется запись о толчке (0–4, см. `--help`) | 4 |
| `--multi-push=M` | M: толкать до M агентов сразу, если все меньше толкающего | 4 |

С выключенными S, Q, M (`run.py --preset R`) SQM совпадает с EPIBT_R. Лестница абляции:
пресеты `E`, `R`, `S`, `SQ`, `SQM_`.

MD-PIBT: `--bump=C`, `--max-replan=R`, `--sf-parent`, `--hf-parent`, `--find-path-mode`.

Guidance: `--guidance=G0` — поле направлений EPIBT (чередующиеся односторонние полосы,
`--guidance-pattern=grid` или `--guidance-file`), одно на `V^(0)` для всех размеров;
штрафы `--guidance-perp`, `--guidance-opp` меняют только порядок кандидатов.

## 7. Метрики и результаты

`meta.json` → `metrics`:

| метрика | смысл |
|---|---|
| `throughput` | выполненных задач за такт, все агенты |
| `finished_tasks` | задач за прогон |
| `plan_ms_mean`, `plan_ms_p99`, `plan_ms_max` | время решения планировщика за такт |
| `plan_timeouts` | тактов, где планировщик упёрся в `--budget-ms` |
| `wait_prop` | доля действий без смены клетки |
| `soc`, `makespan` (+ `_lb`) | one-shot |
| `throughput_k*`, `agents_k*`, `tick_ms_*` | с `--extra-metrics=1` (tools/run.py включает) |
| `tasks_t<T>` | задач, выполненных в тактах `[0, T)`; `T = W, 2W, …` и последний такт (`--window=W`) |
| `plan_ms_w<T>` | среднее время планировщика за такт в окне, которое кончается в `T` |

Throughput по окнам (`tools/collect.py` добавляет в CSV):
`thr_<A>_<B> = (tasks_t<B> − tasks_t<A>) / (B − A)` — окно `[A, B)`;
`thr_0_<B> = tasks_t<B> / B` — накопленный с начала. Задача засчитывается в такт, в
котором агент встал на цель; после такта с индексом `t` (с нуля) выполнено `t + 1` тактов,
поэтому `tasks_t1000` — ровно такты 0…999. Проверено пересчётом из `trajectories.jsonl`.
Отношение вариантов в окне — отношение средних по сидам; среднее по картам —
геометрическое по случаям, где оба > 0 (в summary.md указано n/N).

`meta.json` → `push_stats` (EPIBT, SQM): неудачный толчок (a, b) в такте t — a толкнул b,
и откат отверг толчок.

| поле | смысл |
|---|---|
| `failed_pushes` | всего неудачных толчков |
| `failed_pairs` | пар (a, b, t), пара — раз за такт |
| `repeated_pairs` | пар, неудачных и в такте t − 1 (повторные) |
| `max_streak` | самая длинная серия тактов подряд с неудачным толчком одной пары |
| `streaks` | по классу толкающего `k`: длина серии → число серий |

`tools/collect.py` сводит это в CSV (ещё `failed_per_tick`, `repeated_per_tick`).

## 8. EPIBT и официальный скрипт

`algorithms/epibt` — EPIBT без добавок SQM. Против `epibt_multi_size.py` из репозитория
MD-PIBT (`tools/official/`):

| | официальный скрипт | `--algo=EPIBT` | флаги для совпадения |
|---|---|---|---|
| операции | BFS по 5 ходам (с ожиданием) на `w` шагов, не больше 625 путей | все операции длины `w` | — (при `w ≤ 4` в PM совпадает) |
| ранжирование | (расстояние конца, ушёл с цели, случайно) | по умолчанию — первое попадание на цель, ничьи `--tie-break` | `--rank-tail=1 --tie-break=random` |
| стоящий на цели | ранжирует так же | номер операции | `--rank-at-goal=1` |
| операция «ждать» | всегда | только на цели | `--wait-op=1` |
| приоритет | `h(start)` + такты не на цели + ε | `--priority` | `--priority=sg-dist` |
| лимит посещений | `revisitLimit` 100, `visited[k] += 1` при откате | `--revisit=3` | `--revisit=100 --revisit-inc=1` |
| повторный толчок принятого | да (`hit[k] = 0` при успехе) | нет | `--repush-accepted=1` |
| уступка поперёк толчка | нет | да | `--yield-sideways=0` |
| вытолкнутый без своего хода | да | да | — |
| бюджет | общий лимит времени прогона | `--budget-ms` на такт | — |
| модель | только PM | PM и RM | `--model=PM` |

Пресет `tools/run.py --preset EPIBT_OS` — настройки one-shot прогонов, на которых считались
результаты (`--yield-sideways=1`, `--repush-accepted=0` по умолчанию). Полное совпадение с
официальным скриптом — пресет `EPIBT_OFF`. Разница существенна: на `empty-64-64`, смесь
S = 200 (1x1 + 5x5, one-shot PM, сиды 1–5) решено 5/5 с `EPIBT_OS` и 1/5 с `EPIBT_OFF`
(официальный скрипт на тех же сценариях раньше — 2/5); почти вся разница от
`--yield-sideways` (без него 2/5), `--repush-accepted=1` даёт 4/5.
Lifelong-настройки EPIBT (`--preset EPIBT`: `--tie-break=active --revisit=10`) взяты из
C++-кода статьи EPIBT; RM — оттуда же.
