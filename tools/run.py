#!/usr/bin/env python3
"""Run planners with any hyperparameters on scenarios and collect the per-run metrics.

Every run is one call of build/run_one. A finished run (meta.json present) is kept, so an
interrupted sweep continues where it stopped. Only meta.json is written per run (metrics,
failed pushes); no per-tick log unless --extra="--record-trajectories=1".
At the end: <out>/results.csv (one row per run) and <out>/summary.md (mean over seeds and
geometric mean ratio to the reference variant).

  python3 tools/run.py --preset EPIBT,SQM --maps warehouse-la --scens mix-occ100 --seeds 1-3
  python3 tools/run.py --variant "w5=--algo=EPIBT --horizon=5 --revisit=100 --revisit-inc=1" \\
      --preset EPIBT --maps random-128-128-10-la,room-128-128-la --scens k1-n0300,k2-n0120 --model PM
  python3 tools/run.py --map maps/warehouse-la/warehouse-la.map \\
      --scen maps/warehouse-la/scen/hetero/warehouse-la-mix-occ100-s1.scen --preset SQM --seeds 1-5
  python3 tools/run.py --grid "E=--algo=EPIBT --horizon={3,4,5} --tie-break={random,active}" \\
      --maps warehouse-la --scens k1-n0300 --seeds 1-3 --steps 3000 --out runs/tune
  python3 tools/run.py @experiments/example.args     # arguments from a file, one per line
  python3 tools/run.py --list-presets
  python3 tools/collect.py runs/bench            # results.csv of any directory of runs

--grid expands every {a,b,...} into all combinations: the line above gives six variants
E_3_random, E_3_active, ..., E_5_active.

Throughput by time window: every run keeps tasks_t<T> (tasks finished in [0, T)) at
T = W, 2W, ... (--window W, default 1000) and at the last tick; results.csv adds
thr_<A>_<B> for the windows [A, B) and thr_0_<B> for [0, B) (tools/collect.py).
summary.md: tables per window, ratios to --ref per window.

Scenario names: kK-nNNNN (one size class k, N agents, maps/<map>/scen/homo/) and mix-occNNN
(1x1, 3x3, 5x5 of equal area, occupancy NNN/1000, maps/<map>/scen/hetero/); file
<map>-<scen>-s<seed>.scen. Generate them first: python3 tools/make_scenarios.py (see README).
"""
import argparse
import itertools
import os
import re
import shlex
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from collect import read_run, write_csv, gm, windows  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

# SQM with S, Q, M off and notes only when E > w is EPIBT_R
_OFF = ("--yield-boost=0 --yield-request=0 --yield-safe-top=0 --yield-graded=0 --yield-escape=0 "
        "--yield-hold=0 --yield-gate=1 --multi-push=0")
PRESETS = {
    # baselines with the settings of the papers / official codes
    "PIBT": "--algo=PIBT",
    "EPIBT": "--algo=EPIBT --tie-break=active --revisit=10",
    "MDPIBT": "--algo=MD_PIBT --bump=1000 --max-replan=1000 --sf-parent=latest --hf-parent=earliest",
    "HETPIBT": "--algo=HET_PIBT",
    "PP": "--algo=PP",
    # one-shot: settings of the official multi-size scripts (epibt_multi_size.py, multi_size_MDPIBT.py)
    "EPIBT_OS": "--algo=EPIBT --tie-break=random --revisit=100 --revisit-inc=1 "
                "--rank-at-goal=1 --rank-tail=1 --wait-op=1",
    # epibt_multi_size.py exactly (no sideways yield, repush of accepted agents, its priority)
    "EPIBT_OFF": "--algo=EPIBT --tie-break=random --revisit=100 --revisit-inc=1 "
                 "--rank-at-goal=1 --rank-tail=1 --wait-op=1 --priority=sg-dist --yield-sideways=0 --repush-accepted=1",
    "MDPIBT_OS": "--algo=MD_PIBT --bump=1000 --max-replan=100 --sf-parent=latest --hf-parent=earliest "
                 "--rank-at-goal=1 --rank-tail=1 --wait-op=1",
    # SQM (defaults: T_B 1, T_R 3, M 4, gate 4) on the EPIBT settings
    "SQM": "--algo=SQM --tie-break=active --revisit=10",
    # ablation ladder of the four ideas: E -> R -> S -> SQ -> SQM
    "E": "--algo=EPIBT",
    "R": "--algo=SQM " + _OFF,
    "S": "--algo=SQM --yield-graded=0 --yield-escape=0 --multi-push=0 --yield-gate=1",
    "SQ": "--algo=SQM --multi-push=0 --yield-gate=1",
    "SQM_": "--algo=SQM",
}


def seeds_of(text):
    out = []
    for part in text.split(","):
        a, _, b = part.partition("-")
        out.extend(range(int(a), int(b or a) + 1))
    return out


def scen_file(root, m, scen, seed):
    sub = "hetero" if scen.startswith("mix") else "homo"
    return os.path.join(root, m, "scen", sub, f"{m}-{scen}-s{seed}.scen")


def variants_of(a):
    vs = []
    for p in [x for x in (a.preset or "").split(",") if x]:
        if p not in PRESETS:
            sys.exit(f"unknown preset {p}; --list-presets shows them")
        vs.append((p, PRESETS[p]))
    for v in a.variant or []:
        name, sep, flags = v.partition("=")
        if not sep or not name:
            sys.exit(f"--variant wants NAME=FLAGS, got {v!r}")
        vs.append((name, flags))
    for v in a.grid or []:
        name, sep, flags = v.partition("=")
        if not sep or not name:
            sys.exit(f"--grid wants NAME=FLAGS, got {v!r}")
        vs.extend(expand_grid(name, flags))
    if not vs:
        sys.exit("nothing to run: give --preset or --variant")
    names = [n for n, _ in vs]
    if len(set(names)) != len(names):
        sys.exit(f"variant names repeat: {names}")
    return vs


def expand_grid(name, flags):
    """'E=--horizon={3,4} --tie-break={random,active}' -> E_3_random, E_3_active, E_4_random, ..."""
    choices = [c.split(",") for c in re.findall(r"\{([^}]*)\}", flags)]
    if not choices:
        return [(name, flags)]
    parts = re.split(r"\{[^}]*\}", flags)
    out = []
    for combo in itertools.product(*choices):
        text = parts[0] + "".join(v + p for v, p in zip(combo, parts[1:]))
        out.append(("_".join([name] + [re.sub(r"[^A-Za-z0-9.+-]", "", v) for v in combo]), text))
    return out


def instances(a):
    """(map_name, scen_name, map_file, seed -> scen_file)."""
    if a.scen:
        if not a.map:
            sys.exit("--scen needs --map FILE")
        mname = os.path.splitext(os.path.basename(a.map))[0]
        return [(mname, os.path.splitext(os.path.basename(f))[0], a.map, (lambda s, f=f: f)) for f in a.scen]
    if not a.maps or not a.scens:
        sys.exit("give --maps and --scens (scenario names), or --map and --scen (files)")
    out = []
    for m in a.maps.split(","):
        mf = os.path.join(a.map_root, m, f"{m}.map")
        for sc in a.scens.split(","):
            out.append((m, sc, mf, (lambda s, m=m, sc=sc: scen_file(a.scen_root, m, sc, s))))
    return out


def summary(path, rows, names, ref):
    """Means over seeds; ratio to ref = mean(variant) / mean(ref) per instance, geometric mean over
    instances where both are > 0 (the count n/N of such instances is shown)."""
    by = {(r["map"], r["scen"], r["variant"], r["seed"]): r for r in rows}
    cases = sorted({(r["map"], r["scen"]) for r in rows})
    seeds = sorted({r["seed"] for r in rows})

    def mean(m, sc, v, key):
        xs = [by[(m, sc, v, s)].get(key) for s in seeds if (m, sc, v, s) in by]
        xs = [x for x in xs if x is not None and x != ""]
        return sum(xs) / len(xs) if xs else None

    def ratio(m, sc, v, key):
        x, y = mean(m, sc, v, key), mean(m, sc, ref, key)
        return x / y if x and y else None

    f = lambda x, d=3: "—" if x is None else f"{x:.{d}f}"  # noqa: E731
    head = "| map | scen | " + " | ".join(names) + " |"
    sep = "|---|---|" + "---|" * len(names)

    def table(title, key, d):
        out = [f"## {title}", "", head, sep]
        for m, sc in cases:
            out.append(f"| {m} | {sc} | " + " | ".join(f(mean(m, sc, v, key), d) for v in names) + " |")
        return out + [""]

    def ratio_table(title, key):
        out = [f"## {title}", "", head, sep]
        for m, sc in cases:
            out.append(f"| {m} | {sc} | " + " | ".join(f(ratio(m, sc, v, key), 2) for v in names) + " |")
        cells = []
        for v in names:
            rs = [ratio(m, sc, v, key) for m, sc in cases]
            ok = [x for x in rs if x]
            cells.append(f"{f(gm(ok), 2)} ({len(ok)}/{len(rs)})")
        return out + ["| geo-mean | | " + " | ".join(cells) + " |", ""]

    md = ["# Summary", "", f"Mean over seeds {seeds}. Ratio to `{ref}`: mean / mean per instance; geo-mean over "
          "instances where both are > 0 (n/N).", ""]
    md += table("throughput, tasks per tick", "throughput", 3)
    md += ratio_table(f"throughput / {ref}", "throughput")
    longest = max(rows, key=lambda r: len(windows(r)))
    if len(windows(longest)) > 1:
        for cum in (False, True):
            for a, b, key in windows(longest, cum)[cum:]:
                md += table(f"throughput in [{a}, {b}), tasks per tick", key, 3)
                md += ratio_table(f"throughput in [{a}, {b}) / {ref}", key)
    for title, key, d in (("planner ms per tick, mean", "plan_ms_mean", 1), ("planner ms per tick, p99", "plan_ms_p99", 1),
                          ("timeouts (ticks over budget)", "plan_timeouts", 0),
                          ("failed pushes per tick", "failed_per_tick", 2),
                          ("repeated failed pairs per tick", "repeated_per_tick", 3)):
        md += table(title, key, d)
    open(path, "w").write("\n".join(md) + "\n")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                fromfile_prefix_chars="@")
    g = p.add_argument_group("what to run")
    g.add_argument("--preset", help="comma separated: " + ",".join(PRESETS))
    g.add_argument("--variant", action="append", metavar="NAME=FLAGS",
                   help="any run_one flags under a name (build/run_one --help); repeatable")
    g.add_argument("--grid", action="append", metavar="NAME=FLAGS",
                   help="like --variant, every {a,b,...} expands into all combinations; repeatable")
    g.add_argument("--extra", default="", help="flags added to every run, e.g. --extra=\"--guidance=G0\"")
    g = p.add_argument_group("instances")
    g.add_argument("--maps", help="map names, comma separated (maps/<name>/<name>.map)")
    g.add_argument("--scens", help="scenario names: kK-nNNNN or mix-occNNN, comma separated")
    g.add_argument("--scen-root", default=os.path.join(ROOT, "maps"), help="directory with <map>/scen/")
    g.add_argument("--map-root", default=os.path.join(ROOT, "maps"), help="directory with <map>/<map>.map")
    g.add_argument("--map", help="map file, with --scen")
    g.add_argument("--scen", action="append", help="scenario file; repeatable")
    g.add_argument("--seeds", default="1-3", help="e.g. 1-25 or 1,3,7: scenario file s<seed> and planner seed")
    g = p.add_argument_group("run")
    g.add_argument("--model", default="RM", help="RM or PM")
    g.add_argument("--task", default="lifelong", help="lifelong or one_shot")
    g.add_argument("--steps", type=int, default=1000, help="ticks per run (one_shot: 0 = 10 x lower bound)")
    g.add_argument("--horizon", type=int, default=3, help="w (a variant may set its own --horizon)")
    g.add_argument("--priority", default="sd", help="priority rule (a variant may set its own)")
    g.add_argument("--window", type=int, default=1000, help="ticks between throughput checkpoints")
    g.add_argument("--budget-ms", type=int, default=1000, help="planner budget per tick")
    g.add_argument("--jobs", type=int, default=os.cpu_count(), help="parallel runs")
    g.add_argument("--bin", default=os.path.join(ROOT, "build"), help="directory with run_one")
    g.add_argument("--out", default=os.path.join(ROOT, "runs", "bench"),
                   help="results: <out>/<model>/<map>/<scen>/<variant>/s<seed>/meta.json")
    g.add_argument("--ref", help="reference variant for the ratios (default: the first)")
    g.add_argument("--force", action="store_true", help="rerun finished runs")
    g.add_argument("--dry-run", action="store_true", help="print the commands only")
    g.add_argument("--report-only", action="store_true", help="only rebuild results.csv and summary.md")
    g.add_argument("--list-presets", action="store_true")
    a = p.parse_args()

    if a.list_presets:
        for k, v in PRESETS.items():
            print(f"  {k:10s} {v}")
        return

    variants = variants_of(a)
    seeds = seeds_of(a.seeds)
    # flags of a variant come after these and win
    fixed = [f"--model={a.model}", f"--task={a.task}", f"--horizon={a.horizon}", f"--priority={a.priority}",
             f"--budget-ms={a.budget_ms}", f"--steps={a.steps}", f"--window={a.window}", "--commit=1", "--extra-metrics=1", "--quiet"]

    jobs, missing = [], []
    for m, sc, mf, sf in instances(a):
        if not os.path.exists(mf):
            sys.exit(f"no map {mf}")
        for name, flags in variants:
            for s in seeds:
                scen = sf(s)
                if not os.path.exists(scen):
                    missing.append(scen)
                    continue
                out = os.path.join(a.out, a.model, m, sc, name, f"s{s}")
                cmd = [os.path.join(a.bin, "run_one"), f"--map={mf}", f"--scen={scen}", f"--seed={s}",
                       f"--out={out}"] + fixed + shlex.split(flags) + shlex.split(a.extra)
                jobs.append(((m, sc, name, s), out, cmd))
    if missing:
        print(f"{len(set(missing))} scenario files missing (tools/make_scenarios.py), skipped, e.g. {missing[0]}",
              file=sys.stderr)
    if not jobs:
        sys.exit("no runs")
    if a.dry_run:
        for _, _, cmd in jobs:
            print(" ".join(shlex.quote(c) for c in cmd))
        return

    if not a.report_only:
        if not os.path.exists(os.path.join(a.bin, "run_one")):
            sys.exit(f"{a.bin}/run_one not found: run make first")

        def run(job):
            _, out, cmd = job
            if not a.force and os.path.exists(os.path.join(out, "meta.json")):
                return f"kept {out}"
            os.makedirs(out, exist_ok=True)
            with open(os.path.join(out, "cmd.txt"), "w") as f:
                f.write(" ".join(shlex.quote(c) for c in cmd) + "\n")
            t0 = time.time()
            res = subprocess.run(cmd, capture_output=True, text=True, stdin=subprocess.DEVNULL)
            # one-shot returns 1 when not solved: meta.json is still written
            if not os.path.exists(os.path.join(out, "meta.json")):
                return f"FAILED {out}: {res.stderr.strip()[-400:]}"
            return f"ran  {out} ({time.time() - t0:.0f} s)"

        failed = 0
        with ThreadPoolExecutor(max_workers=a.jobs) as pool:
            for i, msg in enumerate(pool.map(run, jobs), 1):
                failed += msg.startswith("FAILED")
                print(f"[{i}/{len(jobs)}] {msg}", flush=True)
        if failed:
            print(f"{failed} runs FAILED", file=sys.stderr)

    rows = []
    for (m, sc, name, s), out, _ in jobs:
        r = read_run(out)
        if r:
            r.update(map=m, scen=sc, variant=name, seed=s)
            rows.append(r)
    if not rows:
        print("no finished runs")
        return
    os.makedirs(a.out, exist_ok=True)
    write_csv(os.path.join(a.out, "results.csv"), rows)
    names = [n for n, _ in variants]
    ref = a.ref or names[0]
    if ref not in names:
        sys.exit(f"--ref {ref} is not a variant: {names}")
    summary(os.path.join(a.out, "summary.md"), rows, names, ref)
    print(f"{len(rows)} runs -> {a.out}/results.csv, {a.out}/summary.md")


if __name__ == "__main__":
    main()
