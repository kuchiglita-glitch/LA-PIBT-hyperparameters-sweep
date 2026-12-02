#!/usr/bin/env python3
"""Collect meta.json of runs into one CSV row per run.

  python3 tools/collect.py DIR [--out DIR/results.csv]

Walks DIR for */meta.json. Columns: the path parts above meta.json (.../<map>/<scen>/<variant>/
s<seed> by tools/run.py), every metric of meta.json (throughput, plan_ms_mean, plan_ms_p99,
plan_ms_max, plan_timeouts, wait_prop, throughput_k*, tick_ms_*, ...) and the failed pushes of
EPIBT and SQM:
  failed_pushes      pushes rejected by backtracking (events)
  failed_pairs       (pusher, pushed, tick) with a failed push, each pair once per tick
  repeated_pairs     failed pairs that also failed at the previous tick
  max_streak         longest run of consecutive ticks with a failed push of one pair
  failed_per_tick, repeated_per_tick   the same per tick
  streaks            per pusher class k: streak length x count, e.g. "k2:1x18518 2x1318 ..."

Throughput by time window (lifelong; run_one --window=W, default 1000). meta.json keeps
tasks_t<T>: tasks finished in ticks [0, T), at T = W, 2W, ... and at the last tick. From them:
  thr_<A>_<B>   (tasks_t<B> - tasks_t<A>) / (B - A)   window [A, B), consecutive checkpoints
  thr_0_<B>     tasks_t<B> / B                        cumulative window [0, B)
  plan_ms_w<B>  mean planner time per tick in the window that ends at B
A window ratio of two variants is a ratio of their thr_<A>_<B> (same denominator B - A);
geometric means of ratios skip windows where either side finished 0 tasks.
"""
import argparse
import csv
import json
import math
import os
import re

KEY_ORDER = ["map", "scen", "variant", "seed", "model", "task", "algo", "agents", "horizon", "steps", "solved",
             "throughput", "finished_tasks", "plan_ms_mean", "plan_ms_p99", "plan_ms_max", "plan_timeouts",
             "tick_ms_mean", "wait_prop", "failed_pushes", "failed_pairs", "repeated_pairs", "max_streak",
             "failed_per_tick", "repeated_per_tick", "streaks"]


def gm(xs):
    xs = [x for x in xs if x is not None and x > 0]
    return math.exp(sum(map(math.log, xs)) / len(xs)) if xs else None


def checkpoints(r):
    """Sorted ticks T with a tasks_t<T> column."""
    return sorted(int(m.group(1)) for k in r if (m := re.fullmatch(r"tasks_t(\d+)", k)))


def add_windows(r):
    """thr_<A>_<B> per consecutive window and thr_0_<B> cumulative, from tasks_t<T>."""
    prev, prev_tasks = 0, 0.0
    for t in checkpoints(r):
        tasks = float(r[f"tasks_t{t}"])
        r[f"thr_{prev}_{t}"] = (tasks - prev_tasks) / (t - prev)
        if prev:
            r[f"thr_0_{t}"] = tasks / t
        prev, prev_tasks = t, tasks
    return r


def windows(r, cumulative=False):
    """[(A, B, column)] in tick order."""
    out, prev = [], 0
    for t in checkpoints(r):
        a = 0 if cumulative else prev
        out.append((a, t, f"thr_{a}_{t}"))
        prev = t
    return out


def read_run(run_dir):
    """One run as a flat dict, or None if meta.json is missing."""
    f = os.path.join(run_dir, "meta.json")
    if not os.path.exists(f):
        return None
    x = json.load(open(f))
    r = {"model": x.get("model"), "task": x.get("task"), "algo": x.get("algo"), "agents": x.get("agents"),
         "horizon": x.get("horizon"), "solved": x.get("solved"), "config": x.get("config")}
    r.update(x.get("metrics", {}))
    ps = x.get("push_stats")
    steps = max(1.0, float(r.get("steps") or 1))
    if ps:
        r.update(failed_pushes=ps["failed_pushes"], failed_pairs=ps["failed_pairs"],
                 repeated_pairs=ps["repeated_pairs"], max_streak=ps["max_streak"],
                 failed_per_tick=ps["failed_pushes"] / steps, repeated_per_tick=ps["repeated_pairs"] / steps,
                 streaks="; ".join(f"{k}:" + " ".join(f"{n}x{c}" for n, c in sorted(h.items(), key=lambda t: int(t[0])))
                                   for k, h in sorted(ps["streaks"].items())))
    else:
        r.update(failed_pushes=None, failed_pairs=None, repeated_pairs=None, max_streak=None,
                 failed_per_tick=None, repeated_per_tick=None, streaks="")
    return add_windows(r)


def write_csv(path, rows):
    keys = [k for k in KEY_ORDER if any(k in r for r in rows)]
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, restval="")
        w.writeheader()
        w.writerows(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("dir")
    p.add_argument("--out", help="CSV path (default DIR/results.csv)")
    a = p.parse_args()
    rows = []
    for root, _, files in os.walk(a.dir):
        if "meta.json" not in files:
            continue
        r = read_run(root)
        parts = os.path.relpath(root, a.dir).split(os.sep)
        parts = ([""] * 4 + parts)[-4:]
        r.update(map=parts[0], scen=parts[1], variant=parts[2],
                 seed=int(parts[3][1:]) if parts[3][1:].isdigit() else parts[3])
        rows.append(r)
    if not rows:
        raise SystemExit(f"no meta.json under {a.dir}")
    rows.sort(key=lambda r: (str(r["map"]), str(r["scen"]), str(r["variant"]), str(r["seed"])))
    out = a.out or os.path.join(a.dir, "results.csv")
    write_csv(out, rows)
    print(f"{len(rows)} runs -> {out}")


if __name__ == "__main__":
    main()
