#!/usr/bin/env python3
"""Plots from results.csv of tools/run.py (or tools/collect.py).

  python3 tools/plot.py windows  runs/bench/results.csv            # throughput per time window
  python3 tools/plot.py scaling  runs/bench/results.csv            # throughput and time vs agents
  python3 tools/plot.py pareto   runs/bench/results.csv            # throughput vs planner time
  python3 tools/plot.py ratio    runs/bench/results.csv --ref EPIBT # ratio to a variant per window

Common options: --out DIR (default <csv dir>/plots), --variants A,B (order and subset),
--maps, --scens (filters), --model RM|PM, --format png|pdf.

windows  one figure per (map, scen): left throughput in each window [A, B), right in [0, B).
scaling  one figure per (map, family k0/k1/k2/mix): throughput and planner ms against agents.
pareto   one figure per scen family: throughput against planner ms, one point per (map, variant).
ratio    one figure per scen family: mean(variant) / mean(ref) per map and window, bars.
Lines are means over seeds; bands go from the minimum to the maximum seed.
"""
import argparse
import csv
import math
import os
import sys
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from collect import windows  # noqa: E402


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def family(scen):
    return scen.split("-")[0]


def load(a):
    rows = list(csv.DictReader(open(a.csv)))
    keep = lambda r, key, allowed: not allowed or r.get(key) in allowed.split(",")  # noqa: E731
    rows = [r for r in rows if keep(r, "map", a.maps) and keep(r, "scen", a.scens) and keep(r, "model", a.model)]
    if not rows:
        sys.exit("no rows after filters")
    for r in rows:
        for k in list(r):
            if k.startswith("tasks_t"):
                r[k] = num(r[k])
    order = a.variants.split(",") if a.variants else sorted({r["variant"] for r in rows})
    return [r for r in rows if r["variant"] in order], order


def stats(xs):
    xs = [x for x in xs if x is not None]
    return (sum(xs) / len(xs), min(xs), max(xs)) if xs else (None, None, None)


def save(fig, a, name):
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, f"{name}.{a.format}")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print(path)


def colors(order):
    cmap = plt.get_cmap("tab10")
    return {v: cmap(i % 10) for i, v in enumerate(order)}


def plot_windows(a):
    rows, order = load(a)
    col = colors(order)
    groups = defaultdict(list)
    for r in rows:
        groups[(r["map"], r["scen"])].append(r)
    for (m, sc), rs in sorted(groups.items()):
        longest = max(rs, key=lambda r: len(windows(r)))
        fig, ax = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
        for i, cum in enumerate((False, True)):
            wins = windows(longest, cum)
            for v in order:
                vr = [r for r in rs if r["variant"] == v]
                if not vr:
                    continue
                s = [stats([num(r.get(key)) for r in vr]) for _, _, key in wins]
                xs = [b for _, b, _ in wins]
                pts = [(x, st) for x, st in zip(xs, s) if st[0] is not None]
                if not pts:
                    continue
                ax[i].plot([x for x, _ in pts], [st[0] for _, st in pts], marker="o", ms=4, color=col[v], label=v)
                ax[i].fill_between([x for x, _ in pts], [st[1] for _, st in pts], [st[2] for _, st in pts],
                                   color=col[v], alpha=0.15, lw=0)
            ax[i].set_xticks([b for _, b, _ in wins])
            ax[i].set_xticklabels([f"{x}-{b}" for x, b, _ in wins], rotation=30, fontsize=8)
            ax[i].set_xlabel("ticks")
            ax[i].set_title("window [A, B)" if not cum else "cumulative [0, B)", fontsize=10)
            ax[i].grid(alpha=0.3)
        ax[0].set_ylabel("throughput, tasks per tick")
        ax[0].legend(fontsize=8)
        fig.suptitle(f"{m}, {sc}")
        save(fig, a, f"windows_{m}_{sc}")


def plot_scaling(a):
    rows, order = load(a)
    col = colors(order)
    data = defaultdict(lambda: defaultdict(list))
    for r in rows:
        if num(r.get("throughput")) is None:
            continue
        data[(r["map"], family(r["scen"]))][(r["variant"], int(r["agents"]))].append(
            (num(r["throughput"]), num(r.get(a.time))))
    for (m, fam), d in sorted(data.items()):
        fig, ax = plt.subplots(1, 2, figsize=(11, 4))
        for v in order:
            xs = sorted(n for (vv, n) in d if vv == v)
            if not xs:
                continue
            for i, ylab in enumerate(("throughput, tasks per tick", f"{a.time}, ms")):
                s = [stats([t[i] for t in d[(v, n)]]) for n in xs]
                ax[i].plot(xs, [x[0] for x in s], marker="o", ms=3, color=col[v], label=v)
                ax[i].fill_between(xs, [x[1] for x in s], [x[2] for x in s], color=col[v], alpha=0.15, lw=0)
                ax[i].set_xlabel("agents")
                ax[i].set_ylabel(ylab)
                ax[i].grid(alpha=0.3)
        ax[1].set_yscale("log")
        ax[0].legend(fontsize=8)
        fig.suptitle(f"{m}, {fam}")
        save(fig, a, f"scaling_{m}_{fam}")


def plot_pareto(a):
    rows, order = load(a)
    col = colors(order)
    maps = sorted({r["map"] for r in rows})
    marks = dict(zip(maps, "osD^vP*X"))
    fams = defaultdict(list)
    for r in rows:
        fams[r["scen"]].append(r)
    for sc, rs in sorted(fams.items()):
        fig, ax = plt.subplots(figsize=(6.5, 4.5))
        for m in maps:
            for v in order:
                vr = [r for r in rs if r["map"] == m and r["variant"] == v]
                t, ms = stats([num(r.get(a.y)) for r in vr])[0], stats([num(r.get(a.time)) for r in vr])[0]
                if t is None or ms is None:
                    continue
                ax.scatter(ms, t, color=col[v], marker=marks[m], s=40)
        for v in order:
            ax.scatter([], [], color=col[v], marker="o", label=v)
        for m in maps:
            ax.scatter([], [], color="gray", marker=marks[m], label=m)
        ax.set_xscale("log")
        ax.set_xlabel(f"{a.time}, ms (log)")
        ax.set_ylabel(a.y)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7)
        ax.set_title(sc)
        save(fig, a, f"pareto_{sc}")


def plot_ratio(a):
    rows, order = load(a)
    ref = a.ref or order[0]
    others = [v for v in order if v != ref]
    col = colors(order)
    fams = defaultdict(list)
    for r in rows:
        fams[r["scen"]].append(r)
    for sc, rs in sorted(fams.items()):
        longest = max(rs, key=lambda r: len(windows(r)))
        wins = windows(longest) + windows(longest, True)[-1:]
        maps = sorted({r["map"] for r in rs})
        fig, axes = plt.subplots(1, len(wins), figsize=(3.2 * len(wins), 3.8), sharey=True, squeeze=False)
        for ax, (lo, hi, key) in zip(axes[0], wins):
            width = 0.8 / max(1, len(others))
            for j, v in enumerate(others):
                ys = []
                for m in maps:
                    x = stats([num(r.get(key)) for r in rs if r["map"] == m and r["variant"] == v])[0]
                    y = stats([num(r.get(key)) for r in rs if r["map"] == m and r["variant"] == ref])[0]
                    ys.append(x / y if x and y else float("nan"))
                ax.bar([i + j * width for i in range(len(maps))], ys, width, color=col[v], label=v)
                for i, yv in enumerate(ys):
                    if not math.isnan(yv):
                        ax.text(i + j * width, yv, f"{yv:.2f}", ha="center", va="bottom", fontsize=6)
            ax.axhline(1, color="k", lw=0.8)
            ax.set_xticks([i + width * (len(others) - 1) / 2 for i in range(len(maps))])
            ax.set_xticklabels([m.replace("-128-128", "").replace("-la", "") for m in maps], rotation=30, fontsize=8)
            ax.set_title(f"[{lo}, {hi})", fontsize=10)
            ax.grid(alpha=0.3, axis="y")
        if a.log:
            axes[0][0].set_yscale("log")
        axes[0][0].set_ylabel(f"throughput / {ref}")
        axes[0][0].legend(fontsize=7)
        fig.suptitle(sc)
        save(fig, a, f"ratio_{sc}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("kind", choices=["windows", "scaling", "pareto", "ratio"])
    p.add_argument("csv")
    p.add_argument("--out")
    p.add_argument("--variants", help="comma separated, in this order (default: all, sorted)")
    p.add_argument("--maps")
    p.add_argument("--scens")
    p.add_argument("--model")
    p.add_argument("--ref", help="ratio: reference variant (default: the first of --variants)")
    p.add_argument("--log", action="store_true", help="ratio: log scale")
    p.add_argument("--time", default="plan_ms_mean", help="time column (plan_ms_mean, plan_ms_p99, tick_ms_mean)")
    p.add_argument("--y", default="throughput", help="pareto: y column (throughput, thr_2000_3000, ...)")
    p.add_argument("--format", default="png")
    a = p.parse_args()
    a.out = a.out or os.path.join(os.path.dirname(os.path.abspath(a.csv)), "plots")
    {"windows": plot_windows, "scaling": plot_scaling, "pareto": plot_pareto, "ratio": plot_ratio}[a.kind](a)


if __name__ == "__main__":
    main()
