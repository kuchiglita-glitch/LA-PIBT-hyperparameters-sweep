"""Plots from the CSV written by run_sweep.

The X axis is explicit because LA has several non-interchangeable ones: agent
count, area occupancy (occ), size spread (rho), horizon w, limit C. Comparing
algorithms by agent count across different k is meaningless -- 200 agents of
5x5 and 200 of 1x1 are different densities -- so the right axis is usually occ.

  python3 visualization/draw_metrics.py results/sweep.csv --x=horizon --y=soc_ratio
  python3 visualization/draw_metrics.py results/sweep.csv --x=bump --y=throughput \
      --group=algo --filter=model=RM
"""
from __future__ import annotations

import argparse
import os
import sys
from collections import defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from common import read_metrics_csv


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("csv")
    parser.add_argument("--x", default="agents")
    parser.add_argument("--y", default="soc_ratio")
    parser.add_argument("--group", default="algo", help="column that defines the curves")
    parser.add_argument("--filter", action="append", default=[],
                        help="column=value, repeatable")
    parser.add_argument("--save")
    parser.add_argument("--list", action="store_true", help="list available columns")
    args = parser.parse_args()

    rows = read_metrics_csv(args.csv)
    if not rows:
        print("empty csv", file=sys.stderr)
        return 1

    if args.list:
        print("\n".join(sorted(rows[0].keys())))
        return 0

    for item in args.filter:
        key, _, value = item.partition("=")
        rows = [r for r in rows if r.get(key) == value]
    if not rows:
        print("no rows left after filters", file=sys.stderr)
        return 1

    missing = [c for c in (args.x, args.y) if c not in rows[0]]
    if missing:
        print(f"missing columns: {missing}. Available: {sorted(rows[0])}", file=sys.stderr)
        return 1

    series = defaultdict(list)
    for r in rows:
        try:
            x = float(r[args.x])
            y = float(r[args.y])
        except (TypeError, ValueError):
            continue
        series[r.get(args.group, "all")].append((x, y))

    # Seed repeats are averaged: otherwise the curve follows the seed, not
    # the parameter.
    import matplotlib
    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(7, 4.5))
    for name, points in sorted(series.items()):
        grouped = defaultdict(list)
        for x, y in points:
            grouped[x].append(y)
        xs = sorted(grouped)
        ys = [sum(grouped[x]) / len(grouped[x]) for x in xs]
        ax.plot(xs, ys, marker="o", label=f"{name} (n={len(points)})")

    ax.set_xlabel(args.x)
    ax.set_ylabel(args.y)
    ax.grid(alpha=0.3)
    if len(series) > 1:
        ax.legend(fontsize=8)
    title = os.path.basename(args.csv)
    if args.filter:
        title += "  [" + ", ".join(args.filter) + "]"
    ax.set_title(title, fontsize=10)
    fig.tight_layout()

    if args.save:
        fig.savefig(args.save, dpi=150, bbox_inches="tight")
        print(f"wrote {args.save}")
    else:
        plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
