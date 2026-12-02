"""The map and its erosions V^(k) side by side.

First thing to look at when picking a map for LA: one that suits a point agent
may be a forest of dead ends for a 3x3 agent. A width-2 passage disappears
entirely at k = 1; a width-3 one survives but stops being two-way. The number
of components of G^(k) and the share of cells with degree >= 3 show this at a
glance, which is why both are printed.

  python3 visualization/draw_map.py runs/x --save erosion.png
  python3 visualization/draw_map.py --map maps/room-128-128-la/room-128-128-la.map --k 0,1,2
"""
from __future__ import annotations

import argparse
import os
import sys
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from common import load_run


def read_movingai(path: str) -> list[str]:
    with open(path) as handle:
        lines = [line.rstrip("\n") for line in handle]
    start = next(i for i, line in enumerate(lines) if line.strip() == "map") + 1
    return [line for line in lines[start:] if line]


def erode(layout: list[str], k: int) -> list[str]:
    rows, cols = len(layout), len(layout[0])
    out = []
    for r in range(rows):
        row = []
        for c in range(cols):
            ok = True
            for dr in range(-k, k + 1):
                for dc in range(-k, k + 1):
                    rr, cc = r + dr, c + dc
                    if not (0 <= rr < rows and 0 <= cc < cols) or layout[rr][cc] == "@":
                        ok = False
                        break
                if not ok:
                    break
            row.append("." if ok else "@")
        out.append("".join(row))
    return out


def analyse(free: list[str]) -> dict:
    """Components of G^(k) and the share of cells where agents can pass."""
    rows, cols = len(free), len(free[0])
    seen = [[False] * cols for _ in range(rows)]
    components, largest, total = 0, 0, 0
    branching = 0

    for r in range(rows):
        for c in range(cols):
            if free[r][c] != "." or seen[r][c]:
                continue
            components += 1
            size = 0
            queue = deque([(r, c)])
            seen[r][c] = True
            while queue:
                cr, cc = queue.popleft()
                size += 1
                degree = 0
                for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    nr, nc = cr + dr, cc + dc
                    if not (0 <= nr < rows and 0 <= nc < cols) or free[nr][nc] != ".":
                        continue
                    degree += 1
                    if not seen[nr][nc]:
                        seen[nr][nc] = True
                        queue.append((nr, nc))
                # Degree >= 3 is a junction: only there can agents pass
                # without backing off, so this share is the most honest
                # measure of how usable the map is for size-k agents.
                if degree >= 3:
                    branching += 1
            total += size
            largest = max(largest, size)

    return {
        "free": total,
        "components": components,
        "largest": largest,
        "branching_frac": (branching / total) if total else 0.0,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("directory", nargs="?", help="run directory (map.json)")
    parser.add_argument("--map", help="a MovingAI .map instead of a run directory")
    parser.add_argument("--k", default="0,1,2", help="size classes, comma separated")
    parser.add_argument("--save")
    args = parser.parse_args()

    if args.map:
        layout = read_movingai(args.map)
        free_by_k = {}
        title = os.path.basename(args.map)
    elif args.directory:
        run = load_run(args.directory, with_trajectories=False)
        layout = run.layout
        free_by_k = run.free_by_k
        title = args.directory
    else:
        parser.error("needs either a run directory or --map")
        return 2

    ks = [int(x) for x in args.k.split(",")]
    panels = []
    for k in ks:
        free = free_by_k.get(k) or erode(layout, k)
        stats = analyse(free)
        panels.append((k, free, stats))
        print(f"k={k} ({2 * k + 1}x{2 * k + 1}): |V^(k)|={stats['free']} "
              f"компонент={stats['components']} крупнейшая={stats['largest']} "
              f"развилок={stats['branching_frac']:.1%}")

    if args.save is None and os.environ.get("DISPLAY") is None:
        return 0

    import matplotlib
    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    fig, axes = plt.subplots(1, len(panels), figsize=(5 * len(panels), 5.4))
    if len(panels) == 1:
        axes = [axes]

    for ax, (k, free, stats) in zip(axes, panels):
        grid = np.zeros((len(layout), len(layout[0])))
        for r in range(len(layout)):
            for c in range(len(layout[0])):
                if layout[r][c] == "@":
                    grid[r, c] = 1.0
                elif free[r][c] == "@":
                    grid[r, c] = 0.45  # free but eaten by erosion
        ax.imshow(grid, cmap="Greys", vmin=0.0, vmax=1.0, interpolation="nearest")
        ax.set_title(f"V^({k})  {2 * k + 1}x{2 * k + 1}\n"
                     f"{stats['free']} клеток, {stats['components']} комп., "
                     f"развилок {stats['branching_frac']:.0%}", fontsize=9)
        ax.set_xticks([])
        ax.set_yticks([])

    fig.suptitle(title, fontsize=10)
    fig.tight_layout()
    if args.save:
        fig.savefig(args.save, dpi=150, bbox_inches="tight")
        print(f"wrote {args.save}")
    else:
        plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
