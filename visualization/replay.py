"""Replay a run: agents are drawn as (2k+1)x(2k+1) SQUARES.

Not cosmetic. Drawing a size-k agent as a dot hides exactly what is being
debugged: how much area it holds, why it does not fit through a passage, and
why an agent parked on its goal blocks half a corridor. So the square is drawn
at full size and the centre is marked separately.

  python3 visualization/replay.py runs/rm_lifelong            # interactive
  python3 visualization/replay.py runs/rm_lifelong --save out.mp4
  python3 visualization/replay.py runs/rm_lifelong --frame 42 --save t42.png
  python3 visualization/replay.py runs/x --agents 3,7 --trails
"""
from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import matplotlib

from common import load_run, size_palette


def draw_background(ax, run, overlay_k=None):
    import numpy as np

    grid = np.zeros((run.rows, run.cols))
    for r, row in enumerate(run.layout):
        for c, ch in enumerate(row):
            if ch == "@":
                grid[r, c] = 1.0

    if overlay_k is not None:
        free = run.free_for(overlay_k)
        if free is not None:
            for r in range(run.rows):
                for c in range(run.cols):
                    if grid[r, c] == 0.0 and free[r][c] == "@":
                        # Cell is free, but a size-k agent cannot stand here.
                        grid[r, c] = 0.45

    ax.imshow(grid, cmap="Greys", vmin=0.0, vmax=1.0, interpolation="nearest")
    ax.set_xticks([])
    ax.set_yticks([])


def agent_patches(ax, run, agents, palette):
    from matplotlib.patches import Rectangle

    squares, centres = {}, {}
    for a in agents:
        colour = palette[a.k]
        side = a.side
        square = Rectangle((0, 0), side, side, facecolor=colour, edgecolor="black",
                           linewidth=0.6, alpha=0.65, zorder=3)
        ax.add_patch(square)
        squares[a.id] = square
        centre, = ax.plot([], [], marker="o", markersize=2.5, color="black", zorder=4)
        centres[a.id] = centre

        # The goal is an empty square of the same size: shows whether the
        # agent fits and who is covering it.
        gr, gc = a.goal
        ax.add_patch(Rectangle((gc - a.k - 0.5, gr - a.k - 0.5), side, side,
                               fill=False, edgecolor=colour, linewidth=0.8,
                               linestyle=":", zorder=2))
    return squares, centres


def place(squares, centres, run, agents, positions):
    for a in agents:
        r, c = positions[a.id]
        squares[a.id].set_xy((c - a.k - 0.5, r - a.k - 0.5))
        centres[a.id].set_data([c], [r])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("directory")
    parser.add_argument("--save", help="write .mp4/.gif (animation) or .png (with --frame)")
    parser.add_argument("--frame", type=int, help="draw a single timestep")
    parser.add_argument("--agents", help="only these agents, comma separated")
    parser.add_argument("--overlay-k", type=int,
                        help="highlight cells unreachable for a size-k agent")
    parser.add_argument("--trails", action="store_true", help="draw travelled paths")
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--stride", type=int, default=1, help="take every n-th timestep")
    args = parser.parse_args()

    if args.save and not args.frame:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    run = load_run(args.directory)
    if not run.steps:
        print("run has no trajectories: use --record-trajectories=1",
              file=sys.stderr)
        return 1

    agents = run.agents
    if args.agents:
        wanted = {int(x) for x in args.agents.split(",")}
        agents = [a for a in run.agents if a.id in wanted]

    palette = size_palette(run.size_classes)
    fig, ax = plt.subplots(figsize=(8, 8))
    draw_background(ax, run, args.overlay_k)
    squares, centres = agent_patches(ax, run, agents, palette)

    trails = {}
    if args.trails:
        for a in agents:
            line, = ax.plot([], [], linewidth=0.7, alpha=0.5, color=palette[a.k], zorder=1)
            trails[a.id] = line

    title = ax.set_title("")
    label = ", ".join(f"k={k} ({2 * k + 1}x{2 * k + 1})" for k in run.size_classes)

    frames = list(range(0, len(run.steps), max(1, args.stride)))

    def render(index):
        step = run.steps[index]
        place(squares, centres, run, agents, step.pos)
        if args.trails:
            for a in agents:
                history = [s.pos[a.id] for s in run.steps[: index + 1]]
                trails[a.id].set_data([p[1] for p in history], [p[0] for p in history])
        title.set_text(f"t={step.t}   {label}   plan={step.plan_ms:.2f} ms")
        return list(squares.values()) + list(centres.values()) + list(trails.values())

    if args.frame is not None:
        render(min(args.frame, len(run.steps) - 1))
        if args.save:
            fig.savefig(args.save, dpi=150, bbox_inches="tight")
            print(f"wrote {args.save}")
        else:
            plt.show()
        return 0

    animation = FuncAnimation(fig, render, frames=frames, interval=1000 // args.fps,
                             blit=False, repeat=False)
    if args.save:
        writer = "pillow" if args.save.endswith(".gif") else "ffmpeg"
        animation.save(args.save, writer=writer, fps=args.fps)
        print(f"wrote {args.save}")
    else:
        plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
