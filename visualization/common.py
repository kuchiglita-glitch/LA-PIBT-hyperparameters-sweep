"""Readers for what runner/io.cpp writes.

The format is deliberately plain (JSON + JSONL + CSV), so this module is only
loading plus a couple of geometric helpers. Depends on matplotlib and numpy
only, so it runs on a machine with nothing else set up.
"""
from __future__ import annotations

import json
import gzip
import os
from dataclasses import dataclass, field


@dataclass
class Agent:
    id: int
    k: int
    start: tuple[int, int]
    goal: tuple[int, int]
    dir: int = 0

    @property
    def side(self) -> int:
        return 2 * self.k + 1


@dataclass
class Step:
    t: int
    pos: list[tuple[int, int]]
    act: str
    plan_ms: float = 0.0
    blocked_area: int = 0


@dataclass
class Run:
    """One run: map, agents, trajectories, metadata."""

    rows: int
    cols: int
    layout: list[str]
    free_by_k: dict[int, list[str]]
    agents: list[Agent]
    steps: list[Step] = field(default_factory=list)
    meta: dict = field(default_factory=dict)

    def is_obstacle(self, row: int, col: int) -> bool:
        return self.layout[row][col] == "@"

    def free_for(self, k: int) -> list[str] | None:
        """Erosion V^(k): where a size-k agent can stand at all."""
        return self.free_by_k.get(k)

    @property
    def size_classes(self) -> list[int]:
        return sorted({a.k for a in self.agents})


def load_run(directory: str, with_trajectories: bool = True) -> Run:
    with open(os.path.join(directory, "map.json")) as handle:
        map_data = json.load(handle)
    with open(os.path.join(directory, "agents.json")) as handle:
        agent_data = json.load(handle)

    meta: dict = {}
    meta_path = os.path.join(directory, "meta.json")
    if os.path.exists(meta_path):
        with open(meta_path) as handle:
            meta = json.load(handle)

    run = Run(
        rows=map_data["rows"],
        cols=map_data["cols"],
        layout=map_data["layout"],
        free_by_k={int(k): v for k, v in map_data.get("free_by_k", {}).items()},
        agents=[
            Agent(
                id=a["id"],
                k=a["k"],
                start=tuple(a["start"]),
                goal=tuple(a["goal"]),
                dir=a.get("dir", 0),
            )
            for a in agent_data
        ],
        meta=meta,
    )

    traj_path = os.path.join(directory, "trajectories.jsonl")
    if not os.path.exists(traj_path) and os.path.exists(traj_path + ".gz"):
        traj_path += ".gz"
    if with_trajectories and os.path.exists(traj_path):
        with (gzip.open(traj_path, "rt") if traj_path.endswith(".gz") else open(traj_path)) as handle:
            for line in handle:
                line = line.strip()
                if not line:
                    continue
                item = json.loads(line)
                run.steps.append(
                    Step(
                        t=item["t"],
                        pos=[tuple(p) for p in item["pos"]],
                        act=item.get("act", ""),
                        plan_ms=item.get("plan_ms", 0.0),
                        blocked_area=item.get("blocked_area", 0),
                    )
                )
    return run


def size_palette(size_classes: list[int]) -> dict[int, str]:
    """Colour per size class: in LA the size matters more than the agent id."""
    base = ["#3b7dd8", "#d8733b", "#3bd87d", "#d83b7d", "#7d3bd8", "#d8d03b"]
    return {k: base[i % len(base)] for i, k in enumerate(size_classes)}


def read_metrics_csv(path: str) -> list[dict[str, str]]:
    import csv

    with open(path, newline="") as handle:
        return list(csv.DictReader(handle))
