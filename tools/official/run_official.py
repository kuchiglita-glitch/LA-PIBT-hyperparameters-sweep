#!/usr/bin/env python3
"""Run the official multi-size scripts of the MD-PIBT repository on our scenarios.

  python3 tools/official/run_official.py --algo epibt|mdpibt \
      --map maps/empty-64-64/empty-64-64.map --scen SCEN --seed 1 --out runs/official/X \
      [--maxSteps 10x] [--timeLimit 600] [-- extra flags of the script]

The scripts (tools/official/) come from the official MD-PIBT repository
(one-shot / multi-agent, multi-size versions); they are kept unchanged. Differences from us:
  anchor   top-left corner of the footprint; we use the centre, so x_tl = x_c - k, side 2k+1
  motion   4-connected moves + wait, no rotations (our --model=PM)
  task     one-shot: agents stop at their goals
  priority distance to the goal at t = 0 + ticks not at goal (our --priority=sg-dist)
Our native scenario (col 9 = k, anchor = centre) is converted to their format (col 10 = side,
anchor = top-left). The script runs in its own temporary directory (it caches heuristics in
./heuristics). The path file is read back and scored by the same rules as run_one:
  solved    every agent at its goal at the last tick
  soc       sum over agents of the first tick from which the agent stays at its goal
            (the last tick if it never settles)
  makespan  max of the same
Writes <out>/meta.json (metrics as run_one: solved, soc, makespan, runtime_s, steps, ...).
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = {"epibt": "epibt_multi_size.py", "mdpibt": "multi_size_MDPIBT.py"}


def convert(scen, out):
    """Our native scen -> their format; returns the number of agents."""
    n = 0
    with open(scen) as f, open(out, "w") as g:
        g.write("version 1\n")
        for line in f:
            if line.startswith("version") or line.startswith("#") or not line.strip():
                continue
            t = line.split("\t")
            k = int(t[9])
            sx, sy, gx, gy = int(t[4]) - k, int(t[5]) - k, int(t[6]) - k, int(t[7]) - k
            g.write("\t".join([t[0], t[1], t[2], t[3], str(sx), str(sy), str(gx), str(gy), "0",
                               str(2 * k + 1)]) + "\n")
            n += 1
    return n


def score(path, goals):
    """solved, soc, makespan from paths [T+1, N, 2] (row, col) and goals [N, 2]."""
    at = np.all(path == goals[None], axis=2)  # [T+1, N]
    T = at.shape[0] - 1
    settle = np.full(at.shape[1], T)
    for i in range(at.shape[1]):
        col = at[:, i]
        if col[-1]:
            idx = np.where(~col)[0]
            settle[i] = 0 if len(idx) == 0 else idx[-1] + 1
    return bool(at[-1].all()), int(settle.sum()), int(settle.max()), int(at[-1].sum())


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--algo", choices=sorted(SCRIPTS), required=True)
    p.add_argument("--map", required=True)
    p.add_argument("--scen", required=True)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--out", required=True)
    p.add_argument("--maxSteps", default="10x")
    p.add_argument("--timeLimit", type=int, default=600)
    p.add_argument("extra", nargs=argparse.REMAINDER, help="after --: flags of the script")
    a = p.parse_args()
    extra = [x for x in a.extra if x != "--"]
    os.makedirs(a.out, exist_ok=True)
    work = tempfile.mkdtemp(prefix="official_")
    try:
        scen = os.path.join(work, "agents.scen")
        n = convert(a.scen, scen)
        csv_out = os.path.join(work, "out.csv")
        paths = os.path.join(work, "paths.npy")
        cmd = [sys.executable, os.path.join(HERE, SCRIPTS[a.algo]), "--mapFile", os.path.abspath(a.map),
               "--scenFile", scen, "--agentNum", str(n), "--maxSteps", a.maxSteps, "--seed", str(a.seed),
               "--timeLimit", str(a.timeLimit), "--outputCSVFile", csv_out, "--outputPathsFile", paths] + extra
        t0 = time.time()
        r = subprocess.run(cmd, cwd=work, stdin=subprocess.DEVNULL, capture_output=True, text=True)
        wall = time.time() - t0
        open(os.path.join(a.out, "stdout.txt"), "w").write(r.stdout[-20000:] + "\n--- stderr\n" + r.stderr[-20000:])
        meta = {"algo": "OFFICIAL_" + a.algo.upper(), "map": a.map, "scen": a.scen, "seed": a.seed,
                "agents": n, "flags": extra, "returncode": r.returncode}
        if r.returncode != 0 or not os.path.exists(paths):
            meta["metrics"] = {"solved": 0, "error": 1, "runtime_s": wall}
        else:
            path = np.load(paths)
            goals = []
            for line in open(scen):
                if line.startswith("version"):
                    continue
                t = line.split("\t")
                goals.append((int(t[7]), int(t[6])))
            solved, soc, ms, at_goal = score(path, np.array(goals))
            meta["steps"] = int(path.shape[0] - 1)
            meta["metrics"] = {"solved": int(solved), "soc": soc, "makespan": ms, "agents_at_goal": at_goal,
                               "runtime_s": wall, "error": 0,
                               "plan_ms_mean": 1000.0 * wall / max(1, path.shape[0] - 1)}
        json.dump(meta, open(os.path.join(a.out, "meta.json"), "w"), indent=1)
        print(json.dumps(meta["metrics"]))
    finally:
        shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    main()
