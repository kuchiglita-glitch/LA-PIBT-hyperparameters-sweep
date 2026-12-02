#!/usr/bin/env python3
"""One-shot PMLA mixes as in the MD-PIBT paper (arXiv 2603.23405, Fig. 3):
1x1 + 5x5 agents on empty-64-64 and maze-128-128-10, (S, L) = (S, S/25), equal area.

  python3 tools/make_paper_scen.py [--root maps] \
      [--maps empty-64-64,maze-128-128-10] [--small 100,200,300,400,500] [--seeds 1-10]

The paper uses S = 100, 300, 500 (L = 4, 12, 20). Placement and format are those of
make_scenarios.py (centre anchor, col 9 = k, largest component of V^(k), no start-start and
no goal-goal overlaps). Output: <root>/<map>/scen/paper/<map>-mix-S<SSSS>-s<seed>.scen.
"""
import argparse
import hashlib
import os
import sys
import zlib

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_scenarios import Placer, parse_seeds, read_map, write_scen  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--root", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "maps"))
    p.add_argument("--maps", default="empty-64-64,maze-128-128-10")
    p.add_argument("--small", default="100,200,300,400,500")
    p.add_argument("--seeds", default="1-10")
    p.add_argument("--attempts", type=int, default=20000)
    a = p.parse_args()
    for name in a.maps.split(","):
        path = os.path.join(a.root, name, name + ".map")
        free = read_map(path)
        h, w = free.shape
        md5 = hashlib.md5(open(path, "rb").read()).hexdigest()
        placer = Placer(free)
        out = os.path.join(a.root, name, "scen", "paper")
        os.makedirs(out, exist_ok=True)
        for s in map(int, a.small.split(",")):
            counts = {0: s, 2: s // 25}
            occ = (s + 25 * counts[2]) / free.sum()
            for seed in parse_seeds(a.seeds):
                f = os.path.join(out, f"{name}-mix-S{s:04d}-s{seed}.scen")
                if os.path.exists(f):
                    continue
                rng = np.random.default_rng([zlib.crc32(f"{name}|paper|{s}|{seed}".encode()), seed])
                agents = placer.place(counts, rng, a.attempts)
                write_scen(f, name, h, w, agents, rng,
                           [f"map: {name}.map md5 {md5}",
                            f"kind: paper mix (MD-PIBT Fig. 3); S={s} L={counts[2]}; occ: {occ:.4f}; seed: {seed}",
                            f"counts: k0={s} k2={counts[2]}",
                            "placement: largest component of V^(k); no start-start and no "
                            "goal-goal footprint overlaps across all agents"])
            print(f"{name}: S={s} L={counts[2]} occ={occ:.4f}")


if __name__ == "__main__":
    main()
