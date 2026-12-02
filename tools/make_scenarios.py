#!/usr/bin/env python3
"""Generate LA-MAPF scenarios next to the maps.

Layout (per map):
  maps/<map>/scen/homo/<map>-k<k>-n<NNNN>-s<seed>.scen    one size class, n agents
  maps/<map>/scen/hetero/<map>-mix-occ<NNN>-s<seed>.scen  all classes, one joint placement
  maps/<map>/scen/manifest.csv

Counts: homogeneous files use fixed round agent counts per class (HOMO_N,
the same on every map); heterogeneous files are set by occupancy and split the
occupied area equally between classes, n_k = round(occ*|V|/m/(2k+1)^2).

Placement: starts and goals only in the largest 4-connected component of
V^(k) (so every start reaches its goal); agents are placed large-first; one
start mask and one goal mask are shared by ALL agents of the file, so no two
start footprints and no two goal footprints overlap, across classes too.
A heterogeneous file is never assembled from homogeneous ones.
"""
import argparse
import csv
import hashlib
import os
import sys
import zlib

import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))

TEST_MAPS = ["random-128-128-10-la", "warehouse-la", "room-128-128-la"]
OCC_LADDER = [0.025, 0.05, 0.075, 0.10, 0.125, 0.15, 0.175, 0.20, 0.25]
CLASSES = [0, 1, 2]
# homogeneous ladders: 9 levels each; n*(2k+1)^2 gives the same area for k=0
# and k=2 (500n <-> 20n*25) and 0.9 of it for k=1 (50n*9)
HOMO_N = {0: list(range(500, 4501, 500)),
          1: list(range(50, 451, 50)),
          2: list(range(20, 181, 20))}
FOUR = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]])


def read_map(path):
    lines = open(path).read().split("\n")
    i = lines.index("map")
    rows = [r for r in lines[i + 1:] if r != ""]
    return np.array([[ch in ".G" for ch in r] for r in rows], dtype=bool)


def eroded(free, k):
    """V^(k): centres whose (2k+1)x(2k+1) footprint is free and inside the map."""
    if k == 0:
        return free.copy()
    return ndimage.binary_erosion(free, structure=np.ones((2 * k + 1,) * 2), border_value=0)


def main_component(mask):
    lab, n = ndimage.label(mask, structure=FOUR)
    if n == 0:
        return mask & False
    sizes = np.bincount(lab.ravel())
    sizes[0] = 0
    return lab == int(np.argmax(sizes))




def hetero_counts(n_free, occ, classes, shares):
    tot = float(sum(shares))
    return {k: int(round(occ * n_free * s / tot / (2 * k + 1) ** 2))
            for k, s in zip(classes, shares)}


def occ_tag(occ):
    return f"{int(round(occ * 1000)):03d}"


def level_tag(kind, level):
    """homo: agent count n -> 'n0500'; hetero: occupancy -> 'occ100'."""
    return f"n{level:04d}" if kind == "homo" else f"occ{occ_tag(level)}"


def scen_name(map_name, kind, level, seed, k=None):
    if kind == "homo":
        return f"{map_name}-k{k}-{level_tag(kind, level)}-s{seed}.scen"
    return f"{map_name}-mix-{level_tag(kind, level)}-s{seed}.scen"


def rng_for(map_name, kind, level, seed, k):
    tag = level_tag(kind, level)[3:] if kind == "hetero" else level_tag(kind, level)
    key = f"{map_name}|{kind}|{tag}|{seed}|{k}".encode()
    return np.random.default_rng([zlib.crc32(key), seed])


class Placer:
    def __init__(self, free):
        self.free = free
        self.h, self.w = free.shape
        self.pool = {}

    def candidates(self, k):
        if k not in self.pool:
            m = main_component(eroded(self.free, k))
            self.pool[k] = np.argwhere(m)
        return self.pool[k]

    def place(self, counts, rng, attempts):
        """counts: {k: n}. Returns list of (k, sr, sc, gr, gc) or raises."""
        start_mask = np.zeros_like(self.free)
        goal_mask = np.zeros_like(self.free)
        agents = []
        for k in sorted(counts, reverse=True):
            cand = self.candidates(k)
            if counts[k] > 0 and len(cand) == 0:
                raise RuntimeError(f"V^({k}) is empty")
            for _ in range(counts[k]):
                s = self._pick(cand, start_mask, k, rng, attempts, None)
                g = self._pick(cand, goal_mask, k, rng, attempts, s)
                if s is None or g is None:
                    raise RuntimeError(f"cannot place agent k={k} #{len(agents)}")
                self._paint(start_mask, s, k)
                self._paint(goal_mask, g, k)
                agents.append((k, s[0], s[1], g[0], g[1]))
        return agents

    @staticmethod
    def _pick(cand, mask, k, rng, attempts, avoid):
        for _ in range(attempts):
            r, c = cand[rng.integers(len(cand))]
            if avoid is not None and r == avoid[0] and c == avoid[1]:
                continue
            if not mask[r - k:r + k + 1, c - k:c + k + 1].any():
                return (int(r), int(c))
        return None

    @staticmethod
    def _paint(mask, p, k):
        mask[p[0] - k:p[0] + k + 1, p[1] - k:p[1] + k + 1] = True


def write_scen(path, map_name, h, w, agents, rng, header):
    with open(path, "w") as f:
        f.write("version 1\n")
        f.write("# format: native (col 9 = radius k, anchor = centre)\n")
        for line in header:
            f.write(f"# {line}\n")
        for i, (k, sr, sc, gr, gc) in enumerate(agents):
            d = int(rng.integers(4))
            # bucket map w h sx sy gx gy dist k dir  (x = column, y = row)
            f.write(f"{i}\t{map_name}.map\t{w}\t{h}\t{sc}\t{sr}\t{gc}\t{gr}\t0\t{k}\t{d}\n")


def parse_seeds(text):
    out = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            out.extend(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


def parse_floats(text):
    return [float(x) for x in text.split(",")]


def jobs_for(map_name, n_free, args):
    """(kind, level, k, counts); level = n for homo, occ for hetero."""
    jobs = []
    if args.kind in ("homo", "both"):
        for k in args.classes:
            for n in args.homo_n[k]:
                jobs.append(("homo", n, k, {k: n}))
    for occ in args.occ:
        if args.kind in ("hetero", "both"):
            jobs.append(("hetero", occ, None,
                         hetero_counts(n_free, occ, args.classes, args.shares)))
    return jobs


def print_counts(maps, args):
    for name in maps:
        free = read_map(os.path.join(args.root, name, name + ".map"))
        n_free = int(free.sum())
        print(f"\n{name}  |V| = {n_free}")
        print("homo:  " + "  ".join(f"k{k}: n (occ)      " for k in args.classes))
        for i in range(max(len(v) for v in args.homo_n.values())):
            cells = []
            for k in args.classes:
                ns = args.homo_n[k]
                cells.append(f"{ns[i]:5d} ({ns[i] * (2 * k + 1) ** 2 / n_free:.3f})  "
                             if i < len(ns) else " " * 16)
            print("       " + "  ".join(cells))
        print("hetero: occ  " + ":".join(f"k{k}" for k in args.classes))
        for occ in args.occ:
            het = hetero_counts(n_free, occ, args.classes, args.shares)
            print(f"        {occ:<6} " + "/".join(str(het[k]) for k in args.classes))


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--root", default=os.path.join(ROOT, "maps"))
    p.add_argument("--maps", default=",".join(TEST_MAPS),
                   help="comma list of map names (dirs under --root) or 'all'")
    p.add_argument("--kind", choices=["homo", "hetero", "both"], default="both")
    p.add_argument("--classes", default="0,1,2")
    p.add_argument("--shares", default="1,1,1",
                   help="hetero: area shares per class (1,1,1 = equal area, 225:25:9 by count)")
    p.add_argument("--occ", default=",".join(str(x) for x in OCC_LADDER),
                   help="hetero occupancy levels")
    for k in CLASSES:
        p.add_argument(f"--n{k}", default=",".join(map(str, HOMO_N[k])),
                       help=f"homo agent counts for k={k}")
    p.add_argument("--seeds", default="1-10", help="e.g. 1-10 or 1,2,5")
    p.add_argument("--attempts", type=int, default=5000)
    p.add_argument("--force", action="store_true", help="overwrite existing files")
    p.add_argument("--counts", action="store_true", help="only print agent counts")
    p.add_argument("--check", action="store_true", help="run check_scenarios.py afterwards")
    args = p.parse_args()
    args.classes = [int(x) for x in args.classes.split(",")]
    args.shares = parse_floats(args.shares)
    args.occ = parse_floats(args.occ)
    args.homo_n = {k: [int(x) for x in getattr(args, f"n{k}").split(",") if x]
                   for k in CLASSES}
    seeds = parse_seeds(args.seeds)
    if len(args.shares) != len(args.classes):
        p.error("--shares must have one value per class")

    if args.maps == "all":
        maps = sorted(d for d in os.listdir(args.root)
                      if os.path.isfile(os.path.join(args.root, d, d + ".map")))
    else:
        maps = args.maps.split(",")

    if args.counts:
        print_counts(maps, args)
        return

    failures = []
    for name in maps:
        map_path = os.path.join(args.root, name, name + ".map")
        free = read_map(map_path)
        h, w = free.shape
        n_free = int(free.sum())
        map_md5 = hashlib.md5(open(map_path, "rb").read()).hexdigest()
        placer = Placer(free)
        scen_dir = os.path.join(args.root, name, "scen")
        rows = []
        made = skipped = 0
        empty = [c for c in args.classes if len(placer.candidates(c)) == 0]
        if empty:
            print(f"{name}: V^(k) is empty for k={empty}; those homo files and all "
                  f"hetero files are skipped")
        for kind, level, k, counts in jobs_for(name, n_free, args):
            if any(counts.get(c, 0) > 0 for c in empty):
                continue
            sub = os.path.join(scen_dir, kind)
            os.makedirs(sub, exist_ok=True)
            for seed in seeds:
                fname = scen_name(name, kind, level, seed, k)
                occ_real = round(sum(n * (2 * c + 1) ** 2 for c, n in counts.items()) / n_free, 4)
                path = os.path.join(sub, fname)
                rows.append({"file": f"{kind}/{fname}", "kind": kind,
                             "occ": level if kind == "hetero" else "", "seed": seed,
                             **{f"n_k{c}": counts.get(c, 0) for c in args.classes},
                             "n": sum(counts.values()), "occ_real": occ_real})
                if os.path.exists(path) and not args.force:
                    skipped += 1
                    continue
                rng = rng_for(name, kind, level, seed, k)
                try:
                    agents = placer.place(counts, rng, args.attempts)
                except RuntimeError as e:
                    print(f"  cannot build {fname}: {e} (map too tight for this occupancy)")
                    failures.append(f"{name}/{kind}/{fname}")
                    rows.pop()
                    continue
                header = [f"map: {name}.map md5 {map_md5}",
                          (f"kind: homo; n: {level}; occ: {occ_real}; seed: {seed}"
                           if kind == "homo" else f"kind: hetero; occ: {level}; seed: {seed}"),
                          "counts: " + " ".join(f"k{c}={n}" for c, n in sorted(counts.items())),
                          "placement: largest component of V^(k); no start-start and no "
                          "goal-goal footprint overlaps across all agents"]
                if kind == "hetero":
                    header.insert(3, "shares: " + " ".join(
                        f"k{c}={sh:g}" for c, sh in zip(args.classes, args.shares)))
                write_scen(path, name, h, w, agents, rng, header)
                made += 1
        man_path = os.path.join(scen_dir, "manifest.csv")
        merged = {}
        if os.path.exists(man_path):
            with open(man_path) as f:
                merged = {r["file"]: r for r in csv.DictReader(f)}
        merged.update({r["file"]: r for r in rows})
        rows = [merged[key] for key in sorted(merged)
                if os.path.exists(os.path.join(scen_dir, key))]
        if not rows:
            print(f"{name}: nothing to write")
            continue
        fields = []
        for r in rows:
            fields += [key for key in r if key not in fields]
        with open(man_path, "w", newline="") as f:
            wr = csv.DictWriter(f, fieldnames=fields, restval="")
            wr.writeheader()
            wr.writerows(rows)
        print(f"{name}: |V|={n_free}, written {made}, kept {skipped}, -> {scen_dir}")

    if failures:
        print(f"{len(failures)} files could not be built (see above)")
    if args.check:
        import subprocess
        cmd = [sys.executable, os.path.join(HERE, "check_scenarios.py"),
               "--root", args.root, "--maps", ",".join(maps)]
        rc = subprocess.call(cmd)
        sys.exit(rc or (2 if failures else 0))
    sys.exit(2 if failures else 0)


if __name__ == "__main__":
    main()
