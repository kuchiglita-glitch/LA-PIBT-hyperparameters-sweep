#!/usr/bin/env python3
"""Independent check of scenarios produced by make_scenarios.py.

Shares no code with the generator. For every maps/<map>/scen/{homo,hetero}/*.scen:
  format     native header in the first 8 lines; map size and name match;
             ids are 0..n-1
  counts     per-class counts equal the header AND the formula from the file
             name (homo: n from '-k<k>-n<NNNN>-'; hetero: equal area per class
             from '-mix-occ<NNN>-', n_k = round(occ|V|/3/(2k+1)^2))
  kind       homo: exactly one class, the one in the name; hetero: every class
  footprint  start and goal (2k+1)x(2k+1) squares lie inside the map on free cells
  route      start != goal; both in the LARGEST 4-connected component of V^(k)
  collisions no two start footprints overlap and no two goal footprints overlap,
             for every pair of agents (same class and across classes):
             overlap <=> max(|dr|, |dc|) <= k_i + k_j
Reported, not failed: start-goal overlaps between different agents.
Optional --cpp N: load N files per map with build/run_one (C++ validation).
Exit code 1 if any file fails.
"""
import argparse
import os
import re
import subprocess
import sys
from collections import defaultdict

import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
NAME_RE = re.compile(r"^(?P<map>.+)-(?:k(?P<k>\d+)-n(?P<n>\d+)|mix-occ(?P<occ>\d{3}))"
                     r"-s(?P<seed>\d+)\.scen$")


def load_free(path):
    text = open(path).read().splitlines()
    start = text.index("map") + 1
    grid = [row for row in text[start:] if row]
    return np.array([[c in ".G" for c in row] for row in grid], dtype=bool)


class MapInfo:
    def __init__(self, free):
        self.free = free
        self.n_free = int(free.sum())
        self.h, self.w = free.shape
        self._comp = {}

    def comp(self, k):
        """(labels, largest_label) for V^(k), computed by brute window test."""
        if k not in self._comp:
            h, w = self.free.shape
            ok = np.zeros_like(self.free)
            # integral image: window sum of obstacles == 0
            obst = np.pad((~self.free).astype(np.int64), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
            s = 2 * k + 1
            if h >= s and w >= s:
                win = obst[s:, s:] - obst[:-s, s:] - obst[s:, :-s] + obst[:-s, :-s]
                ok[k:h - k, k:w - k] = win == 0
            lab, n = ndimage.label(ok, structure=[[0, 1, 0], [1, 1, 1], [0, 1, 0]])
            sizes = np.bincount(lab.ravel())
            sizes[0] = 0
            self._comp[k] = (lab, int(np.argmax(sizes)) if n else 0)
        return self._comp[k]


def expected_counts(kind, k, level, n_free, shares):
    if kind == "homo":
        return {k: level}
    occ = level
    tot = float(sum(shares.values()))
    return {c: int(round(occ * n_free * s / tot / (2 * c + 1) ** 2)) for c, s in shares.items()}


def overlaps(r, c, k):
    """Pairs (i, j), i < j, whose footprints overlap."""
    n = len(r)
    out = []
    block = 1024
    for a in range(0, n, block):
        ra, ca, ka = r[a:a + block, None], c[a:a + block, None], k[a:a + block, None]
        hit = (np.abs(ra - r[None, :]) <= ka + k[None, :]) & \
              (np.abs(ca - c[None, :]) <= ka + k[None, :])
        ii, jj = np.nonzero(hit)
        ii = ii + a
        keep = ii < jj
        out.extend(zip(ii[keep].tolist(), jj[keep].tolist()))
    return out


def check_file(path, map_name, kind_dir, info, classes):
    errors, notes = [], []
    base = os.path.basename(path)
    m = NAME_RE.match(base)
    if not m or m.group("map") != map_name:
        return [f"bad file name {base}"], notes, {}
    kind = "homo" if m.group("k") is not None else "hetero"
    if kind != kind_dir:
        errors.append(f"{kind} file in {kind_dir}/")
    k_name = int(m.group("k")) if m.group("k") is not None else None
    level = int(m.group("n")) if kind == "homo" else int(m.group("occ")) / 1000.0

    lines = open(path).read().splitlines()
    if not lines or lines[0].strip() != "version 1":
        errors.append("first line is not 'version 1'")
    if not any("format: native" in ln for ln in lines[:8]):
        errors.append("no 'format: native' in the first 8 lines")
    header_counts = {}
    shares = {c: 1.0 for c in classes}
    for ln in lines:
        if ln.startswith("# shares:"):
            shares = {int(t.split("=")[0][1:]): float(t.split("=")[1])
                      for t in ln.split(":", 1)[1].split()}
        if ln.startswith("# counts:"):
            for tok in ln.split(":", 1)[1].split():
                kk, nn = tok.split("=")
                header_counts[int(kk[1:])] = int(nn)

    rows = [ln.split("\t") for ln in lines if ln and not ln.startswith(("#", "version"))]
    if not rows:
        return errors + ["no agents"], notes, {}
    ids, ks, sr, sc, gr, gc = [], [], [], [], [], []
    for p in rows:
        if len(p) < 10:
            errors.append(f"short row: {p}")
            continue
        if p[1] != map_name + ".map" or int(p[2]) != info.w or int(p[3]) != info.h:
            errors.append(f"row {p[0]}: map/size mismatch")
        ids.append(int(p[0]))
        sc.append(int(p[4])); sr.append(int(p[5]))
        gc.append(int(p[6])); gr.append(int(p[7]))
        ks.append(int(p[9]))
    if ids != list(range(len(ids))):
        errors.append("ids are not 0..n-1")
    ks, sr, sc, gr, gc = map(np.array, (ks, sr, sc, gr, gc))

    got = {int(c): int((ks == c).sum()) for c in np.unique(ks)}
    want = expected_counts(kind, k_name, level, info.n_free, shares)
    want = {c: n for c, n in want.items() if n > 0}
    if got != want:
        errors.append(f"counts {got} != formula {want}")
    if header_counts and {c: n for c, n in header_counts.items() if n > 0} != got:
        errors.append(f"counts {got} != header {header_counts}")
    if kind == "homo" and set(got) != {k_name}:
        errors.append(f"homo file holds classes {sorted(got)}")
    if kind == "hetero" and set(got) != {c for c, n in want.items() if n > 0}:
        errors.append(f"hetero file holds classes {sorted(got)}")
    if kind == "hetero" and len(got) < 2:
        errors.append("hetero file holds fewer than two classes")

    for i in range(len(ks)):
        k = int(ks[i])
        lab, big = info.comp(k)
        for tag, r, c in (("start", sr[i], sc[i]), ("goal", gr[i], gc[i])):
            if not (k <= r < info.h - k and k <= c < info.w - k) or \
                    not info.free[r - k:r + k + 1, c - k:c + k + 1].all():
                errors.append(f"agent {i} k={k}: {tag} footprint not free")
            elif lab[r, c] != big:
                errors.append(f"agent {i} k={k}: {tag} outside the largest component of V^({k})")
        if sr[i] == gr[i] and sc[i] == gc[i]:
            errors.append(f"agent {i}: start == goal")

    for tag, r, c in (("start", sr, sc), ("goal", gr, gc)):
        for i, j in overlaps(r, c, ks)[:5]:
            cross = "cross-class" if ks[i] != ks[j] else "same-class"
            errors.append(f"{tag}-{tag} overlap ({cross}): agents {i} (k={ks[i]}) and {j} (k={ks[j]})")

    # start of i vs goal of j, i != j: allowed, reported
    allr, allc = np.concatenate([sr, gr]), np.concatenate([sc, gc])
    allk = np.concatenate([ks, ks])
    n = len(ks)
    sg = sum(1 for i, j in overlaps(allr, allc, allk) if i < n <= j and j - n != i)
    if sg:
        notes.append(sg)
    stats = {"n": len(ks), "counts": got, "start_goal_overlaps": sg}
    return errors, notes, stats


def run_cpp(map_path, scen_path):
    exe = os.path.join(ROOT, "build", "run_one")
    if not os.path.exists(exe):
        return "build/run_one not found (make build)"
    out = os.path.join("/tmp", "check_scen_cpp")
    cmd = [exe, f"--map={map_path}", f"--scen={scen_path}", "--model=RM", "--task=lifelong",
           "--steps=1", "--quiet", f"--out={out}"]
    res = subprocess.run(cmd, capture_output=True, text=True)
    return None if res.returncode == 0 else (res.stderr or res.stdout).strip()[-400:]


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--root", default=os.path.join(ROOT, "maps"))
    p.add_argument("--maps", default="all")
    p.add_argument("--classes", default="0,1,2", help="hetero classes if a file has no shares line")
    p.add_argument("--cpp", type=int, default=0, help="also load N files per map with run_one")
    p.add_argument("--verbose", action="store_true")
    args = p.parse_args()
    classes = [int(x) for x in args.classes.split(",")]
    maps = (sorted(d for d in os.listdir(args.root) if os.path.isdir(os.path.join(args.root, d, "scen")))
            if args.maps == "all" else args.maps.split(","))

    failed = 0
    total = 0
    for name in maps:
        map_path = os.path.join(args.root, name, name + ".map")
        info = MapInfo(load_free(map_path))
        summary = defaultdict(lambda: [0, 0, 0])  # files, failed, start-goal overlaps
        checked = []
        for kind in ("homo", "hetero"):
            d = os.path.join(args.root, name, "scen", kind)
            if not os.path.isdir(d):
                continue
            for f in sorted(os.listdir(d)):
                if not f.endswith(".scen"):
                    continue
                path = os.path.join(d, f)
                errors, notes, stats = check_file(path, name, kind, info, classes)
                total += 1
                summary[kind][0] += 1
                summary[kind][2] += stats.get("start_goal_overlaps", 0)
                checked.append(path)
                if errors:
                    failed += 1
                    summary[kind][1] += 1
                    print(f"FAIL {name}/{kind}/{f}")
                    for e in errors[:10]:
                        print(f"     {e}")
                elif args.verbose:
                    print(f"ok   {name}/{kind}/{f}  {stats['counts']}")
        for kind, (nf, nb, sg) in summary.items():
            print(f"{name:24s} {kind:6s} files {nf:4d}  failed {nb:3d}  "
                  f"start-goal overlaps (allowed) {sg}")
        if args.cpp and checked:
            step = max(1, len(checked) // args.cpp)
            for path in checked[::step][:args.cpp]:
                err = run_cpp(map_path, path)
                if err:
                    failed += 1
                    print(f"FAIL cpp {path}\n     {err}")
            print(f"{name:24s} cpp    loaded {min(args.cpp, len(checked))} files")
    print(f"checked {total} files, failed {failed}")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
