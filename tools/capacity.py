#!/usr/bin/env python3
"""How many (2k+1)x(2k+1) agents fit on a map: starts in the largest 4-connected component of V^(k)
(as tools/make_scenarios.py places them), footprints pairwise disjoint.

  python3 tools/capacity.py --maps brc202d-la,random-128-128-10-la,warehouse-la,empty-64-64,room-128-128-la

Columns per map and k:
  |V|      free cells of the map
  cand     centres in the largest component of V^(k)
  area_ub  upper bound: cells covered by the footprints of all candidates / (2k+1)^2
  pack     greedy packing: scan the candidates row by row (4 scan directions, best kept) and place
           every footprint that fits. Achievable, so max >= pack (a lower bound of the maximum)
  max      maximum (MILP, scipy/HiGHS): one binary per candidate, every cell covered at most once.
           "1391" = proven optimal; "1380..1402" = best found..upper bound at --time-limit
  rsa      random sequential placement until no footprint fits (min / mean over --trials):
           what random placement, as in make_scenarios.py, can reach at most
  occ      max * (2k+1)^2 / |V|
"""
import argparse
import os
import sys

import numpy as np
from scipy import ndimage
from scipy.optimize import Bounds, LinearConstraint, milp
from scipy.sparse import coo_matrix

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_scenarios import ROOT, eroded, main_component, read_map  # noqa: E402


def fits(mask, r, c, k):
    return not mask[r - k:r + k + 1, c - k:c + k + 1].any()


def place_in_order(shape, cells, k):
    mask = np.zeros(shape, dtype=bool)
    n = 0
    for r, c in cells:
        if fits(mask, r, c, k):
            mask[r - k:r + k + 1, c - k:c + k + 1] = True
            n += 1
    return n


def exact_max(free, cells, k, time_limit):
    """(best, upper bound) of the maximum packing; best == bound when proven optimal."""
    if k == 0:
        return len(cells), len(cells)
    h, w = free.shape
    rows, cols = [], []
    for j, (r, c) in enumerate(cells):
        for dr in range(-k, k + 1):
            for dc in range(-k, k + 1):
                rows.append((r + dr) * w + c + dc)
                cols.append(j)
    a = coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(h * w, len(cells))).tocsr()
    a = a[np.unique(a.nonzero()[0])]
    res = milp(-np.ones(len(cells)), constraints=LinearConstraint(a, 0, 1), integrality=np.ones(len(cells)),
               bounds=Bounds(0, 1), options={"time_limit": time_limit, "disp": False})
    best = int(round(-res.fun)) if res.x is not None else 0
    bound = getattr(res, "mip_dual_bound", None)
    bound = int(np.floor(-bound + 1e-6)) if bound is not None else None
    return best, (best if res.status == 0 else bound)


def capacity(free, k, trials, seed, time_limit):
    cand = main_component(eroded(free, k))
    cells = np.argwhere(cand)
    side = 2 * k + 1
    covered = ndimage.binary_dilation(cand, structure=np.ones((side, side))) if k else cand
    area_ub = int(covered.sum()) // (side * side)
    orders = [cells,                                    # rows top-down, columns left-right
              cells[::-1],                              # bottom-up, right-left
              cells[np.lexsort((-cells[:, 1], cells[:, 0]))],  # top-down, right-left
              cells[np.lexsort((cells[:, 1], -cells[:, 0]))]]  # bottom-up, left-right
    pack = max(place_in_order(free.shape, o, k) for o in orders)
    rng = np.random.default_rng(seed)
    rsa = [place_in_order(free.shape, cells[rng.permutation(len(cells))], k) for _ in range(trials)]
    best, bound = exact_max(free, cells, k, time_limit)
    return len(cells), area_ub, max(pack, best), bound, pack, min(rsa), sum(rsa) / len(rsa)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--root", default=os.path.join(ROOT, "maps"))
    p.add_argument("--maps", default="brc202d-la,random-128-128-10-la,warehouse-la,empty-64-64,room-128-128-la")
    p.add_argument("--classes", default="0,1,2")
    p.add_argument("--trials", type=int, default=5)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--time-limit", type=float, default=300, help="seconds per MILP")
    p.add_argument("--csv", help="also write the table to this CSV")
    a = p.parse_args()
    rows = []
    print("| map | \\|V\\| | k | cand | area_ub | max | pack | rsa min / mean | occ |")
    print("|---|---|---|---|---|---|---|---|---|")
    for m in a.maps.split(","):
        free = read_map(os.path.join(a.root, m, m + ".map"))
        nv = int(free.sum())
        for k in map(int, a.classes.split(",")):
            cand, ub, best, bound, pack, rmin, rmean = capacity(free, k, a.trials, a.seed, a.time_limit)
            occ = best * (2 * k + 1) ** 2 / nv
            mx = f"{best}" if bound == best else f"{best}..{bound}"
            rows.append(dict(map=m, V=nv, k=k, cand=cand, area_ub=ub, max=best, max_bound=bound, pack=pack,
                             rsa_min=rmin, rsa_mean=rmean, occ=occ))
            print(f"| {m} | {nv} | {k} | {cand} | {ub} | {mx} | {pack} | {rmin} / {rmean:.0f} | {occ:.3f} |",
                  flush=True)
    if a.csv:
        import csv
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


if __name__ == "__main__":
    main()
