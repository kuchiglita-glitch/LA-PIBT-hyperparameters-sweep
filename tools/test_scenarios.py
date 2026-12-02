#!/usr/bin/env python3
"""Self-test: the checker accepts generated files and rejects broken ones.

Generates one seed for a map into a temp dir, then mutates copies:
  cross-class start overlap, cross-class goal overlap, start on an obstacle,
  wrong count, homo k0 + k1 + k2 files glued with the hetero quotas (the
  naive way to build a mix), a homo file placed in hetero/. Each mutant must FAIL.
"""
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
MAP = sys.argv[1] if len(sys.argv) > 1 else "random-128-128-10-la"


def run(*args):
    return subprocess.run([sys.executable, *args], capture_output=True, text=True)


def rows(path):
    lines = open(path).read().splitlines()
    head = [ln for ln in lines if ln.startswith(("#", "version"))]
    body = [ln.split("\t") for ln in lines if ln and not ln.startswith(("#", "version"))]
    return head, body


def write(path, head, body):
    with open(path, "w") as f:
        f.write("\n".join(head) + "\n")
        for i, p in enumerate(body):
            p = list(p)
            p[0] = str(i)
            f.write("\t".join(p) + "\n")


def check_one(root, label, expect_ok):
    res = run(os.path.join(HERE, "check_scenarios.py"), "--root", root, "--maps", MAP)
    ok = res.returncode == 0
    status = "pass" if ok == expect_ok else "WRONG"
    print(f"{status:5s} {label}: checker {'accepted' if ok else 'rejected'}")
    if ok != expect_ok:
        print(res.stdout[-2000:])
    return ok == expect_ok


def main():
    tmp = tempfile.mkdtemp(prefix="scen_test_")
    try:
        os.makedirs(os.path.join(tmp, MAP))
        shutil.copy(os.path.join(ROOT, "maps", MAP, MAP + ".map"), os.path.join(tmp, MAP))
        # homo counts equal to the hetero quotas, so a glued file has the right
        # counts and only the collision check can reject it
        sys.path.insert(0, HERE)
        from make_scenarios import hetero_counts, read_map
        free_n = int(read_map(os.path.join(tmp, MAP, MAP + ".map")).sum())
        q = hetero_counts(free_n, 0.1, [0, 1, 2], [1, 1, 1])
        res = run(os.path.join(HERE, "make_scenarios.py"), "--root", tmp, "--maps", MAP,
                  "--seeds", "1", "--occ", "0.1",
                  "--n0", str(q[0]), "--n1", str(q[1]), "--n2", str(q[2]))
        assert res.returncode == 0, res.stderr
        scen = os.path.join(tmp, MAP, "scen")
        het = os.path.join(scen, "hetero", f"{MAP}-mix-occ100-s1.scen")
        h0 = os.path.join(scen, "homo", f"{MAP}-k0-n{q[0]:04d}-s1.scen")
        h1 = os.path.join(scen, "homo", f"{MAP}-k1-n{q[1]:04d}-s1.scen")
        h2 = os.path.join(scen, "homo", f"{MAP}-k2-n{q[2]:04d}-s1.scen")
        good = all([check_one(tmp, "generated files", True)])
        original = open(het).read()
        head, body = rows(het)
        big = next(i for i, p in enumerate(body) if p[9] == "2")
        small = next(i for i, p in enumerate(body) if p[9] == "0")

        def mutant(label, fn, target=het):
            nonlocal good
            saved = open(target).read()
            fn()
            good &= check_one(tmp, label, False)
            open(target, "w").write(saved)

        def start_overlap():
            b = [list(p) for p in body]
            b[small][4], b[small][5] = b[big][4], b[big][5]
            write(het, head, b)

        def goal_overlap():
            b = [list(p) for p in body]
            b[small][6], b[small][7] = str(int(b[big][6]) + 2), b[big][7]
            write(het, head, b)

        grid = open(os.path.join(tmp, MAP, MAP + ".map")).read().split("map\n", 1)[1].split()
        orow = next(r for r, line in enumerate(grid) if set(line) - set(".G"))
        ocol = next(c for c, ch in enumerate(grid[orow]) if ch not in ".G")

        def obstacle():
            b = [list(p) for p in body]
            b[small][4], b[small][5] = str(ocol), str(orow)
            write(het, head, b)

        def wrong_count():
            write(het, head, body[:-1])

        def glued():
            # naive mix: homo k2 + k1 + k0 appended into one hetero file
            _, b0 = rows(h0)
            _, b1 = rows(h1)
            _, b2 = rows(h2)
            write(het, head, b2 + b1 + b0)

        def misplaced():
            shutil.copy(h0, os.path.join(scen, "hetero", os.path.basename(h0)))

        mutant("cross-class start-start overlap", start_overlap)
        mutant("cross-class goal-goal overlap", goal_overlap)
        mutant("start on an obstacle", obstacle)
        mutant("one agent missing", wrong_count)
        mutant("hetero glued from homo k0 + k1 + k2 (counts right)", glued)
        misplaced()
        good &= check_one(tmp, "homo file in hetero/", False)
        os.remove(os.path.join(scen, "hetero", os.path.basename(h0)))
        assert open(het).read() == original
        print("all ok" if good else "SELF-TEST FAILED")
        sys.exit(0 if good else 1)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()
