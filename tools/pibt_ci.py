#!/usr/bin/env python3
"""Manual PIBT benchmark: exact fleets, reproducible scenarios, sharded runs and results.
Uses the scenario generator and collector from LA-PIBT b4e9cc2.
"""
import argparse
import csv
import hashlib
import json
import math
import os
import random
import shutil
import subprocess
import sys
import time
import zlib
from pathlib import Path

MAPS = ('brc202d-la', 'random-128-128-10-la', 'warehouse-la',
        'empty-64-64', 'room-128-128-la')
FLEETS = ('k0', 'k1', 'k2', 'mix')
MODELS = ('PM', 'RM')
STEPS = 5000
BUDGET = 1000
# Change this version whenever generation or experiment semantics change.
PROTOCOL = 'pibt-exact-counts-v1'


def dump(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2) + '\n')


def load(path):
    return json.loads(path.read_text())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def fleet_counts(map_name, fleet, level):
    small = map_name == 'empty-64-64'
    increments = ({'k0': (250, 0, 0), 'k1': (0, 15, 0),
                   'k2': (0, 0, 5), 'mix': (50, 5, 2)} if small else
                  {'k0': (1000, 0, 0), 'k1': (0, 50, 0),
                   'k2': (0, 0, 20), 'mix': (200, 20, 8)})
    return [level * n for n in increments[fleet]]


def jobs_for(scope, level, first, last):
    levels = (1, 10) if scope == 'pilot' else (range(1, 11) if level == 'all' else [int(level)])
    seeds = [first] if scope == 'pilot' else range(first, last + 1)
    groups = []
    for m in MAPS:
        for f in FLEETS:
            for lv in levels:
                for seed in seeds:
                    counts = fleet_counts(m, f, lv)
                    groups.append([dict(id=f'{model}/{m}/{f}-l{lv:02d}/PIBT/s{seed:02d}',
                                        model=model, map=m, fleet=f, level=lv, seed=seed,
                                        counts=counts) for model in MODELS])
    random.Random(20261203).shuffle(groups)
    return groups


def validated(run, job):
    """Only a complete, validated run with matching provenance is reusable."""
    try:
        s, m = load(run / 'status.json'), load(run / 'meta.json')
        return (s['status'] == 'ok' and s['job'] == job and s['protocol'] == PROTOCOL
                and m['algo'] == 'PIBT' and m['model'] == job['model']
                and int(m['seed']) == job['seed'] and int(m['steps']) == STEPS
                and int(m['agents']) == sum(job['counts'])
                and 'throughput' in m['metrics'] and math.isfinite(float(m['metrics']['throughput'])))
    except (OSError, ValueError, KeyError, TypeError):
        return False


def prior_root(path, source):
    if not path:
        return None
    path = Path(path)
    info = load(path / 'provenance.json')
    if info != {'source_sha': source, 'protocol': PROTOCOL, 'steps': STEPS, 'budget_ms': BUDGET}:
        raise SystemExit('Previous artifact has incompatible source SHA or protocol.')
    return path / 'raw'


def prepare(a):
    if not 1 <= a.first <= a.last <= 25:
        raise SystemExit('Seed range must be within 1..25.')
    if a.level not in ('all', *map(str, range(1, 11))):
        raise SystemExit('level must be all or 1..10.')
    for m in MAPS:
        if not Path(f'maps/{m}/{m}.map').is_file():
            raise SystemExit(f'Missing map: {m}')
    groups = jobs_for(a.scope, a.level, a.first, a.last)
    expected = [j for g in groups for j in g]
    prior = prior_root(a.previous, a.source)
    pending = [[j for j in g if not (prior and validated(prior / j['id'], j))] for g in groups]
    pending = [g for g in pending if g]
    # <= 200 matrix jobs; up to 25 scenario groups / 50 runs per shard in full sweep.
    count = min(len(pending), 200, max(20, math.ceil(len(pending) / 25)))
    shards = [[] for _ in range(max(1, count))]
    for i, g in enumerate(pending):
        shards[i % len(shards)].extend(g)
    plan = Path(a.plan)
    dump(plan / 'expected.json', expected)
    dump(plan / 'provenance.json', {'source_sha': a.source, 'protocol': PROTOCOL,
                                    'steps': STEPS, 'budget_ms': BUDGET})
    for i, jobs in enumerate(shards):
        dump(plan / 'shards' / f'{i:03d}.json', jobs)
    matrix = json.dumps({'shard': [f'{i:03d}' for i in range(len(shards))]}, separators=(',', ':'))
    with open(os.environ['GITHUB_OUTPUT'], 'a') as f:
        f.write(f'matrix={matrix}\n')
    print(f'Expected {len(expected)}, remaining {sum(map(len, pending))}, shards {len(shards)}')


def make_scenario(j, path, placers):
    import numpy as np
    from make_scenarios import Placer, read_map, rng_for, write_scen
    m, f, seed, lv = (j[x] for x in ('map', 'fleet', 'seed', 'level'))
    mp = Path(f'maps/{m}/{m}.map')
    if m not in placers:
        placers[m] = Placer(read_map(mp))
    p = placers[m]
    counts = {k: n for k, n in enumerate(j['counts']) if n}
    # Homo first attempt uses original upstream RNG. Mix uses exact counts, not rounded occupancy.
    key = f'{PROTOCOL}|{m}|{f}|{lv}|{seed}|{j["counts"]}'.encode()
    error = None
    for retry in range(4):
        if f != 'mix' and retry == 0:
            k, n = next(iter(counts.items()))
            rng = rng_for(m, 'homo', n, seed, k)
        else:
            rng = np.random.default_rng([zlib.crc32(key), seed, retry])
        try:
            agents = p.place(counts, rng, 5000)
        except RuntimeError as exc:
            error = exc
            continue
        area = sum(n * (2*k+1)**2 for k, n in counts.items())
        occ = area / int(p.free.sum())
        path.parent.mkdir(parents=True, exist_ok=True)
        write_scen(path, m, p.h, p.w, agents, rng,
                   [f'map: {m}.map; sha256: {digest(mp)}',
                    f'protocol: {PROTOCOL}; seed: {seed}; retry: {retry}',
                    f'fleet: {f}; level: {lv}; occupancy: {occ:.12g}',
                    'counts: ' + ' '.join(f'k{k}={n}' for k, n in sorted(counts.items()))])
        return {'scenario_sha256': digest(path), 'map_sha256': digest(mp), 'occupancy': occ,
                'free_cells': int(p.free.sum()), 'generation_retry': retry}
    raise RuntimeError(f'Cannot place exact fleet after four attempts: {error}')


def work(a):
    plan, output = Path(a.plan), Path(a.output)
    info = load(plan / 'provenance.json')
    if info['source_sha'] != a.source:
        raise SystemExit('Source SHA mismatch')
    jobs = load(plan / 'shards' / f'{a.shard}.json')
    output.mkdir(parents=True, exist_ok=True)
    dump(output / 'shard.json', {'shard': a.shard, 'expected': len(jobs), **info})
    cutoff = time.monotonic() + 300 * 60  # leave time for artifact upload
    placers, scenarios = {}, {}
    failures = 0
    for i, j in enumerate(jobs, 1):
        out = output / 'raw' / j['id']
        out.mkdir(parents=True, exist_ok=True)
        status = {'job': j, 'protocol': PROTOCOL, 'status': 'not_started'}
        started = time.monotonic()
        try:
            if cutoff - started < 60:
                raise TimeoutError('Shard time budget exhausted; resume this run later')
            # Both models see exactly the same scenario; regenerate deterministically across shards.
            k = (j['map'], j['fleet'], j['level'], j['seed'])
            scen = Path('pibt-scenarios') / j['map'] / f'{j["fleet"]}-l{j["level"]:02d}-s{j["seed"]:02d}.scen'
            if k not in scenarios:
                scenarios[k] = make_scenario(j, scen, placers)
            status.update(scenarios[k])
            cmd = [str(plan.resolve() / 'run_one'), f'--map=maps/{j["map"]}/{j["map"]}.map',
                   f'--scen={scen}', '--size-column=radius', '--algo=PIBT', f'--model={j["model"]}',
                   '--task=lifelong', '--stop-when-solved=0', f'--steps={STEPS}', f'--budget-ms={BUDGET}',
                   f'--seed={j["seed"]}', f'--horizon={1 if j["model"] == "PM" else 3}',
                   '--priority=sg', '--tie-break=random', '--reroot-failed=0', '--guidance=none',
                   '--extra-metrics=1', '--window=1000', '--record-trajectories=0', '--quiet', f'--out={out}']
            import shlex
            (out / 'cmd.txt').write_text(shlex.join(cmd) + '\n')
            with open(out / 'run.log', 'w') as log:
                res = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                     timeout=max(1, cutoff - time.monotonic()), check=False)
            if res.returncode != 0:
                raise RuntimeError(f'run_one exit code {res.returncode}')
            status['status'] = 'ok'
            dump(out / 'status.json', status)
            if not validated(out, j):
                raise RuntimeError('Invalid or incomplete meta.json')
            # Logs are useful for failures; raw successful meta.json and cmd.txt suffice.
            (out / 'run.log').unlink(missing_ok=True)
        except (Exception,) as exc:
            status.update(status='failed', error=f'{type(exc).__name__}: {exc}')
            failures += 1
        status['elapsed_seconds'] = round(time.monotonic() - started, 3)
        dump(out / 'status.json', status)
        print(f'[{i}/{len(jobs)}] {j["id"]}: {status["status"]} ({status["elapsed_seconds"]} s)', flush=True)
    print(f'{len(jobs)-failures}/{len(jobs)} completed')
    # Collector decides overall success; worker still uploads partial results on ordinary failure.
    return 0


def assemble(a):
    from collect import read_run, write_csv
    plan, output = Path(a.plan), Path(a.output)
    expected = load(plan / 'expected.json')
    info = load(plan / 'provenance.json')
    prior = prior_root(a.previous, info['source_sha'])
    roots = [p / 'raw' for p in sorted(Path(a.workers).glob('pibt-shard-*'))]
    if prior:
        roots.insert(0, prior)
    output.mkdir(parents=True, exist_ok=True)
    dump(output / 'provenance.json', info)
    dump(output / 'expected.json', expected)
    rows, statuses = [], []
    for j in expected:
        matches = [r / j['id'] for r in roots if (r / j['id'] / 'status.json').is_file()]
        ok = [p for p in matches if validated(p, j)]
        chosen = ok[-1] if ok else (matches[-1] if matches else None)
        status = load(chosen / 'status.json') if chosen else {'status': 'missing', 'error': 'No worker result'}
        state = 'ok' if ok else 'failed' if chosen else 'missing'
        row = dict(id=j['id'], map=j['map'], fleet=j['fleet'], level=j['level'], seed=j['seed'],
                   model=j['model'], n_k0=j['counts'][0], n_k1=j['counts'][1], n_k2=j['counts'][2],
                   occupied_cells=sum(n*(2*k+1)**2 for k,n in enumerate(j['counts'])),
                   status=state, error=status.get('error', ''), occupancy=status.get('occupancy', ''),
                   scenario_sha256=status.get('scenario_sha256', ''), map_sha256=status.get('map_sha256', ''),
                   generation_retry=status.get('generation_retry', ''), source_sha=info['source_sha'])
        statuses.append(row)
        if chosen:
            dest = output / 'raw' / j['id']
            shutil.copytree(chosen, dest, dirs_exist_ok=True)
        if ok:
            r = read_run(str(chosen))
            meta = load(chosen / 'meta.json')
            r.update(row, scen=f'{j["fleet"]}-l{j["level"]:02d}', variant='PIBT', steps=meta['steps'],
                     wall_seconds=meta['wall_seconds'], elapsed_seconds=status.get('elapsed_seconds'))
            rows.append(r)
    for filename, records in [('status.csv', statuses), ('missing.csv', [r for r in statuses if r['status'] != 'ok'])]:
        with open(output / filename, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(statuses[0]))
            w.writeheader(); w.writerows(records)
    if rows:
        write_csv(str(output / 'results.csv'), rows)
    else:
        (output / 'results.csv').write_text('map,scen,variant,seed,model,throughput\n')
    summary = f'PIBT: {len(rows)}/{len(expected)} runs complete; {len(expected)-len(rows)} missing or failed.\n'
    (output / 'summary.txt').write_text(summary)
    print(summary, end='')
    if os.getenv('GITHUB_STEP_SUMMARY'):
        with open(os.environ['GITHUB_STEP_SUMMARY'], 'a') as f:
            f.write(summary)
    return 0 if len(rows) == len(expected) else 2


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='command', required=True)
    q = sub.add_parser('prepare')
    q.add_argument('--scope', choices=('pilot', 'full'), required=True)
    q.add_argument('--level', default='all')
    q.add_argument('--first', type=int, default=1)
    q.add_argument('--last', type=int, default=25)
    q.add_argument('--source', required=True)
    q.add_argument('--previous', default='')
    q.add_argument('--plan', default='pibt-plan')
    q.set_defaults(func=prepare)
    q = sub.add_parser('work')
    q.add_argument('--source', required=True)
    q.add_argument('--shard', required=True)
    q.add_argument('--plan', default='pibt-plan')
    q.add_argument('--output', default='pibt-worker')
    q.set_defaults(func=work)
    q = sub.add_parser('assemble')
    q.add_argument('--plan', default='pibt-plan')
    q.add_argument('--workers', default='pibt-workers')
    q.add_argument('--previous', default='')
    q.add_argument('--output', default='pibt-results')
    q.set_defaults(func=assemble)
    a = p.parse_args()
    return a.func(a) or 0


if __name__ == '__main__':
    sys.exit(main())
