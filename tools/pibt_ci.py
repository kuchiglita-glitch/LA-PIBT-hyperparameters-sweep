#!/usr/bin/env python3
"""Manual PIBT benchmark: exact fleets, reproducible scenarios, sharded runs and results.
Uses exact-count scenarios from LA-PIBT; calibrated sharding for optimized PIBT.
"""
import argparse
import csv
import hashlib
import json
import math
import os
import random
import shutil
import signal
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
SCENARIO_PROTOCOL = 'pibt-exact-counts-v1'
PROTOCOL = 'pibt-exact-counts-prune100-v2'
PRUNE = 100
CALIBRATION_LEVELS = (1, 5, 10)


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
    levels = CALIBRATION_LEVELS if scope == 'pilot' else (range(1, 11) if level == 'all' else [int(level)])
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


def read_calibration(path):
    if not Path(path).is_file():
        raise SystemExit(f'Missing calibration CSV: {path}. Copy timings.csv from the completed calibration pilot first.')
    times = {}
    with open(path, newline='') as f:
        for row in csv.DictReader(f):
            if row['status'] != 'ok' or int(row['steps']) != STEPS:
                continue
            key = row['map'], row['fleet'], row['model'], int(row['level'])
            runtime = float(row['elapsed_seconds'])
            generation = float(row.get('generation_seconds') or 0)
            if not math.isfinite(runtime) or runtime <= 0 or not math.isfinite(generation) or generation < 0:
                continue
            if int(row['agents']) != sum(fleet_counts(key[0], key[1], key[3])):
                raise SystemExit(f'Wrong fleet size in calibration: {key}')
            # Count generation conservatively in each model; multiple samples use the maximum.
            times[key] = max(times.get(key, 0), runtime + generation)
    return times


def estimate(job, times):
    key = job['map'], job['fleet'], job['model']
    values = []
    for lv in CALIBRATION_LEVELS:
        if (*key, lv) not in times:
            raise SystemExit(f'Missing successful calibration for {(*key, lv)}; repeat or repair the pilot.')
        values.append(times[(*key, lv)])
    level = job['level']
    i = 0 if level <= 5 else 1
    lo, hi = CALIBRATION_LEVELS[i:i+2]
    return values[i] + (values[i+1]-values[i]) * (level-lo)/(hi-lo)


def pack_calibrated(groups, times, target_minutes):
    # First-fit decreasing by predicted runtime. 50% buffer plus per-run overhead.
    # The target is a planning estimate, not a hard runtime guarantee.
    capacity = target_minutes * 60
    weighted = [(sum(1.5 * estimate(j, times) + 5 for j in g), g) for g in groups]
    weighted.sort(key=lambda x: -x[0])
    shards, loads = [], []
    for seconds, group in weighted:
        if seconds > capacity:
            raise SystemExit(f'One scenario group needs ~{seconds/60:.1f} padded minutes; raise target or split this group manually.')
        for i, used in enumerate(loads):
            if used + seconds <= capacity:
                shards[i].extend(group)
                loads[i] += seconds
                break
        else:
            shards.append(list(group))
            loads.append(seconds)
    if len(shards) > 240:
        raise SystemExit(f'Estimated {len(shards)} shards exceeds the 240-shard safety cap. Select a smaller seed range or one level, or increase target_minutes within the allowed limit.')
    return shards or [[]], loads or [0]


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
    if not 5 <= a.target_minutes <= 240:
        raise SystemExit('target_minutes must be in 5..240.')
    if a.scope == 'full' and pending:
        times = read_calibration(a.timings)
        shards, loads = pack_calibrated(pending, times, a.target_minutes)
        nominal = sum(estimate(j, times) for g in pending for j in g)
        print(f'Estimated sequential runner time: {nominal/3600:.2f} h; padded shard sum: {sum(loads)/3600:.2f} h; max shard: {max(loads)/60:.1f} min')
    else:
        count = min(12, max(1, len(pending)))
        shards = [[] for _ in range(count)]
        for i, g in enumerate(pending):
            shards[i % len(shards)].extend(g)
        loads = None
    plan = Path(a.plan)
    dump(plan / 'expected.json', expected)
    dump(plan / 'provenance.json', {'source_sha': a.source, 'protocol': PROTOCOL,
                                    'steps': STEPS, 'budget_ms': BUDGET})
    for i, jobs in enumerate(shards):
        dump(plan / 'shards' / f'{i:03d}.json', jobs)
    dump(plan / 'estimated_shards.json', {'padded_seconds': loads, 'target_minutes': a.target_minutes})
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
    key = f'{SCENARIO_PROTOCOL}|{m}|{f}|{lv}|{seed}|{j["counts"]}'.encode()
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
                    f'protocol: {SCENARIO_PROTOCOL}; seed: {seed}; retry: {retry}',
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
                gstart = time.monotonic()
                scenarios[k] = make_scenario(j, scen, placers)
                status['generation_seconds'] = round(time.monotonic()-gstart, 3)
            else:
                status['generation_seconds'] = 0
            status.update(scenarios[k])
            cmd = [str(plan.resolve() / 'run_one'), f'--map=maps/{j["map"]}/{j["map"]}.map',
                   f'--scen={scen}', '--size-column=radius', '--algo=PIBT', f'--model={j["model"]}',
                   '--task=lifelong', '--stop-when-solved=0', f'--steps={STEPS}', f'--budget-ms={BUDGET}',
                   f'--seed={j["seed"]}', f'--horizon={1 if j["model"] == "PM" else 3}',
                   '--priority=sg', '--tie-break=random', '--reroot-failed=0', '--guidance=none',
                   f'--prune-heuristics={PRUNE}', '--extra-metrics=1', '--window=1000', '--record-trajectories=0', '--quiet', f'--out={out}']
            import shlex
            (out / 'cmd.txt').write_text(shlex.join(cmd) + '\n')
            sim_start = time.monotonic()
            with open(out / 'run.log', 'w') as log:
                with subprocess.Popen(['/usr/bin/time', '-f', '%M,%U,%S', '-o', str(out / 'resource.csv'), *cmd],
                                      stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                      start_new_session=True) as proc:
                    try:
                        returncode = proc.wait(timeout=max(1, cutoff - time.monotonic()))
                    except subprocess.TimeoutExpired:
                        # Stop the simulator as well as its timing wrapper.
                        os.killpg(proc.pid, signal.SIGKILL)
                        proc.wait()
                        raise
            status['process_seconds'] = round(time.monotonic() - sim_start, 3)
            if returncode != 0:
                raise RuntimeError(f'run_one exit code {returncode}')
            rss, user, system = (out / 'resource.csv').read_text().strip().split(',')
            status.update(max_rss_kb=int(rss), user_seconds=float(user), system_seconds=float(system))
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
    for batch in getattr(a, 'batch', []):
        roots.insert(0, prior_root(batch, info['source_sha']))
    output.mkdir(parents=True, exist_ok=True)
    dump(output / 'provenance.json', info)
    dump(output / 'expected.json', expected)
    rows, statuses, timings = [], [], []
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
            timings.append(dict(map=j['map'], fleet=j['fleet'], level=j['level'], model=j['model'],
                                seed=j['seed'], agents=sum(j['counts']), steps=meta['steps'], status='ok',
                                elapsed_seconds=status.get('process_seconds', status.get('elapsed_seconds')),
                                generation_seconds=status.get('generation_seconds', 0),
                                wall_seconds=meta['wall_seconds'], max_rss_kb=status.get('max_rss_kb', ''),
                                user_seconds=status.get('user_seconds', ''), system_seconds=status.get('system_seconds', '')))
    for filename, records in [('status.csv', statuses), ('missing.csv', [r for r in statuses if r['status'] != 'ok'])]:
        with open(output / filename, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(statuses[0]))
            w.writeheader(); w.writerows(records)
    if rows:
        write_csv(str(output / 'results.csv'), rows)
    else:
        (output / 'results.csv').write_text('map,scen,variant,seed,model,throughput\n')
    if timings:
        with open(output / 'timings.csv', 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(timings[0])); w.writeheader(); w.writerows(timings)
    summary = f'PIBT: {len(rows)}/{len(expected)} runs complete; {len(expected)-len(rows)} missing or failed.\n'
    (output / 'summary.txt').write_text(summary)
    print(summary, end='')
    if os.getenv('GITHUB_STEP_SUMMARY'):
        with open(os.environ['GITHUB_STEP_SUMMARY'], 'a') as f:
            f.write(summary)
    return 0 if len(rows) == len(expected) else 2


def merge(a):
    # Use the same validated assembler, with the full grid as the manifest.
    if not a.batch:
        raise SystemExit('Specify extracted pibt-results directories with --batch.')
    info = load(Path(a.batch[0]) / 'provenance.json')
    prior_root(a.batch[0], info['source_sha'])
    plan = Path(a.plan)
    dump(plan / 'expected.json', [j for g in jobs_for('full', 'all', 1, 25) for j in g])
    dump(plan / 'provenance.json', info)
    a.previous = ''
    a.workers = str(plan / 'no-workers')
    return assemble(a)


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
    q.add_argument('--timings', default='tools/pibt-calibration.csv')
    q.add_argument('--target-minutes', type=int, default=90)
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
    q = sub.add_parser('merge')
    q.add_argument('--batch', action='append', required=True)
    q.add_argument('--plan', default='pibt-merge-plan')
    q.add_argument('--output', default='pibt-merged')
    q.set_defaults(func=merge)
    a = p.parse_args()
    return a.func(a) or 0


if __name__ == '__main__':
    sys.exit(main())
