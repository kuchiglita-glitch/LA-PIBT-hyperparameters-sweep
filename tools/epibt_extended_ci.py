#!/usr/bin/env python3
"""EPIBT RM W3 extended sweep: batches 9..16, seeds 3..11, memory-aware concurrency."""
import argparse
import csv
import hashlib
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from pibt_ci import MAPS, FLEETS, fleet_counts, make_scenario, SCENARIO_PROTOCOL

STEPS, BUDGET, PRUNE = 5000, 1000, 100
PROTOCOL = 'epibt-rm-sg-none-prune100-v1'
# Seeds 3..11 are disjoint from the initial seed-2 GitHub sweep and seed-1 Kaggle pilot.
CONFIGS = [(100,'active'), (100,'random'), (100,'frw'), (100,'fwr'),
           (10,'active'), (10,'random'), (1000,'active'), (1000,'random')]
# Measured GH batch 1, run 47302575038, seed 2, W3 L100 active.
# These are elapsed times under mixed concurrency, used only as scheduling weights.
OBS = {('brc202d-la', 'k0', 1): 123.997, ('brc202d-la', 'k0', 2): 193.449, ('brc202d-la', 'k0', 3): 240.535, ('brc202d-la', 'k0', 4): 270.188, ('brc202d-la', 'k0', 5): 374.441, ('brc202d-la', 'k0', 6): 379.708, ('brc202d-la', 'k0', 7): 411.076, ('brc202d-la', 'k0', 8): 516.143, ('brc202d-la', 'k0', 9): 666.849, ('brc202d-la', 'k0', 10): 797.301, ('brc202d-la', 'k1', 1): 3.015, ('brc202d-la', 'k1', 2): 6.034, ('brc202d-la', 'k1', 3): 14.833, ('brc202d-la', 'k1', 4): 13.587, ('brc202d-la', 'k1', 5): 10.313, ('brc202d-la', 'k1', 6): 20.374, ('brc202d-la', 'k1', 7): 19.349, ('brc202d-la', 'k1', 8): 29.428, ('brc202d-la', 'k1', 9): 51.337, ('brc202d-la', 'k1', 10): 40.771, ('brc202d-la', 'k2', 1): 5.784, ('brc202d-la', 'k2', 2): 24.146, ('brc202d-la', 'k2', 3): 20.571, ('brc202d-la', 'k2', 4): 32.416, ('brc202d-la', 'k2', 5): 52.537, ('brc202d-la', 'k2', 6): 66.865, ('brc202d-la', 'k2', 7): 76.872, ('brc202d-la', 'k2', 8): 60.786, ('brc202d-la', 'k2', 9): 36.451, ('brc202d-la', 'k2', 10): 117.312, ('brc202d-la', 'mix', 1): 10.793, ('brc202d-la', 'mix', 2): 94.541, ('brc202d-la', 'mix', 3): 39.448, ('brc202d-la', 'mix', 4): 34.197, ('brc202d-la', 'mix', 5): 132.756, ('brc202d-la', 'mix', 6): 68.341, ('brc202d-la', 'mix', 7): 129.644, ('brc202d-la', 'mix', 8): 139.324, ('brc202d-la', 'mix', 9): 100.69, ('brc202d-la', 'mix', 10): 137.33, ('random-128-128-10-la', 'k0', 1): 262.457, ('random-128-128-10-la', 'k0', 2): 433.801, ('random-128-128-10-la', 'k0', 3): 352.897, ('random-128-128-10-la', 'k0', 4): 356.307, ('random-128-128-10-la', 'k0', 5): 365.536, ('random-128-128-10-la', 'k0', 6): 366.588, ('random-128-128-10-la', 'k0', 7): 349.035, ('random-128-128-10-la', 'k0', 8): 471.757, ('random-128-128-10-la', 'k0', 9): 427.192, ('random-128-128-10-la', 'k0', 10): 386.278, ('random-128-128-10-la', 'k1', 1): 5.28, ('random-128-128-10-la', 'k1', 2): 10.071, ('random-128-128-10-la', 'k1', 3): 8.551, ('random-128-128-10-la', 'k1', 4): 8.03, ('random-128-128-10-la', 'k1', 5): 16.609, ('random-128-128-10-la', 'k1', 6): 12.822, ('random-128-128-10-la', 'k1', 7): 20.112, ('random-128-128-10-la', 'k1', 8): 15.101, ('random-128-128-10-la', 'k1', 9): 21.37, ('random-128-128-10-la', 'k1', 10): 26.147, ('random-128-128-10-la', 'k2', 1): 1.256, ('random-128-128-10-la', 'k2', 2): 2.263, ('random-128-128-10-la', 'k2', 3): 4.014, ('random-128-128-10-la', 'k2', 4): 6.275, ('random-128-128-10-la', 'k2', 5): 10.304, ('random-128-128-10-la', 'k2', 6): 8.293, ('random-128-128-10-la', 'k2', 7): 35.728, ('random-128-128-10-la', 'k2', 8): 14.065, ('random-128-128-10-la', 'k2', 9): 19.617, ('random-128-128-10-la', 'k2', 10): 18.362, ('random-128-128-10-la', 'mix', 1): 73.77, ('random-128-128-10-la', 'mix', 2): 67.618, ('random-128-128-10-la', 'mix', 3): 46.243, ('random-128-128-10-la', 'mix', 4): 63.864, ('random-128-128-10-la', 'mix', 5): 67.616, ('random-128-128-10-la', 'mix', 6): 64.995, ('random-128-128-10-la', 'mix', 7): 70.358, ('random-128-128-10-la', 'mix', 8): 92.923, ('random-128-128-10-la', 'mix', 9): 80.307, ('random-128-128-10-la', 'mix', 10): 95.623, ('warehouse-la', 'k0', 1): 253.823, ('warehouse-la', 'k0', 2): 299.168, ('warehouse-la', 'k0', 3): 297.504, ('warehouse-la', 'k0', 4): 364.385, ('warehouse-la', 'k0', 5): 294.816, ('warehouse-la', 'k0', 6): 289.937, ('warehouse-la', 'k0', 7): 302.447, ('warehouse-la', 'k0', 8): 346.718, ('warehouse-la', 'k0', 9): 504.251, ('warehouse-la', 'k0', 10): 393.81, ('warehouse-la', 'k1', 1): 6.784, ('warehouse-la', 'k1', 2): 11.548, ('warehouse-la', 'k1', 3): 19.856, ('warehouse-la', 'k1', 4): 32.971, ('warehouse-la', 'k1', 5): 41.726, ('warehouse-la', 'k1', 6): 20.338, ('warehouse-la', 'k1', 7): 32.117, ('warehouse-la', 'k1', 8): 112.008, ('warehouse-la', 'k1', 9): 73.107, ('warehouse-la', 'k1', 10): 82.952, ('warehouse-la', 'k2', 1): 2.511, ('warehouse-la', 'k2', 2): 14.58, ('warehouse-la', 'k2', 3): 17.089, ('warehouse-la', 'k2', 4): 13.313, ('warehouse-la', 'k2', 5): 25.629, ('warehouse-la', 'k2', 6): 26.647, ('warehouse-la', 'k2', 7): 36.143, ('warehouse-la', 'k2', 8): 61.836, ('warehouse-la', 'k2', 9): 36.926, ('warehouse-la', 'k2', 10): 81.037, ('warehouse-la', 'mix', 1): 21.145, ('warehouse-la', 'mix', 2): 22.369, ('warehouse-la', 'mix', 3): 33.235, ('warehouse-la', 'mix', 4): 42.472, ('warehouse-la', 'mix', 5): 48.78, ('warehouse-la', 'mix', 6): 51.634, ('warehouse-la', 'mix', 7): 97.724, ('warehouse-la', 'mix', 8): 83.808, ('warehouse-la', 'mix', 9): 111.989, ('warehouse-la', 'mix', 10): 132.091, ('empty-64-64', 'k0', 1): 40.469, ('empty-64-64', 'k0', 2): 58.806, ('empty-64-64', 'k0', 3): 90.386, ('empty-64-64', 'k0', 4): 73.907, ('empty-64-64', 'k0', 5): 86.108, ('empty-64-64', 'k0', 6): 87.429, ('empty-64-64', 'k0', 7): 101.586, ('empty-64-64', 'k0', 8): 92.134, ('empty-64-64', 'k0', 9): 104.022, ('empty-64-64', 'k0', 10): 91.72, ('empty-64-64', 'k1', 1): 2.513, ('empty-64-64', 'k1', 2): 3.764, ('empty-64-64', 'k1', 3): 5.279, ('empty-64-64', 'k1', 4): 7.036, ('empty-64-64', 'k1', 5): 6.291, ('empty-64-64', 'k1', 6): 9.315, ('empty-64-64', 'k1', 7): 10.323, ('empty-64-64', 'k1', 8): 9.55, ('empty-64-64', 'k1', 9): 8.048, ('empty-64-64', 'k1', 10): 12.58, ('empty-64-64', 'k2', 1): 0.502, ('empty-64-64', 'k2', 2): 1.004, ('empty-64-64', 'k2', 3): 1.005, ('empty-64-64', 'k2', 4): 2.765, ('empty-64-64', 'k2', 5): 2.011, ('empty-64-64', 'k2', 6): 3.015, ('empty-64-64', 'k2', 7): 1.761, ('empty-64-64', 'k2', 8): 2.008, ('empty-64-64', 'k2', 9): 2.511, ('empty-64-64', 'k2', 10): 4.269, ('empty-64-64', 'mix', 1): 7.788, ('empty-64-64', 'mix', 2): 13.827, ('empty-64-64', 'mix', 3): 32.968, ('empty-64-64', 'mix', 4): 25.645, ('empty-64-64', 'mix', 5): 33.688, ('empty-64-64', 'mix', 6): 30.604, ('empty-64-64', 'mix', 7): 24.642, ('empty-64-64', 'mix', 8): 24.912, ('empty-64-64', 'mix', 9): 21.661, ('empty-64-64', 'mix', 10): 20.112, ('room-128-128-la', 'k0', 1): 89.85, ('room-128-128-la', 'k0', 2): 125.813, ('room-128-128-la', 'k0', 3): 148.466, ('room-128-128-la', 'k0', 4): 180.798, ('room-128-128-la', 'k0', 5): 236.816, ('room-128-128-la', 'k0', 6): 309.127, ('room-128-128-la', 'k0', 7): 294.308, ('room-128-128-la', 'k0', 8): 322.469, ('room-128-128-la', 'k0', 9): 612.227, ('room-128-128-la', 'k0', 10): 866.512, ('room-128-128-la', 'k1', 1): 6.037, ('room-128-128-la', 'k1', 2): 8.034, ('room-128-128-la', 'k1', 3): 12.821, ('room-128-128-la', 'k1', 4): 13.582, ('room-128-128-la', 'k1', 5): 25.169, ('room-128-128-la', 'k1', 6): 15.599, ('room-128-128-la', 'k1', 7): 28.646, ('room-128-128-la', 'k1', 8): 52.79, ('room-128-128-la', 'k1', 9): 36.178, ('room-128-128-la', 'k1', 10): 33.687, ('room-128-128-la', 'k2', 1): 10.288, ('room-128-128-la', 'k2', 2): 2.265, ('room-128-128-la', 'k2', 3): 7.286, ('room-128-128-la', 'k2', 4): 4.277, ('room-128-128-la', 'k2', 5): 12.545, ('room-128-128-la', 'k2', 6): 20.597, ('room-128-128-la', 'k2', 7): 9.806, ('room-128-128-la', 'k2', 8): 26.372, ('room-128-128-la', 'k2', 9): 30.867, ('room-128-128-la', 'k2', 10): 31.408, ('room-128-128-la', 'mix', 1): 26.894, ('room-128-128-la', 'mix', 2): 22.882, ('room-128-128-la', 'mix', 3): 24.399, ('room-128-128-la', 'mix', 4): 27.913, ('room-128-128-la', 'mix', 5): 63.35, ('room-128-128-la', 'mix', 6): 42.504, ('room-128-128-la', 'mix', 7): 41.488, ('room-128-128-la', 'mix', 8): 68.006, ('room-128-128-la', 'mix', 9): 73.05, ('room-128-128-la', 'mix', 10): 75.039}
SEEDS=range(3,12)
MIB=1024**2
GIB=1024**3
RESERVE=int(1.5*GIB)
GUARD=768*MIB

def dump(p,x):
    p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
    t=p.with_suffix(p.suffix+'.tmp');t.write_text(json.dumps(x,indent=2,ensure_ascii=False)+'\n');t.replace(p)
def load(p): return json.loads(Path(p).read_text())
def weight(m,f,l):
    return OBS[m,f,l]

def jobs_for(batch):
    L,tie=CONFIGS[batch-9];jobs=[]
    for m in MAPS:
        for f in FLEETS:
            for lv in range(1,11):
                for seed in SEEDS:
                    j=dict(map=m,fleet=f,level=lv,seed=seed,counts=fleet_counts(m,f,lv),model='RM',algo='EPIBT',horizon=3,revisit=L,tie_break=tie)
                    j['id']=f'RM/{m}/{f}-l{lv:02d}/EPIBT-w3-L{L}-{tie}/s{seed:02d}'
                    jobs.append(j)
    return jobs

def valid(root,j):
    try:
        s=load(root/'status.json');m=load(root/'meta.json')
        return (s['status']=='ok' and s['job']==j and s['protocol']==PROTOCOL and m['algo']=='EPIBT' and m['model']=='RM' and int(m['steps'])==STEPS and int(m['seed'])==j['seed'] and int(m['agents'])==sum(j['counts']) and math.isfinite(float(m['metrics']['throughput'])) and math.isfinite(float(m['metrics']['plan_timeouts'])))
    except (OSError,ValueError,TypeError,KeyError): return False

def provenance(a):
    return dict(source_sha=a.source,batch=a.batch,protocol=PROTOCOL,scenario_protocol=SCENARIO_PROTOCOL,steps=STEPS,budget_ms=BUDGET,prune=PRUNE,priority='sg',guidance='none',reroot_failed=0)
def prior(a,info):
    if not a.previous:return None
    p=Path(a.previous)
    if load(p/'provenance.json')!=info:raise SystemExit('Previous results: incompatible commit, batch or protocol')
    return p/'raw'

def prepare(a):
    root=Path(a.plan);info=provenance(a);old=prior(a,info)
    jobs=jobs_for(a.batch);remaining=[j for j in jobs if not(old and valid(old/j['id'],j))]
    buckets=[[] for _ in range(min(20,max(1,len(remaining))))];loads=[0.]*len(buckets)
    for j in sorted(remaining,key=lambda j:(-weight(j['map'],j['fleet'],j['level']),j['id'])):
        i=min(range(len(loads)),key=loads.__getitem__);buckets[i].append(j);loads[i]+=weight(j['map'],j['fleet'],j['level'])
    dump(root/'expected.json',jobs);dump(root/'provenance.json',info)
    for i,group in enumerate(buckets):dump(root/'shards'/f'{i:03d}.json',group)
    dump(root/'planning.json',dict(weight_source='GitHub run 47302575038 seed2 W3 L100 active, measured all 200 cases; seconds under observed concurrency',shard_weights_seconds=loads))
    with open(os.environ['GITHUB_OUTPUT'],'a') as f:f.write('matrix='+json.dumps({'shard':[f'{i:03d}' for i in range(len(buckets))]},separators=(',',':'))+'\n')
    print(f'Batch {a.batch}: {len(jobs)} expected; {len(remaining)} pending; {len(buckets)} shards; largest serial proxy {max(loads)/60:.1f} min')

def cg_dirs():
    base=Path('/sys/fs/cgroup')
    for line in Path('/proc/self/cgroup').read_text().splitlines():
        if line.startswith('0::'):
            p=base/line[3:].lstrip('/')
            if not p.is_dir():p=base
            while True:
                yield p
                if p==base:break
                p=p.parent
            return
    yield base

def cpu_count():
    n=min(4,len(os.sched_getaffinity(0)))
    for p in cg_dirs():
        try:
            q,period=(p/'cpu.max').read_text().split()
            if q!='max':n=min(n,max(1,int(q)//int(period)))
        except (OSError,ValueError):pass
    return max(1,n)
def available():
    a=next(int(l.split()[1])*1024 for l in Path('/proc/meminfo').read_text().splitlines() if l.startswith('MemAvailable:'))
    for p in cg_dirs():
        try:
            lim=(p/'memory.max').read_text().strip()
            if lim!='max':a=min(a,max(0,int(lim)-int((p/'memory.current').read_text())))
        except (OSError,ValueError):pass
    return a

def memory(pid):
    d={}
    try:
        for l in Path(f'/proc/{pid}/status').read_text().splitlines():
            if l.startswith(('VmRSS:','VmHWM:')):d[l.split(':')[0]]=int(l.split()[1])*1024
    except (OSError,ValueError):pass
    return d.get('VmRSS',0),d.get('VmHWM',0)

def estimate_mem(j):
    # Conservative admission heuristic, NOT a proven memory upper bound.
    # W6 dense pair already reached 3.1 GiB/process before being stopped.
    return int(0.65*GIB+sum(j['counts'])*0.34*MIB)

def kill(p):
    try:os.killpg(p.pid,signal.SIGKILL)
    except ProcessLookupError:pass
    p.wait()

def work(a):
    plan=Path(a.plan);out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    info=load(plan/'provenance.json')
    if info['source_sha']!=a.source:raise SystemExit('Source mismatch')
    jobs=load(plan/'shards'/f'{a.shard}.json');dump(out/'provenance.json',info)
    n=cpu_count();start=time.monotonic();deadline=start+150*60
    print(f'CPU process cap={n}; initial available RAM={available()/GIB:.2f} GiB',flush=True)
    pending=[];placers={};active=[];rows=[];peak=0;minavail=available();prev=0;last=start;integral=0.;max_active=0
    def record(j,s):
        s.update(job=j,protocol=PROTOCOL);dump(out/'raw'/j['id']/'status.json',s);rows.append(s)
        print(j['id'],s['status'],s.get('elapsed_seconds',''),s.get('error',''),flush=True)
    for j in jobs:
        dest=out/'raw'/j['id'];dest.mkdir(parents=True,exist_ok=True)
        t=time.monotonic()
        if t>=deadline-60:record(j,dict(status='deferred',error='Shard deadline before generation'));continue
        try:
            sc=out/'scenarios'/j['map']/f'{j["fleet"]}-l{j["level"]:02d}-s{j["seed"]:02d}.scen'
            meta=make_scenario(j,sc,placers)
            pending.append(dict(j=j,dest=dest,sc=sc,scenario=meta,generation_seconds=time.monotonic()-t,estimate=estimate_mem(j)))
        except Exception as e:record(j,dict(status='failed',error=f'Scenario: {e}'))
    placers.clear()
    def finish(x,reason=None):
        p=x['p'];x['log'].close();j=x['j'];dest=x['dest']
        s=dict(status='failed',elapsed_seconds=time.monotonic()-x['start'],generation_seconds=x['generation_seconds'],max_rss_kb=x['peak']//1024,returncode=p.returncode,**x['scenario'])
        try:
            if reason or p.returncode!=0:raise RuntimeError(reason or f'run_one exit {p.returncode}')
            m=load(dest/'meta.json');s.update(status='ok',throughput=m['metrics']['throughput'],timeouts=m['metrics']['plan_timeouts'],wall_seconds=m['wall_seconds'],job=j,protocol=PROTOCOL)
            dump(dest/'status.json',s)
            if not valid(dest,j):raise ValueError('Invalid or incomplete result')
            (dest/'run.log').unlink(missing_ok=True)
        except Exception as e:s.update(status='failed',error=str(e))
        record(j,s)
    def launch(x):
        j=x['j'];dest=x['dest']
        cmd=[str((plan/'run_one').resolve()),f'--map=maps/{j["map"]}/{j["map"]}.map',f'--scen={x["sc"]}', '--size-column=radius','--algo=EPIBT','--model=RM','--task=lifelong','--stop-when-solved=0',f'--steps={STEPS}',f'--budget-ms={BUDGET}',f'--seed={j["seed"]}',f'--horizon={j["horizon"]}',f'--revisit={j["revisit"]}',f'--tie-break={j["tie_break"]}','--priority=sg','--guidance=none','--reroot-failed=0',f'--prune-heuristics={PRUNE}','--extra-metrics=1','--window=1000','--record-trajectories=0','--quiet',f'--out={dest}']
        dump(dest/'command.json',cmd);log=(dest/'run.log').open('w')
        try:p=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
        except BaseException:log.close();raise
        x.update(p=p,log=log,start=time.monotonic(),rss=0,peak=0);active.append(x)
        print('START',j['id'],'pid',p.pid,flush=True)
    try:
        next_heartbeat=start+60
        with (out/'memory.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['elapsed_seconds','active','rss_bytes','available_bytes'])
            while pending or active:
                now=time.monotonic();avail=available();minavail=min(minavail,avail)
                for x in active:
                    r,h=memory(x['p'].pid);x['rss']=r;x['peak']=max(x['peak'],r,h)
                total=sum(x['rss'] for x in active);peak=max(peak,total);integral+=prev*(now-last);prev=total;last=now
                w.writerow([now-start,len(active),total,avail]);f.flush()
                for x in active[:]:
                    if x['p'].poll() is not None:active.remove(x);finish(x)
                if now>=next_heartbeat:
                    print(f'HEARTBEAT completed={len(rows)}/{len(jobs)} active={len(active)} pending={len(pending)} available={avail/GIB:.2f} GiB',flush=True)
                    for x in active: print(f'  {x["j"]["id"]} elapsed={now-x["start"]:.0f}s RSS={x["rss"]/GIB:.2f} GiB',flush=True)
                    next_heartbeat=now+60
                if now>=deadline:
                    for x in active[:]:kill(x['p']);active.remove(x);finish(x,'Shard deadline reached')
                    for x in pending:record(x['j'],dict(status='deferred',error='Shard deadline reached'))
                    pending.clear();break
                if active and avail<GUARD:
                    # Stop just the largest process, let survivors finish. Never silently call this success.
                    x=max(active,key=lambda x:x['rss']);kill(x['p']);active.remove(x);finish(x,'RAM safety guard');time.sleep(1);continue
                while pending and len(active)<n:
                    free=available()-RESERVE-sum(max(0,x['estimate']-x['rss']) for x in active)
                    k=next((i for i,x in enumerate(pending) if x['estimate']<=free),None)
                    if k is None:
                        if active:break
                        # If even one estimated job cannot fit, report it rather than hang.
                        x=pending.pop(0);record(x['j'],dict(status='deferred',error='Insufficient RAM for estimated single process'));continue
                    x=pending.pop(k)
                    try:launch(x);max_active=max(max_active,len(active))
                    except Exception as e:record(x['j'],dict(status='failed',error=f'Launch: {e}'))
                if active:time.sleep(.25)
    finally:
        for x in active[:]:kill(x['p']);finish(x,'Worker interrupted')
    elapsed=time.monotonic()-start
    summary=dict(cpu_cap=n,max_active=max_active,expected=len(jobs),ok=sum(s['status']=='ok' for s in rows),elapsed_seconds=elapsed,peak_sum_rss_bytes=peak,mean_sum_rss_bytes=integral/max(elapsed,1e-6),min_available_bytes=minavail)
    dump(out/'summary.json',summary);print(summary,flush=True)

def assemble(a):
    plan=Path(a.plan);out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    info=load(plan/'provenance.json');jobs=load(plan/'expected.json');old=prior(a,info)
    roots=[p/'raw' for p in sorted(Path(a.workers).glob('epibt-shard-*')) if (p/'provenance.json').is_file() and load(p/'provenance.json')==info]
    if old:roots.insert(0,old)
    dump(out/'provenance.json',info);dump(out/'expected.json',jobs)
    rows=[]
    for j in jobs:
        candidates=[r/j['id'] for r in roots if (r/j['id']/'status.json').is_file()]
        good=[p for p in candidates if valid(p,j)];chosen=good[-1] if good else (candidates[-1] if candidates else None)
        s=load(chosen/'status.json') if chosen else dict(status='missing',error='No worker result')
        row={k:v for k,v in j.items() if k!='counts'};row.update(agents=sum(j['counts']),k0=j['counts'][0],k1=j['counts'][1],k2=j['counts'][2],source_sha=info['source_sha'])
        for k in ('elapsed_seconds','generation_seconds','max_rss_kb','throughput','timeouts','wall_seconds','scenario_sha256','map_sha256','error'):row[k]=s.get(k,'')
        row['status']='ok' if good else ('failed' if s['status']=='ok' else s['status'])
        if chosen:shutil.copytree(chosen,out/'raw'/j['id'],dirs_exist_ok=True)
        if good:
            m=load(chosen/'meta.json');row.update({f'metric_{k}':v for k,v in m['metrics'].items() if isinstance(v,(str,int,float,bool))})
        rows.append(row)
    fields=list(dict.fromkeys(k for r in rows for k in r))
    for name,data in [('status.csv',rows),('results.csv',[r for r in rows if r['status']=='ok']),('missing.csv',[r for r in rows if r['status']!='ok'])]:
        with (out/name).open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(data)
    if old and (old.parent/'scenarios').is_dir():
        shutil.copytree(old.parent/'scenarios',out/'scenarios',dirs_exist_ok=True)
    for p in Path(a.workers).glob('epibt-shard-*'):
        if (p/'summary.json').is_file():
            d=out/'shards'/p.name;d.mkdir(parents=True,exist_ok=True)
            for name in ('summary.json','machine.txt','memory.csv'):
                if (p/name).is_file():shutil.copy2(p/name,d/name)
        if (p/'scenarios').is_dir():shutil.copytree(p/'scenarios',out/'scenarios',dirs_exist_ok=True)
    ok=sum(r['status']=='ok' for r in rows);msg=f'EPIBT batch {info["batch"]}: {ok}/{len(rows)} complete; {len(rows)-ok} missing or failed.'
    (out/'summary.txt').write_text(msg+'\n');print(msg)
    if os.getenv('GITHUB_STEP_SUMMARY'):
        with open(os.environ['GITHUB_STEP_SUMMARY'],'a') as f:f.write(msg+'\n')
    return 0 if ok==len(rows) else 2

def main():
    p=argparse.ArgumentParser();sub=p.add_subparsers(dest='cmd',required=True)
    q=sub.add_parser('prepare');q.add_argument('--batch',type=int,choices=range(9,17),required=True);q.add_argument('--source',required=True);q.add_argument('--previous',default='');q.add_argument('--plan',default='epibt-plan');q.set_defaults(fn=prepare)
    q=sub.add_parser('work');q.add_argument('--source',required=True);q.add_argument('--shard',required=True);q.add_argument('--plan',default='epibt-plan');q.add_argument('--output',default='epibt-worker');q.set_defaults(fn=work)
    q=sub.add_parser('assemble');q.add_argument('--plan',default='epibt-plan');q.add_argument('--previous',default='');q.add_argument('--workers',default='epibt-workers');q.add_argument('--output',default='epibt-results');q.set_defaults(fn=assemble)
    a=p.parse_args();return a.fn(a) or 0
if __name__=='__main__':sys.exit(main())
