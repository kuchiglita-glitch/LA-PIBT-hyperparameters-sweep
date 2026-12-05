# EPIBT RM W=3 — remaining batches 17–52

Install into the root of `LA-PIBT-hyperparameters-sweep`. All files are new; no old workflows, C++ code or previous results are changed. Existing `tools/pibt_ci.py` and `tools/make_scenarios.py` are required.

## Scope and reproducibility

This completes the planned **RM W=3** grid (not PM W=3): 5 maps × 4 fleets × 10 levels × 25 seeds × 3 revisit limits × 4 tie-break rules = 60,000 runs. Batches 1–16 were checked as successful in GitHub; together they cover 16,000 runs, seeds 2–11 for eight configurations. The 60 W3/L100/active/seed1 cases at levels 1,5,10 on all maps/fleets were reported completed in the user's Kaggle logs and are deliberately excluded; keep the corresponding Kaggle results and provenance. Their original dataset commit was not independently verified. If those results are lost or incompatible, recover those 60 separately. All other combinations are scheduled exactly once (43,940 new runs). No W4–W6 or PM runs.

Settings unchanged: RM, EPIBT, W=3, 5000 ticks, priority=sg, guidance=none, reroot-failed=0, prune=100, budget-ms=1000, exact-count scenario protocol. The new commit SHA will differ, and must be retained. Do not edit historical source SHAs to merge results. Resume same batch and exact commit via `previous_run_id`; leave it blank for a new batch.

## Batch schedule

The first eight new batches (17–24) prioritize previously untested L10/L1000 frw/fwr configurations. Later batches fill their remaining seeds and then the original eight configurations. L1000 batches have 3–4 seeds (600–800 runs) rather than 9, to avoid the previous near-deadline behavior. L10 batches have up to 15 seeds. All batches have up to 20 runners, up to 4 processes per runner (automatically reduced for CPU affinity/quota and memory). Existing 150-minute worker and 180-minute job limits, RAM guard, heartbeat logging, and artifacts remain unchanged.

| Batch | L | Tie | Seeds | Runs | Nominal minutes* |
|---:|---:|---|---|---:|---:|
|17|10|frw|2-11|2000|45.3|
|18|10|fwr|2-11|2000|45.3|
|19|1000|frw|2-4|600|48.8|
|20|1000|fwr|2-4|600|48.8|
|21|1000|frw|5-8|800|65.0|
|22|1000|fwr|5-8|800|65.0|
|23|1000|frw|9-12|800|65.0|
|24|1000|fwr|9-12|800|65.0|
|25|10|frw|1,12-25|3000|68.0|
|26|10|fwr|1,12-25|3000|68.0|
|27|1000|frw|1,13-15|800|65.0|
|28|1000|fwr|1,13-15|800|65.0|
|29|1000|frw|16-19|800|65.0|
|30|1000|fwr|16-19|800|65.0|
|31|1000|frw|20-22|600|48.8|
|32|1000|fwr|20-22|600|48.8|
|33|1000|frw|23-25|600|48.8|
|34|1000|fwr|23-25|600|48.8|
|35|100|active|12-19|1600|54.9|
|36|100|random|12-19|1600|54.9|
|37|100|frw|12-19|1600|54.9|
|38|100|fwr|12-19|1600|54.9|
|39|100|active|1,20-25|1340|46.0|
|40|100|random|1,20-25|1400|48.0|
|41|100|frw|1,20-25|1400|48.0|
|42|100|fwr|1,20-25|1400|48.0|
|43|10|active|1,12-25|3000|68.0|
|44|10|random|1,12-25|3000|68.0|
|45|1000|active|12-15|800|65.0|
|46|1000|random|12-15|800|65.0|
|47|1000|active|16-19|800|65.0|
|48|1000|random|16-19|800|65.0|
|49|1000|active|20-23|800|65.0|
|50|1000|random|20-23|800|65.0|
|51|1000|active|1,24-25|600|48.8|
|52|1000|random|1,24-25|600|48.8|

*Nominal estimates scale from measured workflow durations: L10 active/random ~40–41 min, L100 ~58–62 min, L1000 active/random ~144–146 min for 1800 runs. This excludes queue delay and is NOT a guarantee or bound. In particular, L1000 single cases previously took up to 77 minutes, so even a small batch may exceed the scaled nominal estimate. L10/L1000 frw/fwr are not calibrated and may be slower. Check batches 17–20 before queueing all remaining L1000 work. The separate `EPIBT_W3_REMAINING_BATCHES.csv` lists every batch.

The scheduler uses measured per-case means from completed L1000 batches 15 (artifact 15909378702) and 16 (artifact 15915787293), taking the larger mean for unmeasured frw/fwr. For L100/L10 use the prior batch-1 weights (L10 scaled by 0.68). Longest-first greedy balance across 20 shards; no fixed scenario count per shard. The estimates are based on elapsed times under observed concurrency, not isolated CPU times.

## Running and results

Select **EPIBT RM benchmark (remaining W3 batches 17-52)** in Actions, choose `main`, and enter batch 17 through 52. Same concurrency group and `queue: max` as previous sweeps; no automated dispatch. Retains `epibt-results` for 14 days, with `results.csv`, `status.csv`, `missing.csv`, raw metadata, scenarios, memory samples, provenance and summary. Check available Actions usage/billing before submitting long queues.

All 1800 runs in batches 15 and 16 completed, but their metadata records 192679 and 188878 planner step timeouts respectively (141 and 134 affected runs). These are not workflow failures. Keep the 1000ms budget unchanged for comparability; analyze timeouts when evaluating quality. The existing RAM admission guard is heuristic, not a proof of OOM safety. Failed/missing jobs are not counted as complete.

Validation: manifest enumeration, exact ID coverage and no overlaps against both prior workflow archives and the 60 Kaggle W3 cases; Python syntax and YAML parse; generated all 36 plans with 20 nonempty shards each. No real simulation or GitHub run was launched by this package.
