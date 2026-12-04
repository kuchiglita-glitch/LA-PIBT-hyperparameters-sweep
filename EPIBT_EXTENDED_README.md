# EPIBT RM extended batches 9–16

Install into the root of LA-PIBT-hyperparameters-sweep, alongside the existing workflow. No old files are replaced; existing pibt_ci.py and make_scenarios.py are required. No C++ changes. Existing batches 1–8 remain available.

Each batch: all 5 maps × 4 fleets × 10 levels × seeds 3–11 = 1800 runs. RM, W=3, 5000 ticks, priority=sg, guidance=none, reroot-failed=0, prune=100, per-tick budget 1000ms. Batch 9–16 use the same eight configurations as batches 1–8, respectively. Total 14400 new runs; disjoint from seed 1 Kaggle and seed 2 initial GH runs.

| Batch | Revisit | Tie-break |
|---|---:|---|
|9|100|active|
|10|100|random|
|11|100|frw|
|12|100|fwr|
|13|10|active|
|14|10|random|
|15|1000|active|
|16|1000|random|

Workflow: EPIBT RM benchmark (extended batches 9-16). Select main, batch 9 through 16; leave previous_run_id blank for new batches. Uses the same concurrency group as initial PIBT/EPIBT, queue:max; one workflow at a time, max 20 matrix jobs. Each runner uses up to 4 processes based on affinity, CPU quota, and RAM guard. Existing hard deadlines unchanged (150 min compute, 180 min job). Every minute a heartbeat shows active jobs, elapsed seconds, RSS and available memory. It does not show simulator tick progress.

Packing: measured elapsed seconds + scenario generation seconds from all 200 successful runs of GH run 47302575038, repeated across seeds, L and tie-break as planning proxies, longest-first to least loaded of 20 shards. Measured initial batch: 20249.5 s summed simulator durations, 9104.9 s summed shard wall time, 2.224 effective concurrent simulations. With 9 seed repetitions and 20 runners, estimated 50.6–68.3 min per batch assuming 3.0–2.224 effective concurrency, excluding setup/queue. This is not a guarantee; runtime changes with seed/configuration/hardware. 8 batches approximately 7–9+ hours under comparable resources. No automatic dispatch of runs. Consider Actions usage and billing limits before queueing all.

Results: epibt-results artifact with results.csv, status.csv, missing.csv, raw results, scenarios and per-shard memory logs, retained 14 days. Resume only from same batch and exact commit using previous_run_id. Initial batches cannot be resumed with a different commit; archive them separately. Source SHA will differ after adding these infrastructure files; do not falsely rewrite provenance. Timeouts/failed runs are not silently accepted as successful. The memory guard is heuristic, not a proof of OOM safety. A 150-minute shard deadline preserves partial results if exceeded. Existing guard and physics/algorithm semantics are unchanged.

Validation: Python syntax, YAML parse, 8 manifests, 160 shards, 14400 unique job IDs, no overlap with seeds 1–2. Tested using a stub for the existing generator module (no simulations or build). Not yet executed on GitHub.
