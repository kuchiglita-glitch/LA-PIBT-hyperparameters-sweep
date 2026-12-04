# EPIBT RM — initial GitHub Actions batches

For the existing `kuchiglita-glitch/LA-PIBT-hyperparameters-sweep` repository, with the optimized C++ implementation and `tools/pibt_ci.py` already installed. No modifications to PIBT, the C++ implementation, or the main research repository are required.

## Install and launch

Extract the archive into the root of the sweep repository. Commit the three new files:

```bash
git add .github/workflows/epibt-benchmark.yml tools/epibt_ci.py EPIBT_WORKFLOW_README.md
git commit -m "Add memory-aware EPIBT RM benchmark batches"
git push
```

In Actions, select **EPIBT RM benchmark (initial 8 batches)**, Run workflow, branch `main`. Select `batch` 1 through 8 in separate dispatches; leave `previous_run_id` empty for new batches. It is prudent to verify batch 1 before dispatching the rest. The workflow uses `queue: max` and the existing PIBT concurrency group, so pending batches are serialized rather than replacing one another. GitHub may allocate fewer than 20 runners.

## Initial experiment grid

Every batch has all five maps, all four fleet types, all ten load levels, seed 2, RM, W=3, 5000 ticks; 200 runs per batch. Seed 2 avoids overlap with the seed-1 Kaggle pilot. These are eight of the twelve W=3 configurations, not the complete RM sweep.

| Batch | W | L (revisit) | Tie break | Runs |
|---|---:|---:|---|---:|
| 1 | 3 | 100 | active | 200 |
| 2 | 3 | 100 | random | 200 |
| 3 | 3 | 100 | frw | 200 |
| 4 | 3 | 100 | fwr | 200 |
| 5 | 3 | 10 | active | 200 |
| 6 | 3 | 10 | random | 200 |
| 7 | 3 | 1000 | active | 200 |
| 8 | 3 | 1000 | random | 200 |

Fixed settings: lifelong, priority sg, guidance none, reroot-failed 0, prune-heuristics 100, budget-ms 1000, extra-metrics 1, window 1000, record-trajectories 0. Scenario generation uses the existing PIBT script, with the same exact counts and scenario protocol. The outputs retain the configuration, scenario and map hashes, source commit, and raw metadata.

## Resources and timing

- 20 shards per full batch, `max-parallel: 20` as a literal number (no expression evaluation problem).
- Up to four processes per runner, bounded by CPU affinity, cgroup CPU quota (where available), and RAM admission checks. No change to C++ warmup threads.
- Planning weights are the supplied measured Kaggle W3 L100 active seed-1 runtimes for 60 scenarios. Other levels are linearly interpolated. The total serial proxy is 14.87 hours per 200-run batch, and the 20 shards have 43.6–57.3 proxy minutes each. These are NOT measured GitHub runtimes. Actual durations depend on runner availability, seed, L, tie-break, hardware, scheduling and memory contention.
- The scheduler reserves 1.5 GiB headroom plus a conservative estimated allocation for new processes. At less than 768 MiB measured available memory, it stops the largest active process and records the failure. Memory checks are sampled, not a proof against OOM. Heavy processes may run serially. The RAM estimate is heuristic, not a proven upper bound.
- A shard stops computations after 150 minutes; step timeout is 160 minutes, job timeout 180 minutes. These ceilings are safety limits, not target duration. Partial results are retained on ordinary failures. Per-tick planner timeouts (1000 ms budget) are recorded, not disabled. No guarantee against timeouts, machine termination or service interruption.
- Actual machine resources, memory samples, maximum concurrency, peak summed RSS, mean summed RSS and per-run sampled peak RSS/HWM are recorded. The mean is over the shard interval including scenario preparation and idle time. RSS can double-count shared pages. A transient memory spike can be missed.

## Results

Download the `epibt-results` artifact from each run's Summary page. It includes `results.csv`, `status.csv`, `missing.csv`, `summary.txt`, `provenance.json`, `expected.json`, scenario files, raw per-run metadata and runner memory samples. Keep each batch in its own directory/archive. Retention: 14 days. The collector reports failure if any expected run is missing or failed.

To resume a partial batch, use the same batch number and exact same source commit; enter the earlier run ID in `previous_run_id`. Compatible successful runs are reused. The workflow requires matching provenance, including the Git commit; do not modify the source between resumptions. The new artifact combines successful earlier runs and new results. Preserve original artifacts as well.

## Verification

Python syntax and YAML structure checked locally. Planning test: 1600 unique runs, exactly 200 per batch, 20 shards per batch. Synthetic test with a mock executable verified four-process scheduling, collection and missing-run reporting. Actual EPIBT execution on the second repository has not been tested. The initial eight batches deliberately exclude W=4–6 until further calibration and RAM data are available.
