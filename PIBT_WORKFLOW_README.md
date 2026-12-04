# PIBT benchmark: calibrated sweep

## Installation

Use the optimized source from `optimization-proposal`, commit `5b4869d6b282b92cf4eb8a7c3ecd2d0a677e73dc` (or its equivalent in the sweep repository). Extract this archive into the repository root, preserving paths. No C++ source files are overwritten.

```bash
git add .github/workflows/pibt-benchmark.yml tools/pibt_ci.py
git commit -m "Calibrate PIBT benchmark shards"
git push
```

The full sweep needs the successful calibration `timings.csv` (download artifact `pibt-calibration` from the calibration run in the main repository). Copy it to `tools/pibt-calibration.csv` and commit it before starting the full sweep. Only timings, not raw results, are imported across repositories. The calibration hardware may differ; compare runner type and available memory. Do not mix results across different code SHAs or run protocols.

## Run

Actions → PIBT benchmark (PM + RM) → Run workflow (the workflow must exist on the default branch).

- `scope=pilot`: 120 runs, levels 1, 5, 10, one seed (`seed_first`). Only needed if calibration must be repeated.
- `scope=full`: select `level=all` or 1..10 and inclusive `seed_first`, `seed_last` in 1..25. Full grid: 5 maps × 4 fleets × 10 levels × 25 seeds × 2 models = 10,000 runs.
- `target_minutes=90`: padded estimated runtime per shard, range 5..240. Estimates interpolate between measured levels 1, 5, 10 for each map/fleet/model, multiply by 1.5, add five seconds per run, and pack PM/RM pairs using first-fit decreasing. Refuses more than 240 shards; select fewer seeds or levels if necessary. A shard estimate is not a guaranteed bound.
- `max_parallel=12`: adjustable within 1..20, subject to your actual GitHub plan, availability, spending limits and permitted usage. Concurrency does not reduce total runner minutes.
- `previous_run_id`: optional result artifact from the exact same source SHA and run protocol, preferably with the same scope. The collector will keep only the current selection. Repeat the same selection to resume incomplete work. Artifacts expire after 14 days.

Runtime settings are unchanged except for `--prune-heuristics=100`: PIBT, lifelong, 5000 ticks, 1000 ms per planning tick, sg, random tie break, no guidance/reroot, PM horizon 1, RM horizon 3, extra metrics, window 1000, no trajectories. Scenario generator uses original exact-count protocol `pibt-exact-counts-v1`; run protocol is `pibt-exact-counts-prune100-v2` to prevent accidental reuse of incompatible results. PM and RM share a deterministic scenario. Fixed numpy 2.2.6 and scipy 1.15.3.

## Limits and planning

Use actual calibration values before deciding how many seeds per batch are affordable. For a planning-only preview, run from the project root (no simulation or compilation):

```bash
GITHUB_OUTPUT=/tmp/pibt-matrix.txt python3 tools/pibt_ci.py prepare \
  --scope full --level all --first 1 --last 25 \
  --source "$(git rev-parse HEAD)" --target-minutes 90 --plan pibt-preview
```

The prepare command prints estimated sequential runner hours, padded shard load and shard count. The worker runs one simulator at a time; it stops starting work near 300 minutes and bounds a subprocess by the remaining worker time. The workflow step timeout is 320 minutes and job timeout 360 minutes. Ordinary failures are reported in partial artifacts. A runner termination or OOM may lose data; no scheduler can guarantee that GitHub quotas, queueing or platform restrictions will never apply. Check your account's Actions usage and budget before starting. Do not start overlapping full sweeps.

## Results

`pibt-results` contains `results.csv`, `status.csv`, `missing.csv`, `timings.csv` (successful runs), raw metadata/commands/status/resource usage, `expected.json`, `provenance.json`, `summary.txt`. `pibt-plan` contains `estimated_shards.json`, the manifest and executable. `elapsed_seconds` in timing CSV is the measured simulator process time including startup; generation_seconds is separate; wall_seconds is the C++ recorded executor loop time; max_rss_kb comes from GNU time. The calibration artifact from the main repo is for planning only; it is not a substitute for the final sweep results.

If running batches, download and extract each result ZIP into a separate directory. From project root, combine batches into the full expected grid (all must share source SHA/protocol):

```bash
python3 tools/pibt_ci.py merge --batch batch-01 --batch batch-02 --output pibt-merged
```

Missing combinations are reported; merge exits 2 until all 10,000 runs are valid. To resume, use a workflow with the same commit and scope as the incomplete batch. Full artifacts may be large; retain local copies, check storage quota.

## Validation

Python syntax and YAML parsing checked; synthetic 120-row calibration was used to verify packing all 10,000 unique job IDs with capacity constraints. This is not a test of real scenario generation, C++ execution, workflow deployment, actual runner timings, or the offline merge with real artifacts. No large local experiments were run. The separate remote calibration workflow is the first actual check of the optimized code with pruning enabled.
