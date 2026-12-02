# tools/mc

Monte Carlo batch runner for the 10 km flight (`docs/flight10k_plan.md` section 7). Standard library only.

```bash
python3 -I tools/mc/run_batch.py --exe build/sim_cli/Release/sim_cli --tier T1 --seeds 1:100 --out out/t1
python3 -I tools/mc/run_batch.py --compare out/before out/after
python3 -I tools/mc/test_run_batch.py
```

- Runs `sim_cli --flight tenk --seed N --summary-json FILE <tier flags> <--extra-arg ...>` in parallel (`--jobs`, default half the CPUs, max 4). Seeds `A:B` are inclusive. `--timeout` is wall seconds per run (default 900).
- The tier to flag mapping is the `TIER_FLAGS` table at the top of `run_batch.py`.
- Output in `--out`: `seed_NNNNNN.json` per good run, `runs.jsonl` and `runs.csv` of all runs sorted by seed. A crash, nonzero exit, timeout or missing or invalid JSON becomes outcome `RunnerError` with the reason (in `runner_error`); it writes no seed file, so rerunning the same command retries only those seeds and skips valid ones.
- The report prints outcome counts, p05/p50/p95/max of numeric fields, and PASS/FAIL against the placeholder targets (`TIER_TARGETS`). Exit code 1 if any check fails.
- `--compare A B` lists seeds whose outcome differs between two batch directories (a seed missing on one side counts as a change).
- Tests use `tests/stub_sim_cli.py`, a stub that writes the summary schema; no real simulator is needed.
