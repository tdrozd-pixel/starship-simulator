#!/usr/bin/env python3
"""Stub for sim_cli used by test_run_batch.py. Writes a summary JSON in the plan schema.

Behavior is chosen by the seed: seed % 10 == 3 -> TowerStrike, == 5 -> PadFallback, others
Caught. Special seeds: 900 exits 3, 901 writes garbage, 902 writes nothing, 903 sleeps 30 s.
The environment variable STUB_LOG, if set, gets one line with the full argument list.
"""
import json
import os
import sys
import time

args = sys.argv[1:]
seed = int(args[args.index("--seed") + 1])
out = args[args.index("--summary-json") + 1]
if os.environ.get("STUB_LOG"):
    with open(os.environ["STUB_LOG"], "a") as f:
        f.write(" ".join(args) + "\n")
if seed == 900:
    sys.stderr.write("boom\n")
    sys.exit(3)
if seed == 901:
    open(out, "w").write("{not json")
    sys.exit(0)
if seed == 902:
    sys.exit(0)
if seed == 903:
    time.sleep(30)
outcome = "TowerStrike" if seed % 10 == 3 else "PadFallback" if seed % 10 == 5 else "Caught"
rec = {"seed": seed, "flight": "tenk", "outcome": outcome,
       "abort_reason": "none" if outcome == "Caught" else "gate",
       "apogee_m": 10000.0 + seed, "max_mach": 1.5, "contact_mass_kg": 240000.0 + 1.0 * seed,
       "contact_sink_ms": 0.5, "sim_time_s": 200.0, "wall_time_s": 1.0}
with open(out, "w") as f:
    json.dump(rec, f)
