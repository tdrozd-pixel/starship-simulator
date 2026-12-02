#!/usr/bin/env python3
"""Monte Carlo batch runner for the 10 km flight (plan W7, docs/flight10k_plan.md section 7).

Runs `sim_cli --flight tenk --seed N --summary-json FILE <tier flags>` for a seed range in
parallel, collects one summary JSON per seed, writes runs.jsonl and runs.csv, prints outcome
counts, percentiles and per-tier checks against the placeholder targets. Standard library only.

    python3 -I tools/mc/run_batch.py --exe build/sim_cli/Release/sim_cli --tier T1 --seeds 1:100 --out out/t1
    python3 -I tools/mc/run_batch.py --compare out/a out/b
"""
from __future__ import annotations

import argparse
import concurrent.futures
import csv
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

# ---------------------------------------------------------------------------------------------
# Tier to sim_cli flags: the ONE place to change the mapping.
# ---------------------------------------------------------------------------------------------
TIER_FLAGS: dict[str, list[str]] = {
    "T0": ["--ideal-sensors", "--no-wind"],
    "T1": [],  # default wind and turbulence, no gust
    "T2": ["--aero-dispersions"],
    "T3": ["--aero-dispersions", "--vehicle-dispersions", "--wind-cross", "8"],
    "T4": ["--gnss", "standalone"],
}

# Placeholder targets (plan section 7): (seed count, required caught fraction). None = not checked.
TIER_TARGETS: dict[str, tuple[int | None, float | None]] = {
    "T0": (1, 1.0),
    "T1": (100, 0.98),
    "T2": (500, 0.90),
    "T3": (500, 0.80),
    "T4": (None, None),  # clean fallback or abort, no tower strike
}
TOWER_STRIKE_MAX_FRACTION = 0.01   # overall, any tier
CONTACT_MASS_MIN_KG = 231000.0     # [kg]
CONTACT_MASS_MIN_FRACTION = 0.99
CLEAN_OUTCOMES = ("Caught", "PadFallback")
STRIKE_OUTCOMES = ("TowerStrike", "ArmStrike")

OUTCOMES = ("Caught", "PadFallback", "ArmStrike", "TowerStrike", "GroundImpact",
            "HullImpact", "Timeout", "RunnerError")

STRING_FIELDS = ("flight", "outcome", "abort_reason")
NUMERIC_FIELDS = (
    "apogee_m", "meco_east_m", "meco_north_m", "max_mach", "mach_over_limit_s", "max_q_pa",
    "max_specific_force_g", "peak_hinge_knm", "glide_rms_alpha_err_deg", "flap_saturation_frac",
    "flip_trigger_alt_m", "flip_duration_s", "flip_min_mast_clearance_m", "gate_sink_ms",
    "gate_hspeed_ms", "gate_error_m", "gate_tilt_deg", "contact_sink_ms", "contact_hspeed_ms",
    "contact_lateral_m", "contact_along_m", "contact_tilt_deg", "contact_heading_err_deg",
    "contact_mass_kg", "propellant_at_contact_kg", "rcs_gas_used_kg", "rcs_gas_remaining_kg",
    "min_tw_floor_ratio", "nav_err_apogee_m", "nav_err_flip_m", "nav_err_contact_m",
    "heading_err_contact_deg", "sim_time_s", "wall_time_s",
)
# Column order of the CSV and the JSONL records.
FIELDS = ("seed", "flight", "outcome", "abort_reason") + NUMERIC_FIELDS + ("runner_error",)


def parse_seeds(text: str) -> list[int]:
    """'A:B' is inclusive on both ends; a bare 'A' is one seed."""
    parts = text.split(":")
    try:
        if len(parts) == 1:
            a = b = int(parts[0])
        elif len(parts) == 2:
            a, b = int(parts[0]), int(parts[1])
        else:
            raise ValueError
    except ValueError:
        raise argparse.ArgumentTypeError(f"bad seed range '{text}', expected A:B") from None
    if a < 0 or b < a:
        raise argparse.ArgumentTypeError(f"bad seed range '{text}'")
    return list(range(a, b + 1))


def seed_path(out: Path, seed: int) -> Path:
    return out / f"seed_{seed:06d}.json"


def normalize(raw: object, seed: int) -> dict | None:
    """Validate a summary object; returns a record with all FIELDS, or None if invalid."""
    if not isinstance(raw, dict):
        return None
    if raw.get("seed") != seed or isinstance(raw.get("seed"), bool):
        return None
    outcome = raw.get("outcome")
    if not isinstance(outcome, str) or not outcome:
        return None
    rec: dict = {k: None for k in FIELDS}
    rec["seed"] = seed
    for k in STRING_FIELDS:
        v = raw.get(k)
        rec[k] = v if isinstance(v, str) else None
    for k in NUMERIC_FIELDS:
        v = raw.get(k)
        ok = isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
        rec[k] = v if ok else None
    return rec


def load_valid(path: Path, seed: int) -> dict | None:
    try:
        with open(path, encoding="utf-8") as f:
            return normalize(json.load(f), seed)
    except (OSError, ValueError):
        return None


def runner_error(seed: int, reason: str, wall_s: float | None = None) -> dict:
    rec: dict = {k: None for k in FIELDS}
    rec.update(seed=seed, outcome="RunnerError", abort_reason=reason, runner_error=reason)
    rec["wall_time_s"] = wall_s
    return rec


def build_command(exe: str, tier: str, seed: int, summary: Path, extra: list[str]) -> list[str]:
    cmd = [sys.executable, exe] if exe.lower().endswith(".py") else [exe]
    cmd += ["--flight", "tenk", "--seed", str(seed), "--summary-json", str(summary)]
    cmd += TIER_FLAGS[tier] + list(extra)
    return cmd


def run_one(exe: str, tier: str, seed: int, out: Path, extra: list[str], timeout: float) -> dict:
    final = seed_path(out, seed)
    part = final.with_name(final.name + ".part")
    part.unlink(missing_ok=True)
    cmd = build_command(exe, tier, seed, part, extra)
    t0 = time.monotonic()
    try:
        proc = subprocess.run(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, timeout=timeout)
    except subprocess.TimeoutExpired:
        part.unlink(missing_ok=True)
        return runner_error(seed, f"timeout after {timeout:g} s", time.monotonic() - t0)
    except OSError as e:
        return runner_error(seed, f"cannot launch: {e}")
    wall = time.monotonic() - t0
    if proc.returncode != 0:
        tail = proc.stderr.decode("utf-8", "replace").strip().splitlines()[-1:] or [""]
        part.unlink(missing_ok=True)
        code = proc.returncode
        return runner_error(seed, f"exit code {code}: {tail[0][:200]}".rstrip(": "), wall)
    rec = load_valid(part, seed)
    if rec is None:
        part.unlink(missing_ok=True)
        return runner_error(seed, "missing or invalid summary JSON", wall)
    os.replace(part, final)
    if rec["wall_time_s"] is None:
        rec["wall_time_s"] = wall
    return rec


def default_jobs() -> int:
    return max(1, min(4, (os.cpu_count() or 2) // 2))


def write_outputs(out: Path, records: list[dict]) -> None:
    records = sorted(records, key=lambda r: r["seed"])
    with open(out / "runs.jsonl", "w", encoding="utf-8", newline="\n") as f:
        for r in records:
            f.write(json.dumps({k: r[k] for k in FIELDS}) + "\n")
    with open(out / "runs.csv", "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(FIELDS)
        for r in records:
            w.writerow(["" if r[k] is None else r[k] for k in FIELDS])


def run_batch(exe: str, tier: str, seeds: list[int], jobs: int, out: Path, extra: list[str],
              timeout: float, log=print) -> list[dict]:
    out.mkdir(parents=True, exist_ok=True)
    records: dict[int, dict] = {}
    todo: list[int] = []
    for s in seeds:
        rec = load_valid(seed_path(out, s), s)
        if rec is None:
            todo.append(s)
        else:
            records[s] = rec
    log(f"{len(seeds)} seeds, {len(records)} resumed, {len(todo)} to run, {jobs} jobs")
    if todo:
        with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as ex:
            futs = {ex.submit(run_one, exe, tier, s, out, extra, timeout): s for s in todo}
            done = 0
            for fut in concurrent.futures.as_completed(futs):
                s = futs[fut]
                try:
                    records[s] = fut.result()
                except Exception as e:  # noqa: BLE001 - one bad run must not stop the batch
                    records[s] = runner_error(s, f"runner exception: {e}")
                done += 1
                if done % 10 == 0 or done == len(todo):
                    log(f"  {done}/{len(todo)} done")
    result = [records[s] for s in sorted(records)]
    write_outputs(out, result)
    return result


# ---------------------------------------------------------------------------------------------
# Statistics and tier checks
# ---------------------------------------------------------------------------------------------
def percentile(sorted_vals: list[float], p: float) -> float:
    """Linear interpolation between closest ranks; p in [0, 100]."""
    if not sorted_vals:
        return math.nan
    k = (len(sorted_vals) - 1) * p / 100.0
    lo = math.floor(k)
    hi = math.ceil(k)
    return sorted_vals[lo] + (sorted_vals[hi] - sorted_vals[lo]) * (k - lo)


def outcome_counts(records: list[dict]) -> dict[str, int]:
    counts: dict[str, int] = {}
    for r in records:
        counts[r["outcome"]] = counts.get(r["outcome"], 0) + 1
    ordered = {k: counts[k] for k in OUTCOMES if k in counts}
    for k in sorted(counts):
        ordered.setdefault(k, counts[k])
    return ordered


def field_stats(records: list[dict]) -> dict[str, dict]:
    stats: dict[str, dict] = {}
    for k in NUMERIC_FIELDS:
        vals = sorted(r[k] for r in records if r[k] is not None)
        if vals:
            stats[k] = {"n": len(vals), "p05": percentile(vals, 5), "p50": percentile(vals, 50),
                        "p95": percentile(vals, 95), "max": vals[-1]}
    return stats


def tier_checks(tier: str, records: list[dict]) -> list[tuple[str, bool, str]]:
    """Returns (name, passed, detail) per check against the placeholder targets."""
    n = len(records)
    checks: list[tuple[str, bool, str]] = []
    if n == 0:
        return [("runs", False, "no runs")]
    count = outcome_counts(records)
    caught = count.get("Caught", 0)
    strikes = count.get("TowerStrike", 0)
    need_n, need_frac = TIER_TARGETS[tier]
    if need_n is not None:
        checks.append((f"{tier} seeds >= {need_n}", n >= need_n, f"{n} run"))
    if need_frac is not None:
        frac = caught / n
        checks.append((f"{tier} caught >= {need_frac:.0%}", frac >= need_frac,
                       f"{caught}/{n} = {frac:.1%}"))
    if tier == "T4":
        clean = sum(1 for r in records if r["outcome"] in CLEAN_OUTCOMES or
                    (r["abort_reason"] and r["outcome"] not in STRIKE_OUTCOMES
                     and r["outcome"] != "RunnerError"))
        checks.append(("T4 clean fallback or abort", clean == n, f"{clean}/{n} clean"))
    if tier in ("T0", "T1", "T2", "T4"):
        checks.append(("no tower strikes", strikes == 0, f"{strikes}"))
    checks.append((f"tower strikes < {TOWER_STRIKE_MAX_FRACTION:.0%}",
                   strikes / n < TOWER_STRIKE_MAX_FRACTION, f"{strikes}/{n}"))
    masses = [r["contact_mass_kg"] for r in records if r["contact_mass_kg"] is not None]
    if masses:
        ok = sum(1 for m in masses if m >= CONTACT_MASS_MIN_KG)
        checks.append((f"contact mass >= {CONTACT_MASS_MIN_KG / 1000:.0f} t in "
                       f"{CONTACT_MASS_MIN_FRACTION:.0%}",
                       ok / len(masses) >= CONTACT_MASS_MIN_FRACTION,
                       f"{ok}/{len(masses)}"))
    else:
        checks.append(("contact mass", False, "no contact_mass_kg values"))
    return checks


def format_report(tier: str, records: list[dict]) -> str:
    n = len(records)
    lines = [f"Tier {tier}: {n} runs", "", "Outcome counts"]
    for k, c in outcome_counts(records).items():
        lines.append(f"  {k:<14}{c:>6}{c / n * 100 if n else 0:>8.1f}%")
    errs = [r for r in records if r["outcome"] == "RunnerError"]
    if errs:
        lines += ["", "Runner errors"]
        lines += [f"  seed {r['seed']}: {r['runner_error']}" for r in errs[:20]]
        if len(errs) > 20:
            lines.append(f"  ... {len(errs) - 20} more")
    stats = field_stats(records)
    if stats:
        lines += ["", f"{'field':<26}{'n':>5}{'p05':>13}{'p50':>13}{'p95':>13}{'max':>13}"]
        for k, s in stats.items():
            lines.append(f"{k:<26}{s['n']:>5}{s['p05']:>13.4g}{s['p50']:>13.4g}"
                         f"{s['p95']:>13.4g}{s['max']:>13.4g}")
    lines += ["", "Checks against placeholder targets"]
    for name, ok, detail in tier_checks(tier, records):
        lines.append(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    return "\n".join(lines)


# ---------------------------------------------------------------------------------------------
# Compare
# ---------------------------------------------------------------------------------------------
def load_dir(d: Path) -> dict[int, dict]:
    """Records of a finished batch: runs.jsonl if present, else the seed_*.json files."""
    recs: dict[int, dict] = {}
    jl = d / "runs.jsonl"
    if jl.is_file():
        with open(jl, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if line:
                    r = json.loads(line)
                    recs[r["seed"]] = r
        return recs
    for p in sorted(d.glob("seed_*.json")):
        try:
            seed = int(p.stem.split("_")[1])
        except (IndexError, ValueError):
            continue
        r = load_valid(p, seed)
        if r is not None:
            recs[seed] = r
    return recs


def compare(a: dict[int, dict], b: dict[int, dict]) -> list[tuple[int, str, str]]:
    changed = []
    for s in sorted(set(a) | set(b)):
        oa = a[s]["outcome"] if s in a else "(missing)"
        ob = b[s]["outcome"] if s in b else "(missing)"
        if oa != ob:
            changed.append((s, oa, ob))
    return changed


def format_compare(a: dict[int, dict], b: dict[int, dict], name_a: str, name_b: str) -> str:
    changed = compare(a, b)
    lines = [f"A = {name_a} ({len(a)} runs)", f"B = {name_b} ({len(b)} runs)",
             f"{len(changed)} seeds changed outcome"]
    if changed:
        lines.append(f"{'seed':>8}  {'A':<14}  B")
        lines += [f"{s:>8}  {oa:<14}  {ob}" for s, oa, ob in changed]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--exe", help="path to sim_cli")
    ap.add_argument("--tier", choices=sorted(TIER_FLAGS))
    ap.add_argument("--seeds", type=parse_seeds, help="A:B, inclusive")
    ap.add_argument("--jobs", type=int, default=default_jobs(),
                    help="parallel runs (default: half the CPUs, max 4)")
    ap.add_argument("--out", type=Path, help="output directory")
    ap.add_argument("--extra-arg", action="append", default=[], metavar="ARG",
                    help="extra sim_cli argument, repeatable")
    ap.add_argument("--timeout", type=float, default=900.0, help="wall seconds per run")
    ap.add_argument("--compare", nargs=2, type=Path, metavar=("DIR_A", "DIR_B"),
                    help="list seeds whose outcome changed between two batch directories")
    args = ap.parse_args(argv)

    if args.compare:
        for d in args.compare:
            if not d.is_dir():
                ap.error(f"not a directory: {d}")
        print(format_compare(load_dir(args.compare[0]), load_dir(args.compare[1]),
                             str(args.compare[0]), str(args.compare[1])))
        return 0
    for name in ("exe", "tier", "seeds", "out"):
        if getattr(args, name) is None:
            ap.error(f"--{name} is required")
    if args.jobs < 1:
        ap.error("--jobs must be at least 1")
    records = run_batch(args.exe, args.tier, args.seeds, args.jobs, args.out, args.extra_arg,
                        args.timeout)
    print()
    print(format_report(args.tier, records))
    return 0 if all(ok for _, ok, _ in tier_checks(args.tier, records)) else 1


if __name__ == "__main__":
    sys.exit(main())
