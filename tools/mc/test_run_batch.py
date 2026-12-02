"""Tests for run_batch.py against a stub sim_cli. Run: python3 -I tools/mc/test_run_batch.py"""
import io
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import run_batch as rb  # noqa: E402

STUB = str(HERE / "tests" / "stub_sim_cli.py")


def quiet(*_a, **_k):
    pass


def rec(seed, outcome="Caught", **kw):
    r = {k: None for k in rb.FIELDS}
    r.update(seed=seed, outcome=outcome, **kw)
    return r


class Parsing(unittest.TestCase):
    def test_seed_ranges(self):
        self.assertEqual(rb.parse_seeds("3:5"), [3, 4, 5])
        self.assertEqual(rb.parse_seeds("7"), [7])
        for bad in ("5:3", "a:b", "1:2:3", "-1:4"):
            with self.assertRaises(Exception):
                rb.parse_seeds(bad)

    def test_normalize(self):
        r = rb.normalize({"seed": 4, "outcome": "Caught", "apogee_m": 1.5, "max_mach": None,
                          "max_q_pa": "x", "extra": 1}, 4)
        self.assertEqual(r["apogee_m"], 1.5)
        self.assertIsNone(r["max_mach"])
        self.assertIsNone(r["max_q_pa"])
        self.assertNotIn("extra", r)
        self.assertIsNone(rb.normalize({"seed": 5, "outcome": "Caught"}, 4))
        self.assertIsNone(rb.normalize({"seed": 4}, 4))
        self.assertIsNone(rb.normalize([], 4))
        self.assertIsNone(rb.normalize({"seed": 4, "outcome": "Caught", "apogee_m": float("nan")}, 4)["apogee_m"])


class TierMapping(unittest.TestCase):
    def test_table(self):
        self.assertEqual(rb.TIER_FLAGS["T0"], ["--ideal-sensors", "--no-wind"])
        self.assertEqual(rb.TIER_FLAGS["T1"], [])
        self.assertEqual(rb.TIER_FLAGS["T2"], ["--aero-dispersions"])
        self.assertEqual(rb.TIER_FLAGS["T3"], ["--aero-dispersions", "--vehicle-dispersions",
                                               "--wind-cross", "8"])
        self.assertEqual(rb.TIER_FLAGS["T4"], ["--gnss", "standalone"])

    def test_command(self):
        cmd = rb.build_command("/x/sim_cli", "T2", 7, Path("o.json"), ["--foo", "1"])
        self.assertEqual(cmd, ["/x/sim_cli", "--flight", "tenk", "--seed", "7", "--summary-json",
                               "o.json", "--aero-dispersions", "--foo", "1"])


class Runs(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.out = Path(self._tmp.name) / "out"
        self.addCleanup(self._tmp.cleanup)

    def run_b(self, seeds, tier="T1", extra=(), timeout=20.0, jobs=2):
        return rb.run_batch(STUB, tier, seeds, jobs, self.out, list(extra), timeout, quiet)

    def test_batch_outputs_and_order(self):
        recs = self.run_b([5, 1, 2, 3, 4])
        self.assertEqual([r["seed"] for r in recs], [1, 2, 3, 4, 5])
        self.assertEqual([r["outcome"] for r in recs],
                         ["Caught", "Caught", "TowerStrike", "Caught", "PadFallback"])
        lines = (self.out / "runs.jsonl").read_text().splitlines()
        self.assertEqual([json.loads(x)["seed"] for x in lines], [1, 2, 3, 4, 5])
        csv_lines = (self.out / "runs.csv").read_text().splitlines()
        self.assertEqual(csv_lines[0].split(",")[:3], ["seed", "flight", "outcome"])
        self.assertEqual(len(csv_lines), 6)
        self.assertTrue((self.out / "seed_000001.json").is_file())
        self.assertFalse(list(self.out.glob("*.part")))

    def test_flags_reach_exe(self):
        log = Path(self._tmp.name) / "log.txt"
        os.environ["STUB_LOG"] = str(log)
        self.addCleanup(os.environ.pop, "STUB_LOG", None)
        self.run_b([1], tier="T3", extra=["--zzz"])
        text = log.read_text()
        for tok in ("--flight tenk", "--seed 1", "--aero-dispersions", "--vehicle-dispersions",
                    "--wind-cross 8", "--zzz"):
            self.assertIn(tok, text)

    def test_resume_skips_valid_and_reruns_invalid(self):
        self.run_b([1, 2, 4])
        (self.out / "seed_000002.json").write_text("{broken")
        (self.out / "seed_000004.json").write_text(json.dumps({"seed": 4, "outcome": "Caught",
                                                               "apogee_m": -1.0}))
        log = Path(self._tmp.name) / "log.txt"
        os.environ["STUB_LOG"] = str(log)
        self.addCleanup(os.environ.pop, "STUB_LOG", None)
        recs = self.run_b([1, 2, 4])
        ran = [ln.split("--seed ")[1].split()[0] for ln in log.read_text().splitlines()]
        self.assertEqual(ran, ["2"])  # 1 and 4 valid (4 is kept as is), 2 rerun
        self.assertEqual(recs[2]["apogee_m"], -1.0)
        self.assertEqual(recs[1]["apogee_m"], 10002.0)

    def test_errors(self):
        recs = {r["seed"]: r for r in self.run_b([1, 900, 901, 902, 903], timeout=1.0, jobs=4)}
        self.assertEqual(recs[1]["outcome"], "Caught")
        for s in (900, 901, 902, 903):
            self.assertEqual(recs[s]["outcome"], "RunnerError")
        self.assertIn("exit code 3", recs[900]["runner_error"])
        self.assertIn("boom", recs[900]["runner_error"])
        self.assertIn("invalid", recs[901]["runner_error"])
        self.assertIn("invalid", recs[902]["runner_error"])
        self.assertIn("timeout", recs[903]["runner_error"])
        # failures leave no seed file, so a resume retries them
        self.assertFalse((self.out / "seed_000900.json").exists())
        self.assertEqual(len((self.out / "runs.jsonl").read_text().splitlines()), 5)

    def test_missing_exe(self):
        recs = rb.run_batch("/nonexistent/sim_cli", "T1", [1], 1, self.out, [], 5.0, quiet)
        self.assertEqual(recs[0]["outcome"], "RunnerError")
        self.assertIn("cannot launch", recs[0]["runner_error"])

    def test_deterministic_outputs(self):
        self.run_b([1, 2, 3, 4, 5], jobs=4)
        first = (self.out / "runs.jsonl").read_text()
        for p in self.out.glob("seed_*.json"):
            p.unlink()
        self.run_b([1, 2, 3, 4, 5], jobs=1)
        self.assertEqual(first, (self.out / "runs.jsonl").read_text())

    def test_main_end_to_end(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            code = rb.main(["--exe", STUB, "--tier", "T0", "--seeds", "1:2", "--jobs", "2",
                            "--out", str(self.out)])
        self.assertEqual(code, 0)
        self.assertIn("Outcome counts", buf.getvalue())
        self.assertIn("[PASS] T0 caught", buf.getvalue())


class Statistics(unittest.TestCase):
    def test_percentile(self):
        v = [1.0, 2.0, 3.0, 4.0, 5.0]
        self.assertEqual(rb.percentile(v, 50), 3.0)
        self.assertEqual(rb.percentile(v, 0), 1.0)
        self.assertEqual(rb.percentile(v, 100), 5.0)
        self.assertAlmostEqual(rb.percentile(v, 25), 2.0)
        self.assertAlmostEqual(rb.percentile([0.0, 10.0], 5), 0.5)

    def test_counts_and_fields(self):
        rs = [rec(1, apogee_m=1.0), rec(2, "TowerStrike", apogee_m=3.0), rec(3, apogee_m=None),
              rec(4, "RunnerError")]
        c = rb.outcome_counts(rs)
        self.assertEqual(list(c), ["Caught", "TowerStrike", "RunnerError"])
        self.assertEqual(c["Caught"], 2)
        st = rb.field_stats(rs)
        self.assertEqual(st["apogee_m"]["n"], 2)
        self.assertEqual(st["apogee_m"]["max"], 3.0)
        self.assertNotIn("max_mach", st)

    def test_report_text(self):
        text = rb.format_report("T1", [rec(1, contact_mass_kg=240000.0), rec(2, "RunnerError", runner_error="x")])
        self.assertIn("Caught", text)
        self.assertIn("50.0%", text)
        self.assertIn("contact_mass_kg", text)
        self.assertIn("Runner errors", text)

    def checks(self, tier, rs):
        return {n: ok for n, ok, _ in rb.tier_checks(tier, rs)}

    def test_t0(self):
        ok = self.checks("T0", [rec(1, contact_mass_kg=240000.0)])
        self.assertTrue(all(ok.values()), ok)
        bad = self.checks("T0", [rec(1, "GroundImpact", contact_mass_kg=240000.0)])
        self.assertFalse(bad["T0 caught >= 100%"])

    def test_t1_threshold_and_strikes(self):
        rs = [rec(i, contact_mass_kg=240000.0) for i in range(98)]
        rs += [rec(98, "GroundImpact", contact_mass_kg=240000.0),
               rec(99, "PadFallback", contact_mass_kg=240000.0)]
        self.assertTrue(all(self.checks("T1", rs).values()))
        rs[0] = rec(0, "TowerStrike", contact_mass_kg=240000.0)
        c = self.checks("T1", rs)
        self.assertFalse(c["T1 caught >= 98%"])
        self.assertFalse(c["no tower strikes"])
        self.assertFalse(c["tower strikes < 1%"])

    def test_t3_allows_rare_strike_and_mass_check(self):
        rs = [rec(i, contact_mass_kg=240000.0) for i in range(500)]
        rs[0] = rec(0, "TowerStrike", contact_mass_kg=240000.0)
        c = self.checks("T3", rs)
        self.assertTrue(c["tower strikes < 1%"])
        self.assertNotIn("no tower strikes", c)
        rs = [rec(i, contact_mass_kg=230000.0 if i < 10 else 240000.0) for i in range(500)]
        self.assertFalse(self.checks("T3", rs)["contact mass >= 231 t in 99%"])

    def test_t4(self):
        good = [rec(1, "PadFallback"), rec(2, "GroundImpact", abort_reason="nav")]
        self.assertTrue(self.checks("T4", good)["T4 clean fallback or abort"])
        bad = good + [rec(3, "GroundImpact")]
        self.assertFalse(self.checks("T4", bad)["T4 clean fallback or abort"])
        strike = good + [rec(4, "TowerStrike", abort_reason="x")]
        self.assertFalse(self.checks("T4", strike)["no tower strikes"])


class Compare(unittest.TestCase):
    def test_compare_dirs(self):
        with tempfile.TemporaryDirectory() as t:
            a, b = Path(t) / "a", Path(t) / "b"
            rb.write_outputs(self._mk(a), [rec(1), rec(2), rec(3, "TowerStrike")])
            # b has no runs.jsonl for part: use seed files instead
            b.mkdir()
            (b / "seed_000001.json").write_text(json.dumps({"seed": 1, "outcome": "Caught"}))
            (b / "seed_000002.json").write_text(json.dumps({"seed": 2, "outcome": "GroundImpact"}))
            (b / "seed_000004.json").write_text(json.dumps({"seed": 4, "outcome": "Caught"}))
            changed = rb.compare(rb.load_dir(a), rb.load_dir(b))
            self.assertEqual(changed, [(2, "Caught", "GroundImpact"),
                                       (3, "TowerStrike", "(missing)"),
                                       (4, "(missing)", "Caught")])
            buf = io.StringIO()
            with redirect_stdout(buf):
                self.assertEqual(rb.main(["--compare", str(a), str(b)]), 0)
            self.assertIn("3 seeds changed outcome", buf.getvalue())

    @staticmethod
    def _mk(p):
        p.mkdir()
        return p


if __name__ == "__main__":
    unittest.main()
