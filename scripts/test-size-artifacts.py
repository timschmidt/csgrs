"""Check native Cargo output selection and interval resource accounting."""

from decimal import Decimal
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class IntervalSizeAccounts(unittest.TestCase):
    """Replay the archived per-metric charges independently of build or target availability."""

    @classmethod
    def setUpClass(cls):
        """Read fractional caps as decimals so equality at either cap is exact."""
        path = ROOT / "docs/research/interval-size-accounts.json"
        cls.accounts = json.loads(path.read_text(), parse_float=Decimal)["accounts"]

    def test_taylor_charges(self):
        """The first controller charge was already in the checkpoint before order continuation."""
        # Prior checkpoint, order continuation increase, positive power increase.
        # The intervening work budget change added zero bytes to these metrics.
        for bench, metric, prior, orders, power in [
            ("taylor_orders", "file", 48, 648, 2384),
            ("taylor_evolution", "text", 16, 528, 1344),
            ("taylor_flow", "file", 448, 584, 2432),
            ("taylor_flow", "text", 160, 544, 1344),
            ("taylor_flow", "named_text", 164, 553, 1350),
        ]:
            with self.subTest(bench=bench, metric=metric):
                artifact = f"crates/hyperdynamics/benches/{bench}.rs"
                account, = (a for a in self.accounts if a["artifact"] == artifact)
                self.assertEqual(account["metrics"][metric]["accepted_positive_growth_bytes"], prior)
                for change, increase in [("adaptive-order-continuation", orders),
                                         ("work-budget-receipt", 0),
                                         ("positive-integer-power", power)]:
                    row, = (r for r in account["subsequent_charges"]
                            if r["change"] == change and r["metric"] == metric)
                    self.assertEqual(row["charged_bytes"], increase)
                    prior += increase
                    self.assertEqual(row["cumulative_charged_bytes"], prior, change)

    def test_positive_growth(self):
        """Sum increases once, keeping later savings and each metric's two caps independent."""
        for account in self.accounts:
            rows = account.get("subsequent_charges", [])
            self.assertTrue({r["metric"] for r in rows} <= account["metrics"].keys())
            for name, metric in account["metrics"].items():
                with self.subTest(artifact=account["artifact"], metric=name):
                    self.check_metric(metric, [r for r in rows if r["metric"] == name])

    def check_metric(self, metric, rows):
        """Rebuild the checkpoint from original observations, then replay later measurements."""
        base = metric["baseline"]
        caps = metric["caps"]

        def fits(kind, charge, denominator):
            """Compare against both caps before rounding any displayed percentages."""
            return (charge <= caps[kind + "_bytes"]
                    and charge * 100 <= caps[kind + "_percent"] * denominator)

        def percentage(record, key, amount, denominator):
            """Allow the six-place display rounding used in the archived reports."""
            if key in record:
                if not denominator:
                    self.assertEqual(amount, 0)
                    self.assertEqual(record[key], 0)
                else:
                    expected = Decimal(amount * 100) / denominator
                    self.assertAlmostEqual(record[key], expected, delta=Decimal("0.0000005"))

        net = metric["retained"] - base
        if "net_growth_bytes" in metric:
            self.assertEqual(metric["net_growth_bytes"], net)
        percentage(metric, "growth_percent", net, base)
        if "steps" in metric:
            incremental_ok = True
            charged = 0
            before = base
            for step in metric["steps"]:
                delta = step["bytes"]
                percentage(step, "percent", delta, before)
                incremental_ok &= fits("incremental", max(0, delta), before)
                charged += max(0, delta)
                before += delta
            self.assertEqual(before, metric["retained"])
        else:
            before = metric.get("previous_retained", base)
            delta = metric["retained"] - before
            prior = max(0, before - base)
            if "prior_positive_growth_bytes" in metric:
                # The dyadic overlap records use positive-only incremental fields.
                self.assertEqual(metric["prior_positive_growth_bytes"], prior)
                delta = max(0, delta)
                for kind, denominator, spent in [("incremental", before, delta),
                                                 ("cumulative", base, prior + delta)]:
                    relative = denominator * caps[kind + "_percent"] // 100
                    limit = min(caps[kind + "_bytes"], relative)
                    self.assertEqual(metric["remaining_effective_" + kind + "_bytes"], limit - spent)
            if "incremental_growth_bytes" in metric:
                self.assertEqual(metric["incremental_growth_bytes"], delta)
            percentage(metric, "incremental_growth_percent", delta, before)
            incremental_ok = fits("incremental", max(0, delta), before)
            charged = prior + max(0, delta)

        # Each early change is included in the checkpoint for its own
        # artifact. Later rows carry a running total from that checkpoint.
        checkpoint = charged
        for row in rows:
            delta = row["after"] - row["before"]
            increase = max(0, delta)
            self.assertEqual(row["incremental_growth_bytes"], delta)
            percentage(row, "incremental_growth_percent", delta, row["before"])
            self.assertEqual(row["charged_bytes"], increase)
            self.assertEqual(row["passes_incremental_caps"], fits("incremental", increase, row["before"]))
            charged += increase
            if row["change"] in {"flow-noise-evolution", "3664c7d08", "ea846698d"}:
                self.assertNotIn("cumulative_charged_bytes", row)
                checkpoint += increase
            else:
                self.assertEqual(row["cumulative_charged_bytes"], charged, row["change"])
                self.assertEqual(row["passes_cumulative_caps"], fits("cumulative", charged, base))

        self.assertEqual(metric["accepted_positive_growth_bytes"], checkpoint)
        self.assertEqual(metric["remaining_cumulative_bytes"], caps["cumulative_bytes"] - checkpoint)
        self.assertEqual(metric["passes_both_caps"], incremental_ok and fits("cumulative", checkpoint, base))
        if base:
            remaining = caps["cumulative_percent"] - Decimal(100 * checkpoint) / base
            self.assertAlmostEqual(metric["remaining_cumulative_percent"], remaining,
                                   delta=Decimal("0.0000005"))


class IntervalMemoryAccounts(unittest.TestCase):
    """Keep the observed job peak separate from the running sum of positive increases."""

    def test_scalar_job_growth_after_decrease(self):
        """Replay four warmed scalar jobs from the archived cgroup memory.peak logs."""
        path = ROOT / "docs/research/interval-memory-accounts.json"
        ledger = json.loads(path.read_text())
        initial = ledger["whole_scalar_wasi_qualification"]
        refinement = ledger["periodic_refinement_qualification"]
        ingress = ledger["rational_periodic_ingress"]
        monotone = ledger["monotone_composition_qualification"]
        limits = (initial["capacity_bytes"], initial["required_headroom_bytes"])
        self.assertEqual((refinement["whole_job_capacity_bytes"], refinement["whole_job_reserved_bytes"]), limits)
        self.assertEqual((ingress["whole_scalar_capacity_bytes"], ingress["whole_scalar_reserve_bytes"]), limits)
        self.assertEqual((monotone["whole_job_capacity_bytes"], monotone["whole_job_reserved_bytes"]), limits)
        for compiler, peaks in [
            ("1.88.0", (225976320, 226770944, 223449088, 220835840)),
            ("1.95.0", (197312512, 197091328, 201060352, 199544832)),
            ("stable", (187351040, 187109376, 185024512, 186904576)),
        ]:
            with self.subTest(compiler=compiler):
                first = initial["targets"][compiler]
                second = refinement["targets"][compiler]["whole_scalar_job"]
                third = ingress["jobs"][compiler]
                fourth = monotone["targets"][compiler]["whole_warmed_job"]
                self.assertEqual((first["measured_whole_job_bytes"], second["measured_peak_bytes"],
                                  third["whole_warmed_peak"], fourth["peak_bytes"]), peaks)
                self.assertEqual(first["registered_whole_job_charge_bytes"], peaks[0])
                available = initial["capacity_bytes"] - initial["required_headroom_bytes"]
                self.assertEqual(first["remaining_with_reserve_bytes"], available - peaks[0])
                charged = peaks[0]
                for i, (previous, change, total, remaining) in enumerate([
                    (second["previous_positive_charge_bytes"], second["incremental_positive_charge_bytes"],
                     second["cumulative_positive_charge_bytes"], second["remaining_above_required_reserve_bytes"]),
                    (third["previous_cumulative_positive"], third["incremental_positive"],
                     third["cumulative_positive"], third["remaining_above_required_reserve"]),
                    (fourth["previous_cumulative_positive"], fourth["incremental_positive"],
                     fourth["cumulative_positive"], fourth["remaining_above_reserve"]),
                ], start=1):
                    # Compare adjacent observations even when the previous peak
                    # fell below the amount already charged to the job.
                    growth = max(0, peaks[i] - peaks[i - 1])
                    self.assertEqual((previous, change), (charged, growth))
                    charged += growth
                    self.assertEqual((total, remaining), (charged, available - charged))
                    self.assertGreaterEqual(remaining, 0)
                self.assertEqual(third["previous_warmed_peak"], peaks[1])
                self.assertEqual(fourth["previous_warmed_peak"], peaks[2])


class SizeArtifacts(unittest.TestCase):
    """Cargo uses target/TRIPLE/PROFILE when the host is an explicit target."""

    def test_library_outputs(self):
        """Require the shared and static outputs of the same completed build."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            manifest = str(root / "Cargo.toml")
            paths = [str(root / ("libexample." + ext)) for ext in ("so", "a")]
            for path in paths:
                Path(path).touch()
            artifact = {"reason": "compiler-artifact", "manifest_path": manifest,
                        "filenames": paths, "profile": {"test": False}}
            done = {"reason": "build-finished", "success": True}

            def verify(*messages):
                """Supply a complete or deliberately damaged Cargo stream."""
                return subprocess.run(
                    [sys.executable, ROOT / "scripts/release-consumer-artifacts.py",
                     "--expect-files", manifest, *paths],
                    input="\n".join(map(json.dumps, messages)), text=True, capture_output=True,
                )

            self.assertEqual(verify(artifact, done).returncode, 0)
            for records in [
                [artifact], [artifact, dict(done, success=False)], [done, artifact],
                [artifact, done, done], [artifact, artifact, done],
                [dict(artifact, profile={"test": True}), done],
                [dict(artifact, filenames=paths[:1]), done],
                [dict(artifact, manifest_path="elsewhere"), done],
            ]:
                with self.subTest(records=records):
                    self.assertNotEqual(verify(*records).returncode, 0)
            Path(paths[1]).unlink()
            self.assertNotEqual(verify(artifact, done).returncode, 0)

    def test_reused_target(self):
        """A successful redirected build cannot authorize reading the previous path."""
        host = next(line.split()[1] for line in subprocess.check_output(
            ["rustc", "-vV"], text=True).splitlines() if line.startswith("host: "))
        with tempfile.TemporaryDirectory(prefix="size report ") as directory:
            root = Path(directory)
            tools = root / "scripts"
            tools.mkdir()
            shutil.copy(ROOT / "scripts/release-consumer-artifacts.py", tools)
            # Stop at the first size report. The actual Cargo build must succeed.
            stat = tools / "stat"
            stat.write_text("#!/bin/sh\nexit 87\n")
            stat.chmod(0o755)
            for prefix, variable, binary, mode in [
                ("crates/hypertri", "HYPERTRI", "hypertri-size-harness", "core"),
                ("crates/hypermesh", "HYPERMESH", "hypermesh-size-harness", "default"),
                ("", "CSGRS", "primitive", "primitive"),
            ]:
                with self.subTest(mode=mode):
                    relative = Path(prefix) / "benchmarks/size-harness"
                    harness = root / relative
                    (harness / "src").mkdir(parents=True)
                    shutil.copy(ROOT / relative / "measure.sh", harness)
                    (harness / "src/main.rs").write_text("fn main() {}\n")
                    (harness / "Cargo.toml").write_text(
                        f'[package]\nname="{binary}"\nversion="1.0.0"\nedition="2024"\n[workspace]\n'
                    )
                    target = root / variable
                    output = target if prefix else target / "harness"
                    stale = output / "release" / binary
                    stale.parent.mkdir(parents=True)
                    stale.write_text("old")
                    env = dict(os.environ, CARGO_NET_OFFLINE="true", CARGO_BUILD_TARGET=host,
                               PATH=str(tools) + os.pathsep + os.environ["PATH"])
                    env[variable + "_SIZE_TARGET_DIR"] = str(target)
                    subprocess.run(["cargo", "generate-lockfile"], cwd=harness, env=env, check=True)
                    command = ["bash", harness / "measure.sh", mode]
                    blocked = subprocess.run(command, cwd=root, env=env, capture_output=True, text=True)
                    self.assertTrue((output / host / "release" / binary).is_file(), blocked.stderr)
                    self.assertNotEqual(blocked.returncode, 0)
                    self.assertNotIn("native/", blocked.stdout)
                    self.assertIn("missing Cargo output", blocked.stderr)
                    # Remove the old fixture before asking Cargo to fill its original path.
                    stale.unlink()
                    del env["CARGO_BUILD_TARGET"]
                    for _ in range(2):
                        valid = subprocess.run(command, cwd=root, env=env, capture_output=True, text=True)
                        self.assertEqual(valid.returncode, 87, valid.stderr)
                        self.assertIn("native/release/", valid.stdout)


if __name__ == "__main__":
    unittest.main()
