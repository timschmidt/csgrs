#!/usr/bin/env python3
"""Check benchmark target selection, runner arguments and reported fixture identities."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import csv
from fractions import Fraction
import json
import os
from pathlib import Path
import re
import runpy
import shlex
import shutil
import subprocess
import tempfile
import tomllib
import unittest


ROOT = Path(__file__).resolve().parents[1]
"""Workspace containing the real target manifest and benchmark driver."""


class KernelSelection(unittest.TestCase):
    """Keep the benchmark selectable with its declared minimum and each driver mode."""

    def test_declared_minimum_compiles(self):
        """Compile the actual target with only the features Cargo advertises for it."""
        manifest = tomllib.loads((ROOT / "Cargo.toml").read_text())
        target = next(row for row in manifest["bench"] if row["name"] == "kernel_comparison")
        subprocess.run([
            "cargo", "check", "--locked", "-p", "csgrs", "--bench", target["name"],
            "--no-default-features", "--features", ",".join(target["required-features"]),
        ], cwd=ROOT, check=True)

    def test_sphere_normal_row_counts_completed_normals(self):
        """The 32-by-16 sphere has 32 triangles per cap and 14 bands of 64.

        Both result fields count completed normals. The former mesh clone
        reported a fingerprint of projected positions in the checksum field.
        """
        manifest = tomllib.loads((ROOT / "Cargo.toml").read_text())
        target = next(row for row in manifest["bench"] if row["name"] == "kernel_comparison")
        env = dict(os.environ, YEAHRIGHT_BENCH="", CSGRS_BENCH_TEMPERATURE="warm",
                   CSGRS_BENCH_FILTER="kernel/renormalize/sphere_medium",
                   CSGRS_BENCH_WARMUP="0", CSGRS_BENCH_SAMPLES="1",
                   CSGRS_BENCH_ITERATIONS="1", CSGRS_BENCH_SCALE="1")
        output = subprocess.check_output([
            "cargo", "bench", "--locked", "--profile", "dev", "-p", "csgrs",
            "--bench", target["name"], "--no-default-features",
            "--features", ",".join(target["required-features"]),
        ], cwd=ROOT, env=env, text=True)
        [row] = csv.DictReader(output.splitlines())
        self.assertEqual(row["benchmark"], "renormalize")
        self.assertEqual((row["work_units"], row["output_size"], row["checksum"]),
                         ("960", "960", "960"))

    def test_driver_selects_target_in_all_temperature_modes(self):
        """Run both shell branches and inspect Cargo argv without starting native workloads."""
        manifest = tomllib.loads((ROOT / "Cargo.toml").read_text())
        required = next(set(row["required-features"]) for row in manifest["bench"]
                        if row["name"] == "kernel_comparison")
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            commands = root / "bin"
            bench = root / "benchmarks"
            native = root / "target/native-benchmarks"
            for directory in (commands, bench, native):
                directory.mkdir(parents=True)
            shutil.copy(ROOT / "benchmarks/run.sh", bench)
            (bench / "summarize.py").touch()
            (commands / "cargo").write_text(
                "#!/usr/bin/env python3\nimport json, os, sys\n"
                "with open(os.environ['CALL_LOG'], 'a') as log:\n"
                "    print(json.dumps([os.environ['CSGRS_BENCH_TEMPERATURE'], sys.argv[1:]]), file=log)\n"
            )
            (commands / "cargo").chmod(0o755)
            for executable in (commands / "cmake", native / "csgrs_bench_cgal",
                               native / "csgrs_bench_occt"):
                executable.symlink_to(shutil.which("true"))
            log = root / "calls"
            env = dict(os.environ, PATH=f"{commands}{os.pathsep}{os.environ['PATH']}",
                       CALL_LOG=str(log), SOLIDEAN_BENCH="", CSGRS_BENCH_TEMPERATURE="warm")
            for mode, temperatures in [(["--csgrs-only"], ["warm"]),
                                       (["--cold-warm"], ["warm", "cold"])]:
                with self.subTest(mode=mode):
                    log.write_text("")
                    subprocess.run(["bash", str(bench / "run.sh"), "--quick", *mode,
                                    "--output", str(root / "out")], env=env, check=True)
                    calls = [json.loads(line) for line in log.read_text().splitlines()]
                    kernel = [(temp, args) for temp, args in calls
                              if args[:3] == ["bench", "--bench", "kernel_comparison"]]
                    self.assertEqual([temp for temp, _ in kernel], temperatures)
                    for _, args in kernel:
                        enabled = set(manifest["features"]["default"]) if "--no-default-features" not in args else set()
                        for flag, value in zip(args, args[1:]):
                            if flag == "--features":
                                enabled.update(value.replace(",", " ").split())
                        self.assertFalse(required - enabled, f"missing {required - enabled} in {args}")


class DispatchReports(unittest.TestCase):
    """Run standalone dispatch reporters in isolation."""

    def test_documented_targets(self):
        """Resolve the profiling guide's benchmark commands from the Hyperreal crate."""
        guide = ROOT / "crates/hyperreal/PERFORMANCE.md"
        section = guide.read_text().split("## Benchmark Commands\n", 1)[1].split("\n## ", 1)[0]
        checked = set()
        for line in section.splitlines():
            if not line.startswith("cargo bench "):
                continue
            args = shlex.split(line.split(" -- ", 1)[0])
            package = args[args.index("-p") + 1] if "-p" in args else "hyperreal"
            manifest = ROOT / "crates" / package / "Cargo.toml"
            if "--manifest-path" in args:
                manifest = guide.parent / args[args.index("--manifest-path") + 1]
            crate = tomllib.loads(manifest.read_text())
            name = args[args.index("--bench") + 1]
            targets = {bench["name"]: bench for bench in crate["bench"]}
            self.assertIn(name, targets, line)
            features = set(crate["features"]["default"])
            if "--features" in args:
                features.update(args[args.index("--features") + 1].split(","))
            self.assertFalse(set(targets[name].get("required-features", [])) - features, line)
            checked.add((crate["package"]["name"], name))
        self.assertIn(("hyperreal", "library_perf"), checked)
        self.assertIn(("hyperlattice", "mathbench"), checked)

    def exercise(self, package, target, *features):
        """Check publication, refusal and recovery against the actual optimized executable."""
        build = subprocess.run([
            "cargo", "build", "--locked", "--release", "-p", package, "--bench", target,
            "--message-format=json-render-diagnostics", *features,
        ], cwd=ROOT, stdout=subprocess.PIPE, text=True, check=True)
        artifacts = (json.loads(line) for line in build.stdout.splitlines())
        binary = next(row["executable"] for row in artifacts
                      if row.get("executable") and row["target"]["name"] == target)
        skip = package.upper() + "_SKIP_BENCHMARK_REPORTS"
        env = os.environ.copy()
        env.pop(skip, None)
        args = ["--bench"]
        if package == "hyperlimit":
            args.append("--write-dispatch-trace-md")

        with tempfile.TemporaryDirectory() as scratch:
            report = Path(scratch, "api_dispatch_trace.md" if target == "api_dispatch_trace"
                          else "dispatch_trace.md")
            seed = b"previous evidence\n"
            report.write_bytes(seed)

            def unchanged(argv, *, failure=False, **kwargs):
                """Reject both a false update message and a leaked staging file."""
                run = subprocess.run([binary, *argv], cwd=scratch, capture_output=True,
                                     env=kwargs.pop("env", env), **kwargs)
                self.assertEqual(run.returncode != 0, failure, run.stderr)
                self.assertNotIn(f"updated {report.name}".encode(), run.stderr)
                self.assertEqual(report.read_bytes(), seed)
                self.assertEqual(list(Path(scratch).iterdir()), [report])
                return run.stderr

            if not features:
                for flag in ("--write-dispatch-trace-md", "--dispatch-trace-only"):
                    self.assertIn(b"dispatch-trace", unchanged([flag], failure=True))
                return
            unchanged(args, env={**env, skip: ""})
            if package != "hyperlimit":
                unchanged([])
            for flag in ("--test", "--list", "--help"):
                unchanged([*args, flag])
            if package == "hyperreal":
                error = unchanged([*args, "no-such-scalar-workload"], failure=True)
                self.assertIn(b"no dispatch trace samples", error)
            if os.name == "posix":
                import resource
                import signal

                def short_write():
                    """Force EFBIG after 1 KiB in the child without killing it."""
                    signal.signal(signal.SIGXFSZ, signal.SIG_IGN)
                    resource.setrlimit(resource.RLIMIT_FSIZE, (1024, 1024))

                error = unchanged(args, failure=True, preexec_fn=short_write)
                self.assertIn(b"FileTooLarge", error)
            subprocess.run([binary, *args], cwd=scratch, env=env, capture_output=True, check=True)
            expected = ROOT / "crates" / package / report.name
            self.assertEqual(report.read_bytes(), expected.read_bytes())
            self.assertEqual(list(Path(scratch).iterdir()), [report])
            if package == "hyperlimit":
                report.unlink()
                subprocess.run([binary, "--dispatch-trace-only"], cwd=scratch, env=env,
                               capture_output=True, check=True)
                self.assertEqual(report.read_bytes(), expected.read_bytes())
            if package == "hyperreal":
                row = "computable/compare/exact_rational"
                run = subprocess.run([binary, *args, row], cwd=scratch, env=env,
                                     capture_output=True, check=True)
                self.assertIn(b"updated dispatch_trace.md from 1 trace rows", run.stderr)
                rows = [line.split("`")[1] for line in report.read_text().splitlines()
                        if line.startswith("| `")]
                self.assertGreater(len(rows), 1)
                self.assertEqual(set(rows), {row})

    def test_scalar(self):
        """Only a nonempty scalar selection may replace the complete report."""
        self.exercise("hyperreal", "dispatch_trace", "--features", "dispatch-trace")

    def test_lattice_api(self):
        """Only a complete benchmark invocation may replace the four API traces."""
        self.exercise("hyperlattice", "api_dispatch_trace", "--features", "hyperreal-dispatch-trace")

    def test_predicates(self):
        """Both explicit flags must emit the same trace with counters enabled."""
        self.exercise("hyperlimit", "predicates", "--all-features")

    def test_missing_counters(self):
        """A timing-only binary cannot acknowledge a request for dispatch evidence."""
        self.exercise("hyperlimit", "predicates")

    def test_triangulation(self):
        """Keep the four strict triangulation workloads together across failed writes."""
        self.exercise("hypertri", "dispatch_trace", "--features",
                      "all-algorithms,runtime-select,dispatch-trace")


class MathbenchReports(unittest.TestCase):
    """Exercise explicit report modes with isolated estimates and Markdown destinations."""

    @classmethod
    def setUpClass(cls):
        """Locate Cargo's test-profile benchmark executables without running timings."""
        cls.binaries = {}
        for mode, features in (("timing", []), ("trace", ["--features", "hyperreal-dispatch-trace"])):
            build = subprocess.run([
                "cargo", "test", "--locked", "-p", "hyperlattice", "--bench", "mathbench",
                "--no-run", "--message-format=json", *features,
            ], cwd=ROOT, stdout=subprocess.PIPE, text=True, check=True)
            artifacts = (json.loads(line) for line in build.stdout.splitlines())
            cls.binaries[mode] = next(row["executable"] for row in artifacts
                                      if row.get("executable") and row["target"]["name"] == "mathbench")

    def setUp(self):
        """Give each test its own cwd and stored-result tree; enable report publication."""
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.criterion = self.root / "criterion"
        self.env = dict(os.environ, CRITERION_HOME=str(self.criterion))
        self.env.pop("HYPERLATTICE_SKIP_BENCHMARK_REPORTS", None)
        self.report = self.root / "benchmarks.md"

    def invoke(self, *args, mode="timing", check=True, root=None):
        """Isolate reports and serialize POSIX trace processes launched by this script.

        Even filtered traces initialize Symbolica, whose restricted mode can abort
        a second instance. Hold the advisory lock until the child exits. Other
        launchers must still arrange exclusive use of the restricted engine.
        """
        root = self.root if root is None else root
        env = dict(self.env, CRITERION_HOME=str(root / "criterion"))
        with ExitStack() as resources:
            if mode == "trace" and os.name == "posix":
                import fcntl
                driver = resources.enter_context(Path(__file__).open("rb"))
                fcntl.flock(driver, fcntl.LOCK_EX)
            return subprocess.run([self.binaries[mode], *args], cwd=root, env=env,
                                  capture_output=True, text=True, check=check, timeout=120)

    def estimate(self, name, contents):
        """Install one stored Criterion estimate beneath the selected directory."""
        path = self.criterion / name / "new/estimates.json"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(contents)

    def test_curated_section_and_median_provenance(self):
        """Refresh a historical section twice while retaining surrounding bytes and authored tables."""
        begin, end = b"<!-- BEGIN mathbench -->", b"<!-- END mathbench -->"
        prefix = b"# Notes\r\n\r\n<!-- BEGIN promoted -->\r\nscore\r\n<!-- END promoted -->\r\n"
        suffix = b"\r\n<!-- BEGIN COMPLETE BENCHMARK REPORT -->\r\ncatalog\r\n<!-- END COMPLETE BENCHMARK REPORT -->"
        self.report.write_bytes(prefix + begin + b"\nold machine and rows\n" + end + suffix)
        self.estimate("scalar_ops/hyperreal_zero", '{"median":{"point_estimate":125},"mean":{"point_estimate":999}}')
        self.estimate("scalar_ops/gmp_mpfr128_zero", '{"median":{"point_estimate":25}}')
        self.estimate("scalar_trig/hyperreal_0.1_sin", '{"median":{"point_estimate":42}}')
        self.invoke("--update-benchmarks-md")
        result = self.report.read_bytes()
        self.assertTrue(result.startswith(prefix + begin))
        self.assertTrue(result.endswith(end + suffix))
        self.assertIn(b"| `zero` | 125.00 ns | - | - | 25.00 ns | - | - | 5.00x | - |", result)
        self.assertIn(b"| `sin 0.1` | 42.00 ns", result)
        for stale in (b"old machine", b"Ryzen", b"Fedora"):
            self.assertNotIn(stale, result)
        self.invoke("--update-benchmarks-md")
        self.assertEqual(self.report.read_bytes(), result)

    def test_retired_estimates_cannot_fill_current_columns(self):
        """Stale backend names and alternate paths must leave unmeasured cells blank."""
        self.report.write_text("untouched")
        old = '{"median":{"point_estimate":777}}'
        for key in ("scalar_ops/realistic_zero", "scalar_ops/realistic-rational_one",
                    "scalar_ops/hyperreal_zero_status_abort", "scalar_ops/symbolica_zero_status_abort",
                    "matrix_ops/hyperreal_mat3_inverse_checked", "matrix_ops/hyperreal/mat4 inverse",
                    "matrix_ops/hyperreal_mat4 reciprocal", "matrix_ops/hyperreal_mat3 reciprocal_checked"):
            self.estimate(key, old)
        self.invoke("--update-benchmarks-md")
        self.assertEqual(self.report.read_text(), "untouched")
        self.estimate("scalar_ops/hyperreal_one", '{"median":{"point_estimate":5}}')
        self.invoke("--update-benchmarks-md")
        result = self.report.read_text()
        self.assertIn("| `one` | 5.00 ns | - |", result)
        self.assertNotIn("777.00 ns", result)

    def test_symbolic_construction_has_no_float_conversion_measurement(self):
        """A stored Atom result can populate the construction table only."""
        self.estimate("scalar_hyperbolic_cases/symbolica_sinh_half", '{"median":{"point_estimate":17}}')
        self.estimate("scalar_hyperbolic_f64_cases/symbolica_sinh_half", '{"median":{"point_estimate":782}}')
        self.estimate("scalar_hyperbolic_f64_cases/hyperreal_sinh_half", '{"median":{"point_estimate":29}}')
        self.invoke("--update-benchmarks-md")
        rows = [line for line in self.report.read_text().splitlines() if line.startswith("| `sinh half`")]
        self.assertEqual(rows, [
            "| `sinh half` | - | - | - | - | 17.00 ns | - | - | - |",
            "| `sinh half` | 29.00 ns | - | - | - | - | - | - | - |",
        ])

    def test_fixed_divisor_rows_identify_the_checked_calls_once(self):
        """Use one label per checked method in timings, ordinary traces and profiles."""
        methods = {"direct_div_matrix_checked": "div-matrix-checked",
                   "direct_div_matrix_checked_abort": "div-matrix-checked-with-abort"}
        expected = {f"matrix_ops/{model}/mat{size} {op}": method
                    for model in ("hyperreal", "hyperreal-rational")
                    for size in (3, 4) for op, method in methods.items()}
        listing = self.invoke("--list", "direct_div_matrix").stdout.splitlines()
        timed = [line.removesuffix(": benchmark") for line in listing if line.startswith("matrix_ops/")]
        self.assertCountEqual(timed, expected.keys())

        self.invoke("--dispatch-trace-only", "--trace-dispatch-filter", "direct_div_matrix", mode="trace")
        rows = (self.root / "dispatch_trace.md").read_text().splitlines()
        calls = [line for line in rows if "| `hyperlattice_matrix` | `method` |" in line]
        self.assertCountEqual(calls, [
            f"| `{name}` | `hyperlattice_matrix` | `method` | `{method}` | 4 |"
            for name, method in expected.items()
        ])
        profiles = [line.split("|")[1:5] for line in rows if line.startswith(("| `mat3`", "| `mat4`"))]
        self.assertCountEqual(profiles, [
            [f" `mat{size}` ", f" `{op}` ", f" `{model}` ", " 4 "]
            for size in (3, 4) for op in methods for model in ("from-f64", "rational")
        ])

    def test_complex_and_borrowed_registrations_match_their_operands(self):
        """Only native rows consume mixed scalar operands or apply checked complex methods."""
        native = ("hyperreal", "hyperreal-rational")
        adapters = ("numerica128", "gmp_mpfr128", "symbolica")
        shared = {"zero", "one", "i", "conjugate", "norm_squared", "reciprocal", "powi",
                  "powi_negative_one", "from_scalar", "add", "sub", "neg", "mul", "div", "div_real"}
        checked = {"reciprocal_checked", "powi_checked", "powi_checked_negative_one",
                   "div_checked", "div_real_checked"}
        listing = self.invoke("--list", "^(borrowed_ops|complex_ops)/", mode="trace").stdout.splitlines()
        for model in native + adapters:
            with self.subTest(model=model):
                modes = (["owned_ref", "ref_owned", "refs", "owned_ref_with_clone", "ref_owned_with_clone"]
                         if model in native else ["refs", "refs_clone_lhs", "refs_clone_rhs"])
                for prefix, expected in [
                    (f"complex_ops/{model}/", shared | checked if model in native else shared),
                    (f"borrowed_ops/{model}/scalar ",
                     [f"{op} {mode}" for op in ("add", "sub", "mul", "div") for mode in modes]),
                ]:
                    with self.subTest(prefix=prefix):
                        self.assertCountEqual(
                            [row.removeprefix(prefix).removesuffix(": benchmark")
                             for row in listing if row.startswith(prefix)], expected)

    def test_estimates_cannot_cross_ownership_or_checked_boundaries(self):
        """Ignore stale backend cells, even malformed ones, and show both negative power paths."""
        for key in ("complex_ops/hyperreal_free_i", "complex_ops/symbolica_powi_checked",
                    "complex_ops/numerica128_div_checked", "complex_ops/gmp_mpfr128_div_real_checked",
                    "complex_ops/gmp_mpfr128_powi_checked_negative_one",
                    "borrowed_ops/symbolica_scalar add owned_ref",
                    "borrowed_ops/gmp_mpfr128_scalar div ref_owned_with_clone",
                    "borrowed_ops/hyperreal_scalar mul refs_clone_rhs"):
            self.estimate(key, "invalid retired estimate")
        self.invoke("--update-benchmarks-md")
        self.assertFalse(self.report.exists())
        for value, key in enumerate((
            "complex_ops/hyperreal_powi_negative_one",
            "complex_ops/numerica128_powi_negative_one",
            "complex_ops/hyperreal-rational_powi_checked_negative_one",
            "borrowed_ops/symbolica_scalar add refs_clone_lhs",
            "borrowed_ops/hyperreal_scalar add owned_ref",
            "borrowed_ops/gmp_mpfr128_scalar div refs_clone_rhs",
        ), start=1):
            self.estimate(key, json.dumps({"median": {"point_estimate": value}}))
        self.invoke("--update-benchmarks-md")
        report = self.report.read_text()
        self.assertNotIn("free i", report)
        for cells in [
            "`powi negative one` | 1.00 ns | - | 2.00 ns | - | - | 0.50x | - | -",
            "`powi checked negative one` | - | 3.00 ns | - | - | - | - | - | -",
            "`scalar add refs_clone_lhs` | - | - | - | - | 4.00 ns | - | - | -",
            "`scalar add owned_ref` | 5.00 ns | - | - | - | - | - | - | -",
            "`scalar div refs_clone_rhs` | - | - | - | 6.00 ns | - | - | - | -",
        ]:
            self.assertEqual(report.count(f"| {cells} |"), 1, cells)

    def test_ratio_range_does_not_publish_infinity_or_false_zero(self):
        """Two finite positive medians can yield an overflowing or vanishing quotient."""
        for op, a, b in (("zero", 1e308, 1e-300), ("one", 1e-300, 1e308),
                         ("add", 1, 1000), ("sub", 0, 2), ("mul", 2, 0), ("div", -0.0, 1)):
            for model, value in (("hyperreal", a), ("numerica128", b)):
                self.estimate(f"scalar_ops/{model}_{op}", json.dumps({"median": {"point_estimate": value}}))
        self.invoke("--update-benchmarks-md")
        scalar = self.report.read_text().split("#### Real API Operations")[1].split("### Complex Operations")[0]
        for op, expected in (("zero", "-"), ("one", "<0.01x"), ("add", "<0.01x"),
                             ("sub", "0.00x"), ("mul", "-"), ("div", "0.00x")):
            [row] = [line for line in scalar.splitlines() if line.startswith(f"| `{op}`")]
            self.assertEqual(row.split("|")[7].strip(), expected, op)
        self.assertIn("| `one` | <0.01 ns |", scalar)
        self.assertIn("| `div` | 0.00 ns |", scalar)

    def test_transform_batch_consumers_visit_every_vector(self):
        """Check four vector exports and one extra sign and zero query per lane over construction."""
        self.invoke("--dispatch-trace-only", "--trace-dispatch-filter",
                    "transform vec3 batch,transform vec4 batch", mode="trace")
        rows = (self.root / "dispatch_trace.md").read_text().splitlines()
        for size, direction in ((3, ""), (4, ""), (4, " direction")):
            for model in ("rational", "symbolic"):
                name = (f"matrix{size}/hyperreal-{model}/mat{size} transform "
                        f"vec{size} batch{direction}")

                def events(suffix, engine, op):
                    """Sum every dispatch route for one operation in this row."""
                    prefix = f"| `{name}{suffix}` | `{engine}` | `{op}` |"
                    return sum(int(row.split("|")[-2]) for row in rows if row.startswith(prefix))

                for op in ("structural_facts", "zero_status"):
                    with self.subTest(row=name, consumer=op):
                        baseline = events("", "real", op)
                        self.assertEqual(events(" structural facts", "real", op) - baseline, 4 * size)
                with self.subTest(row=name, consumer="exports"):
                    self.assertEqual(events(" all-coord approx", "hyperlattice_vector", "export"), 4)
                    self.assertEqual(events(" one-coord approx", "hyperlattice_vector", "export"), 0)

    def test_matrix_profile_matches_real_events(self):
        """Compare per-call profile cells with independent passes and pinned raw path totals."""
        kernels = "direct_div_matrix_checked,known_lower_triangular_inverse"
        self.invoke("--dispatch-trace-only", "--trace-dispatch-filter", kernels, mode="trace")
        rows = (self.root / "dispatch_trace.md").read_text().splitlines()
        operations = ["add", "sub", "mul", "div", "inverse", "product_sum", "dot_product"]
        for matrix, kernel, calls, totals in [
            ("mat3", "known_lower_triangular_inverse", 1, [1, 3, 7, 0, 3, 0, 0]),
            ("mat3", "direct_div_matrix_checked", 4, [0, 0, 36, 0, 4, 36, 40]),
            ("mat4", "direct_div_matrix_checked", 4, [0, 0, 76, 0, 4, 168, 0]),
        ]:
            for model, source in (("hyperreal", "from-f64"), ("hyperreal-rational", "rational")):
                name = f"matrix_ops/{model}/{matrix} {kernel}"
                with self.subTest(row=name):
                    counts = [sum(int(line.split("|")[-2]) for line in rows
                                  if line.startswith(f"| `{name}` | `real` | `{op}` |"))
                              for op in operations]
                    self.assertEqual(counts, totals)
                    prefix = f"| `{matrix}` | `{kernel}` | `{source}` |"
                    [profile] = [line for line in rows if line.startswith(prefix)]
                    values = profile.removeprefix(prefix).split("|")
                    self.assertEqual(int(values[0]), calls)
                    self.assertEqual([Fraction(cell) * calls for cell in values[1:8]], counts)
        [header] = [row for row in rows if row.startswith("| Matrix | Kernel |")]
        self.assertEqual([cell.strip() for cell in header.split("|")[5:12]],
                         [f"`real` `{op}`/call" for op in operations])

    def test_matrix_inversion_rows_use_current_names_and_measures(self):
        """Check both sizes and all five columns, including retired adapter guard estimates."""
        variants = ["hyperreal", "hyperreal-rational", "numerica128", "gmp_mpfr128", "symbolica"]
        listing = self.invoke("--list", "matrix_(ops|forms)/", mode="trace").stdout.splitlines()
        registered = [line.removesuffix(": benchmark") for line in listing if line.startswith("matrix_")]
        self.assertFalse(any("reciprocal" in name for name in registered))
        expected = []
        for start, op in enumerate(("mat3 inverse", "mat3 inverse_checked",
                                    "mat4 inverse", "mat4 inverse_checked"), 1):
            values = [10 * start + i for i in range(len(variants))]
            cells = []
            for variant, value in zip(variants, values, strict=True):
                active = not op.endswith("_checked") or variant in variants[:2]
                self.assertEqual(registered.count(f"matrix_ops/{variant}/{op}"), int(active))
                self.estimate(f"matrix_ops/{variant}_{op}", json.dumps({"median": {"point_estimate": value}}))
                cells.append(f"{value}.00 ns" if active else "-")
            cells = " | ".join(cells)
            expected.append(f"| `{op.replace('_', ' ')}` | {cells} |")
        self.invoke("--update-benchmarks-md")
        report = self.report.read_text()
        for row in expected:
            self.assertEqual(report.count(row), 1, row)
        self.assertNotRegex(report, r"mat[34] reciprocal")

    def test_api_measurements_match_registered_methods(self):
        """Route every live API ID to one cell and ignore malformed files in all other columns."""
        variants = ["hyperreal", "hyperreal-rational", "numerica128", "gmp_mpfr128", "symbolica"]
        groups = {"scalar_ops": ("Real", 40, 30), "vector_ops": ("Vector", 31, 22),
                  "matrix_ops": ("Matrix", 119, 27)}
        listing = self.invoke("--list", "^(scalar|vector|matrix)_ops/", mode="trace").stdout.splitlines()
        registered = [tuple(line.removesuffix(": benchmark").split("/")) for line in listing
                      if line.startswith(tuple(groups))]
        self.assertEqual(len(registered), len(set(registered)))
        for group, (_, native, external) in groups.items():
            for variant in variants:
                names = [op for g, v, op in registered if (g, v) == (group, variant)]
                with self.subTest(group=group, variant=variant):
                    if variant in variants[:2]:
                        self.assertEqual(len(names), native)
                        self.assertNotIn("is_zero", names)
                    else:
                        self.assertFalse([op for op in names if re.search(
                            r"checked|abort|bitxor|^zero_status$|^powi_negative_one$", op)])
                        self.assertEqual(len(names), external)
                        if group == "scalar_ops":
                            self.assertIn("is_zero", names)
                        if group == "vector_ops":
                            for size in (3, 4):
                                for method in ("dot_dense", "magnitude_dense", "normalize"):
                                    self.assertIn(f"vec{size} {method}", names)
        for variant in variants:
            for op in ("vec4 dot", "vec4 magnitude"):
                self.estimate(f"vector_ops/{variant}_{op}", "retired")
        refresh = self.invoke("--update-benchmarks-md", check=False)
        self.assertEqual(refresh.returncode, 0, refresh.stderr)
        self.assertFalse(self.report.exists())

        values = {key: i for i, key in enumerate(registered, 1)}
        expected = {}
        for group, op in sorted({(g, op) for g, _, op in registered}):
            cells = []
            for variant in variants:
                value = values.get((group, variant, op))
                contents = json.dumps({"median": {"point_estimate": value}}) if value else "unregistered"
                key = f"{group}/" + f"{variant}_{op}"[:64]
                self.estimate(key, contents)
                metadata = self.criterion / key / "new/benchmark.json"
                metadata.write_text(json.dumps({"full_id": f"{group}/{variant}/{op}"}))
                cells.append(f"{value}.00 ns" if value else "-")
            expected[group, op.replace("_", " ")] = cells
        self.invoke("--update-benchmarks-md")
        report = self.report.read_text()
        for group, (section, _, _) in groups.items():
            table = report.split(f"#### {section} API Operations\n")[1].split("\n###")[0]
            rows = [line.split("|") for line in table.splitlines() if line.startswith("| `")]
            actual = [(cols[1].strip(" `"), [v.strip() for v in cols[2:7]]) for cols in rows]
            if group == "scalar_ops":
                expected[group, "exp 128"] = ["-"] * 5
            self.assertCountEqual(actual, [(op, cells) for (g, op), cells in expected.items() if g == group])

    def test_truncated_estimate_requires_the_complete_criterion_id(self):
        """A shortened path alone cannot identify which operation produced the measurement."""
        op = "mat4 translated_diagonal_direction_transform_generic"
        full_id = f"matrix_ops/hyperreal-rational/{op}"
        key = "matrix_ops/hyperreal-rational_mat4 translated_diagonal_direction_transform_"
        self.estimate(key, '{"median":{"point_estimate":17}}')
        self.report.write_text("preserve")
        metadata = self.criterion / key / "new/benchmark.json"
        for data in (None, "{", "{}", json.dumps({"full_id": full_id.replace("generic", "other")})):
            with self.subTest(data=data):
                if data is not None:
                    metadata.write_text(data)
                result = self.invoke("--update-benchmarks-md", check=False)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(str(metadata), result.stderr)
                self.assertEqual(self.report.read_text(), "preserve")
        metadata.write_text(json.dumps({"full_id": full_id}))
        self.invoke("--update-benchmarks-md")
        self.assertIn(f"| `{op.replace('_', ' ')}` | - | 17.00 ns |", self.report.read_text())

    def test_untruncated_estimate_cannot_contradict_criterion_metadata(self):
        """A different full ID can normalize to exactly the same file name."""
        key = "scalar_trig/hyperreal_0.1_sin"
        self.estimate(key, '{"median":{"point_estimate":23}}')
        metadata = self.criterion / key / "new/benchmark.json"
        metadata.write_text(json.dumps({"full_id": "scalar_trig/hyperreal/0.1_sin"}))
        result = self.invoke("--update-benchmarks-md", check=False)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn(str(metadata), result.stderr)
        self.assertFalse(self.report.exists())
        metadata.write_text(json.dumps({"full_id": "scalar_trig/hyperreal/0.1/sin"}))
        self.invoke("--update-benchmarks-md")
        self.assertIn("| `sin 0.1` | 23.00 ns |", self.report.read_text())

    def test_batch_profiles_count_invocations_and_identify_checked_inversion(self):
        """Each four-vector batch makes one call. Compare event totals to an independent trace."""
        self.invoke("--dispatch-trace-only", "--trace-dispatch-filter",
                    "batch,affine_inverse,inverse_checked_affine,identity_direction_transform,"
                    "identity_point_transform,div_matrix_affine,affine_div_matrix", mode="trace")
        rows = (self.root / "dispatch_trace.md").read_text().splitlines()
        self.assertFalse(any(re.search(r"_public_assumed|identity_(point|direction)_transform_direct|"
                                       r"inverse_checked_affine|div_matrix_affine", r) for r in rows))
        for variant, source in (("hyperreal", "from-f64"), ("hyperreal-rational", "rational")):
            profiles = [r.split("|") for r in rows if r.startswith(("| `mat3`", "| `mat4`"))
                        and f"| `{source}` |" in r]
            for size in ("mat3", "mat4"):
                for op in ("affine_inverse_checked", "affine_div_matrix"):
                    name = f"matrix_ops/{variant}/{size} {op}"
                    self.assertTrue(any(r.startswith(f"| `{name}` |") for r in rows), name)
                    self.assertEqual(sum(cols[1].strip(" `") == size and cols[2].strip(" `") == op
                                         for cols in profiles), 1)
            batches = [cols for cols in profiles if "batch" in cols[2]]
            self.assertEqual(len(batches), 10)
            for cols in batches:
                name = f"matrix_ops/{variant}/{cols[1].strip(' `')} {cols[2].strip(' `')}"
                self.assertEqual(int(cols[4]), 1, name)
                calls = [r for r in rows if r.startswith(f"| `{name}` | `hyperlattice_matrix` | `method` |")
                         and ("`transform-vector-vec" in r or "`transform-signed-permutation" in r)]
                self.assertEqual([int(r.split("|")[-2]) for r in calls], [1], name)
                for index, operation in enumerate(("add", "sub", "mul", "div", "inverse",
                                                   "product_sum", "dot_product"), 5):
                    prefix = f"| `{name}` | `real` | `{operation}` |"
                    total = sum(int(r.split("|")[-2]) for r in rows if r.startswith(prefix))
                    self.assertEqual(Fraction(cols[index]), total, (name, operation))

    def test_shipped_catalog_refreshes_in_place(self):
        """The shipped markers enclose the historical tables and exclude both neighboring sections."""
        source = (ROOT / "crates/hyperlattice/benchmarks.md").read_bytes()
        begin, end = b"<!-- BEGIN mathbench -->", b"<!-- END mathbench -->"
        prefix, marked = source.split(begin)
        historical, suffix = marked.split(end)
        self.assertIn(b"<!-- END promoted_slow_offender_score -->", prefix)
        self.assertIn(b"### Borrowed API Operations", historical)
        self.assertIn(b"<!-- BEGIN COMPLETE BENCHMARK REPORT -->", suffix)
        self.report.write_bytes(source)
        self.estimate("scalar_ops/hyperreal_zero", '{"median":{"point_estimate":81}}')
        self.invoke("--update-benchmarks-md")
        fresh = self.report.read_bytes()
        self.assertTrue(fresh.startswith(prefix + begin) and fresh.endswith(end + suffix))
        self.assertEqual(fresh.count(b"## Benchmark Results\n"), 1)
        self.assertIn(b"| `zero` | 81.00 ns", fresh)

    def test_failed_and_empty_refresh_preserve_destination(self):
        """Missing or unrelated data, corrupt listed rows and malformed markers preserve the report."""
        original = b"notes with no trailing newline"
        self.report.write_bytes(original)
        self.estimate("other/operation", '{"median":{"point_estimate":99}}')
        self.invoke("--update-benchmarks-md")
        self.assertEqual(self.report.read_bytes(), original)
        self.estimate("scalar_ops/hyperreal_zero", '{"median":{"point_estimate":11}}')
        for data in ("{", "{}", '{"median":{"point_estimate":-1}}'):
            with self.subTest(data=data):
                self.estimate("scalar_ops/hyperreal_one", data)
                failed = self.invoke("--update-benchmarks-md", check=False)
                self.assertNotEqual(failed.returncode, 0)
                self.assertIn("hyperreal_one", failed.stderr)
                self.assertEqual(self.report.read_bytes(), original)
        self.estimate("scalar_ops/hyperreal_one", '{"median":{"point_estimate":0}}')
        self.invoke("--update-benchmarks-md")
        self.assertTrue(self.report.read_bytes().startswith(original + b"\n\n<!-- BEGIN mathbench -->"))
        damaged = original + b"\n<!-- BEGIN mathbench -->\n"
        self.report.write_bytes(damaged)
        failed = self.invoke("--update-benchmarks-md", check=False)
        self.assertNotEqual(failed.returncode, 0)
        self.assertIn("marker", failed.stderr)
        self.assertEqual(self.report.read_bytes(), damaged)

    def test_trace_filter_errors_and_metadata_gates(self):
        """Reject missing/empty filters and feature-disabled trace mode before touching reports."""
        for args in (["--trace-dispatch-filter"], ["--trace-dispatch-filter", "--bench"],
                     ["--trace-dispatch-filter=, ,"], ["--trace-dispatch-filter", ""]):
            with self.subTest(args=args):
                failed = self.invoke("--dispatch-trace-only", *args, mode="trace", check=False)
                self.assertNotEqual(failed.returncode, 0)
                self.assertIn("requires a nonempty substring", failed.stderr)
        failed = self.invoke("--write-dispatch-trace-md", check=False)
        self.assertNotEqual(failed.returncode, 0)
        self.assertIn("hyperreal-dispatch-trace", failed.stderr)
        for flag in ("--list", "--help", "--test"):
            self.invoke("--dispatch-trace-only", flag, mode="trace")
        self.assertFalse((self.root / "dispatch_trace.md").exists())

    @unittest.skipUnless(os.name == "posix", "requires Unix argv bytes and a custom argv[0]")
    def test_native_arguments_and_executable_name(self):
        """The executable name cannot select stored mode; invalid filter bytes yield a diagnostic."""
        run = subprocess.run(["--update-benchmarks-md", "--dispatch-trace-only"],
                             executable=self.binaries["timing"], cwd=self.root, env=self.env,
                             capture_output=True, check=False)
        self.assertNotEqual(run.returncode, 0)
        self.assertIn(b"hyperreal-dispatch-trace", run.stderr)
        for args in ([b"--trace-dispatch-filter=\xff"], ["--trace-dispatch-filter", b"\xff"]):
            failed = self.invoke("--dispatch-trace-only", *args, mode="trace", check=False)
            self.assertNotEqual(failed.returncode, 0)
            self.assertIn("requires UTF-8", failed.stderr)
        self.invoke("--update-benchmarks-md", b"\xff")

    @unittest.skipUnless(os.name == "posix", "POSIX trace process coordination")
    def test_overlapping_trace_requests(self):
        """Two independent reports must survive restricted Symbolica's single-instance limit."""
        name = "vector_ops/hyperreal/vec3 dot_sparse"

        def collect(index):
            """Read the summary and all dispatch paths from a distinct report directory."""
            root = self.root / str(index)
            root.mkdir()
            self.invoke("--dispatch-trace-only", "--trace-dispatch-filter", name,
                        mode="trace", root=root)
            return (root / "dispatch_trace.md").read_text()

        with ThreadPoolExecutor(max_workers=2) as workers:
            first, second = workers.map(collect, range(2))
        self.assertEqual(first, second)
        rows = [line for line in first.splitlines() if line.startswith("| `")]
        self.assertEqual({line.split("`")[1] for line in rows}, {name})
        self.assertIn(f"| `{name}` | `hyperlattice_vector` | `method` | `dot3` | 4 |", rows)

    def test_selected_trace_and_refused_publication(self):
        """Accept both filter spellings, report only the selected row and propagate write failures."""
        name = "vector_ops/hyperreal/vec3 dot_sparse"
        path = self.root / "dispatch_trace.md"
        self.invoke("--dispatch-trace-only", "--trace-dispatch-filter", name, mode="trace")
        report = path.read_text()
        rows = {line.split("`")[1] for line in report.splitlines() if line.startswith("| `")}
        self.assertEqual(rows, {name})
        failed = self.invoke("--dispatch-trace-only", "--trace-dispatch-filter=absent-row",
                             mode="trace", check=False)
        self.assertNotEqual(failed.returncode, 0)
        self.assertIn("no dispatch trace samples", failed.stderr)
        self.assertEqual(path.read_text(), report)
        path.unlink()
        path.mkdir()
        failed = self.invoke("--write-dispatch-trace-md", f"--trace-dispatch-filter={name}",
                             mode="trace", check=False)
        self.assertNotEqual(failed.returncode, 0)
        self.assertTrue(path.is_dir())


class RetainedInputs(unittest.TestCase):
    """Cross-check the committed promotions without regenerating timing observations."""

    seed_crates = ("hyperlattice", "hyperlimit", "hypersolve", "hypertri")
    """Crates using perf-atlas target/seed histories and rotation rules."""

    def test_lattice_probe_completion(self):
        """Exercise the sentinel assertions and both seed parities for every retained recipe."""
        with tempfile.TemporaryDirectory() as scratch:
            env = dict(os.environ, CRITERION_HOME=scratch, HYPERLATTICE_SKIP_BENCHMARK_REPORTS="",
                       HYPERLATTICE_RETAINED_FUZZ_CASES="10")
            command = ["cargo", "test", "--locked", "-p", "hyperlattice", "--bench"]
            output = subprocess.check_output([*command, "regression_sentinels", "--", "--test"],
                                             cwd=ROOT, env=env, text=True)
            self.assertEqual(output.count("Testing sentinel/"), 27)
            # Require a fresh replay so a metadata-only early return cannot pass.
            replay = "promoted_slow_offender_score/replay_promoted_100"
            subprocess.run([*command, "retained_fuzz", "--", "--bench", f"^{replay}$"],
                           cwd=ROOT, env=env, check=True)
            sample = json.loads(Path(scratch, replay, "new/sample.json").read_text())
            self.assertEqual(len(sample["iters"]), 10)
            self.assertTrue(all(count > 0 for count in sample["iters"]))

    def test_voxelis_historical_estimates(self):
        """Distinguish root fill from a full edit loop and check the mixed-unit LOD ratio."""
        docs = ROOT / "crates/hypervoxel/docs"
        tables = (docs / "benches-tables.md").read_text(encoding="utf-8")
        self.assertIn("| `fill` | 32³ | 8.9841 ns | 10.604 ns | 0.8472 |", tables.splitlines())
        self.assertIn("| `set_uniform` | 32³ | 5.1711 ms | 23.110 µs | 223.8 |", tables.splitlines())
        self.assertIn("| `set_uniform` | 64³ | 48.137 ms | 191.93 µs | 250.8 |", tables.splitlines())
        self.assertIn("| 64³ | 5 | 30.814 ns | 35010 |", tables.splitlines())
        subprocess.run(["python3", ROOT / "scripts/voxelis_benchmarks.py"], check=True)

    def test_voxelis_rejects_invalid_archive(self):
        """Refuse a duplicated label, a reversed interval or an omitted timing group."""
        report = runpy.run_path(str(ROOT / "scripts/voxelis_benchmarks.py"))
        raw = (report["DOCS"] / "benches-raw.md").read_text(encoding="utf-8")
        for reason, broken in [
            ("duplicate", raw.replace("voxtree_fill/8/batch", "voxtree_fill/8/single")),
            ("inconsistent", raw.replace("542.40 ps", "542.40 ns")),
            ("expected all", raw.replace("```accesslog", "```text", 1)),
        ]:
            with self.subTest(reason=reason), self.assertRaisesRegex(ValueError, reason):
                report["estimates"](broken)

    def roster(self, crate):
        """Verify the row format, identities and descending historical durations."""
        path = ROOT / "crates" / crate / "promoted_slow_offenders.txt"
        cases = set()
        names = set()
        previous = 2**128 - 1
        for line in path.read_text(encoding="utf-8").splitlines():
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            operation, source, nanos, name = line.split("\t")
            self.assertNotIn((operation, source), cases)
            self.assertNotIn(name, names)
            self.assertRegex(nanos, r"^[0-9]+$")
            self.assertLessEqual(int(nanos), previous)
            previous = int(nanos)
            cases.add((operation, source))
            names.add(name)
            yield operation, source, name
        self.assertEqual(len(cases), 100, crate)

    def test_retained_fuzz_names(self):
        """Each saved target must exist and its Criterion label must select the same seed."""
        for crate in self.seed_crates:
            with self.subTest(crate=crate):
                manifest = ROOT / "crates" / crate / "fuzz" / "Cargo.toml"
                targets = {row["name"] for row in tomllib.loads(manifest.read_text())["bin"]}
                for target, source, name in self.roster(crate):
                    self.assertIn(target, targets)
                    self.assertRegex(source, r"^seed\[[0-9]+\]$")
                    seed = int(source[5:-1])
                    self.assertLess(seed, 2**64)
                    self.assertEqual(name, f"{re.sub('[^a-zA-Z0-9_]', '_', target)}_seed_{seed}")

    def test_retained_history_policy(self):
        """The shared sampler can skip targets and leave some promotion slots vacant."""
        for crate in self.seed_crates:
            with self.subTest(crate=crate):
                root = ROOT / "crates" / crate
                history = (root / "slow_performers.txt").read_text(encoding="utf-8")
                promotions = (root / "promoted_slow_offenders.txt").read_text(encoding="utf-8")
                self.assertIn("target/seed pair", history.split("## Worst Performers")[0])
                policy = history.split("## Retention Policy", 1)[1]
                self.assertIn("round-robin", policy)
                self.assertIn("up to 100 replay cases", policy)
                self.assertIn("mean probe time", policy)
                self.assertIn("up to 100 eligible target/seed pairs", promotions.splitlines()[2])
                guide = (root / "fuzz/README.md").read_text(encoding="utf-8")
                retained = guide.split("## Retained performance", 1)[1].split("\n## ", 1)[0]
                self.assertNotIn("lexicase", (policy + retained).lower())

    def test_promoted_scores(self):
        """Check the wall-clock statistic, signed baseline delta and ranked replay identities."""
        for crate in (*self.seed_crates, "hyperreal"):
            with self.subTest(crate=crate):
                report = (ROOT / "crates" / crate / "benchmarks.md").read_text(encoding="utf-8")
                _, tail = report.split("<!-- BEGIN promoted_slow_offender_score -->")
                score, _ = tail.split("<!-- END promoted_slow_offender_score -->")
                self.assertIn("arithmetic mean of the fastest of five wall-clock probes", score)
                self.assertIn("promoted cases can change", score)
                self.assertNotIn("lexicase", score.lower())
                self.assertIn("| Change in delta |", score)
                metrics = {}
                for field in ("score", "previous_score", "score_delta"):
                    values = re.findall(rf"<!-- promoted_slow_{field}_nanos: (-?\d+) -->", score)
                    self.assertEqual(len(values), 1, field)
                    metrics[field] = int(values[0])
                self.assertEqual(metrics["score"] - metrics["previous_score"], metrics["score_delta"])
                cases = {(target, source) for target, source, _ in self.roster(crate)}
                self.assertIn(f"| Cases scored | {len(cases)} |", score)
                ranked = re.findall(r"^\| (\d+) \| [^|]+ \| `([^`]+)` \| `([^`]+)` \|$", score, re.M)
                self.assertEqual([int(row[0]) for row in ranked], list(range(1, 11)))
                for _, target, source in ranked:
                    self.assertIn((target, source), cases)
                    cases.remove((target, source))

    def test_promoted_scalar_inputs(self):
        """Recover the exact bounded rational and operation from each Hyperreal seed."""
        # The historical logarithm key denotes ln(x² + 1).
        operations = {4: "sin", 5: "cos", 6: "tan", 7: "ln_abs_plus_one", 9: "atan"}
        for operation, source, name in self.roster("hyperreal"):
            self.assertRegex(source, r"^generated\[[0-9]+\] ")
            prefix, value = source.split(" ", 1)
            seed = int(prefix[10:-1])
            self.assertLess(seed, 2**64)
            op = operations[seed % 15]
            self.assertEqual(operation, f"generated_{op}_p96", source)
            expected = Fraction((73 * seed % 2**64) % 1999 - 999,
                                (97 * seed % 2**64) % 997 + 1)
            whole, rest = divmod(abs(expected), 1)
            magnitude = f"{whole} {rest}" if whole and rest else str(abs(expected))
            self.assertEqual(value, ("-" if expected < 0 else "") + magnitude, source)
            label = value.replace("-", "neg_").replace(" ", "_").replace("/", "_")
            self.assertEqual(name, f"{op.split('_')[0]}_generated_{seed}_{label}_p96")


class SpatialRecords(unittest.TestCase):
    """Keep smoke processes distinct from the archived five-trial time series."""

    def check_rows(self, text, operations, trials, count):
        """Check the complete measured work in order, leaving timings machine-specific."""
        rows = csv.reader(text.splitlines())
        self.assertEqual(next(rows), ["operation", "trial", "iterations", "elapsed_ns",
                                      "completed", "certainty"])
        actual = []
        for operation, trial, iterations, nanos, completed, certainty in rows:
            self.assertGreater(int(nanos), 0)
            actual.append((operation, trial, iterations, completed, certainty))
        self.assertEqual(actual, [(operation, str(trial), str(count), str(count), "Exact")
                                  for trial in range(trials) for operation in operations])

    def test_spatial_completion(self):
        """Match the command, named workflow and exact receipt for each retained probe."""
        root = ROOT / "crates/hyperspatial/benchmarks"
        for stem, bench, operations, series in [
            ("smoke", "forward_local", ["prepare", "forward_local_display"], "forward-local"),
            ("inverse", "inverse", ["inverse_receipt_display"], "inverse"),
            ("mercator", "mercator", ["mercator_inverse_local_display"], None),
            ("isometric", "inverse_isometric", ["inverse_isometric_ecef_local"], None),
        ]:
            with self.subTest(probe=stem):
                record = json.loads((root / f"2026-10-18-{stem}-resources.json").read_text())
                executable, flag = record["command"]
                self.assertEqual(flag, "--test")
                self.assertEqual(Path(executable).name.rsplit("-", 1)[0], bench)
                self.check_rows(record["stdout"], operations, 1, 1)
                if series:
                    self.check_rows((root / f"2026-10-18-{series}.csv").read_text(),
                                    operations, 5, 100)


class PrismExchange(unittest.TestCase):
    """Keep the exact export and unsupported representation costs independently identifiable."""

    def test_covering_cut_outcomes(self):
        """Run the benchmark and check the classification of both covering-cut rows."""
        run = subprocess.run(["cargo", "test", "--locked", "-p", "hyperbrep-io",
                              "--bench", "prism_exchange"], cwd=ROOT, stdout=subprocess.PIPE,
                             text=True, check=True)
        rows = [json.loads(line) for line in run.stdout.splitlines() if line.startswith("{")]
        self.assertEqual([(row["case"], row["outcome"]) for row in rows if "covering" in row["case"]],
                         [("prism_exchange/encodable_covering_cuts", "certified"),
                          ("prism_exchange/irrational_covering_cut", "unsupported representation")])


class ArrangementProbe(unittest.TestCase):
    """Exercise fixture identity through the example's command-line entry point."""

    def test_custom_symbolic_depth_survives_reporting(self):
        """The generic symbolic generator label loses the requested depth of two."""
        selector = "deep_symbolic_translated_boxes_2"
        run = subprocess.run(
            ["cargo", "run", "--quiet", "--locked", "-p", "hypermesh",
             "--example", "competitive_arrangement_probe", "--", selector,
             "intersection", "strict", "1"],
            cwd=ROOT, check=True, capture_output=True, text=True,
        )
        fields = dict(field.split("=", 1) for field in run.stdout.splitlines()[0].split())
        self.assertEqual(fields["fixture"], selector)
        self.assertEqual(fields["certainty"], "Certified")
        self.assertEqual((fields["vertices"], fields["triangles"]), ("8", "[12]"))


if __name__ == "__main__":
    unittest.main()
