#!/usr/bin/env python3
"""Execute exact interval conformance clients in a real WebAssembly runtime.

Requires Python, Node with WebAssembly BigInt support, the selected Rust WASM
target, and Binaryen's wasm-as and wasm-dis. All generated artifacts stay in --output.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "crates/hyperinterval/conformance"))
from wasi_libtest import completed, listed_names


def forbidden_operations(assembly, *, imports, memory_growth):
    """Find numeric opcodes and selected module restrictions in folded wasm-dis output."""
    # wasm-dis emits folded instructions. Skip quoted names and data, which
    # can themselves contain text that looks like an instruction.
    tokens = re.finditer(r'"(?:\\.|[^"\\])*"|;;[^\n]*|\((import|memory\.grow)(?=[\s)])|\(([if]\d+(?:x\d+)?)\.([a-z][a-z0-9_]*)(?=[\s)])', assembly)
    forbidden = set()
    for token in tokens:
        restriction, shape, operation = token.groups()
        if (restriction == "import" and imports) or (restriction == "memory.grow" and memory_growth):
            forbidden.add(restriction)
        if shape is None:
            continue
        opcode = f"{shape}.{operation}"
        if opcode in {"i32.reinterpret_f32", "i64.reinterpret_f64", "f32.reinterpret_i32", "f64.reinterpret_i64"}:
            continue
        if shape in {"f32x4", "f64x2"} and operation in {"extract_lane", "replace_lane", "splat"}:
            continue  # Transfer bits between same-width lanes and scalars.
        if shape.startswith("f") or re.search(r"_f\d+(?:x\d+)?(?:_|$)", operation):
            forbidden.add(opcode)
    return sorted(forbidden)


def floating_operations(assembly):
    """List floating opcodes other than admitted bit transfers, independently of imports and growth."""
    return forbidden_operations(assembly, imports=False, memory_growth=False)


def lattice_count(log, listing, transcript, required):
    """Match each Cargo harness with its own guest inventory, including empty harnesses."""
    suites = []
    start = 0
    for end in re.finditer(r"^\d+ tests?, 0 benchmarks\n", listing, re.MULTILINE):
        suites.append(listed_names(listing[start:end.end()], log))
        start = end.end()
    if not suites or listing[start:].strip():
        raise SystemExit(f"Incomplete guest inventory in {log}")
    # Cargo concatenates libtest stdout in executable order. Names may repeat
    # between harnesses. A wholly gated target can have zero registrations.
    runs = re.split(r"(?=^running \d+ tests?$)", transcript, flags=re.MULTILINE)
    if runs[0].strip() or len(runs) != len(suites) + 1:
        raise SystemExit(f"Unexpected number of guest test runs in {log}")
    for index, (names, output) in enumerate(zip(suites, runs[1:]), 1):
        if not completed(output, names):
            raise SystemExit(f"Incomplete guest test run {index} in {log}")
    missing = required.difference(*suites)
    if missing:
        raise SystemExit(f"Missing required guest tests in {log}: {sorted(missing)}")
    count = sum(map(len, suites))
    if not count:
        raise SystemExit(f"No passing guest tests in {log}")
    return count


def check_lattice_replay(log, transcript, case, wires):
    """Require one completed child with exactly one in-test receipt per authored source."""
    if not completed(transcript, {case}):
        raise SystemExit(f"Incomplete lattice replay in {log}")
    prefix = f"test {case} ... "
    marker = "HYPERINTERVAL_REPLAYED "
    expected = sorted(f"{marker}{case} {key}={value}" for key, value in wires.items())
    body = transcript.split(prefix, 1)[1].split("\ntest result:", 1)[0].strip().splitlines()
    if (not wires or body[-1:] != ["ok"] or sorted(body[:-1]) != expected
            or transcript.count(marker) != len(expected)):
        raise SystemExit(f"Invalid lattice replay receipts in {log}")


def lattice_replays():
    """Supply the child branches with the original raw numerators and IEEE bits."""
    # The half-grid parameter is 1/2. Alternating 1/2 and 2 ends at 1/4 after 33 maps.
    def scale(n):
        """Encode a one-dimensional linear coefficient n/2 and zero translation."""
        return [[[[n, n]]], [[0, 0]]]

    fixed = "fixed,serde"
    yield "affine_replay", fixed, "fresh_process_replay_retains_off_grid_point_and_next_operation", {
        "HYPERLATTICE_AFFINE_REPLAY": [[[1, 1]], scale(1)],
    }
    yield "affine_chain_replay", fixed, "fresh_process_runtime_replay_preserves_off_grid_and_restriction", {
        "HYPERLATTICE_AFFINE_CHAIN_REPLAY": [[[1, 1]], [scale(1 if i % 2 == 0 else 4) for i in range(33)]],
    }
    yield "norm_replay", fixed, "fresh_process_replay_recomputes_and_consumes_ranges", {
        "HYPERLATTICE_NORM_REPLAY": [[[-64, -64], [16, 32]], [[-16, 16], [-48, -48]]],
    }
    maximum = 2**63 - 1
    full = [-2**63, maximum]
    one = 0x3ff0000000000000
    for mode, backend in [("qualified", "float-enclosure-wasip1"), ("unqualified", "float-enclosure")]:
        features = f"{fixed},{backend}"
        yield f"{mode}_centered_replay", features, "authored_definition_replays_in_fresh_process", {
            "HYPERLATTICE_AUTHORED_CENTER_RADIUS": [[[maximum, maximum], [-3, -3]], [[1, 1], [2, 2]]],
            "HYPERLATTICE_AUTHORED_CENTER_RADIUS_FLOAT": [[[[one, one], [1, 1]]], [[[1, 1], [1, 1]]]],
        }
        yield f"{mode}_width_replay", features, "fresh_process_replay_preserves_exact_widths_and_selection", {
            "HYPERLATTICE_WIDTH_REPLAY": [[-1, 1], full],
            "HYPERLATTICE_FLOAT_WIDTH_REPLAY": [[2, one], [1, one]],
        }
        yield f"{mode}_midpoint_radius_replay", f"{features},dyadic", "retained_halves_replay_in_a_fresh_process", {
            "HYPERLATTICE_MIDPOINT_RADIUS_REPLAY": [[0, 1], full],
            "HYPERLATTICE_MIDPOINT_RADIUS_FLOAT": [[[0, 1], [0xffefffffffffffff, 0x7fefffffffffffff]]],
            # BigInt stores a sign and little-endian u32 digits for each mantissa.
            "HYPERLATTICE_MIDPOINT_RADIUS_DYADIC": [[[1, [1]], [1, [2]], -2**31]],
        }


def required_lattice_cases(midpoint_replay):
    """Name the witnesses that must be present even when listing and execution agree."""
    affine_cases = {"exhaustive_strict_float_affine_chains", "float_runtime_words",
                    "exact_subnormal_definitions_survive_projection_underflow"}
    reduction_cases = {"float_norms_measures_and_margins", "ieee_subnormals_and_nonrepresentable_sums_remain_enclosed",
                       "float_widths_and_ties", "float_decomposition_and_reconstruction",
                       "subnormal_tails_and_boundary_margins_are_not_rounded_to_proofs"}
    layout_cases = {"all_families_and_dimensions", "ieee_bits_subnormals_rounding_and_overflow"}
    centered_cases = {"ieee_oracles_and_extremes", "ieee_sources_and_cancelled_overflow",
                      "primitive_authored_forms_allocate_nothing"}
    allocation_case = "primitive_construction_composition_and_errors_do_not_allocate"
    cartesian = {"exhaustive_strict_float_exact_oracles", "rectangular_ieee_products"}
    return {
        "qualified_midpoint_replay": {midpoint_replay}, "unqualified_midpoint_replay": {midpoint_replay},
        "arithmetic": affine_cases | reduction_cases | centered_cases | cartesian | {
            allocation_case, "translated_unit_projects_with_one_copy", "shared_budget_copies_exhaustion_and_retry",
            "ordered_relations_stop_before_unaffordable_lanes", "allocation_requests_and_reset",
        },
        "unqualified_centered": centered_cases,
        "unqualified_allocation": {allocation_case},
        "qualified_layout": layout_cases, "unqualified_layout": layout_cases,
        "qualified_layout_abi": {"tests::qualification_and_wrapped_seed"},
        "unqualified_layout_abi": {"tests::qualification_and_wrapped_seed"},
        "unqualified_affine": affine_cases, "unqualified_reductions": reduction_cases,
        "unqualified_cartesian": cartesian,
        "replay": {"arbitrary_dimensions_and_output_replay", "malformed_replay_and_empty_canonicalization",
                   "unit_and_empty_products_have_distinct_replays", "receiving_scale_controls_the_replayed_product"},
        "shape_replay": {"rectangular_replay_and_action", "retained_shape_inputs"},
    }


def main():
    """Build the linked clients and record completed runtime, codegen and guest checks."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--toolchain", default="stable")
    parser.add_argument("--target", choices=("wasm32-unknown-unknown", "wasm32-wasip1"), default="wasm32-unknown-unknown")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    root = ROOT
    client = root / "crates/hyperinterval/conformance/wasm-float"
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    env = os.environ | {"CARGO_TARGET_DIR": str(output / "target"), "CARGO_TERM_COLOR": "never"}
    target = args.target
    runtime = ["--wasi-p1"] if target == "wasm32-wasip1" else []
    ieee = ["--features", "float-enclosure-wasip1"] if runtime else []
    commands = []

    def run(name, command, *, timeout=900, incremental=None):
        """Write separate output streams and record the exit status before accepting a step."""
        start = time.monotonic()
        settings = {} if incremental is None else {"CARGO_INCREMENTAL": str(incremental)}
        with (output / f"{name}.log").open("w") as log, (output / f"{name}.stderr.log").open("w") as errors:
            result = subprocess.run(command, cwd=root, env=env | settings, stdout=log, stderr=errors, timeout=timeout)
        commands.append({"name": name, "command": command, **settings, "exit_code": result.returncode, "seconds": time.monotonic() - start})
        (output / "commands.json").write_text(json.dumps(commands, indent=2) + "\n")
        if result.returncode:
            raise SystemExit(f"{name} failed; see {output / (name + '.log')} and its .stderr.log")

    run("compiler", ["rustc", f"+{args.toolchain}", "-vV"])
    def assemble_control(name, *features):
        """Return folded Binaryen text for the assembled control, using the release disassembler."""
        binary = output / f"{name}.wasm"
        text = output / f"{name}.wat"
        run(f"assemble-{name}", ["wasm-as", *features, str(client / f"{name}.wat"), "-o", str(binary)])
        run(f"disassemble-{name}", ["wasm-dis", str(binary), "-o", str(text)])
        return text.read_text()

    control = assemble_control("codegen-control", "--enable-simd", "--enable-relaxed-simd")
    detected = forbidden_operations(control, imports=True, memory_growth=True)
    expected = ["f32.add", "f32x4.add", "f64x2.convert_low_i32x4_s", "f64x2.relaxed_madd",
                "i32x4.relaxed_trunc_f32x4_s", "i32x4.trunc_sat_f64x2_s_zero"]
    if detected != expected:
        raise SystemExit(f"Unexpected operations in the codegen control: {detected}")
    control = assemble_control("codegen-memory-control")
    if (forbidden_operations(control, imports=True, memory_growth=False) != ["import"]
            or forbidden_operations(control, imports=False, memory_growth=True) != ["memory.grow"]
            or floating_operations(control)):
        raise SystemExit("The codegen control must distinguish imports and memory growth")
    run("oracle", ["python3", str(client / "oracle.py"), str(output / "corpus.json")])
    build = ["cargo", f"+{args.toolchain}", "build", "--locked", "--release", "--manifest-path", str(client / "Cargo.toml"), "--target", target, *ieee]
    artifact = output / "target" / target / "release/interval_float_wasm_conformance.wasm"

    def check_module(suffix, incremental):
        """Check the same operation corpus and instruction restrictions under both codegen partitions."""
        run("build" + suffix, build, incremental=incremental)
        module = output / f"interval_float{suffix}.wasm"
        text = output / f"module{suffix}.wat"
        shutil.copyfile(artifact, module)
        run("execute" + suffix, ["node", str(client / "check.mjs"), str(module), str(output / "corpus.json"), *runtime])
        run("disassemble" + suffix, ["wasm-dis", str(module), "-o", str(text)])
        forbidden = forbidden_operations(text.read_text(), imports=True, memory_growth=True)
        if forbidden:
            raise SystemExit(f"Unexpected arithmetic, allocation/import path in {module.name}: {forbidden}")
        return module, forbidden

    # Out-of-line copies of F64Enclosure::bounds previously introduced f64.load/store
    # only with incremental code generation. Keep both linked artifacts for inspection.
    incremental_binary, incremental_forbidden = check_module("-incremental", 1)
    binary, forbidden = check_module("", 0)
    run("lint", ["cargo", f"+{args.toolchain}", "clippy", "--locked", "--manifest-path", str(client / "Cargo.toml"), "--target", target, *ieee, "--", "-D", "warnings"])
    run("guest-stack", ["node", str(client / "stack.mjs"), str(binary), str(output / "module.wat"), str(output / "corpus.json")])
    run("dependencies", ["cargo", f"+{args.toolchain}", "tree", "--locked", "--manifest-path", str(client / "Cargo.toml"), "--edges", "normal", "--prefix", "none", "--target", target, *ieee])
    dependencies = (output / "dependencies.log").read_text().splitlines()
    expected = ["interval-float-wasm-conformance", "hyperinterval"]
    if target == "wasm32-wasip1":
        expected.append("target-tuple")
    if [line.split()[0] for line in dependencies] != expected:
        raise SystemExit(f"Unexpected dependency closure: {dependencies}")
    lattice_manifest = root / "crates/hyperlattice-interval/conformance/primitive-layouts/wasm/Cargo.toml"
    run("lattice-build", ["cargo", f"+{args.toolchain}", "build", "--locked", "--release", "--manifest-path", str(lattice_manifest), "--target", target, *ieee])
    run("lattice-lint", ["cargo", f"+{args.toolchain}", "clippy", "--locked", "--manifest-path", str(lattice_manifest), "--target", target, *ieee, "--", "-D", "warnings"])
    lattice_binary = output / "interval_layout.wasm"
    shutil.copyfile(output / "target" / target / "release/interval_layout_wasm.wasm", lattice_binary)
    run("lattice-execute", ["node", str(client / "check.mjs"), str(lattice_binary), str(output / "corpus.json"), "--lattice", *runtime])
    fixed = root / "crates/hyperlattice-interval/conformance/fixed-wasm"
    fixed_options = ["--locked", "--manifest-path", str(fixed / "Cargo.toml"), "--target", target]
    run("fixed-lattice-build", ["cargo", f"+{args.toolchain}", "build", "--release", *fixed_options])
    run("fixed-lattice-lint", ["cargo", f"+{args.toolchain}", "clippy", *fixed_options, "--", "-D", "warnings"])
    fixed_binary = output / "interval_fixed_lattice.wasm"
    shutil.copyfile(output / "target" / target / "release/interval_fixed_lattice_wasm.wasm", fixed_binary)
    fixed_wat = output / "fixed-lattice.wat"
    run("fixed-lattice-disassemble", ["wasm-dis", str(fixed_binary), "-o", str(fixed_wat)])
    fixed_assembly = fixed_wat.read_text()
    if forbidden_operations(fixed_assembly, imports=False, memory_growth=True):
        raise SystemExit("Unexpected floating arithmetic or memory growth in fixed lattice client")
    run("fixed-lattice-execute", ["node", str(fixed / "check.mjs"), str(fixed_binary)], timeout=60)
    # Keep the centered client's default IEEE gate on both targets. Its
    # qualification probe must see unqualified ingress on Preview 1.
    centered = fixed.parent / "centered-wasm"
    centered_options = ["--locked", "--manifest-path", str(centered / "Cargo.toml"), "--target", target]
    run("centered-build", ["cargo", f"+{args.toolchain}", "build", "--release", *centered_options])
    run("centered-lint", ["cargo", f"+{args.toolchain}", "clippy", *centered_options, "--", "-D", "warnings"])
    centered_binary = output / "centered_interval.wasm"
    shutil.copyfile(output / "target" / target / "release/centered_interval_wasm.wasm", centered_binary)
    run("centered-execute", ["node", str(centered / "check.mjs"), str(centered_binary), *runtime], timeout=60)
    dyadic_manifest = root / "crates/hyperinterval/conformance/wasm-dyadic/Cargo.toml"
    run("dyadic-build", ["cargo", f"+{args.toolchain}", "build", "--locked", "--release", "--manifest-path", str(dyadic_manifest), "--target", target, *ieee])
    run("dyadic-lint", ["cargo", f"+{args.toolchain}", "clippy", "--locked", "--manifest-path", str(dyadic_manifest), "--target", target, *ieee, "--", "-D", "warnings"])
    dyadic_binary = output / "interval_dyadic.wasm"
    shutil.copyfile(output / "target" / target / "release/interval_dyadic_wasm_conformance.wasm", dyadic_binary)
    run("dyadic-execute", ["node", str(client / "check.mjs"), str(dyadic_binary), str(output / "corpus.json"), "--egress", *runtime])
    run("dyadic-disassemble", ["wasm-dis", str(dyadic_binary), "-o", str(output / "dyadic.wat")])
    dyadic_assembly = (output / "dyadic.wat").read_text()
    dyadic_floating = forbidden_operations(dyadic_assembly, imports=not runtime, memory_growth=False)
    if dyadic_floating:
        raise SystemExit(f"Unexpected dyadic floating arithmetic or imports: {dyadic_floating}")
    report = json.loads((output / "execute.log").read_text())
    report.update({"toolchain": args.toolchain, "target": target, "codegen_control": detected,
                   "binary_bytes": binary.stat().st_size,
                   "binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
                   "corpus_sha256": hashlib.sha256((output / "corpus.json").read_bytes()).hexdigest(),
                   "incremental_binary_sha256": hashlib.sha256(incremental_binary.read_bytes()).hexdigest(),
                   "incremental_binary_bytes": incremental_binary.stat().st_size,
                   "incremental_floating_arithmetic": incremental_forbidden,
                   "floating_arithmetic": forbidden, "memory_grow": False,
                   "no_allocator_consumer": True, "dependencies": dependencies,
                   "guest_stack": json.loads((output / "guest-stack.log").read_text()),
                   "lattice": json.loads((output / "lattice-execute.log").read_text()),
                   "lattice_binary_sha256": hashlib.sha256(lattice_binary.read_bytes()).hexdigest(),
                   "fixed_lattice": json.loads((output / "fixed-lattice-execute.log").read_text()),
                   "fixed_lattice_binary_sha256": hashlib.sha256(fixed_binary.read_bytes()).hexdigest(),
                   "centered": json.loads((output / "centered-execute.log").read_text()),
                   "centered_binary_sha256": hashlib.sha256(centered_binary.read_bytes()).hexdigest(),
                   "dyadic": json.loads((output / "dyadic-execute.log").read_text()),
                   "dyadic_binary_sha256": hashlib.sha256(dyadic_binary.read_bytes()).hexdigest(),
                   "dyadic_floating_arithmetic": dyadic_floating})
    bridge = client.parent / "wasm-real-bridge"
    manifest = bridge / "Cargo.toml"
    run("real-bridge-metadata", ["cargo", f"+{args.toolchain}", "metadata", "--locked", "--no-deps",
                                 "--format-version", "1", "--manifest-path", str(manifest)])
    metadata = json.loads((output / "real-bridge-metadata.log").read_text())
    required = metadata["packages"][0]["rust_version"]
    release = re.search(r"^release: (\d+\.\d+\.\d+)", (output / "compiler.log").read_text(), re.MULTILINE)
    if release is None:
        raise SystemExit("Missing rustc release in compiler.log")
    bridge_report = {"rustc": release[1], "rust_version": required, "executed": False}
    if tuple(map(int, release[1].split("."))) >= tuple(map(int, required.split("."))):
        options = ["--locked", "--manifest-path", str(manifest), "--target", target]
        run("real-bridge-build", ["cargo", f"+{args.toolchain}", "build", "--release", *options])
        run("real-bridge-lint", ["cargo", f"+{args.toolchain}", "clippy", *options, "--", "-D", "warnings"])
        binary_path = output / "interval_real_bridge.wasm"
        shutil.copyfile(output / "target" / target / "release/interval_real_bridge_wasm_conformance.wasm", binary_path)
        run("real-bridge-execute", ["node", str(bridge / "check.mjs"), str(binary_path), *runtime])
        bridge_report.update(json.loads((output / "real-bridge-execute.log").read_text()))
        bridge_report.update(executed=True, binary_sha256=hashlib.sha256(binary_path.read_bytes()).hexdigest())
    report["real_bridge"] = bridge_report
    if runtime:
        runner = root / "crates/hyperlattice-interval/conformance/run-wasi-test.mjs"
        test_command = ["cargo", f"+{args.toolchain}", "test", "--locked", "--release",
                        "--no-default-features", "--target", target]

        def guest_runner(*options):
            """Construct the Cargo runner argument with only the declared guest environment."""
            return ["--config", f"target.{target}.runner={json.dumps(['node', str(runner), *options])}"]

        passed = {}
        midpoint_replay = "binary64_replay_checks_the_receiving_environment"
        lattice_package = ["-p", "hyperlattice-interval"]
        layout_package = ["--manifest-path", str(root / "crates/hyperlattice-interval/conformance/primitive-layouts/Cargo.toml")]
        layout_guest = ["--manifest-path", str(lattice_manifest)]
        required = required_lattice_cases(midpoint_replay)
        for name, package, features, selection in [
            ("arithmetic", lattice_package, "fixed,dyadic,float-enclosure-wasip1", ["--lib", "--tests"]),
            ("unqualified_cartesian", lattice_package, "float-enclosure", ["--test", "cartesian"]),
            ("unqualified_allocation", lattice_package, "fixed,float-enclosure", ["--test", "no_alloc"]),
            ("unqualified_centered", lattice_package, "fixed,float-enclosure",
             ["--test", "centered", "--test", "centered_affine", "--test", "centered_no_alloc"]),
            ("unqualified_affine", lattice_package, "float-enclosure", ["--test", "affine", "--test", "affine_chain"]),
            ("unqualified_reductions", lattice_package, "float-enclosure",
             ["--test", "norms", "--test", "widths", "--test", "midpoint_radius", "--test", "contraction"]),
            ("replay", lattice_package, "fixed,serde", ["--test", "replay"]),
            ("qualified_midpoint_replay", lattice_package, "fixed,serde,float-enclosure-wasip1", ["--test", "midpoint_radius_replay", midpoint_replay]),
            ("unqualified_midpoint_replay", lattice_package, "fixed,serde,float-enclosure", ["--test", "midpoint_radius_replay", midpoint_replay]),
            ("shape_replay", lattice_package, "fixed,serde", ["--test", "shape_replay"]),
            ("qualified_layout", layout_package, "float-enclosure-wasip1", ["--lib", "--test", "layouts"]),
            ("unqualified_layout", layout_package, "", ["--lib", "--test", "layouts"]),
            ("qualified_layout_abi", layout_guest, "float-enclosure-wasip1", ["--lib"]),
            ("unqualified_layout_abi", layout_guest, "", ["--lib"]),
        ]:
            log = f"wasi-lattice-{name}"
            options = ["--env", "EXPECTED_LAYOUT_MASK", "0" if features else "3"] if package == layout_guest else []
            command = [*test_command, *guest_runner(*options), *package, "--features", features, *selection, "--"]
            run(log + "-list", [*command, "--list"])
            # A guest panic can trap before libtest flushes its captured diagnostics.
            run(log, [*command, "--test-threads=1", "--nocapture"])
            passed[name] = lattice_count(log, (output / f"{log}-list.log").read_text(),
                                         (output / f"{log}.log").read_text(), required[name])
        for name, features, case, payloads in lattice_replays():
            suite = name.removeprefix("qualified_").removeprefix("unqualified_")
            wires = {key: json.dumps(value, separators=(",", ":")) for key, value in payloads.items()}
            options = [arg for key, value in wires.items() for arg in ("--env", key, value)]
            log = f"wasi-lattice-{name.replace('_', '-')}"
            run(log, [*test_command, *guest_runner(*options), *lattice_package, "--features", features,
                      "--test", suite, "--", "--exact", case, "--test-threads=1", "--nocapture"])
            transcript = (output / f"{log}.log").read_text()
            check_lattice_replay(log, transcript, case, wires)
            passed[name] = 1
        report["lattice_guest_tests"] = passed
        print(f"WASI Preview 1 lattice tests: {sum(passed.values())} passed")
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"WASM {args.toolchain}: {report['cases']} arithmetic cases passed; {report['binary_bytes']} bytes; no floating arithmetic or allocator")
    print(f"Fixed lattice: {report['fixed_lattice']['calls']} calls passed in two fresh instances")


if __name__ == "__main__":
    main()
