# Alumina differential client

`alumina_q30.rs` compares Hyperinterval results with the Alumina FOC checkout
passed to the runner. For a differential test against the independent Q30
implementation, use firmware revision
`cb92f80c08ba13cb732dd2a3a4ad63ccdee5e1cd`. Its successor
`953ed4b7e8059288abe5146cfd68400f0961587e` delegates interval arithmetic to
Hyperinterval. Running against that successor exercises the firmware adapter.

The client checks 20,736 endpoint quadruples, 100,000 deterministic cases
and 81 extreme i64 ratios. It requires matching bounds and mapped typed
errors. Hyperinterval's owner tests supply independent arithmetic expectations.

Run from the repository root:

```sh
python3 crates/hyperinterval/scripts/alumina_conformance.py \
  --firmware ../alumina-firmware --output /tmp/interval-alumina
```

Use a new or empty output directory. The runner creates a separate
development workspace there. Firmware is not a production or normal dev dependency of the
published Hyperinterval package. The explicit output directory retains the
manifest, lockfile and log for evidence. By default the client uses Rust 1.88.
The runner requires successful reports for all three named comparisons.
`result.json` records the firmware HEAD at startup, the test command, the
last command and its exit code, any validation error and the runner status.
Keep the firmware checkout stable. A commit ID alone cannot describe local
edits or establish that the implementations are independent.

Add `--clock` for firmware with the inverse clock API. This runs the Q30
comparisons and four additional tests in `alumina_clock.rs`. They check
outward rounding against exact products, uncertainty rejection and retry,
and the representable time domain. With 100 ppm drift, two decoded
heartbeats constrain opposite ends of the offset interval. The test checks
both inverse edges against exact products, retries at the required radius
and rejects a stale estimate. The runner records the SHA-256 of
`crates/alumina-clock/src/lib.rs` at startup in `firmware_clock_sha256` so
an uncommitted patch can be distinguished from the same HEAD. Both suites
must pass before sampling. The [clock audit](../../../docs/research/firmware-clock-interval-audit.md#inverse-clock-regression)
includes a failing revision, the tested firmware branch and the patch
with its regression tests.
When firmware depends on a sibling `csgrs`, run the client from that same
checkout. Two paths to Hyperinterval can collide in the generated lockfile.

Add `--bench` to collect 30 paired alternating samples for five Q30 operations,
with exact output checks and separate warmup. The probe measures out-of-line
calls on four successful input cases, including construction and materialized
endpoints. It is not a full FOC, embedded-cycle or HIL benchmark. Raw samples
stay in the chosen output directory; do not compare a successful row with an
overflow/invalid row. The runner reuses the generated lockfile for the
probe. It checks all 300 rows in order, including alternating backends,
positive elapsed nanoseconds and 65,536 operations per row. It derives
each expected checksum independently from exact fractions for the four
fixtures, including outward rounding onto the Q2.30 grid. This detects a
consistently wrong sum across both backends. Checksums can collide, so
the endpoint comparisons remain necessary. Failed runs can leave partial evidence.
Check the runner status before using the samples.

### Fixed-point Cartesian images

The interval WASM runner builds the standalone fixed-point Hyperlattice
client. It checks the affine, norm, width, midpoint/radius and contraction
exports in two fresh instances. The affine-chain oracle follows all four
source corners through each step. The two instances visit the signed 32-bit
extremes and every integer from −1,024 through 1,024 in ascending then
descending order. Each input exercises six single-argument exports and
36 chain depths (0 through 33, 255 and the unsigned 32-bit maximum).
The driver checks each export and its arguments against its position
before calling the guest and requires all 172,284 results. The runner
limits this process to 60 seconds because a guest assertion failure can
spin indefinitely. See the per-client results under
`fixed_lattice` in the runner's `report.json`.

The separate `centered` client checks whole-unit vectors at both signed
widths, both rows of a diagonal matrix action and a translated half-scale
image. Two fresh instances traverse the same 13 centers and 13 radii
per width in opposite orders. The BigInt oracle checks status before
both endpoints, including valid endpoints equal to an error code.
The 5,070 numeric calls exclude the empty and unit checks. This client
keeps the default IEEE gate on both targets. Zero ingress must succeed
on bare Wasm and report `UnqualifiedEnvironment` on Preview 1.

With `--target wasm32-wasip1`, `scripts/check_interval_wasm.py` also
runs the Hyperlattice interval test suites. Each ordinary selection
produces a `wasi-lattice-*-list.log` with the guest registrations and a
matching run log. Cargo may include empty harnesses for disabled features.
Every listed test must pass in its own harness. An entirely empty
selection fails. The runner also checks named witnesses for each
selection, including the fixed-grid replay and rectangular shape tests.
The arithmetic selection requires `allocation_requests_and_reset` even
when panics abort. It checks that the guest counter sees an 8-byte
allocation followed by a resize to 16 bytes, reports two requests and
24 cumulative bytes, then starts the next measurement at zero.

Each fresh replay guest receives JSON fixtures from `lattice_replays()`
and runs one exact test filter. The log must contain one passing test
and one receipt per source. Static affine images, runtime chains and
norms use fixed numerators. Authored centers, retained midpoint forms
and widths receive the same fixed and binary64 inputs with and without
the Preview 1 opt-in. The midpoint test also replays dyadic bounds at
the minimum exponent. On receivers without the opt-in the binary64
receipt confirms rejection after checking the original endpoint bits.

### Real-to-dyadic cancellation and retry

The native and bare-WASM consumers run the same exact checks on
`sqrt(109) - 7/5`. They cover cold and warm cancellation, independent
readers of a shared result, conversion-budget exhaustion
and finer-precision retry. The native target also exercises concurrent
readers. The oracle translates the exported dyadic endpoints back and
compares their squares with 109 using exact rational arithmetic.

The interval WASM runner executes this corpus on toolchains meeting the
client’s declared Rust version. To run the client on its own, use the
following commands from the CSGRS root with Rust 1.95.0, the
`wasm32-unknown-unknown` target and Node.

```sh
cargo +1.95.0 test --locked -p hyperinterval --features hyperreal --test real_dyadic_lifecycle
client=crates/hyperinterval/conformance/wasm-real-bridge
cargo +1.95.0 build --locked --release --manifest-path "$client/Cargo.toml" \
  --target wasm32-unknown-unknown --target-dir target/interval-real-bridge
node "$client/check.mjs" target/interval-real-bridge/wasm32-unknown-unknown/release/interval_real_bridge_wasm_conformance.wasm
```

### Hypersolve tests and fresh-process replay on WASI

From the workspace root, use Rust 1.95 or stable, its `wasm32-wasip1`
target, and Node 24.22.3. Supply a new directory for the test transcripts.

```sh
python3 crates/hyperinterval/conformance/wasi-solver.py --toolchain 1.95.0 --output /tmp/hypersolve-wasi
```

The driver checks the native and WASI test inventories for every library and
integration executable. It runs ordinary solver cases in WASI. For tests
that launch a fresh process, the native parent supplies the original input,
the WASI child executes the exact selected test, and the parent checks its
result. For children that emit model coefficients, work counts, scalar values
or dispatch records, the driver also runs a fresh native child with the same
input and compares the full evidence rows. The report records the number of
child calls and matching rows for each replay. Two
Horner cases compare complete ordered dispatch records across both targets
and both implementations. Thread creation and panic unwinding require a
native run. Each of those cases also exercises the guest limitation explicitly.
