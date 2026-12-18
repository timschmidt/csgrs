# Hypermesh size harness

These dependency-only binaries exercise overlapping exact Booleans without
Hypermesh's dev dependencies, so native and `wasm32-unknown-unknown` artifacts
measure the linked Hyper stack rather than Criterion, fuzzing, UI, or
competitor code.

Both binaries call the canonical shared-arrangement `boolean` API and
materialize its compact triangle batch. `hypermesh-size-harness` uses an exact
tetrahedron workload and consumes the value; `immediate` uses an exact box
workload and also observes aggregate certainty. The distinct consumers expose
link-retention differences without retaining a second Boolean engine or a
compatibility API. Each selects the operation from a runtime argument;
`immediate` also accepts `strict` as its second argument:

```sh
cargo run --release -- union
cargo run --release -- intersection
cargo run --release -- difference
cargo run --release -- symmetric-difference
cargo run --release --bin immediate -- union strict
```

`retention` repeatedly exercises the canonical arrangement with raw mesh views.
It is excluded from `measure.sh` because it is a long-lived-process memory
consumer rather than an artifact-size consumer:

```sh
cargo build --release --bin retention
heaptrack --record-only target/release/retention 512
```

`native_repeat` runs the same workload through owned native views, retaining
only the compact reusable proof facts on each input:

```sh
cargo run --release --bin native_repeat -- 512
```

`carrier_retention` holds 100,000 cold owned meshes to expose the fixed
per-mesh proof-header cost independently of position and triangle buffers:

```sh
cargo build --release --bin carrier_retention
heaptrack --record-only target/release/carrier_retention 100000
```

Measure the default or all-feature dependency graph:

```sh
./measure.sh default
./measure.sh all
```

Set `HYPERMESH_SIZE_TARGET_DIR` to keep build artifacts elsewhere. The script
measures both binaries without running them. The `release` and `size` profiles
report raw bytes, gzip sizes and SHA-256 hashes. Native sections, Brotli sizes
and `wasm-opt -Oz` measurements depend on the corresponding installed tools.

Run in the repository checkout with Bash, Python 3, GNU core utilities,
gzip and the Rust `wasm32-unknown-unknown` target. The
[artifact checker](../../../../scripts/release-consumer-artifacts.py)
requires each file to appear in the current successful Cargo build, including
warm builds. Leave `build.target` and `CARGO_BUILD_TARGET` unset so native
outputs stay in the profile directory. Use separate `HYPERMESH_SIZE_TARGET_DIR`
directories for concurrent runs. Build products and earlier report rows
can remain after failure.
