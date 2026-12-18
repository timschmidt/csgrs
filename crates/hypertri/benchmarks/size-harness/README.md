# Hypertri size harness

This dependency-only binary keeps benchmark, fuzz, UI, and differential-oracle
dependencies out of native and WASM artifact measurements.

Run from `crates/hypertri` in this checkout.

```sh
./benchmarks/size-harness/measure.sh core
./benchmarks/size-harness/measure.sh earcut
./benchmarks/size-harness/measure.sh cdt
./benchmarks/size-harness/measure.sh nd
./benchmarks/size-harness/measure.sh all
```

Each command reports speed-oriented and size-oriented native and
`wasm32-unknown-unknown` artifacts, including compressed sizes and
`wasm-opt -Oz` when the corresponding tools are installed. The core
binary checks the strict policy. It calls no triangulation
algorithm. The optional workloads add Earcut indices, unconstrained Delaunay
triangles from the CDT module, 3D cells or the runtime polygon path to a
combined count. The script builds and measures without running the workloads.
The `all` selection enables those algorithm paths, leaving unrelated library
features such as Serde off.

Run in the repository checkout with Bash, Python 3, GNU core utilities,
gzip and the Rust `wasm32-unknown-unknown` target. The
[artifact checker](../../../../scripts/release-consumer-artifacts.py)
requires each file to appear in the current successful Cargo build, including
warm builds. Leave `build.target` and `CARGO_BUILD_TARGET` unset so native
outputs stay in the profile directory. Use separate `HYPERTRI_SIZE_TARGET_DIR`
directories for concurrent runs. Build products and earlier report rows
can remain after failure.
