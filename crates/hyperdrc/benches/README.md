# hyperdrc Benches

This folder contains optimized smoke-performance targets for `hyperdrc`. They
are broad regression anchors, not claims about statistically stable throughput.
Correctness belongs in unit and property tests beside the owning module.

## Targets

- [`parser_geometry_smoke.rs`](parser_geometry_smoke.rs) exercises synthetic
  parser, source-grid, geometry, check, policy, reporting, waiver, and package
  paths. It includes both dense workloads and sparse cases that should benefit
  from broad-phase candidate filtering.
- [`fixture_smoke.rs`](fixture_smoke.rs) requires `unzip` on the search path.
  It extracts both board archives, runs four checks on each KiCad board and
  checks layer sanity on the CPArti Gerber outline alone. The 120-second
  threshold includes extraction. Reports must list inputs and can contain
  findings or uncertain checks.
- [`spatial_index_audit.rs`](spatial_index_audit.rs) measures the complete
  spacing check on 10,003 drills, including rebuilding the index on every
  iteration. All pairs must clear the 0.2 mm rule.

The benchmark source names each measured operation. Add a case when a new hot
path needs a stable workload; keep fixtures small enough for routine local runs.

## Usage

Compile the targets without executing them:

```sh
cargo check --benches --locked
```

Run one target:

```sh
cargo bench --bench parser_geometry_smoke
cargo bench --bench fixture_smoke
cargo bench --bench spatial_index_audit
```

From the repository root, check cleanup after a failed extraction with
`python3 scripts/test-hyperdrc-fixture-workspace.py`. The test runs the
benchmark with an empty executable search path inside a temporary directory.

Return to the [repository README](../README.md).
