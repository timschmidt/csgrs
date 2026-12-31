# Hyperlattice fuzz targets

This unpublished standalone `cargo-fuzz` package exercises selected Hyperlattice
scalar, complex, vector, point, projective, and matrix operations. The four
`*_ops` targets seed coordinates with exact finite-binary64 values or i128
integers. NaN/infinity bit patterns are replaced by zero before scalar import.
These seeds are dyadic rationals; magnitudes span the finite float range.

`hyperreal_representations` builds 22 fixed scalar recipes, checks their ordered
public structural kinds (eight categories), and adds four opaque graph recipes.
It then applies a nonzero integer scale and visits one rotated partner per value.
Varying the stride makes every ordered recipe pair reachable; the target does
not assert campaign coverage or enumerate every private class/composition.

The arithmetic targets require definite zero after additive cancellation.
For the selected quotients they require `DivideByZero` for a zero divisor
and reconstruct the dividend otherwise. Matrix inversion checks both
products against identity and uses the native determinant to detect
singularity. The scalar and complex targets require `NotANumber` for
zero to power zero. Matrix power zero always returns identity.
A pre-set flag exercises the vector dot path and the nonnegative matrix
power shortcut. These checks establish no interruption deadline.
Normalization requires success on nonzero dyadic vectors and checks
reconstruction when the length exposes an exact rational value.

These identities share arithmetic with the implementation. Calls that
discard results exercise panic resistance alone.

The representation callback checks equality, then the
difference sign if needed, at binary precision −128. A certified inequality
or a proved nonzero difference fails immediately. If both decisions remain
unknown, the check requires two available rational enclosures that intersect.
This last outcome leaves equality unresolved.

Finite input encodings, bounded exponents, and one-to-eight graph updates do not
bound total evaluation work, expression growth, memory, or cancellation latency.
Use the fuzzing engine's execution/resource controls when running campaigns.

## Deterministic replay

Run the five binary tests from the repository root to decode fixed inputs
with the standalone package's dependencies. The tests call the same
operation bodies as the drivers. They omit the libFuzzer adapter and
include short inputs, scalar sanitization, singular matrices, invertible
noncommuting operands and a representation rotation.

```sh
cargo test --manifest-path crates/hyperlattice/fuzz/Cargo.toml --bins
```

Run the workspace test for broader rotation coverage of the
[shared callback](../tests/support/representation_fuzz.rs) without libFuzzer.

```sh
cargo test --locked -p hyperlattice --features arbitrary --test real_representations
```

The replay checks the eight-byte lower size hint and decodes one input per
rotation plus all-zero controls. A separate regression uses a rational inside
π's enclosure to check that overlap cannot override a proof of inequality.
The integration and fuzz manifests resolve dependencies independently.
These tests leave sanitizers, corpus mutation and coverage feedback to
separate fuzz campaigns.

## Run

From the monorepo root, with `cargo-fuzz` and a suitable nightly toolchain installed:

```sh
cargo check --manifest-path crates/hyperlattice/fuzz/Cargo.toml --bins
cd crates/hyperlattice
cargo +nightly fuzz run vector_ops --fuzz-dir fuzz -- -max_total_time=30
```

Targets are `scalar_ops`, `complex_ops`, `vector_ops`, `matrix_ops`, and
`hyperreal_representations`. The manifest excludes them from default documentation
selection. To inspect their private source documentation explicitly, use, for
example, from the monorepo root:

```sh
cargo rustdoc --manifest-path crates/hyperlattice/fuzz/Cargo.toml \
  --bin scalar_ops -- --document-private-items
```

The manual Input decoders keep Arbitrary's default zero lower size hint and can
synthesize zero operands from short/empty input with the current decoder. The
representation target derives an eight-byte lower hint, which the typed macro
checks before entering the callback. Neither rule implies uniform sampling.

Minimize failures and promote suitable inputs to deterministic regressions while
preserving the original hard cases. This package is `publish = false`; see
Hyperlattice's [MIT license](../LICENSE). Its separate lockfile and generated
corpus/artifacts are ignored by Git.

## Retained performance workloads

From the monorepo root, `cargo bench -p hyperlattice --bench retained_fuzz` runs
the separate deterministic workloads in [retained_fuzz.rs](../benches/retained_fuzz.rs).
They use named target/seed recipes rather than replaying the full libFuzzer
callbacks or raw corpus. Benchmark reports are separate evidence from fuzz
coverage and correctness checks.

The benchmark rechecks existing promotions and releases up to one with
the lowest retained time. It fills open slots from eligible history,
skipping the released pair for this refresh. The combined Criterion row
`replay_promoted_100` visits up to 100 cases. The score in
`benchmarks.md` averages each selected case’s fastest of five fresh
wall-clock probes. An empty selection leaves the previous score in place.
A failed power or checked inverse, or a missing scalar enclosure, now
stops the probe before it supplies a time. Earlier records can include
such failures. Completion alone does not verify the returned values.
