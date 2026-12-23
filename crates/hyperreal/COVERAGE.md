# Hyperreal Coverage Contract

Hyperreal's representation space has finite discriminants and unbounded
parameters. The serde-enabled inventory exercises each of the tags listed below.
Matrices, property tests and fuzzing sample values and graph topologies.

## Representation inventory

| Layer | Complete finite inventory | Regression guard |
| --- | ---: | --- |
| Public `StructuralKind` | 8 | Exhaustive Rust `match` plus observed-kind assertion |
| Private optimized `Real::Class` | 22 | Named construction recipe, serialized-tag assertion, and serde unknown-variant drift probe |
| Private `Computable::Approximation` node | 70 | One valid serialized construction per tag, evaluation at two precisions, round trip, opaque-`Real` embedding, and serde drift probe |
| Private shared constant | 18 | One construction/evaluation per tag plus serde drift probe |
| `RationalStorageClass` | 4 | Zero, word-sized, multi-limb, and very-large representatives |
| `PrimitiveFloatStatus` | 5 per primitive type | Zero, normal, subnormal/underflow, overflow, and unknown representatives for both binary32 and binary64 |
| Primitive approximation cache | Four feature combinations | Empty, finite and overflow entries, including binary64 views with both optional features off |
| Cancellation state | 2 | Clear and already-signaled abort handles on exact, symbolic, and opaque values |

The 22 optimized `Real` certificates are:

`One`, `Pi`, `PiPow`, `PiInv`, `PiExp`, `PiInvExp`, `PiSqrt`,
`ConstProduct`, `ConstOffset`, `ConstProductSqrt`, `Sqrt`, `Exp`,
`Ln`, `LnAffine`, `LnProduct`, `Log10`, `Log2`, `Pow10`, `Pow2`, `SinPi`,
`TanPi`, and `Irrational`.

`tests/real_representations.rs` checks each recipe's serialized private tag
and its reported public category. It exercises all 484 ordered certificate
pairs through owned and borrowed arithmetic. The identity checks cover
ownership equivalence, commutativity, antisymmetry and multiplicative
inverses. A proof of inequality fails a check immediately. When both
equality and sign are undecided, overlapping enclosures establish bounded
consistency only. Separate fixtures exercise primitive operands, assignments,
iterator sums, cancellation, cache behavior and JSON/CBOR round trips.

The finite serde inventory intentionally fails when a new private enum variant
is added without a representative.
`fuzz/fuzz_targets/structural_representations.rs` varies parameters and
builds shared `Computable` DAGs using at most 32 construction steps per
input. Each of the 22 retained stride files selects a different cyclic
rotation of the right operand. The integration test reads their bytes and
requires all rotations, covering the 484 ordered pairs on fixed-input replay.

## Feature matrix

Run the focused representation tests with neither optional cache feature,
each separately, both together and all features including Serde. Every
build retains binary64 views. Either cache feature lets a plain rational
clone retain its warmed view. Only `cached-f32-approx` enables storing
binary32 entries.

```sh
scripts/representation_coverage.sh
```

Run instrumented coverage across no features, each cache feature
independently, both features, serde, the Simple expression language, all
features, examples, binaries, and all benchmark fixtures:

```sh
scripts/coverage.sh
```

The raw source report includes mapped tests. The library table counts mapped
physical lines after test-source exclusions. Benchmark fixtures honor
`HYPERREAL_SKIP_BENCHMARK_REPORTS` to preserve tracked timing ledgers.
[Measurement rules and output paths](../../scripts/coverage-lines/README.md)

The 2026-08-29 all-feature/all-target run measured 36,086 of 38,979 raw source
lines (92.58%) and 23,299 of 25,878 lines under the former production filter (90.03%).
Current Rust coverage objects emit no branch counters, so the report does not
mislabel region coverage as branch coverage. The browsable report is written
to `target/coverage/html/index.html`.

## Fuzzing

Compile all six targets:

```sh
cargo check --manifest-path fuzz/Cargo.toml --bins
```

The targets divide the unbounded input space into rational arithmetic, exact
`Real` operations, elementary functions, direct `Computable`
approximation, structural representations, and numeric-string parsing. See
`fuzz/README.md` for bounded smoke and long-running campaign commands.

## Performance and memory

The Criterion benchmark covers 20 named recipes for construction, clone,
export and certification. The test inventory additionally exercises Pow2 and
Pow10.

```sh
cargo bench --bench real_representations
```

The construction, clone, and binary64-export boundaries have paired 192-bit
Rug/MPFR rows for the same mathematical values. MPFR supplies a
fixed-precision approximation while Hyperreal retains exact symbolic meaning.

`tests/gmp_api_coverage.rs` scans literal `pub fn` and `pub const fn` names
under `src/rational`, `src/real` and `src/computable`. It checks each name
against the text of `benches/gmp_api.rs` or an explicit classification and
rejects stale classifications. Equal names across types share one entry.
Comments can match, and macro-generated methods can escape the scan.
Confirm actual registrations and output contracts separately.

For example, the paired `write_primitive_bigint_ratio` benchmark checks
that both implementations reduce `[-6/35, 0, 9/14, -3/10]` to
`[-4, 0, 15, -7]` before timing. Each iteration replaces the contents
of a previously filled vector. This measures reuse of the outer buffer.
Integer magnitudes can still allocate.

```sh
HYPERREAL_SKIP_BENCHMARK_REPORTS=1 cargo bench --bench gmp_api -- write_primitive_bigint_ratio
```

Run the counting-allocator profile with a chosen lifecycle count:

```sh
scripts/memory_profile.sh 64
```

The CSV output records allocation, deallocation, and reallocation events;
allocated/deallocated bytes; peak live-byte growth; and retained bytes for
20 recipes after shared process-cache warmup. Pow2 and Pow10 have no
allocation rows in this profile.
