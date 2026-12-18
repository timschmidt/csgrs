# Hyperspatial directed inputs

The `forward_local` target checks positive rational sphere/oblate/prolate
surfaces at exact special angles, closest-point inversion with certified
latitude/height/forward-residual enclosures, both local-axis conventions,
orthonormality, and repeated source/evidence-preserving composition. It is a separate,
unpublished development package; libFuzzer is not a production dependency.
The `normal_offset` target uses Hyperreal's 22 shared representation recipes
for positive axes and heights, checks the independently constructed normal foot,
then consumes the inverse in fresh forward evaluation and local vector operations.
The `mercator` target uses the same scalar inventory for independently
parameterized latitudes and longitudes, all three longitude policies, false
origins, scales, signed heights and oblate/prolate/spherical source ellipsoids.
It checks fresh inverse/forward arithmetic and downstream ECEF/local use.
The `inverse_isometric` target independently parameterizes the native scalar
inverse and consumes it in geodetic/ECEF/local operations. The
`ellipsoidal_mercator` target exercises the prepared ellipsoidal projection
with the same 22-family inventory, independent oblate/prolate/spherical
northings, fresh inverse arithmetic, retained relation replay, and local use.
The `transverse_mercator` target exercises the spherical transverse chart,
huge-coordinate inverses, pole/edge conventions and angular UTM selection.
The `elliptic` target checks the native RF/RD prerequisites with ordinary,
one-zero, extreme-scale and near-singular inputs, independent identities and
consumption of their outputs in ellipsoid/ECEF construction. It also checks
complete/incomplete Legendre F/E, unwrapped periods, odd symmetry, circular
endpoints, and separate spatial consumption of the Legendre outputs.
The `jacobi` target evaluates the three native components, consumes their
exact unit norm and positive dn in an ellipsoid/ECEF operation, and preserves
qualified input provenance. Its regimes include circular parameters, both
signs of m, quarter-period shifts and small positive complements.

The `complex_jacobi` target checks six component enclosures and three
exact identities before using the unit norm in an equatorial ECEF
construction. `jacobi_epsilon` checks the real inverse-integral identity
and uses complex epsilon components as axis and height inputs.
`complex_atanh` exercises small, reciprocal, axial and near-cut arguments
to the principal inverse hyperbolic tangent. Both of the latter targets
check the local origin, return to ECEF and preservation of the input
qualification. `parameter_encodings` replays bounded parameter, meridian
and time encodings through JSON and checks exact ECEF and anchored local
composition with qualified receipts.

## Campaigns

From the repository root, install nightly Rust and the pinned driver.
For a focused run, select a workload below, use an empty output directory
for each stage and pass the selected cases to the corresponding option.

```sh
rustup toolchain install nightly --profile minimal
cargo install --locked cargo-fuzz --version 0.13.2
cargo check --locked --manifest-path crates/hyperspatial/fuzz/Cargo.toml --bins
python3 crates/hyperspatial/scripts/directed.py --workload complex_atanh \
  --output target/hyperspatial-directed-atanh
python3 crates/hyperspatial/scripts/fuzz-smoke.py --targets complex_atanh \
  --atanh-corpus target/hyperspatial-directed-atanh/corpus
```

The [Hyperspatial workflow](../../../.github/workflows/hyperspatial.yml)
shows the full sequence. Omit `--targets` to run all targets in order
until a failure. The smoke driver reads every file in each supplied
directory, including any earlier selections. Each input must be six
bytes. The forward grid has no directed search. The table counts distinct
initial files in a clean output directory before adding directed inputs.

| Target | Files | Seconds | Directed corpus option |
| --- | ---: | ---: | --- |
| `forward_local` | 918 | 60 | — |
| `normal_offset` | 44 | 60 | `--selected-corpus` |
| `mercator` | 44 | 60 | `--mercator-corpus` |
| `inverse_isometric` | 46 | 900 | `--isometric-corpus` |
| `ellipsoidal_mercator` | 44 | 900 | `--ellipsoidal-corpus` |
| `transverse_mercator` | 176 | 900 | `--transverse-corpus` |
| `elliptic` | 176 | 900 | `--elliptic-corpus` |
| `inverse_legendre` | 176 | 900 | `--inverse-legendre-corpus` |
| `jacobi` | 176 | 1800 | `--jacobi-corpus` |
| `complex_jacobi` | 181 | 1800 | `--complex-jacobi-corpus` |
| `jacobi_epsilon` | 178 | 1800 | `--epsilon-corpus` |
| `complex_atanh` | 176 | 60 | `--atanh-corpus` |
| `parameter_encodings` | 176 | 60 | `--encodings-corpus` |

The inverse scalar grid retains two extra watchdog cases. The 176-file
grids combine 22 families, four regimes and two display-warming states.
Complex Jacobi and epsilon also replay original and minimized failures.
One case in each regression list already occurs in the grid.

All campaigns use ASan, a ten-second input timeout and a 2,048 MiB RSS
limit. These external controls leave native scalar work and allocation
unbounded. Initialization can consume or exceed the time budget. A
900-second Jacobi run finished initialization without reaching mutation,
so the driver allows 1,800 seconds. It requires progress after initialization
and a matching final run count. Short inputs can still skip the geometry.
Preserve every crash or timeout and its minimized counterpart, then
promote the failure to a deterministic regression.

## Selection and evidence

The directed driver runs two generations of four candidates in each of 22
independent first-scalar-family buckets. Exact lexicase selection shuffles the
criteria (checked workflow time, dispatch count, work checkpoints), retains the
largest observed score at each step and breaks remaining ties randomly. The
second generation retains and mutates the selected parent without changing its
family. Only successful observations can win. Errors, undecided results
and timeouts are retained and fail the campaign. The scores help locate
expensive inputs. Timing noise limits performance comparisons.

By default `target/hyperspatial-directed` holds the selection report,
compressed observations and winning cases. The report identifies the
executable Cargo built and records its digest before probing.
`target/hyperspatial-asan` holds the smoke report, input and output
snapshots, corpora and logs. Both drivers record source digests and tool
configuration. Override destinations with `--output`.

The [directed-testing admission](../docs/admission/e1-directed-testing.md) records
actual executed evidence and remaining limits. A build alone establishes
neither an ASan campaign nor coverage.
