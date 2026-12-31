# Hyperlattice interval algebra

Fixed-size Cartesian interval vectors, matrices and boxes. Hyperinterval owns
scalar arithmetic; this package owns Cartesian structure and linear products.
Hyperlattice re-exports the same types for host consumers. This companion
provides the Rust 1.88, allocation-free `no_std` dependency path for firmware.

The optional `float-enclosure-wasip1` feature forwards ordinary WASI
Preview 1 qualification to Hyperinterval for floating-point lattice operations.

<!-- quickstart:start -->
```rust
//! Enclose 2x − y for independent x in [1, 3] and y in [4, 5], then double it.

use hyperlattice_interval::hyperinterval::FixedInterval;
use hyperlattice_interval::{IntervalLatticeError, IntervalMatrix, IntervalVector};

/// Check both images against the extrema at opposite corners. These
/// integer products fit exactly. Propagate construction and arithmetic errors.
fn main() -> Result<(), IntervalLatticeError> {
    /// Whole-unit signed endpoints with no fractional bits.
    type I = FixedInterval<i32, 0>;
    let matrix = IntervalMatrix::new([[I::point(2)?, I::point(-1)?]])?;
    let vector = IntervalVector::new([I::new(1, 3)?, I::new(4, 5)?])?;
    let image = matrix.mul_vector(&vector, &mut ())?;
    assert_eq!(image.lanes().unwrap()[0].bounds(), Some((-3, 2)));
    let scale = IntervalMatrix::new([[I::point(2)?]])?;
    let next = scale.mul_vector(&image, &mut ())?;
    assert_eq!(next.lanes().unwrap()[0].bounds(), Some((-6, 4)));
    Ok(())
}
```
<!-- quickstart:end -->

Build and test with `cargo test -p hyperlattice-interval --features fixed`.
No scalar backend is enabled by default. `fixed` and `float-enclosure` require
no allocator. `dyadic` uses allocation with explicit Hyperinterval work/size
accounting. `rational` enables Hyperreal, std and its Rust 1.95 requirement.
`hyperreal` enables the native certified Real-to-dyadic conversion bridge,
including std and the same Rust 1.95 requirement.
`serde` checks endpoint order, array lengths and the receiving fixed-point
scale. Keep the source type with the data. For example, the vector `[[2,2]]`
represents 1/2 with two fractional bits and 2 with none. A zero-row matrix
`[]` carries no column count, and an empty product `null` carries no shape.

Generate public and private API documentation with
`cargo doc -p hyperlattice-interval --all-features --no-deps --document-private-items`
on a compiler meeting all selected features' requirements. For the primitive
Rust 1.88 path, select `--no-default-features --features fixed` instead of
`--all-features`. The [crate root](src/lib.rs) explains the carrier relationships,
backend contexts and typed errors; private helpers remain part of the documented API.

The affine image example carries one shared parameter through two maps and
checks the exact relation `2x − y = −1`. Run it with
`cargo run -p hyperlattice-interval --features fixed --example affine_image`.

Measure native all-feature test coverage with
`python3 scripts/interval_coverage.py --package hyperlattice-interval` from
the workspace root. Install the active compiler's `llvm-tools-preview`.
For branch counts, use nightly with `RUSTFLAGS=-Zcoverage-options=branch` when
`CARGO_ENCODED_RUSTFLAGS` is unset; otherwise add the option to the encoded flags.
The library tests, integration tests and the `perf_atlas` example's test
harness contribute execution counts. See `test_targets` in `summary.json`
for the name and kind of each executable. The report covers `src/`.
It separates the named test-only module from production sources and writes
per-file counts and uncovered code under the Cargo target directory. Use a
separate `CARGO_TARGET_DIR` for each checkout so LLVM's source paths match
the revision being measured. This measures native test execution, not Rustdoc
coverage or all configurations. Zero branch counts mean unmeasured. A written
`summary.json` can accompany a failing run; check the exit status and diagnostics.

When a generic function has hits on every source line, check the individual
regions and instantiations in `uncovered.txt` as well. For example, a matrix
with zero columns and one with three columns exercise opposite sides of
`C == 0` in separate instantiations. Neither instantiation can take both
paths. Keep the reported coverage and exit status when recording this evidence.

The `float-enclosure-aarch64-linux-gnu` feature enables strict scalar and
Cartesian floating-point enclosures on little-endian LP64 AArch64 GNU/Linux.

Run `python3 scripts/check_interval_wasm.py --target wasm32-wasip1 --output DIR`
from the workspace root with a new output directory. Alongside the linked
WASM clients, Node executes the crate's Rust tests with fixed, dyadic and
Preview 1 floating-point intervals. Runs without the Preview 1 opt-in check
subnormal rejection, zero-dimensional dot and matrix products, maps, norms,
measures and widths. The fixed-point JSON and rectangular shape replay
suites also run in the guest. Fresh guests consume affine definitions,
norm inputs, centers, retained midpoint forms and width inputs. See the
[replay checks](../hyperinterval/conformance/README.md) and the guest
test counts in `report.json`.

Run the rectangular replay and multiplication tests with
`cargo test -p hyperlattice-interval --features fixed,serde --test shape_replay`.
From `crates/hyperinterval`, run the same oracle under libFuzzer with
`cargo +nightly fuzz run cartesian_shapes --features lattice-shapes`. The
target covers empty dimensions and shapes up to 33 lanes, malformed wire
lengths, outward rounding, and overflow in successive products.

Implemented: canonical empty/unit products, component hull/intersection and
inclusion, sums/differences, dot products, matrix products, affine enclosures,
transpose and checked row/column projections. Vector and matrix one/infinity
norms include lower and upper bounds. Square matrices also supply logarithmic
one/infinity measures (with signed diagonals) and row/column diagonal-dominance
margin vectors. These supply interval evidence for downstream decisions. Cartesian
loops are bounded by dimensions; retained affine definitions also scale with map
depth or capacity. Inline storage and stack use grow accordingly. Scalar overflow and
resource errors propagate; no partial result is returned. Rational operations,
explicit clones and serialization have no total-work or heap bound.

The vector/matrix outputs are Cartesian enclosures. They need not equal a
correlated image. `AffineMap::image` instead retains an exact source box and
point map; applying another map preserves the shared source parameters.
`AffineImage::enclosure` composes coefficient bounds before evaluating that box.
Rational/dyadic success gives its exact coordinate hull; primitive rounding
can widen the projection. The exact definition survives overflow or exhaustion
of a projection, off-grid results, parameter restrictions and validated replay.
Maps with empty or nonsingleton coefficients are rejected. Finite nesting lives
in the Rust type; inline storage and stack use grow with dimensions and depth.
`AffineChain<I, S, N, CAP>` retains a runtime-selected number of square maps
in inline storage. `push` reports typed capacity exhaustion without changing
the chain. Zero maps retain the source, and rectangular static images can
precede or follow a chain. Replay checks every map and the receiving capacity.

`widths` returns exact per-coordinate measurements, including full unsigned
fixed widths and float widths that cannot fit a finite float. `widest_axis`
compares exact widths and breaks ties by the lowest index. Empty boxes have no
widths; the zero-dimensional unit has an empty width array and no axis.

Dyadic vectors also provide `bisect_axis` for an exact closed midpoint partition
and `regrid` for explicit outward grid transport. The two bisection children share
their midpoint boundary. An empty source or singleton selected lane has no split;
an invalid axis is rejected first. An unrepresentable exact half or exhausted
budget returns an error rather than a rounded split. Regridding can enlarge the
set and does not retain its original definition; both operations share the caller's
dyadic budget.

Jacobian carriers, broader authored-form composition and measured
specializations remain under development in Phase 6 of the
[implementation plan](../../docs/INTERVAL_REFACTOR_PLAN.md).

Consuming a vector or matrix with `midpoint_radius()` creates a
`MidpointRadiusVector<I, N>` or `MidpointRadiusMatrix<I, R, C>`. Each lane defines
its exact center `(a+b)/2` and radius `(b-a)/2` from checked bounds stored once.
`intervals()` borrows the source; `into_intervals()` reconstructs it exactly by
ownership transfer, including half-steps and cases where a numerical projection
overflows. `midpoint_enclosure` and `radius_enclosure` explicitly produce
endpoint-family enclosures with a shared context. They can be nonsingletons
and never replace the retained exact definition. Replay validates the source
intervals through the existing serializer. On WASI Preview 1, replaying finite
IEEE endpoints requires the scalar backend opt-in. Empty and unit products stay distinct.

`CenteredVector<I, N>` and `CenteredMatrix<I, R, C>` instead retain independently
authored point centers and nonnegative point radii. `new(center, radius)` checks
those conditions without computing bounds. Borrowed `center()` / `radius()` and
owned `into_parts()` retain the definition, including when `enclosure()` fails
with overflow or a resource error. The explicit enclosure uses shared scalar
subtraction, addition and hull; it can round outward and remains separate from
the exact definition. Empty or nonsingleton components are invalid; `empty()`
creates the canonical empty set. Serde revalidates both components. Both use
the same scalar backend. A vector’s `affine_source(context)` creates a
`TranslatedBox` with its exact center and signed offset parameters `[-r,r]`.
Affine images and chains consume this definition before any absolute endpoint
projection. Restrictions select offsets, not absolute coordinates. Replay
validates the center and parameter box. On fixed grids the mapped center and
offset bounds can round separately. For example, scaling a center and radius of
one raw unit by one half gives raw bounds `[-1, 2]`. Matrix forms are not affine sources.

Square matrices provide `identity_minus()` for the Cartesian image of `Id - A`,
and `contraction_margin_one()` / `contraction_margin_infinity()` for the ranges
of `1 - ||A||`. These compose with matrix products and affine enclosures for
Krawczyk arithmetic. Positive lower margins supply norm evidence; consumers
still establish Jacobian validity, self-mapping and solver decisions. Empty
inputs stay empty. Nonempty queries require representable scalar one, except
zero-dimensional identity subtraction; fixed i32/F31 and i64/F63 therefore
report typed overflow. The nonempty zero-dimensional margin returns scalar one
without spending dyadic work. Off-diagonal identity subtraction negates each
interval on its own grid.

The standalone [Alumina FOC client](conformance/alumina-foc/README.md) exercises
Clarke/Park transforms through the shared fixed kernels, retaining Alumina's
rounding boundaries and typed errors. It includes independent exact corner
checks, transform chains and matched cost probes against the firmware routines.
Build it with its own manifest and the sibling `alumina-firmware` checkout.
