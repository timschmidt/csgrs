# Hypersdf

Exact-aware signed-distance and implicit-field carriers for the Hyper geometry
stack.

Hypersdf retains continuous-field expression structure, exact parameters,
classification evidence, interval and differential reports, preview adapters,
solver replay, and voxel handoffs. It can answer inside/boundary/outside
questions without treating primitive-float samples or a preview mesh as
topological truth.

The crate owns implicit fields. Solid-modeling grammar belongs in CSGRS,
analytic boundary topology belongs in Hyperbrep, exact triangle topology
belongs in Hypermesh, and sampled hierarchical storage belongs in Hypervoxel.

This README describes crate version `0.2.0`.

## Primary types

| Type | Role |
| --- | --- |
| `SdfExpr` | Retained implicit expression tree |
| `SdfPrimitive` | Plane, sphere, box, rounded box, cylinder, capsule, torus, or slab |
| `Sdf` | Expression plus cached structural facts and query API |
| `SdfFacts` | Node, primitive, transform, exactness, domain, metric, and schedule summary |
| `SdfPointClassificationReport`, `SdfCellClassificationReport` | Location with certified, approximate or unresolved evidence |
| `SdfIntervalReport`, `SdfGradientReport`, `SdfNormalReport`, `SdfLipschitzReport` | Scalar-range and differential evidence |
| `SdfPreviewGrid`, `SdfSamplingReport`, `SdfMeshPreviewReport` | Explicitly lossy preview data |
| `SdfProjectionReplayReport` | Exact replay of an external solver proposal |
| `SdfVoxelCellGrid`, `SdfVoxelBatch` | Conservative voxel classification |

## Install

Add hypersdf 0.2.0 to a project with `cargo add hypersdf`; it requires Rust
1.95 or newer. The examples below are checked in; from the root of a
[CSGRS source checkout](../../readme.md), run:

```sh
cargo run -p hypersdf --example basic
```

There are no default features. Enable `hypervoxel-adapter` only when
materializing a classified field batch into Hypervoxel records. Enable
`enclosure-program` for `SdfProgram`, an owned translation of smooth scalar
expressions into Hypersolve programs. It certifies whole-cell dyadic images,
including sine/cosine/tangent, and optionally centered Taylor images with their
complete remainder. Source distance qualification is preserved; a range merely
containing zero does not certify a crossing. Constants, coordinates, linear
fields, scalar arithmetic, square root, complement, offset, translations and
affine transforms are
supported, along with polynomial plane, sphere and torus fields. Their original
strict parameter checks retain invalid versus undecided outcomes. Other
primitive and piecewise nodes have explicit unsupported results on this
optional path; existing queries remain available. Graph and
native arithmetic budgets are caller-owned; scalar refinement/payload and heap
exclusions remain explicit.

`SdfProgram::subdivide` builds a bounded adaptive closed cover using native exact
box bisection. It retains parent/child enclosures and explicit unresolved leaves
at the requested depth or at singleton cells. Capacity, arithmetic, domain and
cancellation failures return errors without a partial cover. Adjacent children
share a closed facet; a cover is not a surface mesh or a disjoint-volume model.

## Quick start

This example intersects a sphere with a slab, offsets the result, and performs
three exact point classifications.

<!-- quickstart:start -->
```rust
//! Classify three exact points against an offset intersection of a sphere and a slab.
use hyperlimit::{Plane3, Point3};
use hyperreal::Real;
use hypersdf::{Sdf, SdfExpr, SdfPointLocation};

/// Lift a signed integer to its exact scalar value.
fn r(value: i32) -> Real {
    Real::from(value)
}

/// Construct a query point or plane normal from three integer coordinates.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(r(x), r(y), r(z))
}

/// Intersect the radius-five sphere with the slab |z| ≤ 3 and subtract one
/// from the resulting field. Check an interior point, the new axial boundary
/// and an exterior point using the retained field's point classification.
fn main() {
    let sphere = SdfExpr::sphere(p(0, 0, 0), r(25));
    let slab = SdfExpr::slab(Plane3::new(p(0, 0, 1), r(0)), r(3));
    let field = Sdf::new(sphere.intersection(slab).offset(r(1)));

    assert_eq!(
        field.classify_point(&p(0, 0, 0)).location,
        SdfPointLocation::Inside
    );
    assert_eq!(
        field.classify_point(&p(0, 0, 4)).location,
        SdfPointLocation::Boundary
    );
    assert_eq!(
        field.classify_point(&p(8, 0, 0)).location,
        SdfPointLocation::Outside
    );
}
```
<!-- quickstart:end -->

Run the checked copy:

```sh
cargo run -p hypersdf --example basic
```

## Field and evidence model

```text
SdfPrimitive / coordinate / constant
                 │
              SdfExpr
      arithmetic / CSG / transform
                 │
                Sdf  ── cached SdfFacts
                 │
      ┌──────────┼──────────────┐
 exact reports  preview data  solver/voxel handoffs
```

An `SdfExpr` retains object packages until a query requires a decision. A torus
stays a torus polynomial, a sphere keeps its squared radius, an affine
transform keeps its exact inverse matrix, and a CSG node keeps its min/max
semantics. Construct a new `Sdf` when the expression changes so its cached
facts cannot diverge.

“SDF” is the ecosystem term, but not every supported expression is certified
as a Euclidean signed distance. `SdfMetricStatus::SignEquivalent` means the
zero set and sign are usable while the scalar distance itself is not a metric
guarantee. Negating a field preserves sign equivalence. Negating an
unsigned distance or a lower bound leaves the metric status unknown.

## API guide

### Building expressions

- `SdfExpr::{constant, x, y, z, linear}` creates scalar coordinate fields.
- `SdfExpr::{plane, sphere, aabb, rounded_aabb, cylinder, capsule, torus,
  slab}` creates retained analytic primitives. Radius arguments named
  `radius_squared` are squared radii.
- `union`, `intersection` and `complement` take the minimum, maximum and
  negation of field values. These operations retain zero sets without
  regularization. For example, the intersection of two externally tangent
  spheres still classifies their contact point as boundary.
- `add_expr`, `sub_expr`, `mul_expr`, `abs`, `sqrt`, `sin`, `cos`, and `tan`
  build scalar expressions.
- `offset`, `translate`, and `affine_transform` transform a field.
- `SdfTransform::{translation, affine, inverse_point, inverse_aabb}` exposes
  the checked transform package directly.
- `SdfExpr::metric_status`, `Sdf::metric_status`, and `Sdf::facts` describe
  what the resulting scalar can certify.

### Inverse-square metaballs

`Metaball` retains a Hyperlattice point and positive radius. Its fallible
`influence` computes `r² / distance²` exactly, without truncating distant
contributions; a query at the center reports `DivideByZero` with its native
scalar cause. `MetaballField::new` borrows and validates all sources and a
positive iso value. Its `evaluate_point` returns the continuous normalized
field `(iso-I)/(iso+I)`, with exact limit -1 at centers, including coincident
sources. Negative is inside, zero is the intended level set, and positive is
outside. Multiplying all influences and the iso value by the same positive
factor preserves this field.

`sampling_bounds` returns optional conservative bounds after validating
nonnegative padding. Construction predicates remain strict. The field is
sign-equivalent, not a distance; a mesh sampled from it needs separate topology
validation and carries no analytic-fidelity bound. Scalar work and memory are
not internally bounded. CSGRS uses this carrier for both 3D metaball modeling
and 2D metaball sampling. Hypermesh owns the sampled surface extraction and
Hypercurve owns the sampled planar contour arrangement; neither establishes
continuous-field fidelity merely by certifying its numerical decisions.

### Exact and conservative queries

`Sdf::evaluate_point` returns `Result<Real, SdfEvaluationError>` with strict
construction decisions. Invalid primitive domains, undecided branch choices,
and scalar arithmetic failures remain distinct, with native causes available
through `Error::source`. `SdfPrimitive::scalar_value` uses the same native
primitive implementation and returns the same typed errors.
Constructing a retained scalar proves neither its sign nor continuous-field
topology. Classification and preview APIs retain their separate report contracts.

- `Sdf::classify_point` returns scalar, location, domain, metric, and evidence
  status for one exact point; `classify_points` batches the same semantics.
- `classify_cell` conservatively classifies an exact axis-aligned cell;
  `classify_cells` is the batch form.
- `interval_cell` encloses field values over a cell when supported. Shared
  coordinates can cause interval arithmetic to overestimate the range.
- `gradient_point` and `normal_point` return differential status and evidence;
  `gradient_points` and `normal_points` batch them. Affine gradients use the
  transpose of the stored world-to-child linear map. Sine, cosine, positive
  square roots and tangent away from its poles use the child derivative.
  The torus rule differentiates the retained quartic for every admitted pair
  of squared radii, including a zero minor radius. A certified nonzero
  gradient supplies an unnormalized normal direction. Box and cylinder
  gradients follow the active face or residual. Rounded boxes use squared
  distance outside the core. Capsule gradients extend across both cap joins.
- `lipschitz_cell` reports a supported local Lipschitz bound.
- `SdfDomainStatus`, `SdfEvidenceStatus`, `SdfMetricStatus`,
  `SdfGradientStatus`, `SdfNormalStatus`, and `SdfLipschitzStatus` keep
  independent claims independent.

### Preview and proposal APIs

- `sample_points_preview` and `sample_grid_preview` keep query coordinates
  exact and lower the field values to the selected `SdfSamplingPrecision`.
  Missing values use `None`. Present values must be finite and fit the
  declared precision. Sign counts come from the field before conversion,
  so rounding a positive value to zero leaves it in the positive count.
- `mesh_preview_from_grid` runs Surface Nets diagnostics over a preview grid.
  Crossing counts use finite values at the stored precision. A finite
  binary64 value can contribute to a crossing even if it exceeds the
  binary32 range and prevents preview extraction.
- `dual_contouring_report_from_grid` and
  `gradient_contouring_report_from_grid` retain sampled crossings, proposed
  vertices, connectivity, validation readiness, and blockers.
  Dual contour readiness checks the reported signs, shared edges, cells and
  Hermite terms in grid order. Mesh validation requires a proved nonzero
  step on every axis. A negative step reverses travel along that axis.
  Replay the original field after editing or importing a report to verify
  the geometry. Finite-difference gradient proposals always remain previews.
  Projection needs eight representable corner positions. A partially
  representable cell can retain diagnostic bounds but cannot supply a
  projected point. Rescaling can avoid intermediate overflow or underflow
  in the linearized step. It gives no geometric error bound.
- `export_glsl_preview` emits a named GLSL field and an explicit completeness
  report.
- `replay_projection_proposal` accepts a proposed surface point from another
  solver and replays exact boundary classification before certifying it.

These APIs return proposals or display data. None promotes sampled triangles,
finite gradients, or shader evaluation into exact topology.

### Voxel handoff

- `SdfVoxelCellGrid::{new, with_units, cell_count, validate_positive_step}`
  defines an exact classification grid.
- `Sdf::classify_voxel_grid` returns one conservative `SdfVoxelCell` per cell
  in an `SdfVoxelBatch`; `is_complete` and `has_unknown` summarize it.
- With `hypervoxel-adapter`, `continuous_field_batch_from_sdf` lowers that
  batch into Hypervoxel’s continuous-field intake records. The target frame
  must have the same exact origin, cell pitches and units; mismatches and
  undecided equality return errors. Source dimensions and row indices must fit.
  Partial batches can use sparse intake; exact materialization additionally
  requires a complete target-frame cover without unknown or lossy cells.
- With both `enclosure-program` and `hypervoxel-adapter`,
  `SdfProgram::classify_voxel_grid` accepts a Hypervoxel `GridFrame` and retains
  every native range proof, its source, cell address and frame units in an
  immutable `SdfVoxelEnclosureBatch`. Its `continuous_field_batch` method
  exports occupancy while the report keeps the source evidence. Outward
  coordinate bounds support algebraic frames. Zero-containing ranges remain
  unknown, and exact materialization rejects them. Cell capacity, graph
  work/cancellation and dyadic arithmetic budgets are separate; scalar frame
  construction, Hyperreal refinement and heap bytes retain the native budget
  exclusions.

Run the native voxel example from a source checkout:

```sh
cargo run -p hypersdf --features enclosure-program,hypervoxel-adapter --example voxel_enclosures
```

## Precision and guarantees

- Scalars use `hyperreal::Real`; points and planes use Hyperlimit; vectors and
  matrices use Hyperlattice.
- For a point or cell query, inspect `report.evidence` before acting on
  `report.location`. Only certified whole-cell sign decisions justify
  excluding a zero. An approximate report can be internally consistent.
  Even a certified `Boundary` can mean the enclosure left contact open.
- Sphere, rounded-box, cylinder, capsule, and torus classification retains
  squared-radius or polynomial forms to avoid unnecessary radicals.
- Invalid domains, unsupported trigonometric cell ranges, nonsmooth CSG ties,
  ambiguous gradients, and failed finite lowering are explicit statuses or
  errors.
- Exact regular preview-grid points are formed from origin, step, and integer
  indices before any requested finite conversion.
- `Sdf::new` computes structural facts once; subsequent queries reuse those
  facts without changing classification semantics.

A supported expression node does not imply every interval, derivative, metric,
or topology query is certifiable for every `Real` value. Check the report’s
status rather than interpreting unknown evidence as outside geometry.

## Feature flags

| Feature | Default | Purpose |
| --- | --- | --- |
| `dispatch-trace` | no | Hyperreal/Hyperlimit predicate-dispatch instrumentation |
| `enclosure-program` | no | Compile supported fields for whole-cell enclosures and adaptive subdivision |
| `hypervoxel-adapter` | no | Materialize SDF voxel batches into Hypervoxel intake records |

## Validation and performance

```sh
cargo fmt --all -- --check
cargo test --locked
cargo test --locked --all-features
cargo clippy --all-targets --all-features -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --all-features
cargo check --benches --all-features
```

Reproducible benchmark definitions and the reference-guided performance audit
live in [PERFORMANCE.md](PERFORMANCE.md). The benchmark suite covers primitive,
CSG, transform, differential, interval, preview, replay, and voxel queries.

## References

These sources describe the exact-computation, interval, implicit-surface, and
preview-meshing ideas relevant to the crate:

- Yap, C. K. “Towards Exact Geometric Computation.” *Computational Geometry*
  7(1–2), 1997, 3–23.
  [DOI: 10.1016/0925-7721(95)00040-2](https://doi.org/10.1016/0925-7721(95)00040-2).
- Moore, R. E. *Interval Analysis*. Prentice-Hall, 1966.
- Hart, J. C. “Sphere Tracing: A Geometric Method for the Antialiased Ray
  Tracing of Implicit Surfaces.” *The Visual Computer* 12(10), 1996, 527–545.
  [DOI: 10.1007/s003710050084](https://doi.org/10.1007/s003710050084).
- Frisken, S. F., Perry, R. N., Rockwood, A. P., and Jones, T. R.
  “Adaptively Sampled Distance Fields: A General Representation of Shape for
  Computer Graphics.” *Proceedings of SIGGRAPH 2000*, 249–254.
  [DOI: 10.1145/344779.344899](https://doi.org/10.1145/344779.344899).
- Gibson, S. F. F. “Constrained Elastic Surface Nets: Generating Smooth
  Surfaces from Binary Segmented Data.” *MICCAI 1998*, 888–898.
  [DOI: 10.1007/BFb0056277](https://doi.org/10.1007/BFb0056277).
- Ju, T., Losasso, F., Schaefer, S., and Warren, J. “Dual Contouring of
  Hermite Data.” *Proceedings of SIGGRAPH 2002*, 339–346.
  [DOI: 10.1145/566570.566586](https://doi.org/10.1145/566570.566586).
- Lorensen, W. E., and Cline, H. E. “Marching Cubes: A High Resolution 3D
  Surface Construction Algorithm.” *Computer Graphics* 21(4), 1987, 163–169.
  [DOI: 10.1145/37402.37422](https://doi.org/10.1145/37402.37422).
- Arvo, J. “Transforming Axis-Aligned Bounding Boxes.” In *Graphics Gems*,
  Academic Press, 1990, 548–550.

## Acknowledgements

Hypersdf builds on
[Hyperreal](https://github.com/timschmidt/csgrs/tree/main/crates/hyperreal),
[Hyperlattice](https://github.com/timschmidt/csgrs/tree/main/crates/hyperlattice), and
[Hyperlimit](https://github.com/timschmidt/csgrs/tree/main/crates/hyperlimit), with optional
[Hypervoxel](https://github.com/timschmidt/csgrs/tree/main/crates/hypervoxel) integration.

Preview meshing uses the
[`fast-surface-nets`](https://crates.io/crates/fast-surface-nets) crate as a
proposal engine. The research cited above informs the evidence and adapter
boundaries; it does not imply source-code derivation.

## License and contributing

Licensed under Apache-2.0, as declared in [`Cargo.toml`](Cargo.toml).

Bug reports should include the smallest expression, exact query point or cell,
enabled features, and all returned statuses. Before proposing a change, run
formatting, the focused regression, the complete feature suite, and strict
Clippy.

## Extension protocol

Extensions follow the stack-wide [admission protocol](../../docs/admission.md).
It defines the exactness, certainty, boundary, cache, validation, and evidence
requirements shared by the Hyper crates.
