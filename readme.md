# CSGRS

CSGRS is the constructive-solid-geometry grammar for the Hyper geometry
workspace. It provides an OpenSCAD-like vocabulary for primitives, Boolean
composition, transforms, extrusion, revolution, sweep, loft, conversion, and
CAD interchange without introducing another geometry kernel.

- [Hypercurve](https://github.com/timschmidt/csgrs/tree/main/crates/hypercurve) owns curves, paths, filled regions, and
  certified planar operations.
- [Hypermesh](https://github.com/timschmidt/csgrs/tree/main/crates/hypermesh) owns indexed triangle geometry, certified
  solid Booleans, topology facts, and mesh queries.
- [Hypertri](https://github.com/timschmidt/csgrs/tree/main/crates/hypertri) owns triangulation.
- [Hyperphysics](https://github.com/timschmidt/csgrs/tree/main/crates/hyperphysics) owns physical-property analysis.
- [HyperBRep](crates/hyperbrep/README.md) owns retained spatial geometry and validated
  boundary-representation topology. [HyperBRep IO](crates/hyperbrep-io/README.md)
  provides bounded Part 21 syntax and exact STEP exchange within its
  [declared mapping domain](crates/hyperbrep-io/docs/STEP_MAPPING.md).
- CSGRS supplies the modeling language that composes those native types and
  connects them to file formats and application boundaries.

Core coordinates use `hyperreal::Real`. Primitive floats occur only at
explicit rendering, serialization, adapter, FFI, and WebAssembly boundaries.

![A composed CSG model](docs/csg.png)

## Primary types

CSGRS operates directly on its dependencies' native geometry:

```text
CurveRegion2 ── extrude / revolve / sweep ──► TriangleMesh
     │                                             │
     ├─ CurveString2 and CurvePath2 for open work  ├─ Hypermesh Booleans
     └─ Hypercurve topology and Booleans           └─ queries and interchange
```

- `hypercurve::CurveRegion2` is filled planar material, including holes.
- `hypercurve::CurveString2` is an open or closed curve string without implied
  fill.
- `hypercurve::CurvePath2` preserves higher-order path topology.
- `hypermesh::TriangleMesh`, re-exported as `csgrs::TriangleMesh`, is reusable
  indexed triangle geometry and the input/output type for solid modeling.
- `csgrs::AttributedMesh<M>` is an optional, feature-gated boundary sidecar
  with one metadata value per triangle and optional authored normals. Modeling
  operations still consume its `TriangleMesh` geometry.
- `Real` is CSGRS's re-export of the exact-aware Hyperreal scalar.

Use Hypercurve or Hypermesh directly for kernel-level work. Use CSGRS when the
task is to describe a model, cross between curve and solid representations, or
exchange geometry with another format.

## Quick start

The example below uses the `csgrs 0.23.0` API, which requires Rust 1.95 or
newer. Add the crate to a project with `cargo add csgrs`, or install Rust with
[rustup](https://rustup.rs/) and run the example from this source checkout's root:

```sh
cargo run --example basic
```

It writes `drilled_cube.stl`. The program is included as `examples/basic.rs`.
`Csg` is a modeling session: it selects the predicate policy once and reports
the weakest certainty of the whole chain. Its methods, and the STRICT
convenience functions of `solid` and `curve`, accept ordinary integers, `Real`
values and exactly converted floats through `csgrs::IntoReal`; use
`csgrs::decimal("0.1")` or `csgrs::ratio(1, 10)` when you mean a decimal
value, because `0.1_f64` is not 1/10. Functions that take an explicit
`GeometryContext` take exact `Real` values.

<!-- quickstart:start -->
```rust
//! Strict-session subtraction of an extruded square opening from a cube.
//! Requires `curve` and `stl-io`. The certainty assertion covers the modeling
//! chain before terminal binary STL projection; it does not certify STL fidelity.
//! Writes or replaces `drilled_cube.stl` in the current working directory.

use csgrs::{Csg, GeometryCertainty, io::stl::to_stl_binary};

/// Builds a 12-unit cube with a through opening spanning X/Y 4..8, checks the
/// session receipt and writes binary STL. Modeling/export/IO errors propagate;
/// an unexpected certainty label panics at the assertion.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    // One session chooses the predicate policy and keeps the weakest
    // certainty of every operation in the chain.
    let m = Csg::strict();
    let body = m.cube(12)?;
    let opening = m.translate(&m.extrude(&m.square(4)?, 16)?, 4, 4, -2)?;
    let part = m.difference(&body, &opening)?;
    assert_eq!(m.certainty(), GeometryCertainty::Certified);

    std::fs::write("drilled_cube.stl", to_stl_binary(&part, "drilled_cube")?)?;
    Ok(())
}
```
<!-- quickstart:end -->

## Modeling API

The following is the useful public modeling surface. Generated API
documentation contains complete signatures, feature conditions, and errors.
API and serialization changes that need caller action are listed in
[`docs/MIGRATIONS.md`](docs/MIGRATIONS.md).

### Filled regions and open curves

Functions in `csgrs::curve` return native Hypercurve types.

The planar primitives and sampled outlines below take a final
`GeometryContext` and return `Result<GeometryOutcome<CurveRegion2>, ValidationError>`.
Pass `GeometryContext::STRICT` for certified decisions. Even a successful
empty region can depend on a dimension selected as zero by the approximate
policy. Carry its receipt into subsequent operations with `and_then`.
Negative dimensions, malformed rings, unresolved predicates,
and checked capacity/allocation failures remain failures through scalar
adapters and bindings.

Nonnegative primitive dimensions may produce canonical empty geometry when a
dimension is certified zero, after all arguments are checked. Sampled circles
and ellipses still require at least three segments; polygons require a valid
ring with at least three vertices. Use `curve::empty()` for explicit absence.
Compound constructors retain their documented positive-dimension/range
restrictions. A zero rounded-corner segment count selects the sharp rectangle;
corner radii are clamped to half the smaller dimension. Sampling still defines
a polygon and provides no analytic-surface fidelity bound.

Rounded rectangles retain every nonzero straight side between their tangent
endpoints. A positive `corner_segments = n` gives `n` equal-angle chords per
quarter-circle and at most `4 * (n + 1)` vertices; only proven coincident
endpoints are omitted. This corrects an earlier sampler that omitted distinct
tangent endpoints, cutting away part of the intended polygon. For example,
`rounded_rectangle(4, 2, 1/2, 1)` has area `15/2`, rather than `4`.
Existing rounded-rectangle and Gerber obround outputs may therefore gain
vertices and change exported bytes or previews. Regenerate derived artifacts;
this is a geometry correction, not a performance-only change.

The ring cache retains only successful strict constructions, keyed by owned
exact coordinate rows, in a thread-local FIFO of at most 64 entries. Approximate
requests may reuse those proofs but do not populate the cache. Failures are not
cached. The limit counts entries, not heap bytes; scalar growth, secondary
kernel allocation, total work and cancellation remain unbounded internally.

Arrows and trapezoids require positive widths and lengths. A trapezoid's
top offset can have either sign. An equal-width arrow omits duplicate
shoulders and retains its shaft and triangular head. `teardrop_cylinder`
propagates profile errors and combines construction and extrusion certainty.
[WASM shape constructors](bindings/js/WASM.md) return a `CurveRegionResultJs`
or throw a `GeometryError` with a diagnostic `code`.

Stars require at least three tips and `outer_radius > inner_radius > 0`;
teardrops require `length > width / 2` and at least two semicircle chords.
Eggs and squircles require at least three samples; hearts require eight.
Sectors require a positive radius, a nonzero signed sweep of at most 360 degrees,
and at least one chord. A full turn keeps the existing minimum of three circle
samples. A successfully regularized zero-area sample, such as a one-chord
semicircle, is canonical empty geometry. Supershapes require positive axes,
nonzero `n1`, at least three samples and defined powers at every sample.
Invalid input, undecided predicates, scalar-domain errors and capacity failures
remain distinct from successful empty results. Native topology failures retain
their cause. These sampled polygons carry no analytic-fidelity bound.

TrueType and Hershey text constructors return typed failures and retain
the certainty of their own decisions. Carry earlier construction receipts
through dependent operations with `GeometryOutcome::and_then`.

Rendered filled constructors:

| Preview | Function |
|---|---|
| <img src="docs/square.png" width="144" alt="Filled square with visible edges and vertices"/> | `curve::square(width: impl IntoReal, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/rectangle.png" width="144" alt="Filled rectangle with visible edges and vertices"/> | `curve::rectangle(width: impl IntoReal, height: impl IntoReal, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/circle.png" width="144" alt="Filled sampled circle with visible edges and vertices"/> | `curve::circle(radius: impl IntoReal, segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/right_triangle.png" width="144" alt="Filled right triangle with visible edges and vertices"/> | `curve::right_triangle(width: impl IntoReal, height: impl IntoReal, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/polygon.png" width="144" alt="Filled polygon with visible edges and vertices"/> | `curve::polygon(points: &[[Real; 2]], context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/rounded_rectangle.png" width="144" alt="Filled rounded rectangle with visible edges and vertices"/> | `curve::rounded_rectangle(width: impl IntoReal, height: impl IntoReal, corner_radius: impl IntoReal, corner_segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/ellipse.png" width="144" alt="Filled sampled ellipse with visible edges and vertices"/> | `curve::ellipse(width: impl IntoReal, height: impl IntoReal, segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/regular_ngon.png" width="144" alt="Filled regular polygon with visible edges and vertices"/> | `curve::regular_ngon(sides: usize, radius: impl IntoReal, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/curve_arrow.png" width="144" alt="Filled planar arrow with visible edges and vertices"/> | `curve::arrow(shaft_length: impl IntoReal, shaft_width: impl IntoReal, head_length: impl IntoReal, head_width: impl IntoReal, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/trapezoid.png" width="144" alt="Filled trapezoid with visible edges and vertices"/> | `curve::trapezoid(top_width: impl IntoReal, bottom_width: impl IntoReal, height: impl IntoReal, top_offset: impl IntoReal, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/star.png" width="144" alt="Filled star with visible edges and vertices"/> | `curve::star(num_points: usize, outer_radius: impl IntoReal, inner_radius: impl IntoReal, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/teardrop.png" width="144" alt="Filled teardrop with visible edges and vertices"/> | `curve::teardrop(width: impl IntoReal, length: impl IntoReal, segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/curve_egg.png" width="144" alt="Filled egg with visible edges and vertices"/> | `curve::egg(width: impl IntoReal, length: impl IntoReal, segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/squircle.png" width="144" alt="Filled squircle with visible edges and vertices"/> | `curve::squircle(width: impl IntoReal, height: impl IntoReal, segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/keyhole.png" width="144" alt="Filled keyhole with visible edges and vertices"/> | `curve::keyhole(circle_radius: Real, handle_width: Real, handle_height: Real, segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/reuleaux.png" width="144" alt="Filled Reuleaux polygon with visible exact curve edges and vertices"/> | `curve::reuleaux(sides: usize, diameter: Real, circle_segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/heart.png" width="144" alt="Filled heart with visible edges and vertices"/> | `curve::heart(width: impl IntoReal, height: impl IntoReal, segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/ring.png" width="144" alt="Filled annulus with visible exact curve edges and vertices"/> | `curve::ring(inner_diameter: Real, thickness: Real, segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/pie_slice.png" width="144" alt="Filled circular sector with visible edges and vertices"/> | `curve::pie_slice(radius: impl IntoReal, start_angle_deg: impl IntoReal, end_angle_deg: impl IntoReal, segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/crescent.png" width="144" alt="Filled crescent with visible exact curve edges and vertices"/> | `curve::crescent(outer_radius: Real, inner_radius: Real, offset: Real, segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/supershape.png" width="144" alt="Filled superformula shape with visible edges and vertices"/> | `curve::supershape(a: impl IntoReal, b: impl IntoReal, m: impl IntoReal, n1: impl IntoReal, n2: impl IntoReal, n3: impl IntoReal, segments: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/circle_with_keyway.png" width="144" alt="Circle with a keyway and visible exact curve edges"/> | `curve::circle_with_keyway(radius: Real, segments: usize, key_width: Real, key_depth: Real, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/circle_with_flat.png" width="144" alt="Circle with one flat and visible exact curve edges"/> | `curve::circle_with_flat(radius: Real, segments: usize, flat_distance: Real, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/circle_with_two_flats.png" width="144" alt="Circle with two flats and visible exact curve edges"/> | `curve::circle_with_two_flats(radius: Real, segments: usize, flat_distance: Real, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/involute_gear.png" width="144" alt="Filled involute gear profile with visible edges and vertices"/> | `curve::involute_gear(module: impl IntoReal, teeth: usize, pressure_angle_degrees: impl IntoReal, clearance: impl IntoReal, backlash: impl IntoReal, segments_per_flank: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/cycloidal_gear.png" width="144" alt="Filled cycloidal gear profile with visible edges and vertices"/> | `curve::cycloidal_gear(module: impl IntoReal, teeth: usize, generating_radius: impl IntoReal, clearance: impl IntoReal, segments_per_flank: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/involute_rack.png" width="144" alt="Filled involute rack profile with visible edges and vertices"/> | `curve::involute_rack(module: impl IntoReal, teeth: usize, pressure_angle_degrees: impl IntoReal, clearance: impl IntoReal, backlash: impl IntoReal, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/cycloidal_rack.png" width="144" alt="Filled cycloidal rack profile with visible edges and vertices"/> | `curve::cycloidal_rack(module: impl IntoReal, teeth: usize, clearance: impl IntoReal, segments_per_flank: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/airfoil_naca4.png" width="144" alt="Filled NACA four-digit airfoil with visible edges and vertices"/> | `curve::airfoil_naca4(max_camber: impl IntoReal, camber_position: impl IntoReal, thickness: impl IntoReal, chord: impl IntoReal, samples: usize, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/bezier.png" width="144" alt="Filled exact Bezier boundary with visible edge and vertex"/> | `curve::bezier_region(control: &[[Real; 2]], context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/metaballs_2d.png" width="144" alt="Filled planar metaball contours with visible edges and vertices"/> | `curve::metaballs(balls: &[(Point2, Real)], resolution: (usize, usize), iso_value: impl IntoReal, padding: impl IntoReal, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |
| <img src="docs/from_image.png" width="144" alt="Filled raster-traced region with visible edges and vertices"/> | `curve::from_image(img: &GrayImage, threshold: u8, context: GeometryContext) -> Result<GeometryOutcome<RasterTraceReport>, ValidationError>` |
| <img src="docs/truetype.png" width="144" alt="Filled TrueType glyph regions with visible edges and vertices"/> | `curve::truetype_text(text: &str, font_data: &[u8], scale: impl IntoReal, context: GeometryContext) -> Result<GeometryOutcome<CurveRegion2>, ValidationError>` |

`curve::empty()` is intentionally image-free because it contains no visible
geometry. `curve::polygon_points(points, context)` accepts a slice of native
Hypercurve `Point2` values and returns the same outcome as `curve::polygon`.

Pass a `GeometryContext` to each gear, rack or airfoil constructor.
The outcome pairs a `CurveRegion2` with the weakest certainty used to
validate the parameters and build the profile. Use `GeometryOutcome::and_then`
to carry that certainty into a dependent operation.
`solid::spur_gear_involute`, `spur_gear_cycloid`, and `helical_involute_gear`
propagate construction errors and consumed certainty into extrusion. Invalid
profiles are errors, including at zero thickness. For a helical gear,
`twist_degrees` is the total rotation about +Z across all slices.
A negative thickness reverses the direction of extrusion while keeping
the same rotation. Supply the twist directly, without a pitch-angle conversion.

Modules and chord lengths must be positive; clearance and backlash are
nonnegative. Involute pressure angles lie strictly between 0 and 90 degrees.
Involute gears need four teeth, cycloidal gears three, and racks one. Gear
flanks need two segments; cycloidal rack flanks need four. Derived root radii,
tooth widths, root gaps and first-lobe ordering must satisfy the documented
constructor inequalities. NACA camber and position are in `[0,10)`, thickness
in `(0,100)`, and sample count at least ten; positive camber requires positive
position. Undecided validation remains `Undecided`, count/byte-size overflow is
`ResourceExhausted`, and native causes remain typed. Checked buffer reservations
do not bound total native work, coefficient growth, heap bytes or cancellation.

These APIs preserve the existing finite sampled polygons. NACA coefficient
values remain the represented binary64 constants and retain the existing
trailing-edge closure. Local numerical certainty and native profile topology
do not certify fidelity to an intended analytic gear or airfoil surface.

Open constructors retain their native path/string topology:

| Preview | Function |
|---|---|
| <img src="docs/bezier_path.png" width="144" alt="Exact open Bezier path with visible edge and authored vertices"/> | `curve::bezier_path(control: &[[Real; 2]], context: GeometryContext) -> Result<GeometryOutcome<CurvePath2>, ValidationError>` |
| <img src="docs/bspline_path.png" width="144" alt="Exact open B-spline path with visible edge and authored vertices"/> | `curve::bspline_path(control: &[[Real; 2]], degree: usize, context: GeometryContext) -> Result<GeometryOutcome<CurvePath2>, ValidationError>` |
| <img src="docs/hilbert_strings.png" width="144" alt="Open Hilbert curve strings with visible edges and vertices"/> | `curve::hilbert_strings(boundary: &CurveRegion2, order: usize, padding: impl IntoReal, context: GeometryContext) -> Result<GeometryOutcome<Vec<CurveString2>>, ValidationError>` |
| <img src="docs/hershey_strings.png" width="144" alt="Open Hershey text curve strings with visible edges and vertices"/> | `curve::hershey_strings(text: &str, font: &hypercurve::hershey::Font<'_>, size: impl IntoReal, context: GeometryContext) -> Result<GeometryOutcome<Vec<CurveString2>>, ValidationError>` |

`bezier_path`, `bspline_path`, and `bezier_region` retain the exact control net.
Pass a `GeometryContext` and inspect the returned `GeometryOutcome` for
the geometry and its local predicate certainty. Choose a display tolerance
when projecting a path to a finite polyline. The construction receipt
does not certify the fidelity of that later projection.

A spline needs a positive degree smaller than the control count.
The native knot domain runs from zero to the number of controls minus
the degree. A Bézier region requires coincident endpoints. A retraced
boundary can regularize to an empty region. Use `ValidationError::kind()`
to distinguish invalid input, undecided closure and storage refusal.
Native line and spline failures retain their causes.

With `image-io`, pass a decoded grayscale image to `curve::from_image`.
Every pixel at or above the threshold contributes a closed unit square.
Rows keep their original direction. Exactness applies to this cell model.
Inspect the trace counts before passing its region to the next operation.

```rust
use csgrs::{GeometryContext, curve};
use image::{GrayImage, Luma};

fn main() -> Result<(), csgrs::Error> {
    let image = GrayImage::from_pixel(3, 2, Luma([128]));
    let policy = GeometryContext::STRICT;
    let trace = curve::from_image(&image, 128, policy)?;
    assert_eq!(trace.value.solid_pixel_count(), 6);
    assert_eq!(trace.value.boundary_edge_count(), 10);
    let bounds = trace
        .and_then(|report| curve::bounding_box(report.region(), policy))?
        .require_certified()?;
    assert!(bounds.is_some());
    Ok(())
}
```

Use `curve::hilbert_paths(boundary, order, padding, context)` for exact
clipping against the closed filled set. Each connected run retains its
source segment indices, parameter ranges, boundary overlaps and contact
evidence. Retained fragments can feed `CurvePath2::try_new` directly.
Use `curve::hilbert_strings` when only line strings are needed. It
reports `Unsupported` if a selected endpoint lacks scalar coordinates.

Orders range from 1 to 10. Nonnegative padding insets the bounding
rectangle. It provides no clearance guarantee from holes or other
boundaries. The grid point limit leaves trimming work and memory
unbounded. Even empty regions require valid inputs. Carry the boundary
receipt into the clipping result before extracting certified runs.

```rust
use csgrs::{GeometryContext, curve};

fn main() -> Result<(), csgrs::errors::ValidationError> {
    let policy = GeometryContext::STRICT;
    let runs = curve::square(8, policy)?
        .and_then(|region| curve::hilbert_paths(&region, 2, 1, policy))?
        .require_certified()?;
    assert_eq!(runs.len(), 1);
    assert_eq!(runs[0].fragments().len(), 15);
    Ok(())
}
```

The Hershey catalog is compiled into Hypercurve and exposed as
`hypercurve::hershey::fonts`; no font files or runtime parser are required.

Pass a final `GeometryContext` to both text constructors and inspect
the returned `GeometryOutcome`. Invalid fonts, missing glyphs, failed
outlines and undecided scales are errors, never successful empty or partial
text. Valid empty text, whitespace and blank glyphs remain empty after input
validation. Hershey sizes may be negative but must be provably nonzero;
Cartesian coordinates and horizontal spacing are preserved. `parts::annotate` also returns
`Result` and leaves the drawing unchanged if label construction fails.

TrueType outlines are native lines and quadratic/cubic Bézier curves. The
requested positive `Real` point size and layout arithmetic are exact, using
exactly `127/360` millimeters per point. Use an explicit finite projection for display or an
interchange format that requires polygons. Native curve construction certifies
the represented outline topology; it does not certify a display projection or
an extruded mesh that has not been separately validated.
`try_extrude` retains its documented finite-profile path for curved boundaries;
its local certainty certifies decisions about the sampled mesh, not exact
preservation of the curved font surface. STL adds a separate f32 quantization
boundary. Reimport validation establishes facts about that quantized mesh.

The font parser emits f32 coordinates, which are promoted exactly. Its rounding
of composite, variable or CFF outlines remains a format-boundary limitation;
local certification does not establish fidelity to coordinates before that
rounding. Layout is simple left-to-right glyph mapping with horizontal advances,
pair adjustments, newline, carriage return and four-space tabs, not shaping or
bidirectional text. Class-based pair adjustments respect glyph coverage. An
outline failure is distinct from a proved blank glyph; CFF2 outline absence
currently reports unsupported when blankness cannot be established. The
`truetype-text` feature includes `curve`.
Parsing and selected-glyph checks are not a complete font-file validator; the
parser's lazy handling of other table contents remains outside that guarantee.
Text buffers use checked reservations, but total computation, retained heap
bytes and cancellation are not internally bounded. Operation-local receipts do
not recover provenance discarded by an earlier construction.

Planar operations:

- `curve::boolean(&left, &right, operation, context)` for a regularized
  selection with a receipt. Use `curve::BooleanOp` to choose union, difference,
  intersection or XOR. Hypercurve's `CurveRegion2::boolean_regions` computes
  all four selections from one arrangement.
- `offset` with an explicit `OffsetCornerStyle2` (`Miter`, `Bevel`, or `Round`);
- `transformed`, `translated`, `rotated`, and `scaled`;
- `classify_xy`, `bounding_box`, `try_finite_profiles`, and `try_triangulate`.

`try_finite_profiles` is an explicit display/interchange projection. It is not a
replacement for the native curve topology.

Pass a `GeometryContext` last to `curve::transformed`, `translated`,
`rotated`, `scaled`, and `bounding_box`. Each successful operation returns a
`GeometryOutcome`. Use `and_then` to combine receipts. A consumer that needs
certified decisions can check the combined receipt with `require_certified`.

```rust
use csgrs::{GeometryContext, curve};

fn main() -> Result<(), csgrs::errors::ValidationError> {
    let policy = GeometryContext::STRICT;
    let bounds = curve::square(2, policy)?
        .and_then(|square| curve::scaled(&square, -2, 3, policy))?
        .and_then(|image| curve::translated(&image, 1, 0, policy))?
        .and_then(|image| curve::bounding_box(&image, policy))?
        .require_certified()?;
    assert!(bounds.is_some());
    Ok(())
}
```

`curve::classify_xy(&region, x, y, context)` returns a `GeometryOutcome` on
success. Its `value` is `curve::RegionPointLocation::{Inside, Outside, Boundary}`.
An undecided predicate is an error. Canonical empty regions classify outside.
An empty region inherited from an approximate operation can require approximate
permission even for a point query. Keep the receipt when chaining operations.

A `Matrix4` applied to a planar region must restrict to a nonsingular affine
map on `z = 0`, keep that plane in `z = 0`, and have constant nonzero homogeneous
weight. The weight is divided out, including negative or nonunit values.
The third column has no effect on an XY input. Perspective and out-of-plane
images return `UnsupportedTransform`; a constant zero weight with a nonzero
coordinate image returns `UnboundedTransform`. An all-zero homogeneous image
is invalid input. Unproved constraints remain undecided, or explicitly
qualified when the selected policy consumes approximate evidence. This corrects
the old behavior that ignored these components and could publish a different set.

Scalar adapters validate all three inputs. Z translation must preserve the
plane. Z scale has no effect on XY geometry. X/Y/Z rotations apply in that
order and their combined image must remain planar. An X half-turn reflects
the region. An X quarter-turn is unsupported. Native C calls require
certified transforms and bounds. [WASM](bindings/js/WASM.md) exposes
receipts and distinguishes boundary contact from an undecided predicate.

### Curves to solids

These functions consume a `CurveRegion2` and return a native `TriangleMesh`:

| Preview | Function |
|---|---|
| <img src="docs/extrude.png" width="144" alt="Planar star extruded into a solid with visible faces, edges, and vertices"/> | `curve::try_extrude(region: &CurveRegion2, height: Real, context: GeometryContext) -> Result<GeometryOutcome<TriangleMesh>, ValidationError>` |
| <img src="docs/extrude_vector.png" width="144" alt="Planar star vector-extruded into a solid with visible faces, edges, and vertices"/> | `curve::try_extrude_vector(region: &CurveRegion2, direction: Vector3, context: GeometryContext) -> Result<GeometryOutcome<TriangleMesh>, ValidationError>` |
| <img src="docs/extrude_twisted.png" width="144" alt="Planar star twist-extruded into a solid with visible faces, edges, and vertices"/> | `curve::extrude_twisted(input: &CurveRegion2, height: Real, twist_degrees: Real, end_scale: [Real; 2], slices: usize, context: GeometryContext) -> Result<GeometryOutcome<TriangleMesh>, ValidationError>` |
| <img src="docs/revolve.png" width="144" alt="Planar region revolved into a solid with visible faces, edges, and vertices"/> | `curve::revolve(region: &CurveRegion2, angle_degrees: Real, segments: usize, context: GeometryContext) -> Result<GeometryOutcome<TriangleMesh>, ValidationError>` |
| <img src="docs/sweep.png" width="144" alt="Planar region swept along a path into a solid with visible faces, edges, and vertices"/> | `curve::try_sweep(region: &CurveRegion2, path: &[Point3], context: GeometryContext) -> Result<GeometryOutcome<TriangleMesh>, ValidationError>` |
| <img src="docs/loft.png" width="144" alt="Corresponding planar sections lofted into a solid with visible faces, edges, and vertices"/> | `solid::loft(sections: &[Vec<Point3>]) -> Result<TriangleMesh, ValidationError>` |

The extrusions, `revolve` and `try_sweep` use the exact coordinates of a
profile bounded by lines. A profile with arc or curve boundaries is sampled
at `curve::SAMPLED_PROFILE_CHORD_ERROR` first, and the mesh's construction
evidence records the sampling.

A zero extrusion height is invalid input (`ZeroParameter`), not an empty
solid, for `try_extrude`, `try_extrude_vector` and `extrude_twisted`. Both
`extrude_twisted` end scales zero taper the profile to the apex
`(0, 0, height)`; one zero or a negative scale is rejected. A full turn of
`revolve` splits material at the axis and unites the signed swept polyhedra,
preserving their angular phase; even segment counts permit an equivalent
planar fold. Its legacy partial turn requires each loop to lie on one side
of the axis and can retain overlapping opposite-side boundaries with winding
two. Use `curve::revolve_solid(region, angle, segments, context)` for regularized
partial material: it accepts axis crossings and unites overlapping pieces
exactly. Both APIs construct segmented polyhedra. Point and edge contacts in
`revolve_solid` satisfy the closed PWN contract and can be nonmanifold.

### Solid construction

Functions in `csgrs::solid` return `TriangleMesh`:

| Preview | Function |
|---|---|
| <img src="docs/cube.png" width="144" alt="Cube with visible faces, edges, and vertices"/> | `solid::cube(width: Real) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/cuboid.png" width="144" alt="Cuboid with visible faces, edges, and vertices"/> | `solid::cuboid(width: Real, length: Real, height: Real) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/sphere.png" width="144" alt="Sampled sphere with visible faces, edges, and vertices"/> | `solid::sphere(radius: Real, segments: usize, stacks: usize) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/cylinder.png" width="144" alt="Sampled cylinder with visible faces, edges, and vertices"/> | `solid::cylinder(radius: Real, height: Real, segments: usize) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/ellipsoid.png" width="144" alt="Sampled ellipsoid with visible faces, edges, and vertices"/> | `solid::ellipsoid(radius_x: Real, radius_y: Real, radius_z: Real, segments: usize, stacks: usize) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/frustum.png" width="144" alt="Conical frustum with visible faces, edges, and vertices"/> | `solid::frustum(radius_bottom: Real, radius_top: Real, height: Real, segments: usize) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/frustum_between.png" width="144" alt="Conical frustum between two points with visible faces, edges, and vertices"/> | `solid::frustum_between(start: Point3, end: Point3, start_radius: Real, end_radius: Real, segments: usize) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/polyhedron.png" width="144" alt="Indexed polyhedron with visible faces, edges, and vertices"/> | `solid::polyhedron(points: &[[Real; 3]], faces: &[&[usize]]) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/octahedron.png" width="144" alt="Regular octahedron with visible faces, edges, and vertices"/> | `solid::octahedron(radius: Real) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/icosahedron.png" width="144" alt="Regular icosahedron with visible faces, edges, and vertices"/> | `solid::icosahedron(radius: Real) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/mesh_arrow.png" width="144" alt="Three-dimensional arrow with visible faces, edges, and vertices"/> | `solid::arrow(start: Point3, direction: Vector3, segments: usize, mirrored: bool) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/torus.png" width="144" alt="Sampled torus with visible faces, edges, and vertices"/> | `solid::torus(major_radius: Real, minor_radius: Real, major_segments: usize, minor_segments: usize) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/teardrop_cylinder.png" width="144" alt="Extruded teardrop solid with visible faces, edges, and vertices"/> | `solid::teardrop_cylinder(width: Real, length: Real, height: Real, shape_segments: usize, context: GeometryContext) -> Result<GeometryOutcome<TriangleMesh>, ValidationError>` |
| <img src="docs/spur_gear_involute.png" width="144" alt="Involute spur gear with visible faces, edges, and vertices"/> | `solid::spur_gear_involute(module: Real, teeth: usize, pressure_angle_degrees: Real, clearance: Real, backlash: Real, segments_per_flank: usize, thickness: Real, context: GeometryContext) -> Result<GeometryOutcome<TriangleMesh>, ValidationError>` |
| <img src="docs/spur_gear_cycloid.png" width="144" alt="Cycloidal spur gear with visible faces, edges, and vertices"/> | `solid::spur_gear_cycloid(module: Real, teeth: usize, generating_radius: Real, clearance: Real, segments_per_flank: usize, thickness: Real, context: GeometryContext) -> Result<GeometryOutcome<TriangleMesh>, ValidationError>` |
| <img src="docs/helical_involute_gear.png" width="144" alt="Helical involute gear with visible faces, edges, and vertices"/> | `solid::helical_involute_gear(module: Real, teeth: usize, pressure_angle_degrees: Real, clearance: Real, backlash: Real, segments_per_flank: usize, thickness: Real, twist_degrees: Real, slices: usize, context: GeometryContext) -> Result<GeometryOutcome<TriangleMesh>, ValidationError>` |
| <img src="docs/metaballs_3d.png" width="144" alt="Sampled metaball solid with visible faces, edges, and vertices"/> | `solid::metaballs(balls: &[MetaBall], resolution: (usize, usize, usize), iso_value: Real, padding: Real) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/sdf.png" width="144" alt="Sampled signed-distance-field solid with visible faces, edges, and vertices"/> | `solid::sdf(field: impl Fn(&Point3) -> Real, resolution: (usize, usize, usize), min: Point3, max: Point3, iso_value: Real) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/gyroid.png" width="144" alt="Bounded gyroid solid with visible faces, edges, and vertices"/> | `solid::gyroid_solid(bounds: &TriangleMesh, resolution: usize, scale: Real, iso_value: Real, wall_thickness: Real) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/schwarz_p.png" width="144" alt="Bounded Schwarz-P solid with visible faces, edges, and vertices"/> | `solid::schwarz_p_solid(bounds: &TriangleMesh, resolution: usize, scale: Real, iso_value: Real, wall_thickness: Real) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/schwarz_d.png" width="144" alt="Bounded Schwarz-D solid with visible faces, edges, and vertices"/> | `solid::schwarz_d_solid(bounds: &TriangleMesh, resolution: usize, scale: Real, iso_value: Real, wall_thickness: Real) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/gyroid_surface.png" width="144" alt="Bounded gyroid level surface with visible faces, edges, and vertices"/> | `solid::gyroid(bounds: &TriangleMesh, resolution: usize, scale: Real, iso_value: Real) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/schwarz_p_surface.png" width="144" alt="Bounded Schwarz-P level surface with visible faces, edges, and vertices"/> | `solid::schwarz_p(bounds: &TriangleMesh, resolution: usize, scale: Real, iso_value: Real) -> Result<TriangleMesh, ValidationError>` |
| <img src="docs/schwarz_d_surface.png" width="144" alt="Bounded Schwarz-D level surface with visible faces, edges, and vertices"/> | `solid::schwarz_d(bounds: &TriangleMesh, resolution: usize, scale: Real, iso_value: Real) -> Result<TriangleMesh, ValidationError>` |

Polyhedron faces must be simple and planar. Triangulation preserves each face's
authored winding, including concave faces, and accepts an explicitly repeated
closing coordinate. Crossed or self-touching faces return typed errors.
Polyhedron construction can represent open surfaces; validate the complete
mesh before using it as a solid. Unused positions remain structural data.

Loft sections are corresponding simple planar loops without a repeated closing
point. They have equal vertex counts (`MismatchedVertexCount` otherwise) and no
holes, and no correspondence is inferred. Each side quadrilateral is split
along the diagonal from vertex `i` of one section to vertex `i + 1` of the
next, so the side surface is that triangulation, not a bilinear or ruled
surface. Consecutive sections proved pointwise equal are coalesced. A completed
loft passes native closed-PWN validation before it is returned. This establishes
a consumable winding boundary, without promising an embedded surface or fidelity
to an unspecified continuous sweep. Context forms retain every consumed
predicate's certainty and native error cause. Section validation takes quadratic
edge-pair work; total work, heap bytes and cancellation remain unbounded internally.

`solid::empty()` is intentionally image-free. `sdf_expr` and
`sdf_expr_with_context` accept retained `hypersdf::SdfExpr` values and
produce the same SDF shape family. The `_with_context` sampling forms take a
`SampleOptions`; `SampleOptions::with_diagnostics()` also returns a sampling
report in the outcome's `SampledMesh`, and the default collects none, because
the report costs an exact sign and extremum comparison per sample. Requesting
it changes neither the mesh nor its certainty. All four SDF constructors return `Result`:
use `?` to propagate failures before passing a mesh downstream. Successful
empty level surfaces remain `Ok`; invalid expression domains, undecided
construction or extraction, and capacity exhaustion are errors with retained
native causes. `ValidationError::SdfSample` also records the failing grid index.
Grid dimensions below two are rejected. Diagnostic
queries also fail when their requested sign or extrema cannot be established.

`*_with_context` variants retain the certainty of the decisions consumed under
the selected policy, with or without requested diagnostics.
Expression construction remains strict under either meshing policy. Diagnostic
previews remain lossy and preserve only strict sign evidence; they may withhold
samples accepted approximately by the mesh operation. The display backend also
uses a chunk boundary convention that can omit final-layer faces. The modeling
path uses Hypermesh's `surface_nets_standalone`, which includes all faces
whose four incident cells are present in the grid. Hypermesh's
`surface_nets` keeps its documented chunk convention.
Numerical certification
of the sampled level surface establishes neither closed topology nor fidelity
to the continuous field. Check required topology separately and retain the
source expression when that distinction matters.

The SDF sampling path checks primary buffer capacities and reservations. Scalar
expression growth, secondary extraction/preview allocations, total work and
cancellation do not yet have internal bounds. The 3D metaball constructors share this native sampler and return `Result`.
`MetaBall` reexports Hypersdf's retained `Metaball`; its `influence` returns a
fallible exact inverse-square value, with no distant cutoff and a typed pole
error at the center. `metaballs_with_context` retains the certainty actually
consumed, with or without requested diagnostics.
Radii and iso values must be positive, padding nonnegative, and every requested
grid dimension at least two, including for empty inputs.

Extraction samples
`F = (iso - I)/(iso + I)`, where `I = sum(r² / distance²)`, and uses the exact
continuous limit `F = -1` at centers. The normalization preserves the intended
level set while making finite interpolation well-defined, including for
coincident centers. There is no distance cutoff, singularity sentinel or
`f32` vertex construction. Grid locations use conservative bounds and a
one-cell exterior border. Diagnostic sign counts and extrema describe F, with
negative meaning inside. This is not an analytic-surface fidelity guarantee.

The 2D `curve::metaballs` samples the same normalized field on the
core grid within the conservative bounds, without the 3D exterior
border. Field validation, bounds and sampling remain strict. The final
`GeometryContext` governs contour extraction and region admission. The
returned `GeometryOutcome` retains the certainty of those decisions. Hypercurve owns exact marching-squares edge crossings and material/hole
arrangement. Ambiguous cells retain the center-sample-sum sign rule (zero is
inside). Chords define a deterministic polygonal proposal, not an exact bilinear
level curve or certified approximation of the continuous field. Boundary samples
must be strictly exterior; unresolved decisions and unsupported arrangements
remain typed failures. Primary grid buffers are checked; total work, secondary
allocations, coefficient growth and cancellation remain internally unbounded.

Triangulation and linear extrusion use native certified line profiles and
Hypertri without finite-coordinate projection, including line-image Bézier
boundaries, holes, rational coordinates, and coordinates beyond `f64` range.
Other profile representations use a sampled finite path; source-curve fidelity and end-to-end provenance for that path remain
open targets. Rust extrusion adapters retain native errors, C-family bindings
retain status categories, and WASM extrusion/triangulation expose `GeometryError`
codes. Required topology is checked separately from numerical certainty.

Sampling arguments such as segments, stacks, slices, and resolution are
explicit tessellation choices; CSGRS has no global tolerance setting.

### Solid operations and queries

Native meshes retain a [construction evidence summary](docs/construction-evidence.md)
separately from operation-local certainty and topology proofs. It survives
extraction, transforms, Boolean composition and empty results. Raw buffer and
plain format imports expose missing history; bound binary STL artifacts retain
the summary through in-process export/import. The guide describes mutation,
the Boolean batch API migration, bindings, and remaining proof-replay limits.

`solid::SolidExt` supplies fluent native operations:

- `try_union`, `try_difference`, `try_intersection`, and `try_xor` use
  `GeometryContext::STRICT`;
- `try_union_with_context`, `try_difference_with_context`,
  `try_intersection_with_context`, and `try_xor_with_context` accept
  a `GeometryContext` and return `HypermeshResult<GeometryOutcome<TriangleMesh>>`;
- `transformed`, `translated`, `rotated`, `scaled`, `mirrored` and `centered`;
- `SolidExt::exact_bounds(&mesh)` for strict bounds;
- `visit_native_triangles`.

On `TriangleMesh` itself, use `mesh.has_paired_indexed_edges()?` to check
opposite uses of each indexed edge. The policy-dependent
`mesh.has_paired_geometric_edges(&context)?` identifies coincident
positions and checks face uniqueness and nondegeneracy before pairing
edges. Neither method checks vertex links or self-intersections.

The corresponding free functions and additional operations are:

- Booleans and transforms: `boolean`, `boolean_with_context`, `transform`,
  `rotate`, `scale`, `mirror`, `inverse`, `translation`, and `translation_to`;
- positioning and repetition: `bounding_box`, `center`, `float`, `merge`,
  `distribute_linear`, `distribute_grid`, and `distribute_arc`;
- topology/refinement: `subdivide`, `materialize_finite`,
  `convex_hull`, and `minkowski_sum`;
- geometric queries: `contains_point`, `ray_intersections`,
  `polyline_intersections`, and `dihedral_angle`;
- projections: `flatten` and `slice_z`;
- analysis: `exact_mass_properties`;
- application conversion: `to_bevy_mesh` when `bevymesh` is enabled;
- surface forms of implicit fields: `gyroid`, `schwarz_p`, and `schwarz_d`.

Hypermesh retains reusable bounds, topology, transform, convexity, and
Boolean facts on `TriangleMesh`. Cloning a mesh shares its immutable geometry
and retained facts.

`solid::empty()` is a valid operand for every modeling Boolean. Union can
accumulate from empty, and a subtraction that removes everything can feed the
next operation. Canonical empty geometry has neither positions nor triangles;
a mesh missing just one of those arrays remains an input error. The other
operand is still validated and regularized under the selected policy, even
when the result is necessarily empty. Conversion from a shared Hypermesh
Boolean batch gives empty rows zero positions as well as zero triangles;
nonempty rows share the batch's position allocation.

`ScalarMesh::{union, difference, intersection, xor}` and their context variants
preserve native Boolean failures as
`AdapterError::Construction(ValidationError::Mesh(...))`. Inspect
`ValidationError::kind()` or follow `std::error::Error::source`; the native
diagnostic text is retained. In the C ABI and its C++/Python/Go wrappers,
undecided mesh Booleans report `PREDICATE_UNDECIDED` (5), and invalid input
reports `VALIDATION_FAILED` (4), including malformed operands paired with
empty geometry. No failure publishes
a successful model.

Primitive constructors (`cube`, `cuboid`, `sphere`, `cylinder`, `ellipsoid`,
`frustum`, `frustum_between`, `octahedron`, `icosahedron`, `arrow`, and `torus`)
return `Result<TriangleMesh, ValidationError>`; propagate construction errors
with `?` before transforming or composing a model.
Negative dimensions/radii, invalid sample counts, undecided strict predicates,
unsupported torus representations, and unrepresentable buffer capacities are
errors, with structured variants retained by `AdapterError::Construction`.
Proven zero-size primitives remain canonical empty sets after validation of all
parameters. Cylinder/frustum height is directed, so negative height remains
supported. A cone may have one zero radius. Sample counts require at least three
segments and, for spheres/ellipsoids, two stacks. Nonempty tori require
`major_radius > minor_radius`; a zero minor radius represents the empty set.
Only successful constructions enter the primitive cache.

Modeling transforms (`solid::transform`, `rotate`, `scale`, `mirror`, and
`SolidExt::{transformed, translated}`) also return `Result<TriangleMesh,
ValidationError>`; propagate them with `?`. Their existing `try_` counterparts
remain equivalent. Invalid indices, singular transforms, invalid planes,
undecided predicates, and projective images crossing infinity fail explicitly.
The shared Hypermesh implementation validates indices and certifies a nonzero
homogeneous scale of constant sign on each triangle. Separate components may
have opposite signs. Native diagnostics remain available in
`ValidationError::Mesh` and `AdapterError::Construction`. Open surfaces and point
sets remain supported transform inputs; a transform does not certify topology.
Valid transforms of canonical empty geometry remain canonical empty.
Context variants report operation-local predicate certainty; they do not certify
the provenance of an earlier approximate construction. Transform work and
allocation do not yet have an internal total-work, heap-byte, or cancellation bound.

`solid::bounding_box` and `SolidExt::exact_bounds` return
`Result<Option<Aabb>, ValidationError>`. Planar `curve::bounding_box`
returns `Result<GeometryOutcome<Option<Aabb>>, ValidationError>`.
A completed empty query has no box. A point at the origin has a zero-size
box. Algebraically trimmed curves can have loose enclosing bounds. A
scalar export to floats can round the endpoints inward.
Mesh bounds validate
indices before reusing retained position facts; a bounds query does not validate
closed-solid topology. `solid::center` and `float` return `Result`; they
preserve canonical empty geometry and propagate bounds failures.

The six TPMS constructors (`gyroid`, `schwarz_p`, `schwarz_d`, and their `_solid`
forms) also return `Result<TriangleMesh, ValidationError>`. Resolutions below two
are rejected. Periods must be proved positive and solid wall
thickness must be proved nonnegative. Empty bounds and zero wall thickness
produce canonical empty geometry after parameter validation. Undecided bounds,
sample signs, interpolation, orientation, and native Surface Nets failures are
errors with their diagnostic category, never an empty model.
Certification concerns the sampled representation, not the continuous TPMS field.

These constructors make strict numerical decisions and retain exact sampled
coordinates. They do not certify fidelity to an analytic surface or attach
end-to-end provenance to a mesh. Buffer capacity checks and fallible reservations
report representational overflow and reservation failure. They do not bound total
work, scalar expression growth, peak heap usage, or allocator/process termination;
there is no constructor cancellation contract yet. Use external containment for
large or adversarial sample counts. Other legacy convenience operations that
replace errors with empty geometry remain an open migration target.

For sampled curved solids whose predicates remain undecided in strict mode,
select `GeometryContext::APPROXIMATE_512` explicitly:

```rust
use csgrs::{GeometryContext, Real, solid::{self, SolidExt}};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let body = solid::cuboid(Real::from(12), Real::from(12), Real::from(4))?;
    let drill = solid::cylinder(Real::from(2), Real::from(6), 16)?
        .translated(Real::from(6), Real::from(6), Real::from(-1))?;
    let result = body.try_difference_with_context(
        &drill,
        GeometryContext::APPROXIMATE_512,
    )?;
    println!("Predicate certainty: {:?}", result.certainty);
    let drilled_body = result.into_value();
    println!("Output triangles: {}", drilled_body.triangles.len());
    Ok(())
}
```

The context reaches Hypermesh's input validation, Boolean evaluation, and
output certification. `GeometryCertainty::Approximate512Consumed` means at
least one predicate used the terminal 512-bit interpretation. Operations
whose decisions are all certified still report `Certified` with this context.

The following operations take a context and return
`Result<GeometryOutcome<T>, _>`. The value `T` is a mesh, region, query
result or import report.

| Operation | Context-bearing API |
|---|---|
| Mesh transforms and positioning | `solid::transform_with_context`, `rotate_with_context`, `scale_with_context`, `mirror_with_context`, `center_with_context`, `float_with_context` |
| Mesh bounds and queries | `solid::bounding_box_with_context`, `contains_point_with_context`, `polyline_intersections_with_context`, `dihedral_angle_with_context` |
| Hulls, sums, copies, and polygon caps | `solid::convex_hull_with_context`, `minkowski_sum_with_context`, `minkowski_hull_with_context`, `distribute_linear_with_context`, `distribute_grid_with_context`, `distribute_arc_with_context`, `polyhedron_with_context`, `loft_with_context` |
| Projection and slicing | `solid::flatten_with_context`, `slice_z_with_context` |
| Native Real metaball meshing | `solid::metaballs_with_context` |
| Native Real SDF meshing | `solid::sdf_with_context`, `sdf_expr_with_context` |
| Curve construction | `curve::polygon`, `polygon_points`, `rectangle`, `square`, `circle`, `ellipse`, `regular_ngon`, `rounded_rectangle`, `bezier_path`, `bezier_region`, `bspline_path`, `involute_gear`, `cycloidal_gear`, `involute_rack`, `cycloidal_rack`, `airfoil_naca4` |
| Text and planar fields | `curve::truetype_text`, `hershey_strings`, `metaballs` |
| Curve transforms and queries | `curve::transformed`, `translated`, `rotated`, `scaled`, `bounding_box`, `classify_xy`, `hilbert_paths`, `hilbert_strings` |
| Mesh imports | `io::obj::from_obj_with_context`, `from_obj_attributed_with_context`, `io::dxf::from_dxf_with_context`, `io::vrml::from_vrml_with_context` |
| Gerber conversion | `io::gerber::import_gerber_with_context`, `export_gerber_with_options_and_context` |

`solid::minkowski_sum` adds the represented bounded closed-PWN solids,
including disconnected components and cavities. Unused positions do not change
that set. Both operands are validated before empty identities. Convexification
of all stored vertex sums is `solid::minkowski_hull`. Context variants preserve operation-local certainty and typed
native failures. Bare meshes do not retain an earlier operation's provenance.

`solid::minkowski_sum_with_options` accepts native `hypermesh::MinkowskiOptions`
with cell, convex-pair and per-pair vertex-sum limits and cooperative cancellation.
Defaults add no count limit; these controls are not total-work or heap-byte
bounds. JavaScript exposes `minkowskiSumWithLimits` with the same three counts,
and `minkowskiHull` / `minkowskiHullWithContext` for explicit convexification.
Each JavaScript count must be a finite integer from 0 through 4,294,967,295;
invalid counts raise `invalid_input`, including on empty operands.
Minkowski failures are `GeometryError` objects with a machine-readable `code`.


Curve composites such as `ring`, `crescent`, and `circle_with_keyway` pass their
existing context through component construction, transforms, and Booleans.
`solid::merge` and the strict `distribute_linear`, `distribute_grid`, and
`distribute_arc` wrappers return `Result`. Merge calls native `TriangleMesh::try_concatenate`: it validates and
rebases indices, preserves buffer order, open surfaces and winding multiplicity,
and does not compute a Boolean union. Existing native PWN facts retain their
qualification when concatenated; structural copying does not certify topology.

Distribution accepts canonical empty geometry and closed PWN sources, including
balanced nonmanifold inputs. Native validation applies even to zero-copy,
single-copy and disjoint layouts. Linear direction must be provably nonzero,
including for an empty result. Signed/zero spacing and signed arc radius remain
supported; a single arc copy uses the angular midpoint. Context forms preserve
consumed certainty and native failure causes. Invalid input, undecided
predicates and capacity exhaustion are typed errors, never empty successful models.

Copy counts, aggregate buffer sizes and owned vector reservations are checked
before creating copies. Empty sources require no copy buffers. These checks do
not bound total work, retained heap bytes, scalar growth, secondary allocations
or cancellation. A local receipt does not recover inherited construction
provenance. Native `validate_closed_pwn` shares Boolean input validation without
requiring a bounds query or constructing an output mesh.

Mesh distributions, flattening, and slicing retain certainty in their caches
and include the policy in cache keys. Their context-bearing APIs report
undecided predicates as errors rather than substituting empty geometry.

Scalar mesh adapters expose `union_with_context`, `difference_with_context`,
`intersection_with_context`, `xor_with_context`, and context-bearing transform,
positioning, bounds, and polyhedron methods. Scalar curve adapters take the context as
the last argument to `transform`, `translate`, `rotate`, `scale`, and
`bounding_box`. Their polygon constructor also has a policy-aware form.
JavaScript planar transforms and bounds take a final Boolean selecting
approximate permission. The result records actual consumption in
`approximate512Consumed`. Invalid inputs and unsupported operations
still throw.

Rendered solid operations:

| Preview | Function |
|---|---|
| <img src="docs/inverse.png" width="144" alt="Solid with inverted triangle winding and visible topology"/> | `solid::inverse(mesh: &TriangleMesh) -> TriangleMesh` |
| <img src="docs/convex_hull.png" width="144" alt="Convex hull with visible faces, edges, and vertices"/> | `solid::convex_hull(mesh: &TriangleMesh) -> HypermeshResult<TriangleMesh>` |
| <img src="docs/minkowski_sum.png" width="144" alt="Minkowski sum with visible faces, edges, and vertices"/> | `solid::minkowski_sum(left: &TriangleMesh, right: &TriangleMesh) -> Result<TriangleMesh, ValidationError>` |

### Solids to planar geometry

The inverse dimensional conversions preserve native Hypercurve topology:

| Preview | Function |
|---|---|
| <img src="docs/flatten.png" width="144" alt="Filled planar projection of a three-dimensional solid with visible exact edges and vertices"/> | `solid::flatten(mesh: &TriangleMesh) -> Result<CurveRegion2, ValidationError>` |
| <img src="docs/slice_z.png" width="144" alt="Filled planar slice of a three-dimensional solid with visible exact edges and vertices"/> | `solid::slice_z(mesh: &TriangleMesh, z: Real) -> Result<SliceResult, ValidationError>` |

`flatten` unions the XY projections of all triangle faces, omitting projected
faces of zero area. `slice_z` returns filled closed sections, open curve strings,
and higher-order paths separately. Closed sections and coplanar faces use
signed nonzero winding: holes stay empty, equally oriented shells accumulate,
and opposite traversals cancel. The sections approached from above and below
are united, preserving cuts through shared edges and coplanar caps. Isolated
point contacts are omitted by this regularized area/wire carrier.

Both functions return `Result`. Invalid indices and undecided predicates are
errors, not empty geometry. The context variants retain aggregate operation-local certainty. They do not
certify inherited construction intent or input manifoldness, nor impose an
internal total-work, memory-byte or cancellation bound. Native Hypermesh
section records retain source triangles, edges and exact interpolation
parameters; the planar return value does not expose those mesh-source records.

### Metadata

Enable `attributed` when a renderer or interchange boundary needs aligned
face information:

```rust
use csgrs::{AttributedMesh, Real, solid};

let geometry = solid::cube(Real::from(2)).expect("positive cube width");
let attributed = AttributedMesh::from_uniform(geometry, "housing");
assert_eq!(
    attributed.face_metadata().len(),
    attributed.geometry().triangles.len()
);
```

`AttributedMesh::new` validates one metadata row per triangle.
`with_authored_normals` additionally validates one normal per position.
`geometry`, `face_metadata`, `authored_normals`, `into_parts`, and
`map_metadata` expose the sidecar without duplicating modeling behavior.

## File formats

Feature-gated functions live under `csgrs::io`:

| Format | Import | Export |
|---|---|---|
| STL | `stl::from_stl` | `to_stl_ascii`, `to_stl_binary` |
| OBJ | `obj::from_obj` | `to_obj`, `write_obj` |
| PLY | — | `to_ply`, `write_ply` |
| AMF | — | `to_amf`, `to_amf_with_color`, `write_amf` |
| glTF/GLB | `gltf::from_gltf` | `to_gltf`, `write_gltf`, `to_gltf_scene`, `write_gltf_scene` |
| VRML 2.0 | `vrml::from_vrml` | — |
| DXF | `dxf::from_dxf` | `dxf::to_dxf` |
| SVG | `svg::import_svg` | `svg::export_svg` |
| Gerber | `gerber::import_gerber` | `gerber::export_gerber` |

Triangle importers return `TriangleMesh`; glTF and VRML return it in an
import report's `mesh` field. Curve importers return distinct
filled, string, and path carriers where the source format can contain more
than one topology kind. Mesh exporters accept `TriangleMesh` directly, and
planar exporters accept native `CurveRegion2` values.

Native graphics failures in PLY/glTF export (including `GltfSceneObject::new`)
and invalid OBJ vertex references return `IoError::Construction`. Inspect
`source.kind()` to distinguish invalid input from an undecided predicate, and
`std::error::Error::source()` to inspect the retained native cause. The same
diagnostics reach the corresponding `write_*` functions before any bytes are
written; a later stream I/O error can leave a written prefix.

The display prefix is `"<format> construction failed:"`, followed by the
native diagnostic. PLY/glTF cache only
successful output, so an undecided normal can be retried after stronger proof.
Their four-entry, per-thread FIFO caches retain owned geometry and output
strings; the entry limit is not a heap-byte bound, and no reset/disable API is
provided. Export remains a format projection, with topology validation and
source-geometry fidelity requiring their own checks.

PLY writes each selected binary64 position and normal value exactly in decimal,
using the same formatter as OBJ and ASCII STL, with up to 1074 fractional
digits where a value needs them. This preserves the selected finite projection, not arbitrary exact source
geometry. PLY carries no construction receipt; a consumer validating a parsed
mesh establishes a new claim about its projected coordinates and topology.
AMF spells its binary64 coordinates and color components with the same
formatter, so a coordinate of `2^-70` is no longer written as zero.

glTF supports canonical empty meshes, named empty scene objects, and scenes
with no objects. Empty objects become named nodes without meshes; a scene
with no objects omits its node list. No zero-count accessors or empty buffers
are emitted. Self-contained JSON and GLB imports accept these scenes as
canonical empty geometry, which can continue through transforms and Booleans.
Positions without triangles remain invalid export input. Duplicate object
names and native geometry failures still fail before writing output.

A document without a scene is rejected as `Unsupported`: a glTF library asset can be valid without a scene to
flatten. Invalid node forests, zero-count accessors, invalid references, and
unreadable or mistyped triangle indices return errors before traversal or
reading; indices are never silently replaced. Valid scene traversal is
iterative, including deep hierarchies. This does not establish internal total
work, allocation, or cancellation bounds, or full glTF conformance.

Import flattens node transforms in binary64 from glTF binary32 inputs,
then promotes the resulting coordinates to exact scalars. The imported mesh
records missing source history and, when coordinates were consumed, coordinate
projection. An empty import consumes no coordinates. A later strict proof
establishes facts about the imported set; glTF carries no receipt certifying
the source construction or preservation of its exact geometry.

## Boundary adapters

`csgrs::adapter` provides opt-in primitive-scalar wrappers over native
geometry:

- scalar policies: `RawReal`, `F32`, `F64`, and `I128`;
- solid boundary: `ScalarMesh<A>`;
- curve boundary: `ScalarCurve<A>`;
- result carriers: `GraphicsMesh`, `IndexedMeshBuffers`, and `Aabb3`.

Conversions happen only at ingress and egress. Float output is fallible when
coordinates are not finite; integer output requires an exact, in-range
integer. The adapters do not implement another geometry kernel.

For `ScalarCurve`, pass a final `GeometryContext` to `square`, `rectangle`,
`circle`, `polygon` and `boolean`. Keep each input's receipt when combining
regions. Here the cutter removes the right half of a square. The integer
adapter exports coordinates only when the remaining bounds are requested.

```rust
use csgrs::{GeometryContext, adapter::CurveRegionI128, curve::BooleanOp};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let context = GeometryContext::STRICT;
    let bounds = CurveRegionI128::square(4, context)?
        .and_then(|square| {
            square.translate(2, 0, 0, context)?.and_then(|cutter| {
                square.boolean(&cutter, BooleanOp::Difference, context)
            })
        })?
        .and_then(|remaining| remaining.bounding_box(context))?
        .require_certified()?
        .expect("the left half remains");
    assert_eq!(bounds.mins, [0, 0, 0]);
    assert_eq!(bounds.maxs, [2, 4, 0]);
    Ok(())
}
```

The C ABI is the sibling
[`csgrs-ffi`](https://github.com/timschmidt/csgrs/tree/main/crates/csgrs-ffi) crate. C++, Go, Python,
and TypeScript wrappers are documented in [bindings](bindings/README.md).
The `wasm` feature provides browser-oriented wrappers over the same core;
the [WASM binding guide](bindings/js/WASM.md) covers ownership, named certainty
receipts, and decided/boundary/uncertain point-query status.

## Features

Default features provide the common modeling and interchange surface. For
smaller builds use `default-features = false`. Optional dependencies are not
features of their own; enable the feature that names the capability.

| Feature | Default | Adds |
|---|---|---|
| `curve` | yes | native curve grammar and curve-to-solid operations |
| `attributed` | no | aligned metadata/authored-normal boundary carrier |
| `stl-io`, `obj-io`, `ply-io`, `amf-io` | yes | triangle interchange |
| `gltf-io`, `vrml-io`, `dxf-io` | yes | scene and CAD interchange |
| `gerber-io` | yes | Gerber curve interchange |
| `svg-io` | no | SVG curve interchange |
| `offset` | no | enables `curve` only; Hypercurve's `CurveRegion2::offset` is not feature-gated |
| `truetype-text`, `hershey-text`, `image-io` | yes | text and raster curve construction; `image-io` traces a decoded `GrayImage` and enables no image codecs |
| `metaballs`, `sdf` | yes | sampled implicit geometry |
| `bevymesh` | no | Bevy conversion |
| `wasm` | no | WebAssembly/browser wrappers |
| `dispatch-trace` | no | computation-path evidence for tests and benchmarks |
| `bench-feature-pipeline` | no | internal: every feature the benchmark pipeline measures; not an API |

A minimal curve-and-solid build is:

```toml
[dependencies]
csgrs = { version = "0.23.0", default-features = false, features = ["curve", "stl-io"] }
```

For WebAssembly:

```sh
cargo install wasm-pack
wasm-pack build --profile wasm --target bundler --out-dir pkg -- --features wasm
```

## Correctness boundaries

The stack-wide [admission protocol](docs/admission.md) defines the proof,
certainty, cache, boundary, and validation requirements for extensions.
The [properties execution ledger](docs/properties-status.json) records the
remaining work and its evidence; unverified items are not completion claims.

- Topology-sensitive decisions use `Real` and the Hyper predicate stack.
- Boolean inputs must meet Hypermesh's documented finite, closed, oriented
  solid preconditions. Keep structured `try_*` errors.
- Sampled circles, text, raster contours, implicit fields, and graphics
  buffers remain explicit approximations at caller-chosen resolutions.
- `CurveRegion2`, `CurveString2`, and `CurvePath2` have different meanings;
  CSGRS does not hide them behind a combined 2D facade.
- `TriangleMesh` is authoritative geometry. `AttributedMesh` stores only
  aligned boundary attributes.
- Bevy, WebAssembly, scalar adapters, FFI, and serialization are application
  boundaries; their finite projections never become topology truth.

`solid::cache::with_policy` gives synchronous callers explicit per-cache entry
limits. `CachePolicy::DISABLED` clears grammar caches and retains no new entries;
`policy`, `usage`, and `clear` expose their state. Scopes restore the prior policy
on return or unwinding, and limits apply independently on each thread. These are
entry budgets, not byte budgets. See the [cache contract](src/solid/cache.rs) for
key identity, FIFO eviction, nesting, and certainty semantics.

## Performance and hard tests

The [exactCorelib comparison harness](crates/comparisons/INTEGRATION.md) keeps
the pinned historical audit archive beside runnable native comparisons.
Its validation record distinguishes current test and benchmark execution
checks from historical timing, memory, and numerical claims.

The reproducible harness, CSV schema, dependency policy, and interpretation
rules are in [benchmarks/README.md](benchmarks/README.md). Retained
measurements and optimization notes are in [PERFORMANCE.md](PERFORMANCE.md).

The serialized suite compares CSGRS, CGAL EPECK, and tight-tolerance
OpenCascade across 66 shared construction, transform, Boolean, analysis, and
I/O workloads. That includes deterministic 8,020-triangle concave-labyrinth
and 36,096-triangle level-3 Sierpiński-foam meshes. Rust comparisons add
`boolmesh`, `manifold-rust`, and `tri-mesh` where their representations
overlap.

Set `YEAHRIGHT_BENCH=1` for benchmark runs that should download the optional
public-domain YeahRight corpus into `target/benchmark-fixtures/yeahright`.

## Examples

The `examples` directory covers primitives, native curve extrusion, Booleans,
transforms, hulls, Minkowski sums, metadata, adapters, and interchange. The
Nuxt WebAssembly demo is under
[examples/wasm-nuxt4](examples/wasm-nuxt4/README.md).

Community integrations:

- [csgrs-bevy-example](https://github.com/timschmidt/csgrs-bevy-example)
- [csgrs-egui-example](https://github.com/timschmidt/csgrs-egui-example)
- [csgrs-egui-wasm-example](https://github.com/timschmidt/csgrs-egui-wasm-example)
- [csgrs-druid-example](https://github.com/timschmidt/csgrs-druid-example)

## References

These are the authoritative mathematical and interchange references for the
crate:

- Nicholas M. Patrikalakis, Takashi Maekawa, and Wonjoon Cho,
  [*Shape Interrogation for Computer Aided Design and Manufacturing*](https://web.mit.edu/hyperbook/Patrikalakis-Maekawa-Cho/),
  MIT Press. The curve/surface, intersection, robustness, and offset chapters
  motivate the separation of representation, interrogation, and presentation.
- Jonathan Richard Shewchuk,
  [“Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric Predicates”](https://www.cs.cmu.edu/~quake/robust.html),
  *Discrete & Computational Geometry* 18, 1997, pp. 305–363. This is the
  primary reference for sign-correct adaptive predicates.
- Chee K. Yap,
  [“Towards Exact Geometric Computation”](https://doi.org/10.1016/0925-7721(95)00040-2),
  *Computational Geometry* 7, 1997, pp. 3–23. This informs the separation
  between exact decisions and explicit approximation boundaries.
- Ucamco,
  [Gerber Layer Format specifications](https://www.ucamco.com/en/gerber/downloads),
  the normative source for the Gerber adapter.
- W3C, [Scalable Vector Graphics (SVG) 2](https://www.w3.org/TR/SVG2/),
  the normative source format adapted through Hypercurve.
- Khronos Group,
  [glTF 2.0 specification](https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html),
  the normative scene and buffer format for the glTF adapter.
## Acknowledgements

CSGRS began as a Rust translation of Evan Wallace's
[CSG.js](https://github.com/evanw/csg.js), released under the MIT license.
That lineage and copyright notice remain in [LICENSE](LICENSE).

The crate builds on work by the Hyperreal, Hyperlattice, Hyperlimit,
Hypercurve, Hypertri, Hypermesh, Hyperphysics, and Hypersdf contributors and
the upstream format/rendering crates named in `Cargo.toml`.

The compiled single-stroke font catalog was created by Dr. A. V. Hershey at
the U.S. National Bureau of Standards. Its source distribution format was
created by James Hurt of Cognition, Inc.; the integrated Rust representation
is not the U.S. NTIS distribution format.

## Contributing and license

Run the release checks before submitting changes:

```sh
cargo fmt --all -- --check
cargo test --all-features
cargo clippy --all-features --all-targets -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --all-features --no-deps
cargo check --all-features --benches
```

Discussion is available in the
[CSGRS Discord community](https://discord.gg/9WkD3WFxMC). CSGRS is available
under the [MIT License](LICENSE).
