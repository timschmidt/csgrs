//! Exact constructors return owned bodies or sheets with bound entity access.
//!
//! Each result pairs a validated model with an ordered selection. Refused
//! wire, shell and selection ID buffers report numeric exhaustion through
//! [`ConstructionError::Build`] and [`crate::BuildError::Geometry`]. An
//! impossible buffer layout reports a numeric range error. A failed native
//! contour copy preserves the planar storage diagnostic. Retry from the
//! inputs after a refusal. No partial selection is published. These checks
//! place no total memory limit on construction or validation.

use super::*;
/// Specify one enclosed prismatic cavity for [`extrude_with_voids`].
pub use crate::construction::ExtrusionVoid;
/// Specify one enclosed spherical cavity for [`sphere_with_voids`].
pub use crate::construction::SphereVoid;
use crate::reservation::geometry_vec;
use hypercurve::{Contour2, CurvePath2, CurveRegion2};

/// Attach the single admitted solid to its own revision. Propagate
/// any refusal of the result ID buffer before publishing the body.
fn one_body((model, solid): (ArenaModel, SolidId)) -> Result<BodySet, ConstructionError> {
    Ok(BodySet::from_parts(model, geometry_vec([solid])?))
}

/// Select the constructed face without inferring a closed volume.
/// A refused selection buffer drops the unpublished sheet.
fn one_sheet((model, face): (ArenaModel, FaceId)) -> Result<SheetSet, ConstructionError> {
    Ok(SheetSet::from_parts(model, geometry_vec([face])?))
}

/// Constructs one exact axis-aligned cuboid as a validated canonical model.
///
/// The returned solid is bounded by six outward-oriented parameterized planes.
/// Its twelve topological edges are shared by twenty-four independent face-local
/// pcurves.
pub fn cuboid(min: Point3, max: Point3) -> Result<BodySet, ConstructionError> {
    crate::construction::cuboid(min, max).and_then(one_body)
}

/// Constructs one exact trimmed planar face in an authored parameter frame.
///
/// The outer [`CurvePath2`] is normalized counterclockwise and every hole is
/// normalized clockwise. Complete path simplicity, pairwise non-contact, hole
/// containment, and non-nesting are certified by Hypercurve before topology is
/// authored. Procedural parallels and source restrictions retain their exact
/// definitions and selected endpoints when no native image is available.
/// Line, rational Bézier, and non-periodic NURBS carriers retain
/// their native persistent families and domains; other exact path families
/// are promoted without approximation to persistent rational Bézier or NURBS
/// carriers. The returned model contains one validated open shell and no
/// solid.
/// Eligible retained line/arc images use Hypercurve's complete image proof
/// before the same path validators. Their new spatial parameters are native
/// image parameters, not a persisted map to the authoring chart.
pub fn planar_face(
    outer: &CurvePath2,
    holes: &[CurvePath2],
    origin: Point3,
    u: Vector3,
    v: Vector3,
) -> Result<SheetSet, ConstructionError> {
    crate::construction::planar_face(outer, holes, origin, u, v).and_then(one_sheet)
}

/// Constructs one finite rectangular patch of an exact extrusion surface.
///
/// The profile parameter is retained as `u`; `v_start` and `v_end` are
/// strictly ordered signed coefficients of `direction`. The two profile edges
/// retain the profile's exact curve family and native domain, while the two
/// connector edges are exact lines. Selected profile endpoints retain their
/// source parameters and spatial points; coordinate correspondences certify
/// each complete boundary image without materializing those endpoints. The
/// returned model contains one validated open shell and no solid.
pub fn extrusion_patch(
    profile: Curve3,
    direction: Vector3,
    v_start: Real,
    v_end: Real,
) -> Result<SheetSet, ConstructionError> {
    crate::construction::extrusion_patch(profile, direction, v_start, v_end).and_then(one_sheet)
}

/// Constructs one finite rectangular patch of an exact revolution surface.
///
/// `angle_start` and `angle_end` are strictly ordered and must span less than
/// one full period; complete revolutions require explicit periodic
/// subdivision. The profile's exact curve family and native parameter domain
/// are retained on both meridians. Its complete interval must carry an exact
/// strict axis-clearance certificate; unsupported higher-degree contact
/// problems return [`ConstructionError::UnsupportedRevolutionProfile`]. Selected
/// meridian endpoints retain their exact latitude origins through rotation
/// curves and complete coordinate image proofs. Face admission rechecks the
/// retained profile's axis clearance during native replay. The returned model
/// contains one validated open shell and no solid; global embedding is not proved.
pub fn revolution_patch(
    profile: Curve3,
    axis_origin: Point3,
    axis: Vector3,
    angle_start: Real,
    angle_end: Real,
) -> Result<SheetSet, ConstructionError> {
    crate::construction::revolution_patch(profile, axis_origin, axis, angle_start, angle_end)
        .and_then(one_sheet)
}

/// Build one open tensor-product rational Bézier sheet on the unit square.
///
/// Supply at least two rows of at least two controls each. Column indices
/// advance in u, row indices in v. The rectangular weight net must match
/// the controls and have strictly positive entries. The perimeter uses
/// the extreme rows and columns directly. Invalid data or an unverified
/// trim fails construction.
pub fn rational_bezier_patch(
    control_points: Vec<Vec<Point3>>,
    weights: Vec<Vec<Real>>,
) -> Result<SheetSet, ConstructionError> {
    crate::construction::rational_bezier_patch(control_points, weights).and_then(one_sheet)
}

/// Build one open sheet from a clamped tensor-product NURBS patch.
///
/// Use the same row, column and positive weight convention as
/// [`rational_bezier_patch`]. On each axis the degree must be positive
/// and smaller than the control count. Supply a nondecreasing clamped
/// knot sequence of length `count + degree + 1`. The boundary curves
/// retain the native knots and degrees. Invalid data, undecided comparisons
/// or failure to certify the trimmed face aborts construction.
pub fn nurbs_patch(
    u_degree: usize,
    v_degree: usize,
    control_points: Vec<Vec<Point3>>,
    weights: Vec<Vec<Real>>,
    u_knots: Vec<Real>,
    v_knots: Vec<Real>,
) -> Result<SheetSet, ConstructionError> {
    crate::construction::nurbs_patch(
        u_degree,
        v_degree,
        control_points,
        weights,
        u_knots,
        v_knots,
    )
    .and_then(one_sheet)
}

/// Build one validated sheet shell and select its faces in patch order.
///
/// Match whole boundaries by exact endpoints, allowing reversed traversal.
/// The curves must share a family and have equal degrees and domains, matching
/// knots where applicable, and projectively equal controls up to a common
/// weight scale. Each face keeps its own pcurve and uses the common edge
/// in the opposite direction from its neighbor. Unmatched boundaries stay
/// open. Empty and disconnected patch lists fail. Matching the perimeter
/// proves neither global injectivity nor a filled solid.
pub fn tensor_patch_shell(patches: Vec<TensorPatch>) -> Result<SheetSet, ConstructionError> {
    let (model, faces) = crate::construction::tensor_patch_shell(patches)?;
    Ok(SheetSet::from_parts(model, faces))
}

/// Constructs a right circular cylinder on the positive z axis.
///
/// The base center is the model origin. `radius` and `height` must be
/// certified positive. The result uses four exact quarter-circle edges on
/// each cap, four axial edges, two planar caps, and four trimmed faces sharing
/// one native cylindrical surface. No polygonal approximation is introduced.
pub fn cylinder(radius: Real, height: Real) -> Result<BodySet, ConstructionError> {
    crate::construction::cylinder(radius, height).and_then(one_body)
}

/// Constructs one exact sphere centered at the model origin.
///
/// The sphere is represented by one complete closed-surface face. No
/// artificial longitude seam, collapsed pole edge, or tolerance sewing is
/// introduced.
pub fn sphere(radius: Real) -> Result<BodySet, ConstructionError> {
    crate::construction::sphere(radius).and_then(one_body)
}

/// Constructs one exact origin-centered sphere with disjoint spherical voids.
///
/// All radii must be positive. Each center distance from the origin plus
/// its cavity radius must be strictly less than the outer radius. Each
/// pair of centers must be farther apart than the sum of their radii.
/// Every boundary is one complete face, oriented inward for a cavity.
/// Refusal of the nesting table returns [`ConstructionError::Build`]
/// with numeric exhaustion before the solid claims any shell.
pub fn sphere_with_voids(radius: Real, voids: &[SphereVoid]) -> Result<BodySet, ConstructionError> {
    crate::construction::sphere_with_voids(radius, voids).and_then(one_body)
}

/// Builds a standard z-axis truncated cone with exact circular caps.
///
/// The base lies at `z = 0`, the top at `z = height`, and
/// `base_radius > top_radius > 0`.
pub fn cone_frustum(
    base_radius: Real,
    top_radius: Real,
    height: Real,
) -> Result<BodySet, ConstructionError> {
    crate::construction::cone_frustum(base_radius, top_radius, height).and_then(one_body)
}

/// Builds a standard z-axis ring torus centered at the origin.
///
/// Sixteen exact parameter patches share 32 native circular edges on one
/// analytic torus surface. `major_radius` must be strictly greater than the
/// positive `minor_radius`.
pub fn torus(major_radius: Real, minor_radius: Real) -> Result<BodySet, ConstructionError> {
    crate::construction::torus(major_radius, minor_radius).and_then(one_body)
}

/// Extrudes one exact simple line/arc contour between two z coordinates.
///
/// One complete circular arc suffices for a disk. Native circular segments
/// remain circular on the caps and generate exact
/// extrusion surfaces on the sides. The contour is normalized to
/// counterclockwise orientation; no chords or sampled replacements are
/// authored.
pub fn extrude_contour(
    contour: &Contour2,
    z_min: Real,
    z_max: Real,
) -> Result<BodySet, ConstructionError> {
    crate::construction::extrude_contour(contour, z_min, z_max).and_then(one_body)
}

/// Extrude each line/arc contour region as a separate solid in input order.
///
/// Each tuple supplies an outer loop and its holes. Check strict containment,
/// separation and absence of nested holes within that tuple. Normalize the
/// outer loop counterclockwise and holes clockwise. Separate tuples can
/// overlap. No cross-tuple disjointness check or Boolean union is performed.
/// Require `z_min < z_max` even for an empty batch.
pub fn extrude_contour_regions(
    regions: &[(Contour2, Vec<Contour2>)],
    z_min: Real,
    z_max: Real,
) -> Result<BodySet, ConstructionError> {
    let (model, solids) = crate::construction::extrude_contour_regions(regions, z_min, z_max)?;
    Ok(BodySet::from_parts(model, solids))
}

/// Extrudes one exact simple [`CurvePath2`] between two z coordinates.
///
/// The path is normalized counterclockwise before its native line, circular,
/// rational Bézier, and NURBS carriers are authored. Polynomial carriers are
/// promoted exactly to persistence-supported rational Bézier or NURBS
/// carriers. No fitting, sampling, or direct arena manipulation is required.
pub fn extrude_path(
    path: &CurvePath2,
    z_min: Real,
    z_max: Real,
) -> Result<BodySet, ConstructionError> {
    crate::construction::extrude_path(path, z_min, z_max).and_then(one_body)
}

/// Extrude a simple closed path with holes through both caps.
///
/// Require `z_min < z_max`. Each hole must lie strictly inside the
/// exterior. Touching, crossing or nested holes are rejected. The
/// builder normalizes the outer loop counterclockwise and the holes
/// clockwise. Each hole contributes an inner wire to each cap and
/// walls to the same shell. For enclosed cavities with their own
/// height intervals, use [`extrude_with_voids`] with polygon profiles.
///
/// Nesting requires complete intersection reports and decided point
/// classifications. An incomplete pair report returns
/// [`ConstructionError::UnsupportedPlanarProfile`]. An undecided point
/// classification preserves its reason in the build error. A supported
/// parallel or restriction without a native image can retain its
/// defining curve in an exact plane lift.
pub fn extrude_path_region(
    outer: &CurvePath2,
    holes: &[CurvePath2],
    z_min: Real,
    z_max: Real,
) -> Result<BodySet, ConstructionError> {
    crate::construction::extrude_path_region(outer, holes, z_min, z_max).and_then(one_body)
}

/// Extrude each `CurvePath2` region as a separate solid in input order.
///
/// Each tuple supplies an outer loop and its holes. Check strict containment,
/// separation and absence of nested holes within that tuple. Normalize the
/// outer loop counterclockwise and holes clockwise. Separate tuples can
/// overlap. No cross-tuple disjointness check or Boolean union is performed.
/// Require `z_min < z_max` even for an empty batch.
pub fn extrude_path_regions(
    regions: &[(CurvePath2, Vec<CurvePath2>)],
    z_min: Real,
    z_max: Real,
) -> Result<BodySet, ConstructionError> {
    let (model, solids) = crate::construction::extrude_path_regions(regions, z_min, z_max)?;
    Ok(BodySet::from_parts(model, solids))
}

/// Extrudes a regularized [`CurveRegion2`] between two z coordinates.
///
/// Hypercurve's retained material components determine the solids and their
/// holes. Its certified native line/arc view preserves circular side surfaces,
/// including circles represented by rational boundary spans. The original
/// component remains the solid's planar support proof; no fitting or display
/// geometry is used. Other persistent boundary families retain their existing
/// construction and measurement restrictions as typed errors.
/// Mixed boundaries may also use per-curve native image proofs, so a retained
/// chord need not prevent extrusion of an otherwise persistent profile. Native
/// archives replay the resulting geometry; full authoring-history persistence
/// is a separate contract.
///
/// `z_min` must be strictly less than `z_max`, including for an empty region.
/// Empty material returns an empty body set. Predicate decisions remain strict
/// inside an ambient curve approximation scope, and an enclosing
/// [`OperationContext`] continues to account for solver work.
pub fn extrude_curve_region(
    region: &CurveRegion2,
    z_min: Real,
    z_max: Real,
) -> Result<BodySet, ConstructionError> {
    crate::context::strict(|| {
        let (model, solids) = crate::construction::extrude_curve_region(region, z_min, z_max)?;
        Ok(BodySet::from_parts(model, solids))
    })
}

/// Revolves one exact simple radial/axial polygon around the z axis.
///
/// Profile `x` is radius and must remain strictly positive; profile `y` is
/// axial position. Clockwise input is normalized. Every line segment owns one
/// revolution carrier split into four exact angular faces. The periodic seam
/// shares meridian edges by identity. Each quarter must cover the
/// represented meridian interval exactly once. If the shell proof cannot
/// reserve its face order or coverage table, construction reports numeric
/// exhaustion and leaves the input available for retry.
pub fn revolve(profile: &[Point2]) -> Result<BodySet, ConstructionError> {
    crate::construction::revolve(profile).and_then(one_body)
}

/// Revolves one exact simple radial/axial region around the z axis.
///
/// Each polygon must stay strictly at positive radius. Holes must be
/// strictly inside the outer polygon, pairwise disjoint and unnested.
/// Each gives one inward shell. The solid retains the meridian profiles
/// for measurement and classification. A refused nesting table reports
/// numeric exhaustion through [`ConstructionError::Build`]. A refused
/// table of retained profiles reports it in [`ConstructionError::Validation`].
/// Both failures leave the input loops available for retry.
pub fn revolve_region(
    outer: &[Point2],
    holes: &[Vec<Point2>],
) -> Result<BodySet, ConstructionError> {
    crate::construction::revolve_region(outer, holes).and_then(one_body)
}

/// Revolves one exact simple line/arc contour around the z axis.
///
/// Profile `x` is radius and the complete contour must remain strictly
/// positive. A single complete circle away from the axis gives a torus.
/// Every native line or circular-arc segment owns four periodic
/// revolution faces. Curved meridians remain native circles; no flattening or
/// tolerance sewing enters construction.
pub fn revolve_contour(profile: &Contour2) -> Result<BodySet, ConstructionError> {
    crate::construction::revolve_contour(profile).and_then(one_body)
}

/// Revolves one exact closed curved path around the z axis.
///
/// In the profile plane, `x` is strictly positive radius and `y` is height.
/// Clockwise loops are reversed. A periodic spline can split into several
/// nonperiodic spans. Each resulting meridian carries four angular faces.
/// Selected trims retain the source parameters of the rotation latitudes.
///
/// A positive radial bound suffices. If the bound reaches the axis, a
/// positive start and complete exclusion of axis contacts can still prove
/// clearance. An incomplete intersection cannot establish a valid solid.
/// Native span pairs must meet only at their designated seams. Retained
/// procedural profiles can pass the topology checks even when a volume
/// integral is unavailable.
///
/// The shell proof checks the angular and meridian cuts on each
/// surface. Refusal of a grid or ordered profile buffer propagates as
/// numeric exhaustion. The borrowed path remains available for retry.
/// This check does not bound allocations inside the source curves.
pub fn revolve_path(profile: &CurvePath2) -> Result<BodySet, ConstructionError> {
    crate::construction::revolve_path(profile).and_then(one_body)
}

/// Revolves one exact curved-path region with inward profile cavities.
///
/// Every loop uses the same exact simple-path and positive-radius preflight as
/// [`revolve_path`]. Shell nesting is certified from the retained curved
/// boundaries before the solid is published. Holes must be strictly
/// interior, disjoint and unnested. The nesting and retained profile
/// tables have the same failure behavior as [`revolve_region`].
pub fn revolve_path_region(
    outer: &CurvePath2,
    holes: &[CurvePath2],
) -> Result<BodySet, ConstructionError> {
    crate::construction::revolve_path_region(outer, holes).and_then(one_body)
}

/// Revolves the exact material of a unified radial/axial curve region about z.
///
/// Winding and hole ownership come from Hypercurve. Each material component
/// becomes a solid, and canonical empty input returns an empty body set.
/// Each loop must pass the simplicity and radius checks of [`revolve_path`].
/// A retained procedural loop can be admitted without an area formula.
/// A missing volume integral is reported separately at measurement time.
pub fn revolve_curve_region(region: &CurveRegion2) -> Result<BodySet, ConstructionError> {
    let (model, solids) = crate::construction::revolve_curve_region(region)?;
    Ok(BodySet::from_parts(model, solids))
}

/// Revolves one exact line/arc region with inward profile cavities.
///
/// Require simple contours at strictly positive radius. A hole must
/// lie inside the exterior without touching it or enclosing, touching
/// or crossing another hole. The nesting and retained profile tables
/// have the same failure behavior as [`revolve_region`].
pub fn revolve_contour_region(
    outer: &Contour2,
    holes: &[Contour2],
) -> Result<BodySet, ConstructionError> {
    crate::construction::revolve_contour_region(outer, holes).and_then(one_body)
}

/// Sweeps one exact simple planar polygon along one exact linear path.
///
/// `origin + u*x + v*y` embeds the profile in model space and `path` carries
/// it to the terminal section. The three directions must be linearly
/// independent; shear and nonuniform scale are retained exactly. This is the
/// linear-path sweep contract: no implicit moving-frame or corner policy is
/// invented for a curved path.
pub fn sweep(
    profile: &[Point2],
    origin: Point3,
    u: Vector3,
    v: Vector3,
    path: Vector3,
) -> Result<BodySet, ConstructionError> {
    crate::construction::sweep(profile, origin, u, v, path).and_then(one_body)
}

/// Sweeps one exact planar polygonal region with through-holes along a line.
///
/// This has the same explicit affine frame and linear-path contract as
/// [`sweep`]. Hole topology remains part of the swept shell rather than being
/// approximated or Booleaned after construction.
pub fn sweep_region(
    outer: &[Point2],
    holes: &[Vec<Point2>],
    origin: Point3,
    u: Vector3,
    v: Vector3,
    path: Vector3,
) -> Result<BodySet, ConstructionError> {
    crate::construction::sweep_region(outer, holes, origin, u, v, path).and_then(one_body)
}

/// Sweeps one exact polygon along a rational Bézier path in a fixed frame.
///
/// `path(t) + u*x + v*y` embeds every section. The path is the absolute locus
/// of the profile origin and must cross the oriented profile planes with
/// certified strictly positive speed at every parameter, so each section plane
/// meets it exactly once. Affine progress is recognized by an exact Bernstein
/// identity; other progress by a Bernstein or exact Sturm proof that its
/// derivative never vanishes. A straight image may additionally have isolated
/// stationary parameters: nonnegative progress and distinct endpoints prove
/// strict increase, and regular planar side charts replace the singular tensor
/// chart. Canonical spatial line edges retain the authored progress through
/// exact rational pcurves and coordinate correspondences. Backtracking and
/// lateral stationary paths return [`ConstructionError::NonMonotoneSweepPath`].
/// Other lateral curvature retains native tensor rational Bézier translation
/// sides. No moving-frame, sampling, or corner policy is inferred. Exact Sturm
/// work is not charged to the current root-refinement/promotions budget.
pub fn sweep_curve(
    profile: &[Point2],
    u: Vector3,
    v: Vector3,
    path: Curve3,
) -> Result<BodySet, ConstructionError> {
    crate::construction::sweep_curve(profile, u, v, path).and_then(one_body)
}

/// Sweeps one exact polygonal region with through-holes along a rational
/// Bézier path in a fixed frame.
///
/// The outer loop and holes obey the same exact nesting contract as
/// [`extrude_region`]. All loops share the authored path and fixed `u`/`v`
/// frame. The result is one genus shell: cap holes are inner wires and their
/// tensor side walls face the removed material. No detached void shell,
/// moving frame, sampling, or corner policy is inferred.
pub fn sweep_curve_region(
    outer: &[Point2],
    holes: &[Vec<Point2>],
    u: Vector3,
    v: Vector3,
    path: Curve3,
) -> Result<BodySet, ConstructionError> {
    crate::construction::sweep_curve_region(outer, holes, u, v, path).and_then(one_body)
}

/// Sweep a simple polygon using the authored origin and axis paths.
/// Apply the same frame and progress checks as [`sweep_moving_frame_region`]
/// with no holes. No frame is inferred from a tangent or curvature.
pub fn sweep_moving_frame(
    profile: &[Point2],
    frame: RationalBezierSweepFrame,
) -> Result<BodySet, ConstructionError> {
    crate::construction::sweep_moving_frame(profile, frame).and_then(one_body)
}

/// Sweep an outer polygon and strictly nested, mutually disjoint
/// through-holes with an authored [`RationalBezierSweepFrame`].
///
/// For varying axes, the origin must advance at constant positive
/// speed along the initial section normal. In-plane motion can curve.
/// Fixed axes also permit the monotone progress and stationary straight
/// images described by [`sweep_curve`]. Reject incompatible profiles,
/// uncertified progress and unresolved decisions before publishing a body.
///
/// Section orientation and forward progress determine the material side,
/// including under shear. The solid retains exact volume and point queries.
/// General curved wall area can remain unavailable.
///
/// For equal weights, integrate the polynomial area ratio exactly after
/// proving positivity throughout the span. Individual Bernstein controls
/// may be negative. Unequal weights require a constant area ratio of one.
pub fn sweep_moving_frame_region(
    outer: &[Point2],
    holes: &[Vec<Point2>],
    frame: RationalBezierSweepFrame,
) -> Result<BodySet, ConstructionError> {
    crate::construction::sweep_moving_frame_region(outer, holes, frame).and_then(one_body)
}

/// Join two or more simple polygons at strictly increasing `z` values.
///
/// Supply the same number of vertices in each common xy chart, omitting
/// the repeated closing vertex. Each clockwise list is reversed in full.
/// The resulting lists correspond by index, so a cyclic shift can change
/// the walls. No nearest-point search chooses the alignment.
///
/// Each span must be a positive uniform scaling plus translation, or
/// pass a sufficient test for strictly convex linear interpolation.
/// The former admits concave profiles and uses planar walls. The latter
/// uses bilinear rational Bézier walls. Adjacent spans share a ring
/// with positional continuity only.
///
/// Checks heights before normalizing profiles, then compares vertex
/// counts before testing spans in order. An undecided scale does not
/// permit a convex fallback. A refused section, span or wall buffer
/// reports numeric exhaustion through the build error. Invalid profiles,
/// incompatible spans and failed shell validation remain distinct.
/// No total work or memory bound is implied. The solid supports
/// exact volume and point classification. A general twisted wall can
/// lack an exact area query.
///
/// For the convex case, each quadratic corner turn must stay strictly
/// positive throughout its span. A negative mixed term is allowed when
/// the minimum is still positive. Even isolated flattening fails the test.
pub fn loft(sections: &[LoftSection]) -> Result<BodySet, ConstructionError> {
    crate::construction::loft(sections).and_then(one_body)
}

/// Extrudes one exact simple polygon between two z coordinates.
///
/// Clockwise input is normalized to counterclockwise order. Self-intersections,
/// repeated adjacent points, zero area, and undecidable ordering are rejected
/// before any trusted topology is published.
pub fn extrude(profile: &[Point2], z_min: Real, z_max: Real) -> Result<BodySet, ConstructionError> {
    crate::construction::extrude(profile, z_min, z_max).and_then(one_body)
}

/// Extrudes one simple polygon and subtracts closed prismatic cavities.
///
/// Each simple cavity polygon must lie strictly inside the exterior
/// profile and its increasing z interval strictly between the caps.
/// Cavities may share a footprint when their closed height intervals
/// are disjoint. Touching, crossing or nested cavities are rejected.
/// The inward shells are retained as [`SolidRef::voids`].
///
/// Strictly separated rational boxes can rule out contact. Other
/// pairs require boundary and containment checks. A refused vertex
/// list or bounds table returns numeric exhaustion through
/// [`ConstructionError::Build`] before the body is published.
pub fn extrude_with_voids(
    profile: &[Point2],
    z_min: Real,
    z_max: Real,
    voids: &[ExtrusionVoid],
) -> Result<BodySet, ConstructionError> {
    crate::construction::extrude_with_voids(profile, z_min, z_max, voids).and_then(one_body)
}

/// Extrudes a simple polygon with disjoint, strictly interior holes.
///
/// Supply at least three vertices per loop and omit the repeated
/// closing vertex. Require `z_min < z_max`. Each hole cuts through both
/// caps. Touching or nested holes are rejected. The builder normalizes
/// winding on private copies, then checks the shell and its incidence.
/// A refused cap or connector table reports numeric exhaustion through
/// the build error or the final validation report. No partial model
/// is published. Scalar and curve operations have separate costs.
pub fn extrude_region(
    outer: &[Point2],
    holes: &[Vec<Point2>],
    z_min: Real,
    z_max: Real,
) -> Result<BodySet, ConstructionError> {
    crate::construction::extrude_region(outer, holes, z_min, z_max).and_then(one_body)
}

/// Extrude each polygon region as a separate solid in input order.
///
/// Each tuple supplies an outer loop and its holes. Check strict containment,
/// separation and absence of nested holes within that tuple. Normalize the
/// outer loop counterclockwise and holes clockwise. Separate tuples can
/// overlap. No cross-tuple disjointness check or Boolean union is performed.
/// Require `z_min < z_max` even for an empty batch.
pub fn extrude_regions(
    regions: &[(Vec<Point2>, Vec<Vec<Point2>>)],
    z_min: Real,
    z_max: Real,
) -> Result<BodySet, ConstructionError> {
    let (model, solids) = crate::construction::extrude_regions(regions, z_min, z_max)?;
    Ok(BodySet::from_parts(model, solids))
}
