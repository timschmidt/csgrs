//! Structural facts for exact curve scheduling.
//!
//! Snapshots describe the scanned representation. The same value in a
//! different expression can have different rational eligibility or zero
//! evidence. Counts include repeated coordinates. A shared denominator
//! requires identical reduced denominators, so an integer and a half do
//! not qualify. Public fields are trusted on read. Keep each snapshot
//! with its original geometry and policy receipt.
//!
//! Bit zero denotes x and bit one y for two-component masks. A missing
//! zero proof does not certify a nonzero coordinate. These hints do not
//! decide topology. Segment scans revisit borrowed coordinates in source
//! order. Bernstein masks need at most three edges, two second differences
//! and three determinants. Scalar operations can allocate or reuse certified
//! facts. There is no total work or storage bound on collecting a summary.

use hyperreal::{Real, RealExactSetFacts, SymbolicDependencyMask, ZeroKnowledge};

use crate::region::RegionView2;
use crate::{
    CircularArc2, Contour2, CubicBezier2, CurveString2, LineSeg2, Point2, QuadraticBezier2,
    RationalQuadraticBezier2, Segment2,
};

/// Structural facts for a [`Point2`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Point2Facts {
    /// Exact-rational facts for the point coordinates.
    pub coordinate_exact: RealExactSetFacts,
    /// Coarse symbolic dependency families present in the coordinates.
    pub symbolic_dependencies: SymbolicDependencyMask,
    /// Bit mask of coordinates structurally known to be exactly zero.
    pub known_zero_mask: u8,
    /// Bit mask of coordinates structurally known to be nonzero.
    pub known_nonzero_mask: u8,
    /// Bit mask of coordinates whose zero status is not structurally known.
    pub unknown_zero_mask: u8,
}

impl Point2Facts {
    /// Whether both coordinates are stored rationals with the same reduced denominator.
    pub const fn has_shared_denominator_schedule(self) -> bool {
        self.coordinate_exact.shared_denominator
    }

    /// Returns whether the point is represented entirely by exact rationals.
    pub const fn all_exact_rational(self) -> bool {
        self.coordinate_exact.all_exact_rational
    }
}

/// Segment primitive family.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SegmentKind {
    /// A finite straight line segment.
    Line,
    /// A finite circular arc segment.
    Arc,
}

/// Structural facts for the two stored [`LineSeg2`] endpoints.
/// Differences use end minus start, even for a fragment with a separately
/// retained supporting direction. This snapshot does not validate the segment.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct LineSeg2Facts {
    /// Exact-rational facts for endpoint coordinates.
    pub coordinate_exact: RealExactSetFacts,
    /// Coarse symbolic dependency families present in endpoint coordinates.
    pub symbolic_dependencies: SymbolicDependencyMask,
    /// Bit mask for `(dx, dy)` components structurally known zero.
    pub delta_known_zero_mask: u8,
    /// Bit mask for `(dx, dy)` components structurally known nonzero.
    pub delta_known_nonzero_mask: u8,
    /// Bit mask for `(dx, dy)` components whose zero status is unknown.
    pub delta_unknown_zero_mask: u8,
}

impl LineSeg2Facts {
    /// True only for a proved horizontal or vertical displacement.
    /// A collapsed segment has no direction. With an unresolved component,
    /// `false` can mean that no axis has been certified.
    pub const fn is_axis_aligned(self) -> bool {
        matches!(
            (self.delta_known_zero_mask, self.delta_known_nonzero_mask),
            (1, 2) | (2, 1)
        )
    }
}

/// Structural facts cached by a [`CircularArc2`] and shared by its clones.
/// The snapshot describes seven scalars plus an optional bulge. It
/// cannot establish endpoint incidence, traversal or sweep membership.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct CircularArc2Facts {
    /// Exact-rational facts for endpoint, center, squared radius and optional bulge scalars.
    pub scalar_exact: RealExactSetFacts,
    /// Coarse symbolic dependency families present in arc scalars.
    pub symbolic_dependencies: SymbolicDependencyMask,
    /// Whether the stored representation includes a bulge scalar, regardless of its sign evidence.
    pub has_source_bulge: bool,
    /// Whether the stored radius-squared scalar is exact rational.
    pub radius_squared_exact_rational: bool,
}

/// Stored polynomial Bézier degree. Collinear or repeated controls do not lower this tag.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BezierDegree {
    /// A quadratic Bezier with three control points.
    Quadratic,
    /// A cubic Bezier with four control points.
    Cubic,
}

impl BezierDegree {
    /// Returns the number of control points for this degree.
    pub const fn control_point_count(self) -> usize {
        match self {
            Self::Quadratic => 3,
            Self::Cubic => 4,
        }
    }
}

/// Structural evidence from the polynomial Bernstein control polygon.
///
/// Write `Dᵢ = Pᵢ₊₁ − Pᵢ`. The derivative masks inspect `Dᵢ`, omitting
/// the positive degree factor. The second differences are `Dᵢ₊₁ − Dᵢ`.
/// Cross products are hints about collinearity. A single witness cannot
/// determine regularity, monotonicity or inflections along the curve.
/// Only controls contribute to `coordinate_exact` and `symbolic_dependencies`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Bezier2Facts {
    /// Polynomial degree family.
    pub degree: BezierDegree,
    /// Exact-rational facts for all control-point coordinates.
    pub coordinate_exact: RealExactSetFacts,
    /// Coarse symbolic dependency families present in control coordinates.
    pub symbolic_dependencies: SymbolicDependencyMask,
    /// Structural zero status of the start/end squared distance.
    pub endpoint_coincidence: ZeroKnowledge,
    /// Bit mask for endpoint delta `(dx, dy)` components structurally known zero.
    pub endpoint_delta_known_zero_mask: u8,
    /// Bit mask for endpoint delta `(dx, dy)` components structurally known nonzero.
    pub endpoint_delta_known_nonzero_mask: u8,
    /// Bit mask for endpoint delta `(dx, dy)` components whose zero status is unknown.
    pub endpoint_delta_unknown_zero_mask: u8,
    /// Bit mask for derivative control-vector coordinates structurally known zero.
    ///
    /// Bits are packed as `2 * edge + component`, with `component = 0` for x
    /// and `1` for y. Quadratics use two edges; cubics use three.
    pub derivative_known_zero_mask: u16,
    /// Bit mask for derivative control-vector coordinates structurally known nonzero.
    pub derivative_known_nonzero_mask: u16,
    /// Bit mask for derivative control-vector coordinates whose zero status is unknown.
    pub derivative_unknown_zero_mask: u16,
    /// Bit mask for second-difference coordinates structurally known zero.
    ///
    /// Quadratics have one second difference; cubics have two. The same
    /// `2 * witness + component` packing is used.
    pub second_difference_known_zero_mask: u16,
    /// Bit mask for second-difference coordinates structurally known nonzero.
    pub second_difference_known_nonzero_mask: u16,
    /// Bit mask for second-difference coordinates whose zero status is unknown.
    pub second_difference_unknown_zero_mask: u16,
    /// Bit mask for scalar curvature witnesses structurally known zero.
    ///
    /// Quadratics use the cross product of the two derivative edges. Cubics use
    /// pairs (0, 1), (0, 2), (1, 2) in bit positions 0, 1, 2 respectively.
    pub curvature_known_zero_mask: u8,
    /// Bit mask for scalar curvature witnesses structurally known nonzero.
    pub curvature_known_nonzero_mask: u8,
    /// Bit mask for scalar curvature witnesses whose zero status is unknown.
    pub curvature_unknown_zero_mask: u8,
}

impl Bezier2Facts {
    /// Returns whether every control coordinate is an exact rational.
    pub const fn all_exact_rational(self) -> bool {
        self.coordinate_exact.all_exact_rational
    }

    /// Whether all control coordinates are stored rationals with identical reduced denominators.
    pub const fn has_shared_denominator_schedule(self) -> bool {
        self.coordinate_exact.shared_denominator
    }

    /// Returns whether the endpoints are structurally known to coincide.
    pub const fn endpoints_known_coincident(self) -> bool {
        matches!(self.endpoint_coincidence, ZeroKnowledge::Zero)
    }

    /// Returns whether all derivative control vectors have known zero y components.
    ///
    /// This certifies constant y. The x coordinate can reverse direction
    /// or also be constant.
    pub const fn derivative_y_components_known_zero(self) -> bool {
        match self.degree {
            BezierDegree::Quadratic => self.derivative_known_zero_mask & 0b1010 == 0b1010,
            BezierDegree::Cubic => self.derivative_known_zero_mask & 0b10_1010 == 0b10_1010,
        }
    }
}

/// Summary of the six Cartesian coordinates and three Bernstein weights.
/// Weight bits follow start, control and end. The discriminant reports
/// zero knowledge only. Classifying a nondegenerate conic also requires
/// noncollinearity, and projection requires a nonzero denominator. For
/// example, weights (1, −1, 1) have zero discriminant and a pole or
/// removable singularity at the midpoint.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct RationalQuadraticBezier2Facts {
    /// Exact-rational facts for all control coordinates and weights.
    pub scalar_exact: RealExactSetFacts,
    /// Coarse symbolic dependency families present in coordinates or weights.
    pub symbolic_dependencies: SymbolicDependencyMask,
    /// Structural zero status of the start/end squared distance.
    pub endpoint_coincidence: ZeroKnowledge,
    /// Bit mask for weights structurally known zero.
    pub weight_known_zero_mask: u8,
    /// Bit mask for weights structurally known nonzero.
    pub weight_known_nonzero_mask: u8,
    /// Bit mask for weights whose zero status is unknown.
    pub weight_unknown_zero_mask: u8,
    /// Structural zero status of `middle_weight^2 - start_weight * end_weight`.
    pub conic_discriminant_zero_status: ZeroKnowledge,
}

impl RationalQuadraticBezier2Facts {
    /// Returns whether all coordinates and weights are exact rationals.
    pub const fn all_exact_rational(self) -> bool {
        self.scalar_exact.all_exact_rational
    }

    /// Whether every coordinate and weight is stored rationally with the same reduced denominator.
    pub const fn has_shared_denominator_schedule(self) -> bool {
        self.scalar_exact.shared_denominator
    }
}

/// Structural facts for a native [`Segment2`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Segment2Facts {
    /// Segment primitive family.
    pub kind: SegmentKind,
    /// Exact-rational facts for all scalars carried by this segment.
    pub scalar_exact: RealExactSetFacts,
    /// Coarse symbolic dependency families present in carried scalars.
    pub symbolic_dependencies: SymbolicDependencyMask,
    /// Whether the line endpoints have one proved zero and one proved nonzero displacement component.
    pub axis_aligned_line: bool,
    /// Whether an arc stores a rational **squared** radius. For example,
    /// radius √2 qualifies. A line always reports `false`.
    pub exact_rational_arc_radius: bool,
}

/// Counts of native segment families in a query object.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct SegmentKindCounts {
    /// Number of line segments.
    pub lines: usize,
    /// Number of circular arc segments.
    pub arcs: usize,
}

impl SegmentKindCounts {
    /// Sum the two counts. Manually constructed counts must sum within `usize`.
    pub const fn total(self) -> usize {
        self.lines + self.arcs
    }

    /// True for a nonempty sequence containing only lines.
    pub const fn all_lines(self) -> bool {
        self.total() > 0 && self.arcs == 0
    }

    /// True for a nonempty sequence containing only arcs.
    pub const fn all_arcs(self) -> bool {
        self.total() > 0 && self.lines == 0
    }
}

/// Structural facts for a curve string or contour segment list.
/// Each line contributes four coordinates. An arc contributes endpoints,
/// center, squared radius and any bulge. Shared endpoints count on both
/// incident segments. An unavailable box does not imply empty geometry.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CurveStringFacts {
    /// Segment family counts.
    pub segment_kinds: SegmentKindCounts,
    /// Exact-rational facts for all scalars carried by the segments.
    pub scalar_exact: RealExactSetFacts,
    /// Coarse symbolic dependency families present in carried scalars.
    pub symbolic_dependencies: SymbolicDependencyMask,
    /// Number of decided per-segment broad-phase boxes in the query.
    pub decided_segment_box_count: usize,
    /// Whether the whole curve/contour box was decided in the query.
    pub has_decided_curve_box: bool,
}

impl CurveStringFacts {
    /// Whether this nonempty scan found only represented rational scalars.
    pub const fn all_exact_rational(&self) -> bool {
        self.scalar_exact.all_exact_rational
    }

    /// Whether the scan is nonempty and all scalars are rational with identical reduced denominators.
    pub const fn has_shared_denominator_schedule(&self) -> bool {
        self.scalar_exact.shared_denominator
    }
}

/// Summary of a native region view. Both material and hole contours
/// contribute to the scalar counts. An empty region has no decided box.
/// Larger curve families require successful native lowering before this
/// summary is available. This value alone carries no lowering receipt.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RegionFacts {
    /// Number of material contours.
    pub material_contour_count: usize,
    /// Number of hole contours.
    pub hole_contour_count: usize,
    /// Segment family counts across all contours.
    pub segment_kinds: SegmentKindCounts,
    /// Exact-rational facts for all carried contour scalars.
    pub scalar_exact: RealExactSetFacts,
    /// Coarse symbolic dependency families present in carried contour scalars.
    pub symbolic_dependencies: SymbolicDependencyMask,
    /// Whether the region-level broad-phase box was decided.
    pub has_decided_region_box: bool,
}

/// Over the reals a sum of squares vanishes precisely when both terms
/// vanish. For two stored rationals their signs settle this without
/// reduction, allocation or initializing a cached square. For symbolic
/// inputs keep the squared-norm proof first, then consult the components
/// if the sum is unresolved. Neither path requests scalar refinement.
pub(crate) fn vector_zero_status(dx: &Real, dy: &Real) -> ZeroKnowledge {
    if let (Some(x), Some(y)) = (dx.exact_rational_ref(), dy.exact_rational_ref()) {
        return if x.is_zero() && y.is_zero() {
            ZeroKnowledge::Zero
        } else {
            ZeroKnowledge::NonZero
        };
    }
    match (dx * dx + dy * dy).zero_status() {
        ZeroKnowledge::Unknown
            if dx.zero_status() == ZeroKnowledge::NonZero
                || dy.zero_status() == ZeroKnowledge::NonZero =>
        {
            ZeroKnowledge::NonZero
        }
        status => status,
    }
}

/// Summarize the two coordinates and pack x before y in the zero masks.
pub fn point2_facts(point: &Point2) -> Point2Facts {
    let coordinates = [point.x(), point.y()];
    let coordinate_exact = Real::exact_set_facts(coordinates);
    let (known_zero_mask, known_nonzero_mask, unknown_zero_mask) =
        zero_status_masks([point.x(), point.y()]);
    Point2Facts {
        coordinate_exact,
        symbolic_dependencies: symbolic_dependencies([point.x(), point.y()]),
        known_zero_mask,
        known_nonzero_mask,
        unknown_zero_mask,
    }
}

/// Collect structural facts for a line segment.
pub fn line_segment_facts(line: &LineSeg2) -> LineSeg2Facts {
    line.structural_facts()
}

/// Scan both endpoint pairs and classify the two directed differences independently.
pub(crate) fn compute_line_segment_facts(line: &LineSeg2) -> LineSeg2Facts {
    let scalars = [
        line.start().x(),
        line.start().y(),
        line.end().x(),
        line.end().y(),
    ];
    let (dx, dy) = line.delta();
    let (delta_known_zero_mask, delta_known_nonzero_mask, delta_unknown_zero_mask) =
        zero_status_masks([&dx, &dy]);
    LineSeg2Facts {
        coordinate_exact: Real::exact_set_facts(scalars),
        symbolic_dependencies: symbolic_dependencies(scalars),
        delta_known_zero_mask,
        delta_known_nonzero_mask,
        delta_unknown_zero_mask,
    }
}

/// Collect structural facts for a circular arc.
pub fn circular_arc_facts(arc: &CircularArc2) -> CircularArc2Facts {
    arc.structural_facts()
}

/// Build the arc snapshot from the stored circle and endpoints, including a bulge only when present.
pub(crate) fn compute_circular_arc_facts(arc: &CircularArc2) -> CircularArc2Facts {
    let scalars = segment_scalars(arc.start(), arc.end(), Some(arc));
    CircularArc2Facts {
        scalar_exact: Real::exact_set_facts(scalars.clone()),
        symbolic_dependencies: symbolic_dependencies(scalars),
        has_source_bulge: arc.bulge().is_some(),
        radius_squared_exact_rational: arc.radius_squared_ref().structural_facts().exact_rational,
    }
}

/// Collect structural facts for a quadratic Bezier curve.
pub fn quadratic_bezier_facts(bezier: &QuadraticBezier2) -> Bezier2Facts {
    bezier_facts(bezier.start(), bezier.control(), bezier.end(), None)
}

/// Scan the four controls and all three ordered edge pairs of the cubic.
pub fn cubic_bezier_facts(bezier: &CubicBezier2) -> Bezier2Facts {
    bezier_facts(
        bezier.start(),
        bezier.control1(),
        bezier.control2(),
        Some(bezier.end()),
    )
}

/// Collect structural facts for a rational quadratic Bezier/conic segment.
pub fn rational_quadratic_bezier_facts(
    bezier: &RationalQuadraticBezier2,
) -> RationalQuadraticBezier2Facts {
    let scalars = [
        bezier.start().x(),
        bezier.start().y(),
        bezier.control().x(),
        bezier.control().y(),
        bezier.end().x(),
        bezier.end().y(),
        bezier.start_weight(),
        bezier.control_weight(),
        bezier.end_weight(),
    ];
    let weights = [
        bezier.start_weight(),
        bezier.control_weight(),
        bezier.end_weight(),
    ];
    let (weight_known_zero_mask, weight_known_nonzero_mask, weight_unknown_zero_mask) =
        zero_status_masks(weights);
    let discriminant = (bezier.control_weight() * bezier.control_weight())
        - (bezier.start_weight() * bezier.end_weight());

    RationalQuadraticBezier2Facts {
        scalar_exact: Real::exact_set_facts(scalars),
        symbolic_dependencies: symbolic_dependencies(scalars),
        endpoint_coincidence: bezier.start().distance_squared(bezier.end()).zero_status(),
        weight_known_zero_mask,
        weight_known_nonzero_mask,
        weight_unknown_zero_mask,
        conic_discriminant_zero_status: discriminant.zero_status(),
    }
}

/// Collect structural facts for a native segment.
pub fn segment_facts(segment: &Segment2) -> Segment2Facts {
    match segment {
        Segment2::Line(line) => {
            let facts = line_segment_facts(line);
            Segment2Facts {
                kind: SegmentKind::Line,
                scalar_exact: facts.coordinate_exact,
                symbolic_dependencies: facts.symbolic_dependencies,
                axis_aligned_line: facts.is_axis_aligned(),
                exact_rational_arc_radius: false,
            }
        }
        Segment2::Arc(arc) => {
            let facts = circular_arc_facts(arc);
            Segment2Facts {
                kind: SegmentKind::Arc,
                scalar_exact: facts.scalar_exact,
                symbolic_dependencies: facts.symbolic_dependencies,
                axis_aligned_line: false,
                exact_rational_arc_radius: facts.radius_squared_exact_rational,
            }
        }
    }
}

/// Combine the source string with the box counts supplied by its query pass.
pub(crate) fn curve_string_facts(
    curve: &CurveString2,
    decided_segment_box_count: usize,
    has_decided_curve_box: bool,
) -> CurveStringFacts {
    segment_slice_facts(
        curve.segments(),
        decided_segment_box_count,
        has_decided_curve_box,
    )
}

/// Count a closed traversal as supplied, without repeating its first segment or checking closure.
pub(crate) fn contour_facts(
    contour: &Contour2,
    decided_segment_box_count: usize,
    has_decided_curve_box: bool,
) -> CurveStringFacts {
    segment_slice_facts(
        contour.segments(),
        decided_segment_box_count,
        has_decided_curve_box,
    )
}

/// Scan material then hole segments, keeping the two role counts and the supplied union-box result.
pub(crate) fn region_view_facts(
    region: &RegionView2<'_>,
    has_decided_region_box: bool,
) -> RegionFacts {
    let contours = region
        .material_contours()
        .iter()
        .chain(region.hole_contours().iter())
        .copied();
    let segments = contours.flat_map(Contour2::segments);
    let (segment_kinds, scalar_exact, symbolic_dependencies) =
        collect_segment_slice_facts(segments);
    RegionFacts {
        material_contour_count: region.material_contours().len(),
        hole_contour_count: region.hole_contours().len(),
        segment_kinds,
        scalar_exact,
        symbolic_dependencies,
        has_decided_region_box,
    }
}

/// Associate the ordered segment scan with the caller’s box evidence. The booleans do not validate the bounds.
fn segment_slice_facts(
    segments: &[Segment2],
    decided_segment_box_count: usize,
    has_decided_curve_box: bool,
) -> CurveStringFacts {
    let (segment_kinds, scalar_exact, symbolic_dependencies) =
        collect_segment_slice_facts(segments);
    CurveStringFacts {
        segment_kinds,
        scalar_exact,
        symbolic_dependencies,
        decided_segment_box_count,
        has_decided_curve_box,
    }
}

/// Visit all dependencies before the exact-set scan. Both passes see
/// identical segment occurrences, including both uses of shared endpoints.
/// Cloning the borrowed traversal avoids a scalar list proportional to the
/// contour length. Counts are updated only during the first pass.
fn collect_segment_slice_facts<'a>(
    segments: impl IntoIterator<Item = &'a Segment2, IntoIter: Clone>,
) -> (SegmentKindCounts, RealExactSetFacts, SymbolicDependencyMask) {
    let mut kinds = SegmentKindCounts::default();
    let segments = segments.into_iter();
    let scalars = |segment: &'a Segment2| match segment {
        Segment2::Line(line) => segment_scalars(line.start(), line.end(), None),
        Segment2::Arc(arc) => segment_scalars(arc.start(), arc.end(), Some(arc)),
    };
    let counted = segments.clone().inspect(|segment| match segment {
        Segment2::Line(_) => kinds.lines += 1,
        Segment2::Arc(_) => kinds.arcs += 1,
    });
    let dependencies = symbolic_dependencies(counted.flat_map(scalars));
    let exact = Real::exact_set_facts(segments.flat_map(scalars));
    (kinds, exact, dependencies)
}

/// Borrow both endpoints in traversal order. Only an arc contributes
/// a center, squared radius and possible bulge. Retained line supports
/// are excluded from the coordinate summary.
fn segment_scalars<'a>(
    start: &'a Point2,
    end: &'a Point2,
    arc: Option<&'a CircularArc2>,
) -> impl Iterator<Item = &'a Real> + Clone {
    [start.x(), start.y(), end.x(), end.y()]
        .into_iter()
        .chain(arc.into_iter().flat_map(|arc| {
            [arc.center().x(), arc.center().y(), arc.radius_squared_ref()]
                .into_iter()
                .chain(arc.bulge())
        }))
}

/// The optional fourth Bernstein control determines the degree. Form
/// each complete group of differences or determinants before querying
/// its zero masks, so earlier proofs remain available in the same order.
fn bezier_facts(a: &Point2, b: &Point2, c: &Point2, d: Option<&Point2>) -> Bezier2Facts {
    let degree = if d.is_some() {
        BezierDegree::Cubic
    } else {
        BezierDegree::Quadratic
    };
    let scalars = [a, b, c].into_iter().chain(d).flat_map(|p| [p.x(), p.y()]);
    let end = d.unwrap_or(c);
    let endpoint_delta = end.delta_from(a);
    let (
        endpoint_delta_known_zero_mask,
        endpoint_delta_known_nonzero_mask,
        endpoint_delta_unknown_zero_mask,
    ) = zero_status_masks([&endpoint_delta.0, &endpoint_delta.1]);
    let endpoint_coincidence = a.distance_squared(end).zero_status();

    let ab = b.delta_from(a);
    let bc = c.delta_from(b);
    let cd = d.map(|d| d.delta_from(c));
    let (derivative_known_zero_mask, derivative_known_nonzero_mask, derivative_unknown_zero_mask) =
        packed_coordinate_zero_masks([&ab, &bc].into_iter().chain(cd.as_ref()));

    let abc = second_difference(a, b, c);
    let bcd = d.map(|d| second_difference(b, c, d));
    let (
        second_difference_known_zero_mask,
        second_difference_known_nonzero_mask,
        second_difference_unknown_zero_mask,
    ) = packed_coordinate_zero_masks(std::iter::once(&abc).chain(bcd.as_ref()));

    let first = cross(&ab, &bc);
    let (curvature_known_zero_mask, curvature_known_nonzero_mask, curvature_unknown_zero_mask) =
        match &cd {
            Some(cd) => packed_scalar_zero_masks(&[first, cross(&ab, cd), cross(&bc, cd)]),
            None => packed_scalar_zero_masks(&[first]),
        };

    Bezier2Facts {
        degree,
        coordinate_exact: Real::exact_set_facts(scalars.clone()),
        symbolic_dependencies: symbolic_dependencies(scalars),
        endpoint_coincidence,
        endpoint_delta_known_zero_mask,
        endpoint_delta_known_nonzero_mask,
        endpoint_delta_unknown_zero_mask,
        derivative_known_zero_mask,
        derivative_known_nonzero_mask,
        derivative_unknown_zero_mask,
        second_difference_known_zero_mask,
        second_difference_known_nonzero_mask,
        second_difference_unknown_zero_mask,
        curvature_known_zero_mask,
        curvature_known_nonzero_mask,
        curvature_unknown_zero_mask,
    }
}

/// Unscaled second derivative control A − 2B + C in Bernstein order.
fn second_difference(a: &Point2, b: &Point2, c: &Point2) -> (Real, Real) {
    let two = Real::from(2_i8);
    (
        a.x() - (&two * b.x()) + c.x(),
        a.y() - (&two * b.y()) + c.y(),
    )
}

/// Form the signed planar determinant. Only its structural zero evidence is consumed here.
fn cross(left: &(Real, Real), right: &(Real, Real)) -> Real {
    (&left.0 * &right.1) - (&left.1 * &right.0)
}

/// Union the scalar dependency masks, starting from no dependencies for an empty sequence.
fn symbolic_dependencies<'a, I>(values: I) -> SymbolicDependencyMask
where
    I: IntoIterator<Item = &'a Real>,
{
    let mut mask = SymbolicDependencyMask::NONE;
    for value in values {
        mask = mask.union(value.detailed_facts().symbolic.dependencies);
    }
    mask
}

/// Partition at most eight scalars by structural zero status. The first input occupies bit zero.
fn zero_status_masks<const N: usize>(values: [&Real; N]) -> (u8, u8, u8) {
    let mut known_zero_mask = 0_u8;
    let mut known_nonzero_mask = 0_u8;
    let mut unknown_zero_mask = 0_u8;
    for (index, value) in values.into_iter().enumerate() {
        let bit = 1_u8 << index;
        match value.structural_facts().zero {
            ZeroKnowledge::Zero => known_zero_mask |= bit,
            ZeroKnowledge::NonZero => known_nonzero_mask |= bit,
            ZeroKnowledge::Unknown => unknown_zero_mask |= bit,
        }
    }
    (known_zero_mask, known_nonzero_mask, unknown_zero_mask)
}

/// Pack up to eight vectors into disjoint zero, nonzero and unknown masks with x in each even bit.
fn packed_coordinate_zero_masks<'a>(
    values: impl Iterator<Item = &'a (Real, Real)>,
) -> (u16, u16, u16) {
    let mut known_zero_mask = 0_u16;
    let mut known_nonzero_mask = 0_u16;
    let mut unknown_zero_mask = 0_u16;
    for (index, (x, y)) in values.enumerate() {
        for (component, value) in [x, y].into_iter().enumerate() {
            let bit = 1_u16 << (2 * index + component);
            match value.structural_facts().zero {
                ZeroKnowledge::Zero => known_zero_mask |= bit,
                ZeroKnowledge::NonZero => known_nonzero_mask |= bit,
                ZeroKnowledge::Unknown => unknown_zero_mask |= bit,
            }
        }
    }
    (known_zero_mask, known_nonzero_mask, unknown_zero_mask)
}

/// Pack up to eight determinant witnesses in order. Quadratics use one and cubics use three.
fn packed_scalar_zero_masks(values: &[Real]) -> (u8, u8, u8) {
    let mut known_zero_mask = 0_u8;
    let mut known_nonzero_mask = 0_u8;
    let mut unknown_zero_mask = 0_u8;
    for (index, value) in values.iter().enumerate() {
        let bit = 1_u8 << index;
        match value.structural_facts().zero {
            ZeroKnowledge::Zero => known_zero_mask |= bit,
            ZeroKnowledge::NonZero => known_nonzero_mask |= bit,
            ZeroKnowledge::Unknown => unknown_zero_mask |= bit,
        }
    }
    (known_zero_mask, known_nonzero_mask, unknown_zero_mask)
}

/// Structural snapshots should spend no heap storage on borrowed
/// component lists or on squaring two already represented rationals.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::bezier_offset::allocations;
    use crate::test_support::{check_rational_dispatch, point, ratio};

    /// Both derivative carriers must decide even large coprime rational
    /// components by sign alone, with no newly retained product or sum.
    #[test]
    fn rational_vector_storage() {
        for (x, y, status) in [
            (Real::zero(), Real::zero(), ZeroKnowledge::Zero),
            (Real::from(2), Real::zero(), ZeroKnowledge::NonZero),
            (Real::zero(), ratio(-89, 97), ZeroKnowledge::NonZero),
            (
                ratio(i64::MAX, 97),
                ratio(i64::MIN, 101),
                ZeroKnowledge::NonZero,
            ),
        ] {
            let classify = || {
                (
                    crate::EndpointTangent2::new(x.clone(), y.clone()).zero_status(),
                    crate::CurveDerivative2::new(x.clone(), y.clone()).zero_status(),
                )
            };
            let before = allocations();
            let result = classify();
            assert_eq!(allocations(), before);
            assert_eq!(result, (status, status));
            assert_eq!(check_rational_dispatch((0, 0), classify), result);
        }
    }

    /// The line and bulged semicircle share both endpoints. Each traversal
    /// contributes twelve integers including seven zeros, regardless of
    /// whether an arc snapshot was previously requested.
    #[test]
    fn repeated_segment_storage() {
        let arc = CircularArc2::from_bulge(point(0, 0), point(2, 0), Real::one()).unwrap();
        let line = LineSeg2::try_new(point(2, 0), point(0, 0)).unwrap();
        let ring = [Segment2::Line(line), Segment2::Arc(arc.clone())];
        let scan = || collect_segment_slice_facts(ring.iter().cycle().take(512));
        for _ in 0..2 {
            let before = allocations();
            let (kinds, exact, dependencies) = scan();
            let circle = compute_circular_arc_facts(&arc);
            assert_eq!(allocations(), before);
            assert_eq!(
                kinds,
                SegmentKindCounts {
                    lines: 256,
                    arcs: 256
                }
            );
            assert_eq!(exact.len, 12 * 256);
            assert_eq!(exact.exact_integer_count, exact.len);
            assert_eq!(exact.known_zero_count, 7 * 256);
            assert_eq!(exact.known_nonzero_count, 5 * 256);
            assert_eq!(dependencies, SymbolicDependencyMask::NONE);
            assert_eq!(circle.scalar_exact.len, 8);
            assert!(circle.has_source_bulge);
        }
        let empty = segment_slice_facts(&[], 0, false);
        assert_eq!(empty.segment_kinds.total(), 0);
        assert!(!empty.all_exact_rational());
    }

    /// Control references previously occupied a separate row of six or
    /// eight words. Test both degrees with a collinear polygon, keeping
    /// the shared endpoints and every pair of edges in the mask.
    #[test]
    fn bernstein_control_storage() {
        let q = QuadraticBezier2::new(point(0, 0), point(1, 0), point(2, 0));
        let c = CubicBezier2::new(point(0, 0), point(1, 0), point(2, 0), point(0, 0));
        for cubic in [false, true] {
            let query = || {
                if cubic {
                    cubic_bezier_facts(&c)
                } else {
                    quadratic_bezier_facts(&q)
                }
            };
            let count = if cubic { 8 } else { 6 };
            let facts = query();
            assert_eq!(facts.coordinate_exact.len, count);
            assert_eq!(facts.curvature_known_zero_mask, if cubic { 7 } else { 1 });
            assert_eq!(facts.endpoints_known_coincident(), cubic);
            assert_eq!(
                crate::bezier_offset::matching_rows::<&Real>(count, || assert_eq!(query(), facts)),
                0
            );
        }
    }
}
