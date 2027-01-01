//! Exact-parameter subdivision and finite line contacts for polynomial and
//! rational Béziers. These reports have no approximate certainty receipt,
//! so both public policies require certified decisions. Point classes count
//! distinct images. Witness lists preserve separate parameter visits.
//! The subdivision APIs use caller-supplied events and do not discover
//! missing curve-curve intersections.
//!
//! Polynomial Béziers become native subcurves. Rational
//! quadratic conics become homogeneous sub-curve records because restricting a
//! rational Bezier interval does not generally preserve the endpoint-weight
//! normalization used by [`crate::bezier::RationalQuadraticBezier`].

mod roots;

pub(crate) use roots::{compare_contact_roots, image_in_closed_interval};
use roots::{contact_roots, source_in_unit_interval};
use std::cmp::Ordering;

use hyperlimit::{Point2, PredicatePolicy, compare_reals, point2_equal};
use hyperreal::{Real, RealExactSetFacts};
use hypersolve::{
    AlgebraicRootPolynomialImageReport, AlgebraicRootPolynomialImageStatus,
    AlgebraicRootRepresentation, AlgebraicRootRepresentationStatus, Constraint, Expr, Problem,
    transform_algebraic_root_polynomial_image,
};

use crate::bezier::{BezierParameter, CubicBezier, QuadraticBezier, RationalQuadraticBezier};
use crate::curve_cell::{
    CurveArrangementCellError, CurveArrangementCellGraph, arrangement_buffer,
    build_cubic_cell_graph, build_quadratic_cell_graph, build_rational_quadratic_cell_graph,
    fragment_buffer, retain_sources,
};
use crate::segment::{Axis, LinePathSegment};
use crate::tangent::components_are_zero;

/// Errors while building retained Bezier arrangement fragments.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BezierArrangementError {
    /// No source curve was supplied to arrange.
    EmptyInput,
    /// A nonempty source list needs exactly one event list per curve.
    EventCountMismatch {
        /// Number of input curves.
        curves: usize,
        /// Number of supplied parameter lists, including empty lists.
        event_lists: usize,
    },
    /// Parameter comparison could not be decided exactly.
    UndecidableParameterOrder,
    /// A control construction failed to divide by the polynomial degree.
    HomogeneousDenominatorFailure,
    /// A graph endpoint could not be projected or compared exactly.
    UndecidablePointEquality,
    /// Outgoing directions could not be ordered at a graph vertex.
    UndecidableCellOrder {
        /// Vertex index in the graph under construction.
        vertex: usize,
    },
    /// The graph builder reported a required area calculation failure.
    UndecidableCellArea {
        /// Edge index reported by the graph builder.
        edge: usize,
    },
    /// A required source, breakpoint, fragment or cell graph buffer
    /// exceeded the host layout limit or could not be reserved.
    /// Retry with the same cuts. No partial subdivision is returned.
    StorageUnavailable,
}

/// Certified class for a retained line segment against a quadratic Bezier.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineQuadraticBezierIntersectionClass {
    /// The segment and curve are certified disjoint.
    Disjoint,
    /// A regular double contact with a segment of nonzero length.
    Tangent,
    /// One distinct point on the segment, possibly visited twice by the curve.
    OnePoint,
    /// Two distinct certified points on the curve and the closed segment.
    TwoPoints,
    /// The segment and a monotone collinear quadratic Bezier overlap over a
    /// positive-length interval with exact inverse endpoint witnesses.
    Overlap,
    /// The exact predicate package cannot certify the relation.
    Unknown,
}

/// Exact line/quadratic-Bezier event witness.
#[derive(Clone, Debug, PartialEq)]
pub struct LineQuadraticBezierIntersection {
    /// Exact Bezier parameter in `[0, 1]`.
    pub parameter: Real,
    /// Exact point on the retained Bezier and line segment.
    pub point: Point2,
}

/// Exact event report for a retained line segment and quadratic Bezier.
///
/// This is a discovered-event predicate for the mixed line/Bezier arrangement
/// work. For a retained line, substituting the Bezier into the exact implicit
/// line equation gives a scalar quadratic `a t^2 + b t + c = 0`; roots are
/// accepted only after exact parameter-domain and segment-bound replay. This
/// is the standard implicit-line/substitution step used by Bezier arrangement
/// algorithms. The report returns exact witnesses or `Unknown`, never a
/// tolerance-polyline approximation.
#[derive(Clone, Debug, PartialEq)]
pub struct LineQuadraticBezierIntersectionReport {
    /// Certified intersection class.
    pub class: LineQuadraticBezierIntersectionClass,
    /// Witnesses in increasing source parameter order. Two visits to
    /// the same point have separate entries even for `OnePoint`.
    pub intersections: Vec<LineQuadraticBezierIntersection>,
}

/// Resource failure while selecting, mapping or ordering a line contact.
/// Retry the original inputs with fresh resources. Neither outcome decides
/// whether two curves meet.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BezierContactFailure {
    /// A checked reservation for the one-variable equation, boundary
    /// rows, analysis tables, proof or selected visits failed. Expression nodes, names
    /// and scalar internals can still allocate separately.
    StorageUnavailable,
    /// The active solver scope denied work. Its receipt distinguishes
    /// cancellation from refinement, promotion and coefficient limits.
    WorkDenied,
}

/// Reserve the one binding and one residual shared by cubic support
/// and inverse-boundary problems before constructing the expression.
/// Either refused table makes this contact unavailable for scheduling.
pub(crate) fn contact_problem() -> Result<Problem, BezierContactFailure> {
    Ok(Problem {
        variables: arrangement_buffer(1).map_err(|_| BezierContactFailure::StorageUnavailable)?,
        constraints: arrangement_buffer(1).map_err(|_| BezierContactFailure::StorageUnavailable)?,
    })
}

impl BezierContactFailure {
    /// Preserve explicit resource refusals. Other unsuccessful images
    /// retain their own diagnostics and can leave a domain undecided.
    pub(crate) fn check_image(image: &AlgebraicRootPolynomialImageReport) -> Result<(), Self> {
        match image.status {
            AlgebraicRootPolynomialImageStatus::StorageUnavailable => Err(Self::StorageUnavailable),
            AlgebraicRootPolynomialImageStatus::BudgetExhausted => Err(Self::WorkDenied),
            _ => Ok(()),
        }
    }
}

/// Certified class for a retained line segment against a cubic Bezier.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierIntersectionClass {
    /// The segment and curve are certified disjoint.
    Disjoint,
    /// A regular double contact with a segment of nonzero length.
    Tangent,
    /// One distinct point on the segment, possibly visited twice by the curve.
    OnePoint,
    /// Two distinct certified points on the curve and the closed segment.
    TwoPoints,
    /// Reserved for three certified contacts. The direct solver currently
    /// retains genuine cubic roots under `Unknown`.
    ThreePoints,
    /// The segment and a monotone cubic line image overlap over a
    /// positive-length interval with certified endpoint witnesses.
    Overlap,
    /// The exact predicate package cannot certify the relation.
    Unknown,
    /// An algebraic contact could not be certified with the available resources.
    ContactFailure(
        /// The refusal that prevents using this report for topology.
        BezierContactFailure,
    ),
}

/// Exact line/cubic-Bezier event witness.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierIntersection {
    /// Exact cubic Bezier parameter in `[0, 1]`.
    pub parameter: Real,
    /// Exact point on the retained Bezier and line segment.
    pub point: Point2,
}

/// Membership of a selected cubic parameter in the closed unit domain.
/// A comparison can resolve membership even when the original isolator
/// extends past an endpoint.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicAlgebraicRootDomain {
    /// The selected parameter belongs to `[0, 1]`.
    InsideUnitInterval,
    /// The selected parameter lies strictly outside `[0, 1]`.
    OutsideUnitInterval,
    /// The available evidence does not decide membership.
    Unknown,
}

/// Exact segment-domain status for the algebraic image of a line/cubic root.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicAlgebraicPointDomain {
    /// The support equation and coordinate images certify the point inside segment bounds.
    InsideSegmentBounds,
    /// At least one coordinate image is certified outside the retained segment bounds.
    OutsideSegmentBounds,
    /// Image construction or selected-root order did not decide.
    Unknown,
}

/// Coordinate images of a single selected parameter. Inspect each transformation
/// status before consuming its bounds. An axial support determines the fixed
/// coordinate directly. For general segments, inclusion needs both
/// coordinates. Either coordinate can prove a strict exclusion.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierAlgebraicPointImage {
    /// Exact represented image for the curve's x-coordinate at the support root.
    pub x: AlgebraicRootPolynomialImageReport,
    /// Exact represented image for the curve's y-coordinate at the support root.
    pub y: AlgebraicRootPolynomialImageReport,
    /// Certified relation of the algebraic point image to the retained line segment bounds.
    pub segment_domain: LineCubicAlgebraicPointDomain,
}

/// One selected real root of the infinite line equation. The source polynomial and
/// isolator identify the visit. A verified rational parameter can narrow the interval
/// to a singleton before the point is tested against the segment. Check both domain
/// decisions before using the visit.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierAlgebraicSupportRoot {
    /// Represented algebraic parameter root for the cubic support equation.
    pub parameter: AlgebraicRootRepresentation,
    /// Whether the selected parameter is certified inside `[0, 1]`.
    pub parameter_domain: LineCubicAlgebraicRootDomain,
    /// Represented algebraic point image for the root.
    pub point_image: LineCubicBezierAlgebraicPointImage,
}

/// Certified monotonicity of a same-support cubic Bezier line image.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierSupportOverlapMonotonicity {
    /// The varying coordinate is strictly monotone, possibly with isolated stationary parameters.
    Monotone,
    /// The derivative changes sign or vanishes identically.
    NonMonotone,
    /// Exact sign comparison of the hodograph controls did not decide.
    Unknown,
}

/// Segment endpoint that induced a retained cubic inverse-boundary equation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineCubicBezierInverseBoundarySource {
    /// The boundary value comes from the line segment start point.
    SegmentStart,
    /// The boundary value comes from the line segment end point.
    SegmentEnd,
}

/// One selected solution of B(t)=v in the varying coordinate of an axial support. The
/// same endpoint can have multiple preimages. A certified order between two visits
/// does not supply their native parameter values.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierAlgebraicInverseRoot {
    /// Certified domain relationship for the cubic parameter.
    pub parameter_domain: LineCubicAlgebraicRootDomain,
    /// Represented algebraic cubic parameter.
    pub parameter: AlgebraicRootRepresentation,
}

/// Retained inverse-root evidence for one line-segment boundary value.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierInverseBoundaryRoots {
    /// Which line endpoint supplied the retained boundary value.
    pub source: LineCubicBezierInverseBoundarySource,
    /// Exact varying-coordinate value on the retained line support.
    pub value: Real,
    /// Outcome of the entire inverse equation before domain clipping.
    /// Only `Represented` supplies visits. Distinguish `NoRealRoots`
    /// from an identity, an undecided isolation or rejected evidence.
    pub status: AlgebraicRootRepresentationStatus,
    /// Represented roots of `B_v(t) - value == 0`.
    pub roots: Vec<LineCubicBezierAlgebraicInverseRoot>,
}

/// Retained same-support line/cubic overlap evidence.
///
/// A cubic Bezier lies on an axis-aligned retained line support when each
/// support-coordinate Bernstein control equals the line's fixed coordinate.
/// Promotion to concrete overlap topology additionally needs exact inverse
/// witnesses for the varying coordinate. `hodograph_controls` stores the
/// Bernstein controls of that varying-coordinate derivative:
/// `3(P1-P0), 3(P2-P1), 3(P3-P2)`.
///
/// A common weak sign with one nonzero control proves strict monotonicity.
/// With opposite middle sign, compare its square to the product of the
/// ends. An isolated zero of the derivative can preserve traversal.
/// Inverse roots remain available even for a reversing image.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierSupportOverlap {
    /// Axis-aligned line family used for the support equation.
    pub axis: Axis,
    /// Exact retained line support coordinate.
    pub fixed: Real,
    /// Bernstein controls of the cubic varying-coordinate derivative.
    pub hodograph_controls: [Real; 3],
    /// Certified monotonicity status of the cubic line image.
    pub monotonicity: LineCubicBezierSupportOverlapMonotonicity,
    /// Both endpoint equations in segment order, even for a resolved overlap.
    /// Check each equation’s status before interpreting an empty list.
    pub inverse_boundary_roots: Vec<LineCubicBezierInverseBoundaryRoots>,
}

/// Direct contacts between a finite line segment and a cubic. Both the axial and
/// general predicates use this report. A genuine cubic point equation leaves
/// the direct list empty. Under `Unknown`, the arrangement can still use
/// selected roots and image evidence to split both sources. An empty root
/// list alone cannot certify disjointness. Under `ContactFailure`, any
/// retained coordinate reports are diagnostic only.
#[derive(Clone, Debug, PartialEq)]
pub struct LineCubicBezierIntersectionReport {
    /// Contact classification or reason the predicate could not complete.
    pub class: LineCubicBezierIntersectionClass,
    /// Witnesses in increasing cubic-parameter order, including separate
    /// visits to a single point.
    pub intersections: Vec<LineCubicBezierIntersection>,
    /// Outcome of isolating the genuine cubic support equation, when
    /// available. Direct contacts and same-support inverses use separate
    /// evidence. A failure before a row is available leaves this absent.
    pub algebraic_support_status: Option<AlgebraicRootRepresentationStatus>,
    /// Only a complete `Represented` row can supply support roots.
    /// Check the class and each parameter and image domain before use.
    pub algebraic_support_roots: Vec<LineCubicBezierAlgebraicSupportRoot>,
    /// Optional evidence for a shared axial support, including unresolved traversal.
    pub support_overlap: Option<LineCubicBezierSupportOverlap>,
}

/// Certified class for a retained line segment against a rational quadratic conic.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineRationalQuadraticBezierIntersectionClass {
    /// The segment and conic are certified disjoint.
    Disjoint,
    /// A regular double contact with a segment of nonzero length.
    Tangent,
    /// One distinct point on the segment, possibly visited twice by the conic.
    OnePoint,
    /// Two distinct certified points on the conic and the closed segment.
    TwoPoints,
    /// The segment and a monotone rational-quadratic line image overlap over a
    /// positive-length interval with certified endpoint witnesses.
    Overlap,
    /// The exact predicate package cannot certify the relation.
    Unknown,
    /// An algebraic contact could not be certified with the available resources.
    ContactFailure(
        /// The refusal that prevents using this report for topology.
        BezierContactFailure,
    ),
}

/// Certified monotonicity of a same-support rational-quadratic line image.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineRationalQuadraticBezierSupportOverlapMonotonicity {
    /// The varying coordinate is strictly monotone. Its speed may vanish at an endpoint.
    Monotone,
    /// The derivative numerator changes sign or vanishes identically.
    NonMonotone,
    /// Exact sign comparison of the hodograph numerator did not decide.
    Unknown,
}

/// Segment endpoint that induced a retained conic inverse-boundary equation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineRationalQuadraticBezierInverseBoundarySource {
    /// The boundary value comes from the line segment start point.
    SegmentStart,
    /// The boundary value comes from the line segment end point.
    SegmentEnd,
}

/// Certified relationship between a represented conic inverse root and `[0, 1]`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineRationalQuadraticBezierInverseRootDomain {
    /// The selected parameter belongs to the closed conic domain.
    InsideUnitInterval,
    /// The selected parameter lies strictly outside the conic domain.
    OutsideUnitInterval,
    /// Neither bounds nor selected-root order decided membership.
    Unknown,
}

/// One selected solution of N(t)−vW(t)=0 for the varying coordinate N/W at a segment
/// endpoint v. Check the parameter domain before consuming it. Outside the unit
/// interval the equation alone gives no guarantee that W is nonzero.
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierAlgebraicInverseRoot {
    /// Certified domain relationship for the conic parameter.
    pub parameter_domain: LineRationalQuadraticBezierInverseRootDomain,
    /// Represented algebraic conic parameter.
    pub parameter: AlgebraicRootRepresentation,
}

/// Retained inverse-root evidence for one line-segment boundary value.
///
/// A nonmonotone same-support rational quadratic can cross the same segment
/// boundary multiple times. Retaining every represented root lets later path
/// cell scheduling replay branch ownership without pretending the boundary has
/// a unique affine inverse. This is the exact object/report split advocated by
/// Yap (1997), with the homogeneous rational conic equation described by
/// Farouki, *Pythagorean Hodograph Curves* (2008).
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierInverseBoundaryRoots {
    /// Which line endpoint supplied the retained boundary value.
    pub source: LineRationalQuadraticBezierInverseBoundarySource,
    /// Exact varying-coordinate value on the retained line support.
    pub value: Real,
    /// Outcome of the homogeneous equation before clipping. Only
    /// `Represented` supplies visits. `UnsupportedIsolationStatus`
    /// includes an undecided coefficient check before isolation.
    /// `IdenticallyZero` means every admitted parameter solves it.
    pub status: AlgebraicRootRepresentationStatus,
    /// Represented roots of `N_v(t) - value * W(t) == 0`.
    pub roots: Vec<LineRationalQuadraticBezierAlgebraicInverseRoot>,
}

/// A conic on an axial support with varying coordinate N/W and a
/// positive denominator on the unit interval. If the ordinates are
/// p₀, p₁, p₂ and the middle weight is w, the stored triple is
/// `[a,b,c] = [w(p₁−p₀), p₂−p₀, w(p₂−p₁)]`.
///
/// Writing u = 1−t gives `N′W−NW′ = 2(au² + but + ct²)`.
/// The common sign test uses these coefficients directly. To evaluate
/// with the standard quadratic Bernstein basis, use
/// [`Self::derivative_numerator_bernstein`].
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierSupportOverlap {
    /// Axis-aligned line family used for the support equation.
    pub axis: Axis,
    /// Exact retained line support coordinate.
    pub fixed: Real,
    /// Coefficients of half the derivative numerator in u², ut and t².
    /// The mixed term has no binomial factor in this representation.
    pub hodograph_numerator_controls: [Real; 3],
    /// Certified monotonicity status of the rational line image.
    pub monotonicity: LineRationalQuadraticBezierSupportOverlapMonotonicity,
    /// Algebraic inverse-root evidence for line segment boundaries retained
    /// when the same-support conic image is not certified monotone.
    pub inverse_boundary_roots: Vec<LineRationalQuadraticBezierInverseBoundaryRoots>,
}

impl LineRationalQuadraticBezierSupportOverlap {
    /// Return the controls of N′W−NW′ for the basis (u², 2ut, t²),
    /// with u = 1−t. Divide the evaluated polynomial by W² to obtain
    /// the derivative of the varying coordinate.
    pub fn derivative_numerator_bernstein(&self) -> [Real; 3] {
        let [a, b, c] = &self.hodograph_numerator_controls;
        [Real::from(2) * a, b.clone(), Real::from(2) * c]
    }
}

/// Exact line/rational-quadratic event witness.
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierIntersection {
    /// Exact conic parameter in `[0, 1]`.
    pub parameter: Real,
    /// Exact affine point on the retained conic and line segment.
    pub point: Point2,
}

/// Contacts of a finite segment with a rational quadratic. Both the axial and general
/// predicates solve a homogeneous support equation and replay direct visits against
/// the curve domain, denominator and segment bounds. A shared axial support can
/// retain inverse evidence even when the direct class is unknown. General overlaps
/// lack that separate record. A resource refusal during axial isolation
/// gives `ContactFailure` without a partial list of inverse roots.
#[derive(Clone, Debug, PartialEq)]
pub struct LineRationalQuadraticBezierIntersectionReport {
    /// Contact classification or reason the predicate could not complete.
    pub class: LineRationalQuadraticBezierIntersectionClass,
    /// Witnesses in increasing conic-parameter order, including separate
    /// visits to a single point.
    pub intersections: Vec<LineRationalQuadraticBezierIntersection>,
    /// Optional evidence for a shared axial support, including unresolved traversal.
    pub support_overlap: Option<LineRationalQuadraticBezierSupportOverlap>,
}

/// Exact breakpoint on one retained Bezier/conic source.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierArrangementBreakpoint {
    /// Source curve index.
    pub source: usize,
    /// Exact rational source parameter.
    pub parameter: BezierParameter,
}

/// Exact quadratic Bezier sub-curve fragment.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadraticBezierArrangementFragment {
    /// Source curve index.
    pub source: usize,
    /// Start breakpoint.
    pub start: BezierArrangementBreakpoint,
    /// End breakpoint.
    pub end: BezierArrangementBreakpoint,
    /// Retained exact sub-curve.
    pub curve: QuadraticBezier,
}

/// Exact cubic Bezier sub-curve fragment.
#[derive(Clone, Debug, PartialEq)]
pub struct CubicBezierArrangementFragment {
    /// Source curve index.
    pub source: usize,
    /// Start breakpoint.
    pub start: BezierArrangementBreakpoint,
    /// End breakpoint.
    pub end: BezierArrangementBreakpoint,
    /// Retained exact sub-curve.
    pub curve: CubicBezier,
}

/// Homogeneous control point for a rational quadratic sub-curve.
#[derive(Clone, Debug, PartialEq)]
pub struct HomogeneousPoint2 {
    /// Weighted x coordinate.
    pub x: Real,
    /// Weighted y coordinate.
    pub y: Real,
    /// Homogeneous weight.
    pub w: Real,
}

/// Exact homogeneous rational-quadratic sub-curve fragment.
///
/// The fragment stores homogeneous Bernstein controls `(X, Y, W)` directly.
/// That is the exact conic object produced by de Casteljau restriction. It
/// avoids pretending every restricted conic can be represented by the
/// normalized endpoint weights of [`RationalQuadraticBezier`].
#[derive(Clone, Debug, PartialEq)]
pub struct RationalQuadraticBezierArrangementFragment {
    /// Source curve index.
    pub source: usize,
    /// Start breakpoint.
    pub start: BezierArrangementBreakpoint,
    /// End breakpoint.
    pub end: BezierArrangementBreakpoint,
    /// Homogeneous start control.
    pub start_control: HomogeneousPoint2,
    /// Homogeneous middle control.
    pub control: HomogeneousPoint2,
    /// Homogeneous end control.
    pub end_control: HomogeneousPoint2,
}

/// Exact quadratic restrictions at supplied cuts. Each local unit interval
/// maps to the recorded source interval by u ↦ a + (b−a)u. The graph can
/// only account for intersections already present as endpoints.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadraticBezierArrangementReport {
    /// Retained source curves.
    pub curves: Vec<QuadraticBezier>,
    /// Sorted breakpoints per source curve.
    pub breakpoints: Vec<Vec<BezierArrangementBreakpoint>>,
    /// Restrictions on positive-width parameter intervals, including constant images.
    pub fragments: Vec<QuadraticBezierArrangementFragment>,
    /// Exact-set facts across emitted fragment control points.
    pub fragment_exact: RealExactSetFacts,
    /// Endpoint incidence and walks over the supplied subdivision.
    /// Outgoing directions use the first nonzero displacement at a
    /// stationary endpoint. Coincident directions can still tie.
    /// The face list requires certified nonzero integrated area.
    pub cell_graph: CurveArrangementCellGraph,
}

/// Exact split report for a set of cubic Beziers.
#[derive(Clone, Debug, PartialEq)]
pub struct CubicBezierArrangementReport {
    /// Retained source curves.
    pub curves: Vec<CubicBezier>,
    /// Sorted breakpoints per source curve.
    pub breakpoints: Vec<Vec<BezierArrangementBreakpoint>>,
    /// Restrictions on positive-width parameter intervals, including constant images.
    pub fragments: Vec<CubicBezierArrangementFragment>,
    /// Exact-set facts across emitted fragment control points.
    pub fragment_exact: RealExactSetFacts,
    /// Endpoint incidence and walks over the supplied subdivision.
    /// Outgoing directions use the first nonzero displacement at a
    /// stationary endpoint. Coincident directions can still tie.
    /// The face list requires certified nonzero integrated area.
    pub cell_graph: CurveArrangementCellGraph,
}

/// Exact restrictions in homogeneous coordinates. The endpoint weights can
/// change under subdivision. Keep all three weights to preserve the local
/// parameterization and recover affine points only at nonzero weight.
#[derive(Clone, Debug, PartialEq)]
pub struct RationalQuadraticBezierArrangementReport {
    /// Retained source curves.
    pub curves: Vec<RationalQuadraticBezier>,
    /// Sorted breakpoints per source curve.
    pub breakpoints: Vec<Vec<BezierArrangementBreakpoint>>,
    /// Homogeneous restrictions on positive-width parameter intervals.
    pub fragments: Vec<RationalQuadraticBezierArrangementFragment>,
    /// Exact-set facts across emitted homogeneous controls.
    pub fragment_exact: RealExactSetFacts,
    /// Retained conic-only topology graph over homogeneous fragments.
    ///
    /// Vertices are recovered by certified homogeneous affine division, edges
    /// retain fragment identity, half-edges are sorted by exact homogeneous
    /// endpoint tangents, and nonzero faces replay the same rational conic
    /// Green-integral evidence used by mixed line/conic cell scheduling.
    /// A walk whose area or sign cannot be certified appears in
    /// [`CurveArrangementCellGraph::unresolved_walks`] and blocks
    /// containment depth for every bounded face.
    pub cell_graph: CurveArrangementCellGraph,
}

/// Arrange quadratic Beziers at exact rational event parameters.
///
/// Supply a nonempty curve slice and one list per source. An empty
/// list leaves the source whole. Endpoints are automatic and repeated
/// fractions collapse by value. Callers supply all required cuts.
/// Invalid counts, undecided order or required graph decisions and
/// failed subdivision or graph reservations return [`BezierArrangementError`].
/// Inspect the graph separately for blocked loop roles. These checks
/// impose no total work limit and do not cover scalar allocations.
pub fn arrange_quadratic_beziers(
    curves: &[QuadraticBezier],
    events: &[Vec<BezierParameter>],
    policy: PredicatePolicy,
) -> Result<QuadraticBezierArrangementReport, BezierArrangementError> {
    let policy = policy.certified_only();
    validate_inputs(curves.len(), events.len())?;
    let breakpoints = sorted_breakpoints(events, policy)?;
    let fragments = build_quadratic_fragments(curves, &breakpoints, policy)?;
    let fragment_exact = quadratic_fragment_facts(&fragments);
    let cell_graph = build_quadratic_cell_graph(&fragments, policy)
        .map_err(bezier_error_from_curve_cell_error)?;
    Ok(QuadraticBezierArrangementReport {
        curves: retain_sources(curves).map_err(bezier_error_from_curve_cell_error)?,
        breakpoints,
        fragments,
        fragment_exact,
        cell_graph,
    })
}

/// Arrange cubic Beziers at exact rational event parameters.
///
/// Supply a nonempty curve slice and one list per source. An empty
/// list leaves the source whole. Endpoints are automatic and repeated
/// fractions collapse by value. Callers supply all required cuts.
/// Invalid counts, undecided order or required graph decisions and
/// failed subdivision or graph reservations return [`BezierArrangementError`].
/// Inspect the graph separately for blocked loop roles. These checks
/// impose no total work limit and do not cover scalar allocations.
pub fn arrange_cubic_beziers(
    curves: &[CubicBezier],
    events: &[Vec<BezierParameter>],
    policy: PredicatePolicy,
) -> Result<CubicBezierArrangementReport, BezierArrangementError> {
    let policy = policy.certified_only();
    validate_inputs(curves.len(), events.len())?;
    let breakpoints = sorted_breakpoints(events, policy)?;
    let fragments = build_cubic_fragments(curves, &breakpoints, policy)?;
    let fragment_exact = cubic_fragment_facts(&fragments);
    let cell_graph =
        build_cubic_cell_graph(&fragments, policy).map_err(bezier_error_from_curve_cell_error)?;
    Ok(CubicBezierArrangementReport {
        curves: retain_sources(curves).map_err(bezier_error_from_curve_cell_error)?,
        breakpoints,
        fragments,
        fragment_exact,
        cell_graph,
    })
}

/// Arrange rational quadratic Beziers at exact rational event parameters.
///
/// Supply a nonempty curve slice and one list per source. An empty
/// list leaves the source whole. Endpoints are automatic and repeated
/// fractions collapse by value. Callers supply all required cuts.
/// Invalid counts, undecided order or required graph decisions and
/// failed subdivision or graph reservations return [`BezierArrangementError`].
/// Inspect the graph separately for blocked loop roles. These checks
/// impose no total work limit and do not cover scalar allocations.
pub fn arrange_rational_quadratic_beziers(
    curves: &[RationalQuadraticBezier],
    events: &[Vec<BezierParameter>],
    policy: PredicatePolicy,
) -> Result<RationalQuadraticBezierArrangementReport, BezierArrangementError> {
    let policy = policy.certified_only();
    validate_inputs(curves.len(), events.len())?;
    let breakpoints = sorted_breakpoints(events, policy)?;
    let fragments = build_rational_quadratic_fragments(curves, &breakpoints, policy)?;
    let fragment_exact = rational_quadratic_fragment_facts(&fragments);
    let cell_graph = build_rational_quadratic_cell_graph(&fragments, policy)
        .map_err(bezier_error_from_curve_cell_error)?;
    Ok(RationalQuadraticBezierArrangementReport {
        curves: retain_sources(curves).map_err(bezier_error_from_curve_cell_error)?,
        breakpoints,
        fragments,
        fragment_exact,
        cell_graph,
    })
}

/// Carry an unresolved graph decision back to the subdivision caller, keeping any
/// offending vertex or edge index.
/// Keep storage refusal distinct from an undecided predicate.
fn bezier_error_from_curve_cell_error(error: CurveArrangementCellError) -> BezierArrangementError {
    match error {
        CurveArrangementCellError::UndecidablePointEquality => {
            BezierArrangementError::UndecidablePointEquality
        }
        CurveArrangementCellError::UndecidableCellOrder { vertex } => {
            BezierArrangementError::UndecidableCellOrder { vertex }
        }
        CurveArrangementCellError::UndecidableCellArea { edge } => {
            BezierArrangementError::UndecidableCellArea { edge }
        }
        CurveArrangementCellError::StorageUnavailable => BezierArrangementError::StorageUnavailable,
    }
}

/// Intersect a line segment with a quadratic Bezier exactly.
///
/// This general predicate evaluates the quadratic Bezier in the implicit line
/// equation
///
/// `cross(line.end - line.start, B(t) - line.start) = 0`.
///
/// The resulting Bernstein quadratic is lowered to power form and solved as
/// an exact `Real` polynomial. Candidate roots are admitted only after exact
/// replay against the Bezier domain and the closed segment box. If the
/// implicit equation vanishes identically, the general same-support branch
/// replays the segment's normalized line parameter as a scalar quadratic image
/// and promotes only monotone image overlaps with exact inverse witnesses.
/// A reversing quadratic can still be certified disjoint by proving
/// strict separation from the nearer segment boundary over the whole curve.
/// At symbolic roots a coordinate shared structurally by all three
/// controls is retained verbatim. This preserves axis-aligned tangents
/// when subsequent splits reuse the point.
/// This is the Yap object/predicate separation from "Towards Exact Geometric
/// Computation," *Computational Geometry* 7.1-2 (1997): discovered topology is
/// carried by exact witnesses, while unsupported inverse or ordering evidence
/// remains explicit uncertainty. The retained quadratic carrier and
/// derivative/tangent test follow the Bezier treatment in Farouki,
/// *Pythagorean Hodograph Curves* (2008).
pub fn intersect_line_quadratic_bezier(
    segment: &LinePathSegment,
    curve: &QuadraticBezier,
    policy: PredicatePolicy,
) -> LineQuadraticBezierIntersectionReport {
    let policy = policy.certified_only();
    if let Some(axis) = segment.facts().axis_aligned {
        return intersect_axis_aligned_line_quadratic_bezier_with_axis(
            segment, curve, axis, policy,
        );
    }

    let roots = match solve_quadratic_implicit_line_roots(segment, curve, policy) {
        Some(roots) => roots,
        None => {
            return quadratic_general_line_overlap_report(segment, curve, policy)
                .unwrap_or_else(line_quadratic_unknown_report);
        }
    };
    let mut intersections = Vec::new();
    for parameter in roots {
        match parameter_in_unit_interval(&parameter, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return line_quadratic_unknown_report(),
        }
        let point = eval_quadratic_at_real(curve, &parameter);
        match point_inside_segment_bounds(&point, segment, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return line_quadratic_unknown_report(),
        }
        intersections.push(LineQuadraticBezierIntersection { parameter, point });
    }
    let Some(point_count) = distinct_contact_points(&intersections, |event| &event.point, policy)
    else {
        return line_quadratic_unknown_report();
    };
    if sort_line_quadratic_intersections(&mut intersections, policy).is_none() {
        return line_quadratic_unknown_report();
    }
    let class = match point_count {
        0 => LineQuadraticBezierIntersectionClass::Disjoint,
        1 => match regular_double_contact(
            segment,
            implicit_line_quadratic_has_double_root(segment, curve, policy),
            policy,
            || derivative_quadratic_real(curve, &intersections[0].parameter),
        ) {
            Some(true) => LineQuadraticBezierIntersectionClass::Tangent,
            Some(false) => LineQuadraticBezierIntersectionClass::OnePoint,
            None => return line_quadratic_unknown_report(),
        },
        2 => LineQuadraticBezierIntersectionClass::TwoPoints,
        _ => LineQuadraticBezierIntersectionClass::Unknown,
    };
    LineQuadraticBezierIntersectionReport {
        class,
        intersections,
    }
}

/// Intersect an axis-aligned line segment with a quadratic Bezier exactly.
///
/// The returned witnesses are exact `Real` parameter/point objects. A retained
/// horizontal segment substitutes `B_y(t) = y_line`; a retained vertical segment
/// substitutes `B_x(t) = x_line`. The resulting scalar quadratic is solved in
/// the object layer and every candidate root is replayed against `[0, 1]` and
/// the closed segment bounds before it becomes topology. If a support-line
/// overlap has a monotone scalar image and exact `Real` inverse parameters, the
/// overlap interval is promoted to exact endpoint witnesses. Nonmonotone
/// collinear images without a certified strict gap remain
/// [`LineQuadraticBezierIntersectionClass::Unknown`].
///
/// Geometric decisions use exact predicates over retained objects, not sampled
/// approximations. The Bezier substitution is the standard Bernstein-polynomial
/// line incidence test used in curve arrangement kernels.
pub fn intersect_axis_aligned_line_quadratic_bezier(
    segment: &LinePathSegment,
    curve: &QuadraticBezier,
    policy: PredicatePolicy,
) -> LineQuadraticBezierIntersectionReport {
    let policy = policy.certified_only();
    let Some(axis) = segment.facts().axis_aligned else {
        return line_quadratic_unknown_report();
    };
    intersect_axis_aligned_line_quadratic_bezier_with_axis(segment, curve, axis, policy)
}

/// Substitute the certified fixed coordinate. Clip roots to the closed
/// parameter and segment domains and keep each visit to a point.
fn intersect_axis_aligned_line_quadratic_bezier_with_axis(
    segment: &LinePathSegment,
    curve: &QuadraticBezier,
    axis: Axis,
    policy: PredicatePolicy,
) -> LineQuadraticBezierIntersectionReport {
    let fixed = match axis {
        Axis::X => segment.start().y.clone(),
        Axis::Y => segment.start().x.clone(),
    };
    let roots = match solve_quadratic_coordinate_roots(curve, axis, fixed.clone(), policy) {
        Some(roots) => roots,
        None => {
            return quadratic_line_overlap_report(segment, curve, axis, fixed, policy)
                .unwrap_or_else(line_quadratic_unknown_report);
        }
    };
    let mut intersections = Vec::new();
    for parameter in roots {
        match parameter_in_unit_interval(&parameter, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return line_quadratic_unknown_report(),
        }
        let point = eval_quadratic_at_real(curve, &parameter);
        match point_inside_segment_bounds(&point, segment, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return line_quadratic_unknown_report(),
        }
        intersections.push(LineQuadraticBezierIntersection { parameter, point });
    }
    let Some(point_count) = distinct_contact_points(&intersections, |event| &event.point, policy)
    else {
        return line_quadratic_unknown_report();
    };
    if sort_line_quadratic_intersections(&mut intersections, policy).is_none() {
        return line_quadratic_unknown_report();
    }
    let class = match point_count {
        0 => LineQuadraticBezierIntersectionClass::Disjoint,
        1 => match regular_double_contact(
            segment,
            quadratic_has_double_root(curve, axis, segment, policy),
            policy,
            || derivative_quadratic_real(curve, &intersections[0].parameter),
        ) {
            Some(true) => LineQuadraticBezierIntersectionClass::Tangent,
            Some(false) => LineQuadraticBezierIntersectionClass::OnePoint,
            None => return line_quadratic_unknown_report(),
        },
        2 => LineQuadraticBezierIntersectionClass::TwoPoints,
        _ => LineQuadraticBezierIntersectionClass::Unknown,
    };
    LineQuadraticBezierIntersectionReport {
        class,
        intersections,
    }
}

/// Intersect a line segment with a cubic Bezier exactly when its retained
/// support equation has degree at most two, or retain represented roots when
/// that support equation is genuinely cubic.
///
/// For non-axis lines this evaluates the cubic Bezier in the exact implicit
/// line equation `cross(line.end-line.start, B(t)-line.start) = 0`. Constant,
/// linear, and quadratic equations are solved as exact `Real` objects and
/// replayed against the curve domain and segment bounds. If the implicit
/// equation vanishes identically, the general same-support branch replays the
/// segment's normalized line parameter as a scalar cubic image and promotes
/// only monotone overlaps whose inverse witnesses are exact. Genuinely cubic
/// point equations and unsupported inverse witnesses remain
/// [`LineCubicBezierIntersectionClass::Unknown`] for topology, but point
/// equations retain Sturm-isolated algebraic parameters and exact coordinate
/// image evidence for later schedulers. Closed bounds apply to the selected
/// values. When their isolators overlap an endpoint, strict root comparison
/// can resolve membership without changing those isolators. Failed proof storage
/// or denied solver work gives [a resource failure](LineCubicBezierIntersectionClass::ContactFailure).
pub fn intersect_line_cubic_bezier(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    policy: PredicatePolicy,
) -> LineCubicBezierIntersectionReport {
    let policy = policy.certified_only();
    if let Some(axis) = segment.facts().axis_aligned {
        return intersect_axis_aligned_line_cubic_bezier_with_axis(segment, curve, axis, policy);
    }

    let roots = match solve_cubic_implicit_line_roots_up_to_quadratic(segment, curve, policy) {
        Some(roots) => roots,
        None => {
            return cubic_general_line_overlap_report(segment, curve, policy).unwrap_or_else(
                || true_cubic_general_line_algebraic_support_report(segment, curve, policy),
            );
        }
    };
    let mut intersections = Vec::new();
    for parameter in roots {
        match parameter_in_unit_interval(&parameter, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return line_cubic_unknown_report(),
        }
        let point = eval_cubic_at_real(curve, &parameter);
        match point_inside_segment_bounds(&point, segment, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return line_cubic_unknown_report(),
        }
        intersections.push(LineCubicBezierIntersection { parameter, point });
    }
    let Some(point_count) = distinct_contact_points(&intersections, |event| &event.point, policy)
    else {
        return line_cubic_unknown_report();
    };
    if sort_cubic_intersections(&mut intersections, policy).is_none() {
        return line_cubic_unknown_report();
    }
    let class = match point_count {
        0 => LineCubicBezierIntersectionClass::Disjoint,
        1 => match regular_double_contact(
            segment,
            implicit_line_cubic_has_double_root_up_to_quadratic(segment, curve, policy),
            policy,
            || derivative_cubic_real(curve, &intersections[0].parameter),
        ) {
            Some(true) => LineCubicBezierIntersectionClass::Tangent,
            Some(false) => LineCubicBezierIntersectionClass::OnePoint,
            None => return line_cubic_unknown_report(),
        },
        2 => LineCubicBezierIntersectionClass::TwoPoints,
        3 => LineCubicBezierIntersectionClass::ThreePoints,
        _ => LineCubicBezierIntersectionClass::Unknown,
    };
    LineCubicBezierIntersectionReport {
        class,
        intersections,
        algebraic_support_status: None,
        algebraic_support_roots: Vec::new(),
        support_overlap: None,
    }
}

/// Solve degree-lowered contacts directly and retain selected roots for
/// genuine cubic equations. A line without a certified axis yields an empty
/// unknown report. A refused isolation or image proof gives `ContactFailure`.
/// Use [`intersect_line_cubic_bezier`] for general segments.
pub fn intersect_axis_aligned_line_cubic_bezier(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    policy: PredicatePolicy,
) -> LineCubicBezierIntersectionReport {
    let policy = policy.certified_only();
    let Some(axis) = segment.facts().axis_aligned else {
        return line_cubic_unknown_report();
    };
    intersect_axis_aligned_line_cubic_bezier_with_axis(segment, curve, axis, policy)
}

/// Use concrete roots for a degree-lowered support equation. Keep overlap or
/// represented root evidence when direct subdivision is unavailable.
fn intersect_axis_aligned_line_cubic_bezier_with_axis(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    axis: Axis,
    policy: PredicatePolicy,
) -> LineCubicBezierIntersectionReport {
    let fixed = match axis {
        Axis::X => segment.start().y.clone(),
        Axis::Y => segment.start().x.clone(),
    };
    let roots =
        match solve_cubic_coordinate_roots_up_to_quadratic(curve, axis, fixed.clone(), policy) {
            Some(roots) => roots,
            None => {
                return cubic_line_overlap_report(segment, curve, axis, fixed.clone(), policy)
                    .unwrap_or_else(|| {
                        true_cubic_algebraic_support_report(segment, curve, axis, fixed, policy)
                    });
            }
        };
    let mut intersections = Vec::new();
    for parameter in roots {
        match parameter_in_unit_interval(&parameter, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return line_cubic_unknown_report(),
        }
        let point = eval_cubic_at_real(curve, &parameter);
        match point_inside_segment_bounds(&point, segment, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return line_cubic_unknown_report(),
        }
        intersections.push(LineCubicBezierIntersection { parameter, point });
    }
    let Some(point_count) = distinct_contact_points(&intersections, |event| &event.point, policy)
    else {
        return line_cubic_unknown_report();
    };
    if sort_cubic_intersections(&mut intersections, policy).is_none() {
        return line_cubic_unknown_report();
    }
    let class = match point_count {
        0 => LineCubicBezierIntersectionClass::Disjoint,
        1 => match regular_double_contact(
            segment,
            cubic_has_double_root_up_to_quadratic(curve, axis, segment, policy),
            policy,
            || derivative_cubic_real(curve, &intersections[0].parameter),
        ) {
            Some(true) => LineCubicBezierIntersectionClass::Tangent,
            Some(false) => LineCubicBezierIntersectionClass::OnePoint,
            None => return line_cubic_unknown_report(),
        },
        2 => LineCubicBezierIntersectionClass::TwoPoints,
        3 => LineCubicBezierIntersectionClass::ThreePoints,
        _ => LineCubicBezierIntersectionClass::Unknown,
    };
    LineCubicBezierIntersectionReport {
        class,
        intersections,
        algebraic_support_status: None,
        algebraic_support_roots: Vec::new(),
        support_overlap: None,
    }
}

/// Intersect a line segment with a rational quadratic conic exactly.
///
/// For a retained non-axis line this evaluates the homogeneous rational conic
/// in the exact implicit line equation
///
/// `cross(line.end-line.start, (X/W, Y/W)-line.start) = 0`.
///
/// Multiplying by `W` gives the denominator-free Bernstein quadratic
/// `dx*(Y-y0*W)-dy*(X-x0*W)`. Candidate roots are solved as exact `Real`
/// objects, then replayed through rational evaluation so denominator-zero
/// branches remain [`LineRationalQuadraticBezierIntersectionClass::Unknown`]
/// rather than sampled topology. If every homogeneous support coefficient
/// vanishes, a non-axis monotone line image is handled by the same exact
/// discipline using the segment's normalized line parameter as the rational
/// scalar image. On either support, a reversing traversal can be
/// disjoint even when its control hull reaches the segment. The sign
/// of the weighted boundary residual must then prove a strict gap.
/// A possible touch or overlap on such a traversal remains `Unknown`.
/// Axial inverse records survive either outcome. When both endpoints
/// are structural roots of a symbolic degree-two line residual, replay them
/// directly, including the finite segment and denominator checks.
/// A zero middle weight removes that control from the homogeneous sums.
/// At a symbolic root, an exact rational unit middle weight gives
/// `W = 1` and `W′ = 0` throughout the span. Evaluation and subdivision
/// then use the polynomial quadratic formulas, preserving shared
/// coordinates without needing to certify cancellation of basis terms.
/// Projection onto the segment requires only its nonzero squared length.
/// Refusal of an axial inverse proof gives
/// [a contact failure](LineRationalQuadraticBezierIntersectionClass::ContactFailure).
pub fn intersect_line_rational_quadratic_bezier(
    segment: &LinePathSegment,
    curve: &RationalQuadraticBezier,
    policy: PredicatePolicy,
) -> LineRationalQuadraticBezierIntersectionReport {
    let policy = policy.certified_only();
    if let Some(axis) = segment.facts().axis_aligned {
        return intersect_axis_aligned_line_rational_quadratic_bezier_with_axis(
            segment, curve, axis, policy,
        );
    }

    let roots = match solve_rational_quadratic_implicit_line_roots(segment, curve, policy) {
        Some(roots) => roots,
        None => {
            return rational_quadratic_general_line_overlap_report(segment, curve, policy)
                .unwrap_or_else(line_rational_quadratic_unknown_report);
        }
    };
    let mut intersections = Vec::new();
    for parameter in roots {
        match parameter_in_unit_interval(&parameter, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return line_rational_quadratic_unknown_report(),
        }
        let Some(point) = eval_rational_quadratic_at_real(curve, &parameter, policy) else {
            return line_rational_quadratic_unknown_report();
        };
        match point_inside_segment_bounds(&point, segment, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return line_rational_quadratic_unknown_report(),
        }
        intersections.push(LineRationalQuadraticBezierIntersection { parameter, point });
    }
    let Some(point_count) = distinct_contact_points(&intersections, |event| &event.point, policy)
    else {
        return line_rational_quadratic_unknown_report();
    };
    if sort_rational_quadratic_intersections(&mut intersections, policy).is_none() {
        return line_rational_quadratic_unknown_report();
    }
    let class = match point_count {
        0 => LineRationalQuadraticBezierIntersectionClass::Disjoint,
        1 => match regular_double_contact(
            segment,
            implicit_line_rational_quadratic_has_double_root(segment, curve, policy),
            policy,
            || scaled_conic_velocity(curve, &intersections[0]),
        ) {
            Some(true) => LineRationalQuadraticBezierIntersectionClass::Tangent,
            Some(false) => LineRationalQuadraticBezierIntersectionClass::OnePoint,
            None => return line_rational_quadratic_unknown_report(),
        },
        2 => LineRationalQuadraticBezierIntersectionClass::TwoPoints,
        _ => LineRationalQuadraticBezierIntersectionClass::Unknown,
    };
    LineRationalQuadraticBezierIntersectionReport {
        class,
        intersections,
        support_overlap: None,
    }
}

/// Intersect a conic with an axial segment using its homogeneous support
/// equation. Without a certified axis the result is unknown. A refused
/// inverse proof gives `ContactFailure`. Use
/// [`intersect_line_rational_quadratic_bezier`] for general lines.
pub fn intersect_axis_aligned_line_rational_quadratic_bezier(
    segment: &LinePathSegment,
    curve: &RationalQuadraticBezier,
    policy: PredicatePolicy,
) -> LineRationalQuadraticBezierIntersectionReport {
    let policy = policy.certified_only();
    let Some(axis) = segment.facts().axis_aligned else {
        return line_rational_quadratic_unknown_report();
    };
    intersect_axis_aligned_line_rational_quadratic_bezier_with_axis(segment, curve, axis, policy)
}

/// Solve the homogeneous coordinate equation and retain only finite projected contacts
/// inside the segment.
fn intersect_axis_aligned_line_rational_quadratic_bezier_with_axis(
    segment: &LinePathSegment,
    curve: &RationalQuadraticBezier,
    axis: Axis,
    policy: PredicatePolicy,
) -> LineRationalQuadraticBezierIntersectionReport {
    let fixed = match axis {
        Axis::X => segment.start().y.clone(),
        Axis::Y => segment.start().x.clone(),
    };
    let roots = match solve_rational_quadratic_coordinate_roots(curve, axis, fixed.clone(), policy)
    {
        Some(roots) => roots,
        None => {
            return rational_quadratic_line_overlap_report(segment, curve, axis, fixed, policy)
                .unwrap_or_else(line_rational_quadratic_unknown_report);
        }
    };
    let mut intersections = Vec::new();
    for parameter in roots {
        match parameter_in_unit_interval(&parameter, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return line_rational_quadratic_unknown_report(),
        }
        let Some(point) = eval_rational_quadratic_at_real(curve, &parameter, policy) else {
            return line_rational_quadratic_unknown_report();
        };
        match point_inside_segment_bounds(&point, segment, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return line_rational_quadratic_unknown_report(),
        }
        intersections.push(LineRationalQuadraticBezierIntersection { parameter, point });
    }
    let Some(point_count) = distinct_contact_points(&intersections, |event| &event.point, policy)
    else {
        return line_rational_quadratic_unknown_report();
    };
    if sort_rational_quadratic_intersections(&mut intersections, policy).is_none() {
        return line_rational_quadratic_unknown_report();
    }
    let class = match point_count {
        0 => LineRationalQuadraticBezierIntersectionClass::Disjoint,
        1 => match regular_double_contact(
            segment,
            rational_quadratic_has_double_root(curve, axis, segment, policy),
            policy,
            || scaled_conic_velocity(curve, &intersections[0]),
        ) {
            Some(true) => LineRationalQuadraticBezierIntersectionClass::Tangent,
            Some(false) => LineRationalQuadraticBezierIntersectionClass::OnePoint,
            None => return line_rational_quadratic_unknown_report(),
        },
        2 => LineRationalQuadraticBezierIntersectionClass::TwoPoints,
        _ => LineRationalQuadraticBezierIntersectionClass::Unknown,
    };
    LineRationalQuadraticBezierIntersectionReport {
        class,
        intersections,
        support_overlap: None,
    }
}

/// Require at least one source and one event list per curve. Test for absent sources
/// first so an empty curve slice always has the same error.
fn validate_inputs(curves_len: usize, events_len: usize) -> Result<(), BezierArrangementError> {
    if curves_len == 0 {
        return Err(BezierArrangementError::EmptyInput);
    }
    if curves_len != events_len {
        return Err(BezierArrangementError::EventCountMismatch {
            curves: curves_len,
            event_lists: events_len,
        });
    }
    Ok(())
}

/// Seed each row with both endpoints. Reserve the outer list by source
/// count and grow each row only for distinct interior cuts. Insertion
/// can take quadratic work per source. A failed row aborts the schedule.
fn sorted_breakpoints(
    events: &[Vec<BezierParameter>],
    policy: PredicatePolicy,
) -> Result<Vec<Vec<BezierArrangementBreakpoint>>, BezierArrangementError> {
    let mut rows = arrangement_buffer(events.len()).map_err(bezier_error_from_curve_cell_error)?;
    for (source, source_events) in events.iter().enumerate() {
        let mut points = arrangement_buffer(2).map_err(bezier_error_from_curve_cell_error)?;
        for parameter in [BezierParameter::START, BezierParameter::END] {
            points.push(BezierArrangementBreakpoint { source, parameter });
        }
        for &parameter in source_events {
            insert_breakpoint(
                &mut points,
                BezierArrangementBreakpoint { source, parameter },
                policy,
            )?;
        }
        rows.push(points);
    }
    Ok(rows)
}

/// Keep the first representation on equality. Find the insertion
/// position before reserving so duplicate fractions require no growth.
fn insert_breakpoint(
    points: &mut Vec<BezierArrangementBreakpoint>,
    point: BezierArrangementBreakpoint,
    policy: PredicatePolicy,
) -> Result<(), BezierArrangementError> {
    let mut index = points.len();
    for (i, existing) in points.iter().enumerate() {
        match compare_parameters(point.parameter, existing.parameter, policy)? {
            Ordering::Less => {
                index = i;
                break;
            }
            Ordering::Equal => return Ok(()),
            Ordering::Greater => {}
        }
    }
    points
        .try_reserve(1)
        .map_err(|_| BezierArrangementError::StorageUnavailable)?;
    points.insert(index, point);
    Ok(())
}

/// Compare exact rational values so equivalent fractions share a cut. Report an
/// undecided comparison separately from equality.
fn compare_parameters(
    left: BezierParameter,
    right: BezierParameter,
    policy: PredicatePolicy,
) -> Result<Ordering, BezierArrangementError> {
    compare_reals(&left.to_real(), &right.to_real(), policy)
        .value()
        .ok_or(BezierArrangementError::UndecidableParameterOrder)
}

/// Visit consecutive cuts in source order. Retain the original parameter pair and a
/// quadratic in its own unit chart, skipping zero-width pairs.
fn build_quadratic_fragments(
    curves: &[QuadraticBezier],
    breakpoints: &[Vec<BezierArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<Vec<QuadraticBezierArrangementFragment>, BezierArrangementError> {
    let mut fragments = fragment_buffer(breakpoints).map_err(bezier_error_from_curve_cell_error)?;
    for points in breakpoints {
        for window in points.windows(2) {
            if compare_parameters(window[0].parameter, window[1].parameter, policy)?
                == Ordering::Equal
            {
                continue;
            }
            let source = &curves[window[0].source];
            fragments.push(QuadraticBezierArrangementFragment {
                source: window[0].source,
                start: window[0].clone(),
                end: window[1].clone(),
                curve: quadratic_subcurve(source, window[0].parameter, window[1].parameter)?,
            });
        }
    }
    Ok(fragments)
}

/// Restrict each original cubic between consecutive distinct parameters. Equal
/// endpoint images alone do not discard a loop.
fn build_cubic_fragments(
    curves: &[CubicBezier],
    breakpoints: &[Vec<BezierArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<Vec<CubicBezierArrangementFragment>, BezierArrangementError> {
    let mut fragments = fragment_buffer(breakpoints).map_err(bezier_error_from_curve_cell_error)?;
    for points in breakpoints {
        for window in points.windows(2) {
            if compare_parameters(window[0].parameter, window[1].parameter, policy)?
                == Ordering::Equal
            {
                continue;
            }
            let source = &curves[window[0].source];
            fragments.push(CubicBezierArrangementFragment {
                source: window[0].source,
                start: window[0].clone(),
                end: window[1].clone(),
                curve: cubic_subcurve(source, window[0].parameter, window[1].parameter)?,
            });
        }
    }
    Ok(fragments)
}

/// Emit one homogeneous restriction per adjacent distinct pair, preserving the
/// original source and interval. A failed order or division stops construction.
fn build_rational_quadratic_fragments(
    curves: &[RationalQuadraticBezier],
    breakpoints: &[Vec<BezierArrangementBreakpoint>],
    policy: PredicatePolicy,
) -> Result<Vec<RationalQuadraticBezierArrangementFragment>, BezierArrangementError> {
    let mut fragments = fragment_buffer(breakpoints).map_err(bezier_error_from_curve_cell_error)?;
    for points in breakpoints {
        for window in points.windows(2) {
            if compare_parameters(window[0].parameter, window[1].parameter, policy)?
                == Ordering::Equal
            {
                continue;
            }
            let source = &curves[window[0].source];
            fragments.push(rational_quadratic_subcurve(source, &window[0], &window[1])?);
        }
    }
    Ok(fragments)
}

/// Restrict B to `[a,b]` by evaluating both endpoints and using B(a)+(b−a)B′(a)/2 for
/// the middle control. Propagate failure of the division.
fn quadratic_subcurve(
    curve: &QuadraticBezier,
    start: BezierParameter,
    end: BezierParameter,
) -> Result<QuadraticBezier, BezierArrangementError> {
    let start_point = curve.eval(start);
    let end_point = curve.eval(end);
    let delta = end.to_real() - start.to_real();
    let start_derivative = curve.derivative(start);
    let half_dx = div_real(delta.clone() * start_derivative.x, Real::from(2))?;
    let half_dy = div_real(delta * start_derivative.y, Real::from(2))?;
    let control = Point2::new(
        start_point.x.clone() + half_dx,
        start_point.y.clone() + half_dy,
    );
    Ok(QuadraticBezier::new(start_point, control, end_point))
}

/// Rescale endpoint derivatives by b−a. Add one third of the first to B(a) and
/// subtract one third of the second from B(b) to form the inner controls.
fn cubic_subcurve(
    curve: &CubicBezier,
    start: BezierParameter,
    end: BezierParameter,
) -> Result<CubicBezier, BezierArrangementError> {
    let start_point = curve.eval(start);
    let end_point = curve.eval(end);
    let delta = end.to_real() - start.to_real();
    let start_derivative = curve.derivative(start);
    let end_derivative = curve.derivative(end);
    let third_start_dx = div_real(delta.clone() * start_derivative.x, Real::from(3))?;
    let third_start_dy = div_real(delta.clone() * start_derivative.y, Real::from(3))?;
    let third_end_dx = div_real(delta.clone() * end_derivative.x, Real::from(3))?;
    let third_end_dy = div_real(delta * end_derivative.y, Real::from(3))?;
    let control0 = Point2::new(
        start_point.x.clone() + third_start_dx,
        start_point.y.clone() + third_start_dy,
    );
    let control1 = Point2::new(
        end_point.x.clone() - third_end_dx,
        end_point.y.clone() - third_end_dy,
    );
    Ok(CubicBezier::new(start_point, control0, control1, end_point))
}

/// Apply quadratic restriction to X, Y and W together. Retain both homogeneous
/// endpoint values and form the middle control from the scaled derivative at the
/// first cut.
fn rational_quadratic_subcurve(
    curve: &RationalQuadraticBezier,
    start: &BezierArrangementBreakpoint,
    end: &BezierArrangementBreakpoint,
) -> Result<RationalQuadraticBezierArrangementFragment, BezierArrangementError> {
    let start_control = homogeneous_eval_real(curve, &start.parameter.to_real());
    let end_control = homogeneous_eval_real(curve, &end.parameter.to_real());
    let delta = end.parameter.to_real() - start.parameter.to_real();
    let derivative = homogeneous_derivative_real(curve, &start.parameter.to_real());
    let half_dx = div_real(delta.clone() * derivative.x, Real::from(2))?;
    let half_dy = div_real(delta.clone() * derivative.y, Real::from(2))?;
    let half_dw = div_real(delta * derivative.w, Real::from(2))?;
    let control = HomogeneousPoint2 {
        x: start_control.x.clone() + half_dx,
        y: start_control.y.clone() + half_dy,
        w: start_control.w.clone() + half_dw,
    };
    Ok(RationalQuadraticBezierArrangementFragment {
        source: start.source,
        start: start.clone(),
        end: end.clone(),
        start_control,
        control,
        end_control,
    })
}

/// Only a structurally unit middle weight gives this shortcut. Keep
/// the ordinary rational parameter arithmetic, where all three basis
/// terms and their sum are already exact rationals.
fn unit_weight_at_symbolic_parameter(curve: &RationalQuadraticBezier, parameter: &Real) -> bool {
    !parameter.is_rational()
        && curve
            .control_weight()
            .exact_rational_ref()
            .is_some_and(|w| w.is_one())
}

/// Evaluate (X,Y,W) without affine division. For unit weights the
/// Bernstein basis sums to one even at a symbolic parameter. Preserve
/// that identity for the derivative and the next restriction.
pub(crate) fn homogeneous_eval_real(
    curve: &RationalQuadraticBezier,
    parameter: &Real,
) -> HomogeneousPoint2 {
    if unit_weight_at_symbolic_parameter(curve, parameter) {
        let point =
            polynomial_quadratic_point([curve.start(), curve.control(), curve.end()], parameter);
        return HomogeneousPoint2 {
            x: point.x,
            y: point.y,
            w: curve.control_weight().clone(),
        };
    }
    let one_minus_t = Real::one() - parameter.clone();
    let b0 = one_minus_t.clone() * one_minus_t.clone();
    let b1 = Real::from(2) * one_minus_t * parameter.clone();
    let b2 = parameter.clone() * parameter.clone();
    let weighted_b1 = b1 * curve.control_weight().clone();
    HomogeneousPoint2 {
        x: curve.start().x.clone() * b0.clone()
            + curve.control().x.clone() * weighted_b1.clone()
            + curve.end().x.clone() * b2.clone(),
        y: curve.start().y.clone() * b0.clone()
            + curve.control().y.clone() * weighted_b1.clone()
            + curve.end().y.clone() * b2.clone(),
        w: b0 + weighted_b1 + b2,
    }
}

/// Differentiate the homogeneous Bernstein basis, including the middle weight contribution
/// to W′.
pub(crate) fn homogeneous_derivative_real(
    curve: &RationalQuadraticBezier,
    parameter: &Real,
) -> HomogeneousPoint2 {
    if unit_weight_at_symbolic_parameter(curve, parameter) {
        let velocity = polynomial_quadratic_derivative(
            [curve.start(), curve.control(), curve.end()],
            parameter,
        );
        return HomogeneousPoint2 {
            x: velocity.x,
            y: velocity.y,
            w: Real::zero(),
        };
    }
    let db0 = -Real::from(2) * (Real::one() - parameter.clone());
    let db1 = Real::from(2) * (Real::one() - Real::from(2) * parameter.clone());
    let db2 = Real::from(2) * parameter.clone();
    let weighted_db1 = db1 * curve.control_weight().clone();
    HomogeneousPoint2 {
        x: curve.start().x.clone() * db0.clone()
            + curve.control().x.clone() * weighted_db1.clone()
            + curve.end().x.clone() * db2.clone(),
        y: curve.start().y.clone() * db0.clone()
            + curve.control().y.clone() * weighted_db1.clone()
            + curve.end().y.clone() * db2.clone(),
        w: db0 + weighted_db1 + db2,
    }
}

/// Stream scalar representation facts from all three affine controls of each
/// quadratic restriction, counting shared endpoints per occurrence.
fn quadratic_fragment_facts(fragments: &[QuadraticBezierArrangementFragment]) -> RealExactSetFacts {
    Real::exact_set_facts(
        fragments
            .iter()
            .flat_map(|fragment| quadratic_coordinates(&fragment.curve)),
    )
}

/// Borrow the 6 control coordinates in traversal order, including both endpoints.
pub(crate) fn quadratic_coordinates(curve: &QuadraticBezier) -> [&Real; 6] {
    [
        &curve.start().x,
        &curve.start().y,
        &curve.control().x,
        &curve.control().y,
        &curve.end().x,
        &curve.end().y,
    ]
}

/// Scan the four controls per cubic in traversal order. Source parameters and graph
/// predicates do not enter these scalar facts.
fn cubic_fragment_facts(fragments: &[CubicBezierArrangementFragment]) -> RealExactSetFacts {
    Real::exact_set_facts(
        fragments
            .iter()
            .flat_map(|fragment| cubic_coordinates(&fragment.curve)),
    )
}

/// Borrow the 8 control coordinates in traversal order, including both endpoints.
pub(crate) fn cubic_coordinates(curve: &CubicBezier) -> [&Real; 8] {
    [
        &curve.start().x,
        &curve.start().y,
        &curve.control0().x,
        &curve.control0().y,
        &curve.control1().x,
        &curve.control1().y,
        &curve.end().x,
        &curve.end().y,
    ]
}

/// Stream the nine homogeneous coordinates per restriction, including weights
/// before any affine projection.
fn rational_quadratic_fragment_facts(
    fragments: &[RationalQuadraticBezierArrangementFragment],
) -> RealExactSetFacts {
    Real::exact_set_facts(fragments.iter().flat_map(|fragment| {
        [
            &fragment.start_control.x,
            &fragment.start_control.y,
            &fragment.start_control.w,
            &fragment.control.x,
            &fragment.control.y,
            &fragment.control.w,
            &fragment.end_control.x,
            &fragment.end_control.y,
            &fragment.end_control.w,
        ]
    }))
}

/// Divide a derivative contribution by the degree. Map scalar division errors to the
/// existing denominator failure variant for all three curve families.
fn div_real(numerator: Real, denominator: Real) -> Result<Real, BezierArrangementError> {
    (numerator / denominator).map_err(|_| BezierArrangementError::HomogeneousDenominatorFailure)
}

/// Solve the fixed-coordinate Bernstein equation in power form. An empty
/// list proves no real roots. Both an identity and a failed decision yield
/// `None`, so the overlap branch must independently certify support.
fn solve_quadratic_coordinate_roots(
    curve: &QuadraticBezier,
    axis: Axis,
    fixed: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let p0 = coordinate(curve.start(), axis);
    let p1 = coordinate(curve.control(), axis);
    let p2 = coordinate(curve.end(), axis);
    let a = p0.clone() - Real::from(2) * p1.clone() + p2.clone();
    let b = Real::from(2) * (p1 - p0.clone());
    let c = p0 - fixed.clone();
    solve_line_support_polynomial(a, b, c, || p2 - fixed, policy)
}

/// Solve the line determinant in the polynomial parameter. Check finite
/// segment bounds later, including for a root exactly at an endpoint.
fn solve_quadratic_implicit_line_roots(
    segment: &LinePathSegment,
    curve: &QuadraticBezier,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let q0 = implicit_line_support_coefficient(segment, curve.start());
    let q1 = implicit_line_support_coefficient(segment, curve.control());
    let q2 = implicit_line_support_coefficient(segment, curve.end());
    solve_conic_support_roots(q0, q1, q2, policy)
}

/// Solve the fixed homogeneous coordinate minus its target times W. Return
/// unrestricted real candidates for later denominator and segment checks. An identity
/// or failed decision gives no list.
fn solve_rational_quadratic_coordinate_roots(
    curve: &RationalQuadraticBezier,
    axis: Axis,
    fixed: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let q0 = rational_conic_support_coefficient(curve.start(), &Real::one(), axis, &fixed);
    let q1 =
        rational_conic_support_coefficient(curve.control(), curve.control_weight(), axis, &fixed);
    let q2 = rational_conic_support_coefficient(curve.end(), &Real::one(), axis, &fixed);
    solve_conic_support_roots(q0, q1, q2, policy)
}

/// Substitute weighted controls into the line determinant and solve the resulting
/// equation of degree at most two. An unavailable list requires independent support
/// replay.
fn solve_rational_quadratic_implicit_line_roots(
    segment: &LinePathSegment,
    curve: &RationalQuadraticBezier,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let q0 = rational_conic_implicit_line_coefficient(segment, curve.start(), &Real::one());
    let q1 =
        rational_conic_implicit_line_coefficient(segment, curve.control(), curve.control_weight());
    let q2 = rational_conic_implicit_line_coefficient(segment, curve.end(), &Real::one());
    solve_conic_support_roots(q0, q1, q2, policy)
}

/// Convert three Bernstein residuals to powers without discarding the
/// original endpoint values. Rational controls already include the weights.
fn solve_conic_support_roots(
    q0: Real,
    q1: Real,
    q2: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let a = q0.clone() - Real::from(2) * q1.clone() + q2.clone();
    let b = Real::from(2) * (q1 - q0.clone());
    solve_line_support_polynomial(a, b, q0, || q2, policy)
}

/// Solve the line residual at² + bt + c. With certified quadratic
/// degree and both endpoint residuals structurally zero it factors as
/// at(t−1). Recovering 0 and 1 through a square root can instead leave
/// membership undecided for symbolic coefficients. Keep the ordinary
/// rational solver and its reusable arithmetic proofs. Compute the last
/// residual only if needed, directly from the endpoint control.
fn solve_line_support_polynomial(
    a: Real,
    b: Real,
    c: Real,
    end: impl FnOnce() -> Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => solve_linear_root(b, c, policy),
        _ if (!a.is_rational() || !b.is_rational())
            && c.definitely_zero()
            && end().definitely_zero() =>
        {
            Some(vec![Real::zero(), Real::one()])
        }
        _ => solve_quadratic_roots(a, b, c, policy),
    }
}

/// Solve for contact with the fixed axial coordinate only after proving the cubic
/// term vanishes. A genuine cubic or an undecided degree needs another path.
fn solve_cubic_coordinate_roots_up_to_quadratic(
    curve: &CubicBezier,
    axis: Axis,
    fixed: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let (a, b, c, d) = cubic_coordinate_polynomial(curve, axis, fixed);
    match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => match compare_reals(&b, &Real::zero(), policy).value()? {
            Ordering::Equal => solve_linear_root(c, d, policy),
            Ordering::Less | Ordering::Greater => solve_quadratic_roots(b, c, d, policy),
        },
        Ordering::Less | Ordering::Greater => None,
    }
}

/// Solve the implicit line equation when substitution leaves at most a quadratic.
/// Return no direct solution list for a cubic or an undecided reduction.
fn solve_cubic_implicit_line_roots_up_to_quadratic(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let (a, b, c, d) = cubic_implicit_line_polynomial(segment, curve);
    match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => match compare_reals(&b, &Real::zero(), policy).value()? {
            Ordering::Equal => solve_linear_root(c, d, policy),
            Ordering::Less | Ordering::Greater => solve_quadratic_roots(b, c, d, policy),
        },
        Ordering::Less | Ordering::Greater => None,
    }
}

/// Return descending powers for the coordinate perpendicular to the segment direction
/// minus its fixed support value.
fn cubic_coordinate_polynomial(
    curve: &CubicBezier,
    axis: Axis,
    fixed: Real,
) -> (Real, Real, Real, Real) {
    let p0 = coordinate(curve.start(), axis);
    let p1 = coordinate(curve.control0(), axis);
    let p2 = coordinate(curve.control1(), axis);
    let p3 = coordinate(curve.end(), axis);
    let a = -p0.clone() + Real::from(3) * p1.clone() - Real::from(3) * p2.clone() + p3;
    let b = Real::from(3) * p0.clone() - Real::from(6) * p1.clone() + Real::from(3) * p2;
    let c = Real::from(3) * (p1 - p0.clone());
    let d = p0 - fixed;
    (a, b, c, d)
}

/// Convert the four implicit line values at the controls into descending powers of
/// the cubic parameter. Finite segment bounds are applied separately.
fn cubic_implicit_line_polynomial(
    segment: &LinePathSegment,
    curve: &CubicBezier,
) -> (Real, Real, Real, Real) {
    let q0 = implicit_line_support_coefficient(segment, curve.start());
    let q1 = implicit_line_support_coefficient(segment, curve.control0());
    let q2 = implicit_line_support_coefficient(segment, curve.control1());
    let q3 = implicit_line_support_coefficient(segment, curve.end());
    let a = -q0.clone() + Real::from(3) * q1.clone() - Real::from(3) * q2.clone() + q3;
    let b = Real::from(3) * q0.clone() - Real::from(6) * q1.clone() + Real::from(3) * q2;
    let c = Real::from(3) * (q1 - q0.clone());
    let d = q0;
    (a, b, c, d)
}

/// Output coordinate for polynomial evaluation at a selected parameter.
#[derive(Clone, Copy)]
enum PointCoordinate {
    /// Horizontal position in the input frame.
    X,
    /// Vertical position in the input frame.
    Y,
}

/// Return one Cartesian coordinate in ascending powers for evaluation as a polynomial
/// image of an isolated root.
fn cubic_point_coordinate_polynomial(
    curve: &CubicBezier,
    coordinate: PointCoordinate,
) -> Vec<Real> {
    let p0 = point_coordinate(curve.start(), coordinate);
    let p1 = point_coordinate(curve.control0(), coordinate);
    let p2 = point_coordinate(curve.control1(), coordinate);
    let p3 = point_coordinate(curve.end(), coordinate);
    let a = -p0.clone() + Real::from(3) * p1.clone() - Real::from(3) * p2.clone() + p3;
    let b = Real::from(3) * p0.clone() - Real::from(6) * p1.clone() + Real::from(3) * p2;
    let c = Real::from(3) * (p1 - p0.clone());
    vec![p0, c, b, a]
}

/// Copy the chosen Cartesian component, independent of the line direction.
fn point_coordinate(point: &Point2, coordinate: PointCoordinate) -> Real {
    match coordinate {
        PointCoordinate::X => point.x.clone(),
        PointCoordinate::Y => point.y.clone(),
    }
}

/// Retain selections of the axial support equation and clip their varying coordinate
/// images to the segment.
fn true_cubic_algebraic_support_report(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    axis: Axis,
    fixed: Real,
    policy: PredicatePolicy,
) -> LineCubicBezierIntersectionReport {
    // True cubic support equations cross the boundary where a `Real`
    // parameter witness may not be orderable enough for arrangement splitting.
    // We still retain the exact event evidence by delegating to `hypersolve`'s
    // Sturm isolator and algebraic-root representation. Sturm's theorem
    // (1835) supplies the distinct-root interval proof; Yap (1997) supplies the
    // discipline used here: report the exact algebraic object, but do not turn
    // it into topology until later predicates can order its point image.
    let (a, b, c, d) = cubic_coordinate_polynomial(curve, axis, fixed);
    true_cubic_algebraic_support_report_from_polynomial(
        segment,
        curve,
        (a, b, c, d),
        |curve, segment, root, policy| {
            cubic_axis_algebraic_point_image(curve, segment, axis, root, policy)
        },
        policy,
    )
}

/// Substitute the cubic into a general line equation and use both coordinate images
/// to check segment membership.
fn true_cubic_general_line_algebraic_support_report(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    policy: PredicatePolicy,
) -> LineCubicBezierIntersectionReport {
    // A general retained line produces the same univariate support object as
    // the axis-aligned path, but segment membership cannot be replayed from one
    // varying coordinate. We therefore retain both polynomial coordinate
    // images and classify the algebraic point against the full segment box.
    // This is Yap's "exact object first, topology only after certified
    // predicates" rule applied to the non-axis implicit-line equation; the
    // isolated roots come from Sturm (1835), and the coordinate images use the
    // Sylvester resultant construction cited below.
    let polynomial = cubic_implicit_line_polynomial(segment, curve);
    true_cubic_algebraic_support_report_from_polynomial(
        segment,
        curve,
        polynomial,
        cubic_general_line_algebraic_point_image,
        policy,
    )
}

/// Require a proved cubic term. Isolate real roots and recover verified rational
/// witnesses before classifying parameters and images. Keep the direct event unknown
/// even when a scheduler can promote a visit. Retain coordinate diagnostics
/// on a refused image and flag its resource failure before scheduling.
fn true_cubic_algebraic_support_report_from_polynomial(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    polynomial: (Real, Real, Real, Real),
    point_image: impl Fn(
        &CubicBezier,
        &LinePathSegment,
        &AlgebraicRootRepresentation,
        PredicatePolicy,
    ) -> Result<LineCubicBezierAlgebraicPointImage, BezierContactFailure>,
    policy: PredicatePolicy,
) -> LineCubicBezierIntersectionReport {
    let (a, b, c, d) = polynomial;
    match compare_reals(&a, &Real::zero(), policy).value() {
        Some(Ordering::Less | Ordering::Greater) => {}
        Some(Ordering::Equal) | None => return line_cubic_unknown_report(),
    }
    let mut problem = match contact_problem() {
        Ok(problem) => problem,
        Err(reason) => {
            return LineCubicBezierIntersectionReport {
                class: LineCubicBezierIntersectionClass::ContactFailure(reason),
                ..line_cubic_unknown_report()
            };
        }
    };
    let parameter = problem.add_variable("line_cubic_parameter", Real::zero());
    let t = Expr::symbol(parameter.into(), "line_cubic_parameter");
    let residual = Expr::real(d)
        + Expr::real(c) * t.clone()
        + Expr::real(b) * t.clone().powi(2)
        + Expr::real(a) * t.powi(3);
    problem.add_constraint(Constraint::equality("line cubic support root", residual));
    let mut class = LineCubicBezierIntersectionClass::Unknown;
    let roots = contact_roots(&problem, policy, |root| {
        let point_image = point_image(curve, segment, &root, policy)?;
        if class == LineCubicBezierIntersectionClass::Unknown
            && let Err(reason) = BezierContactFailure::check_image(&point_image.x)
                .and_then(|()| BezierContactFailure::check_image(&point_image.y))
        {
            class = LineCubicBezierIntersectionClass::ContactFailure(reason);
        }
        Ok(LineCubicBezierAlgebraicSupportRoot {
            parameter_domain: classify_algebraic_root_unit_domain(&root, policy)?,
            parameter: root,
            point_image,
        })
    });
    let (status, roots) = match roots {
        Ok(roots) => roots,
        Err(reason) => {
            return LineCubicBezierIntersectionReport {
                class: LineCubicBezierIntersectionClass::ContactFailure(reason),
                ..line_cubic_unknown_report()
            };
        }
    };
    LineCubicBezierIntersectionReport {
        class,
        intersections: Vec::new(),
        algebraic_support_status: Some(status),
        algebraic_support_roots: roots,
        support_overlap: None,
    }
}

/// Map the same source selection through both coordinates. The support equation
/// already fixes one coordinate, so only the other image is needed for clipping.
fn cubic_axis_algebraic_point_image(
    curve: &CubicBezier,
    segment: &LinePathSegment,
    axis: Axis,
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<LineCubicBezierAlgebraicPointImage, BezierContactFailure> {
    // `hypersolve` constructs `q(alpha)` by eliminating the source parameter
    // with a Sylvester resultant and then validating the mapped isolating
    // interval. We use it independently for x and y so later path scheduling
    // can replay bound checks without sampling the cubic. See Sylvester
    // (1853), Collins and Loos (1982), and Yap (1997).
    let x = transform_algebraic_root_polynomial_image(
        root,
        &cubic_point_coordinate_polynomial(curve, PointCoordinate::X),
        policy,
    );
    let y = transform_algebraic_root_polynomial_image(
        root,
        &cubic_point_coordinate_polynomial(curve, PointCoordinate::Y),
        policy,
    );
    let segment_domain = classify_algebraic_point_segment_domain(&x, &y, segment, axis, policy)?;
    Ok(LineCubicBezierAlgebraicPointImage {
        x,
        y,
        segment_domain,
    })
}

/// Retain both coordinate transformation reports, including failures, and test their
/// bounds against the finite segment box.
fn cubic_general_line_algebraic_point_image(
    curve: &CubicBezier,
    segment: &LinePathSegment,
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<LineCubicBezierAlgebraicPointImage, BezierContactFailure> {
    // For non-axis lines, the implicit-line support equation certifies
    // incidence on the infinite line but not containment in the finite segment.
    // We keep independent exact x/y images and replay both against the segment
    // bounds. This avoids sampled line parameters while still giving the mixed
    // scheduler a resultant-backed normalized line-parameter image later.
    // See Sylvester (1853), Collins and Loos (1982), and Yap (1997).
    let x = transform_algebraic_root_polynomial_image(
        root,
        &cubic_point_coordinate_polynomial(curve, PointCoordinate::X),
        policy,
    );
    let y = transform_algebraic_root_polynomial_image(
        root,
        &cubic_point_coordinate_polynomial(curve, PointCoordinate::Y),
        policy,
    );
    let segment_domain = classify_algebraic_point_segment_box_domain(&x, &y, segment, policy)?;
    Ok(LineCubicBezierAlgebraicPointImage {
        x,
        y,
        segment_domain,
    })
}

/// Test one selected coordinate against the closed segment extent.
/// For an axial line the support equation already fixes the other coordinate.
fn classify_algebraic_point_segment_domain(
    x: &AlgebraicRootPolynomialImageReport,
    y: &AlgebraicRootPolynomialImageReport,
    segment: &LinePathSegment,
    axis: Axis,
    policy: PredicatePolicy,
) -> Result<LineCubicAlgebraicPointDomain, BezierContactFailure> {
    let (image, min, max) = match axis {
        Axis::X => (x, &segment.bounds_min().x, &segment.bounds_max().x),
        Axis::Y => (y, &segment.bounds_min().y, &segment.bounds_max().y),
    };
    let Some(root) = transformed_image_representation(image) else {
        return Ok(LineCubicAlgebraicPointDomain::Unknown);
    };
    Ok(match image_in_closed_interval(root, min, max, policy)? {
        Some(true) => LineCubicAlgebraicPointDomain::InsideSegmentBounds,
        Some(false) => LineCubicAlgebraicPointDomain::OutsideSegmentBounds,
        None => LineCubicAlgebraicPointDomain::Unknown,
    })
}

/// Both coordinates must be inside. Either strict exclusion is enough,
/// even when the other coordinate has no supported image.
fn classify_algebraic_point_segment_box_domain(
    x: &AlgebraicRootPolynomialImageReport,
    y: &AlgebraicRootPolynomialImageReport,
    segment: &LinePathSegment,
    policy: PredicatePolicy,
) -> Result<LineCubicAlgebraicPointDomain, BezierContactFailure> {
    let x_domain = classify_algebraic_point_segment_domain(x, y, segment, Axis::X, policy)?;
    let y_domain = classify_algebraic_point_segment_domain(x, y, segment, Axis::Y, policy)?;
    use LineCubicAlgebraicPointDomain::{InsideSegmentBounds, OutsideSegmentBounds, Unknown};
    Ok(match (x_domain, y_domain) {
        (InsideSegmentBounds, InsideSegmentBounds) => InsideSegmentBounds,
        (OutsideSegmentBounds, _) | (_, OutsideSegmentBounds) => OutsideSegmentBounds,
        _ => Unknown,
    })
}

/// Borrow a selected coordinate only when the image construction reports success and
/// supplies a representation.
pub(crate) fn transformed_image_representation(
    image: &AlgebraicRootPolynomialImageReport,
) -> Option<&AlgebraicRootRepresentation> {
    (image.status == AlgebraicRootPolynomialImageStatus::Transformed)
        .then_some(image.representation.as_ref())
        .flatten()
}

/// Label a cubic contact or inverse visit without changing its isolator.
fn classify_algebraic_root_unit_domain(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<LineCubicAlgebraicRootDomain, BezierContactFailure> {
    Ok(match source_in_unit_interval(root, policy)? {
        Some(true) => LineCubicAlgebraicRootDomain::InsideUnitInterval,
        Some(false) => LineCubicAlgebraicRootDomain::OutsideUnitInterval,
        None => LineCubicAlgebraicRootDomain::Unknown,
    })
}

/// Label the parameter of an axial conic inverse. Membership alone
/// does not select a traversal through a reversal.
fn classify_rational_quadratic_inverse_root_domain(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<LineRationalQuadraticBezierInverseRootDomain, BezierContactFailure> {
    Ok(match source_in_unit_interval(root, policy)? {
        Some(true) => LineRationalQuadraticBezierInverseRootDomain::InsideUnitInterval,
        Some(false) => LineRationalQuadraticBezierInverseRootDomain::OutsideUnitInterval,
        None => LineRationalQuadraticBezierInverseRootDomain::Unknown,
    })
}

/// Multiply the axial support residual by the control weight. A zero-weight control
/// imposes no condition on its affine position.
fn rational_conic_support_coefficient(
    point: &Point2,
    weight: &Real,
    axis: Axis,
    fixed: &Real,
) -> Real {
    weight.clone() * (coordinate(point, axis) - fixed.clone())
}

/// Evaluate the oriented line determinant on the weighted displacement from its
/// origin. This avoids dividing by the control weight.
fn rational_conic_implicit_line_coefficient(
    segment: &LinePathSegment,
    point: &Point2,
    weight: &Real,
) -> Real {
    let dx = segment.end().x.clone() - segment.start().x.clone();
    let dy = segment.end().y.clone() - segment.start().y.clone();
    let x = weight.clone() * (point.x.clone() - segment.start().x.clone());
    let y = weight.clone() * (point.y.clone() - segment.start().y.clone());
    dx * y - dy * x
}

/// Take the signed determinant of the segment direction and point displacement. Zero
/// proves incidence only with the infinite support for a nondegenerate segment.
fn implicit_line_support_coefficient(segment: &LinePathSegment, point: &Point2) -> Real {
    let dx = segment.end().x.clone() - segment.start().x.clone();
    let dy = segment.end().y.clone() - segment.start().y.clone();
    let px = point.x.clone() - segment.start().x.clone();
    let py = point.y.clone() - segment.start().y.clone();
    dx * py - dy * px
}

/// Solve b t + c = 0. A nonzero constant has no roots. An identity,
/// undecided sign or failed division leaves the root list unavailable.
pub(crate) fn solve_linear_root(b: Real, c: Real, policy: PredicatePolicy) -> Option<Vec<Real>> {
    match compare_reals(&b, &Real::zero(), policy).value()? {
        Ordering::Equal => match compare_reals(&c, &Real::zero(), policy).value()? {
            Ordering::Equal => None,
            Ordering::Less | Ordering::Greater => Some(Vec::new()),
        },
        Ordering::Less | Ordering::Greater => Some(vec![(-c / b).ok()?]),
    }
}

/// Solve a t² + b t + c = 0 for certified nonzero a. Return a double
/// root once. Distinct roots follow the minus and plus signs, so their
/// order depends on a. Failed decisions or arithmetic return `None`.
pub(crate) fn solve_quadratic_roots(
    a: Real,
    b: Real,
    c: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let discriminant = b.clone() * b.clone() - Real::from(4) * a.clone() * c;
    match compare_reals(&discriminant, &Real::zero(), policy).value()? {
        Ordering::Less => Some(Vec::new()),
        Ordering::Equal => Some(vec![((-b) / (Real::from(2) * a)).ok()?]),
        Ordering::Greater => {
            let root = discriminant.sqrt().ok()?;
            let denominator = Real::from(2) * a;
            let first = ((-b.clone() - root.clone()) / denominator.clone()).ok()?;
            let second = ((-b + root) / denominator).ok()?;
            Some(vec![first, second])
        }
    }
}

/// Prove all three axial support coordinates before clipping a monotone
/// image. Unknown degree or discriminant alone cannot prove coincidence.
/// A reversal can prove a strict gap without a unique inverse. Otherwise
/// withhold the report if support, monotonicity or an inverse is undecided.
fn quadratic_line_overlap_report(
    segment: &LinePathSegment,
    curve: &QuadraticBezier,
    axis: Axis,
    fixed: Real,
    policy: PredicatePolicy,
) -> Option<LineQuadraticBezierIntersectionReport> {
    // The solver can decline either an identity or an undecided
    // coefficient, discriminant or division. Only three certified
    // Bernstein zeros prove that the full curve lies on this support.
    for control in [curve.start(), curve.end(), curve.control()] {
        if compare_reals(&support_coordinate(control, axis), &fixed, policy).value()?
            != Ordering::Equal
        {
            return None;
        }
    }
    if !quadratic_line_image_monotone(curve, axis, policy)? {
        return conic_image_misses_segment(
            &[
                varying_coordinate(curve.start(), axis),
                varying_coordinate(curve.control(), axis),
                varying_coordinate(curve.end(), axis),
            ],
            &Real::one(),
            &varying_coordinate(segment.start(), axis),
            &varying_coordinate(segment.end(), axis),
            policy,
        )?
        .then(|| LineQuadraticBezierIntersectionReport {
            class: LineQuadraticBezierIntersectionClass::Disjoint,
            intersections: Vec::new(),
        });
    }

    let curve_a = varying_coordinate(curve.start(), axis);
    let curve_b = varying_coordinate(curve.end(), axis);
    let segment_a = varying_coordinate(segment.start(), axis);
    let segment_b = varying_coordinate(segment.end(), axis);
    let overlap_min = max_real(
        &min_real(&curve_a, &curve_b, policy)?,
        &min_real(&segment_a, &segment_b, policy)?,
        policy,
    )?;
    let overlap_max = min_real(
        &max_real(&curve_a, &curve_b, policy)?,
        &max_real(&segment_a, &segment_b, policy)?,
        policy,
    )?;
    match compare_reals(&overlap_min, &overlap_max, policy).value()? {
        Ordering::Greater => Some(LineQuadraticBezierIntersectionReport {
            class: LineQuadraticBezierIntersectionClass::Disjoint,
            intersections: Vec::new(),
        }),
        Ordering::Equal => {
            let parameter = quadratic_line_image_parameter(curve, axis, &overlap_min, policy)?;
            let point = point_from_axis(axis, fixed, overlap_min);
            Some(LineQuadraticBezierIntersectionReport {
                class: LineQuadraticBezierIntersectionClass::OnePoint,
                intersections: vec![LineQuadraticBezierIntersection { parameter, point }],
            })
        }
        Ordering::Less => {
            let mut intersections = vec![
                LineQuadraticBezierIntersection {
                    parameter: quadratic_line_image_parameter(curve, axis, &overlap_min, policy)?,
                    point: point_from_axis(axis, fixed.clone(), overlap_min),
                },
                LineQuadraticBezierIntersection {
                    parameter: quadratic_line_image_parameter(curve, axis, &overlap_max, policy)?,
                    point: point_from_axis(axis, fixed, overlap_max),
                },
            ];
            sort_line_quadratic_intersections(&mut intersections, policy)?;
            Some(LineQuadraticBezierIntersectionReport {
                class: LineQuadraticBezierIntersectionClass::Overlap,
                intersections,
            })
        }
    }
}

/// Require three vanishing line determinants, then clip the monotone projected image
/// to the unit segment. Each retained boundary needs a unique inverse.
/// A reversing projection can still prove a strict gap by the sign
/// of its boundary residual. Otherwise the relation remains unknown.
fn quadratic_general_line_overlap_report(
    segment: &LinePathSegment,
    curve: &QuadraticBezier,
    policy: PredicatePolicy,
) -> Option<LineQuadraticBezierIntersectionReport> {
    // Non-axis same-support quadratics use the retained segment's normalized
    // line parameter as the one-dimensional Bezier image:
    //
    //     s(t) = dot(B(t)-L0, L1-L0) / |L1-L0|^2.
    //
    // The implicit line equation must vanish at every Bernstein control before
    // this branch is allowed to construct topology. Monotonicity is certified
    // from the scalar image's Bernstein derivative controls, so inverse
    // witnesses are unique and replayable. This is Yap's exact
    // object/predicate split in the general-line setting, and the Bernstein
    // derivative sign test follows the polynomial-curve reasoning described by
    // Farouki, Pythagorean-Hodograph Curves (2008).
    if !quadratic_general_same_support(segment, curve, policy)? {
        return None;
    }
    let scalar_controls = quadratic_line_parameter_controls(segment, curve)?;
    if !quadratic_scalar_image_monotone(&scalar_controls, policy)? {
        let separated = conic_image_misses_segment(
            &scalar_controls,
            &Real::one(),
            &Real::zero(),
            &Real::one(),
            policy,
        );
        return Some(LineQuadraticBezierIntersectionReport {
            class: if separated == Some(true) {
                LineQuadraticBezierIntersectionClass::Disjoint
            } else {
                LineQuadraticBezierIntersectionClass::Unknown
            },
            intersections: Vec::new(),
        });
    }

    let curve_a = scalar_controls[0].clone();
    let curve_b = scalar_controls[2].clone();
    let overlap_min = max_real(
        &min_real(&curve_a, &curve_b, policy)?,
        &Real::zero(),
        policy,
    )?;
    let overlap_max = min_real(&max_real(&curve_a, &curve_b, policy)?, &Real::one(), policy)?;
    match compare_reals(&overlap_min, &overlap_max, policy).value()? {
        Ordering::Greater => Some(LineQuadraticBezierIntersectionReport {
            class: LineQuadraticBezierIntersectionClass::Disjoint,
            intersections: Vec::new(),
        }),
        Ordering::Equal => {
            let parameter =
                quadratic_scalar_image_parameter(&scalar_controls, &overlap_min, policy)?;
            let point = point_from_line_parameter(segment, overlap_min);
            Some(LineQuadraticBezierIntersectionReport {
                class: LineQuadraticBezierIntersectionClass::OnePoint,
                intersections: vec![LineQuadraticBezierIntersection { parameter, point }],
            })
        }
        Ordering::Less => {
            let mut intersections = vec![
                LineQuadraticBezierIntersection {
                    parameter: quadratic_scalar_image_parameter(
                        &scalar_controls,
                        &overlap_min,
                        policy,
                    )?,
                    point: point_from_line_parameter(segment, overlap_min),
                },
                LineQuadraticBezierIntersection {
                    parameter: quadratic_scalar_image_parameter(
                        &scalar_controls,
                        &overlap_max,
                        policy,
                    )?,
                    point: point_from_line_parameter(segment, overlap_max),
                },
            ];
            sort_line_quadratic_intersections(&mut intersections, policy)?;
            Some(LineQuadraticBezierIntersectionReport {
                class: LineQuadraticBezierIntersectionClass::Overlap,
                intersections,
            })
        }
    }
}

/// Project four certified collinear controls into the directed segment chart. A
/// nonmonotone or undecided traversal gives an unknown report. A missing inverse
/// leaves no direct construction.
fn cubic_general_line_overlap_report(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    policy: PredicatePolicy,
) -> Option<LineCubicBezierIntersectionReport> {
    // Non-axis same-support cubics use the retained segment's normalized line
    // parameter as the scalar image:
    //
    //     s(t) = dot(B(t)-L0, L1-L0) / |L1-L0|^2.
    //
    // The implicit line equation must vanish at all four Bernstein controls.
    // Only then do we allow overlap construction, and only when the scalar
    // cubic has a Bernstein-sign monotonicity certificate and the overlap
    // boundary inverses are exact `Real` parameters. This is Yap's retained
    // object/predicate boundary in the same-support case: true algebraic
    // inverse boundaries are not sampled into topology. The derivative
    // Bernstein controls follow Farouki, Pythagorean-Hodograph Curves (2008).
    if !cubic_general_same_support(segment, curve, policy)? {
        return None;
    }
    let scalar_controls = cubic_line_parameter_controls(segment, curve)?;
    if classify_cubic_hodograph_controls(&cubic_scalar_hodograph_controls(&scalar_controls), policy)
        != LineCubicBezierSupportOverlapMonotonicity::Monotone
    {
        return Some(LineCubicBezierIntersectionReport {
            class: LineCubicBezierIntersectionClass::Unknown,
            intersections: Vec::new(),
            algebraic_support_status: None,
            algebraic_support_roots: Vec::new(),
            support_overlap: None,
        });
    }

    let curve_a = scalar_controls[0].clone();
    let curve_b = scalar_controls[3].clone();
    let overlap_min = max_real(
        &min_real(&curve_a, &curve_b, policy)?,
        &Real::zero(),
        policy,
    )?;
    let overlap_max = min_real(&max_real(&curve_a, &curve_b, policy)?, &Real::one(), policy)?;
    match compare_reals(&overlap_min, &overlap_max, policy).value()? {
        Ordering::Greater => Some(LineCubicBezierIntersectionReport {
            class: LineCubicBezierIntersectionClass::Disjoint,
            intersections: Vec::new(),
            algebraic_support_status: None,
            algebraic_support_roots: Vec::new(),
            support_overlap: None,
        }),
        Ordering::Equal => {
            let parameter = cubic_scalar_image_parameter(&scalar_controls, &overlap_min, policy)?;
            let point = point_from_line_parameter(segment, overlap_min);
            Some(LineCubicBezierIntersectionReport {
                class: LineCubicBezierIntersectionClass::OnePoint,
                intersections: vec![LineCubicBezierIntersection { parameter, point }],
                algebraic_support_status: None,
                algebraic_support_roots: Vec::new(),
                support_overlap: None,
            })
        }
        Ordering::Less => {
            let mut intersections = vec![
                LineCubicBezierIntersection {
                    parameter: cubic_scalar_image_parameter(
                        &scalar_controls,
                        &overlap_min,
                        policy,
                    )?,
                    point: point_from_line_parameter(segment, overlap_min),
                },
                LineCubicBezierIntersection {
                    parameter: cubic_scalar_image_parameter(
                        &scalar_controls,
                        &overlap_max,
                        policy,
                    )?,
                    point: point_from_line_parameter(segment, overlap_max),
                },
            ];
            sort_cubic_intersections(&mut intersections, policy)?;
            Some(LineCubicBezierIntersectionReport {
                class: LineCubicBezierIntersectionClass::Overlap,
                intersections,
                algebraic_support_status: None,
                algebraic_support_roots: Vec::new(),
                support_overlap: None,
            })
        }
    }
}

/// Prove disjointness for an axial cubic whose endpoints miss the line
/// segment on the same side. Check every interior stationary value against
/// that same boundary. A turn at the boundary itself counts as contact.
fn cubic_turns_miss_segment(
    curve: &CubicBezier,
    overlap: &LineCubicBezierSupportOverlap,
    overlap_min: &Real,
    overlap_max: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    // With disjoint endpoint ranges, one bound is a segment endpoint
    // and the other is the closest cubic endpoint.
    let start = varying_coordinate(curve.start(), overlap.axis);
    let (boundary, side) = match compare_reals(&start, overlap_max, policy).value()? {
        Ordering::Greater => (overlap_max, Ordering::Greater),
        Ordering::Less | Ordering::Equal => (overlap_min, Ordering::Less),
    };
    cubic_turns_on_side(
        curve,
        overlap.axis,
        &overlap.hodograph_controls,
        boundary,
        side,
        policy,
    )
}

/// Check the varying coordinate at every stationary parameter in
/// [0, 1]. With both endpoints strictly on the required side, this
/// certifies the entire image. A constant coordinate has no finite
/// stationary list and needs a separate control check by the caller.
pub(crate) fn cubic_turns_on_side(
    curve: &CubicBezier,
    axis: Axis,
    [d0, d1, d2]: &[Real; 3],
    boundary: &Real,
    side: Ordering,
    policy: PredicatePolicy,
) -> Option<bool> {
    let a = d0.clone() - Real::from(2) * d1.clone() + d2.clone();
    let b = Real::from(2) * (d1.clone() - d0.clone());
    let roots = match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => solve_linear_root(b, d0.clone(), policy)?,
        Ordering::Less | Ordering::Greater => solve_quadratic_roots(a, b, d0.clone(), policy)?,
    };
    for root in roots {
        if parameter_in_unit_interval(&root, policy)? {
            let value = varying_coordinate(&eval_cubic_at_real(curve, &root), axis);
            if compare_reals(&value, boundary, policy).value()? != side {
                return Some(false);
            }
        }
    }
    Some(true)
}

/// Clip a monotone axial image by its endpoints. A reversing traversal
/// retains the inverse roots for both segment ends. Its endpoints alone
/// cannot establish a singleton or a disjoint range.
fn cubic_line_overlap_report(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    axis: Axis,
    fixed: Real,
    policy: PredicatePolicy,
) -> Option<LineCubicBezierIntersectionReport> {
    // The exact cubic line-support equation vanishes identically for every
    // cubic whose four support-coordinate controls lie on the retained line,
    // including nonlinear one-dimensional cubic images. Following Yap (1997),
    // this branch keeps the support-overlap certificate even when concrete
    // split parameters require represented algebraic inverses. Only endpoints
    // with exact `Real` source parameters are promoted into topology.
    if !cubic_same_support(curve, axis, &fixed, policy)? {
        return None;
    }
    let support_overlap = match cubic_support_overlap(segment, curve, axis, fixed.clone(), policy) {
        Ok(overlap) => overlap,
        Err(reason) => {
            return Some(LineCubicBezierIntersectionReport {
                class: LineCubicBezierIntersectionClass::ContactFailure(reason),
                ..line_cubic_unknown_report()
            });
        }
    };

    let curve_a = varying_coordinate(curve.start(), axis);
    let curve_b = varying_coordinate(curve.end(), axis);
    let segment_a = varying_coordinate(segment.start(), axis);
    let segment_b = varying_coordinate(segment.end(), axis);
    let overlap_min = max_real(
        &min_real(&curve_a, &curve_b, policy)?,
        &min_real(&segment_a, &segment_b, policy)?,
        policy,
    )?;
    let overlap_max = min_real(
        &max_real(&curve_a, &curve_b, policy)?,
        &max_real(&segment_a, &segment_b, policy)?,
        policy,
    )?;
    let order = compare_reals(&overlap_min, &overlap_max, policy).value()?;
    if support_overlap.monotonicity != LineCubicBezierSupportOverlapMonotonicity::Monotone {
        let constant = support_overlap
            .hodograph_controls
            .iter()
            .all(|v| compare_reals(v, &Real::zero(), policy).value() == Some(Ordering::Equal));
        if !constant {
            let separated = order == Ordering::Greater
                && cubic_turns_miss_segment(
                    curve,
                    &support_overlap,
                    &overlap_min,
                    &overlap_max,
                    policy,
                ) == Some(true);
            return Some(LineCubicBezierIntersectionReport {
                class: if separated {
                    LineCubicBezierIntersectionClass::Disjoint
                } else {
                    LineCubicBezierIntersectionClass::Unknown
                },
                support_overlap: Some(support_overlap),
                ..line_cubic_unknown_report()
            });
        }
    }
    match order {
        Ordering::Greater => Some(LineCubicBezierIntersectionReport {
            class: LineCubicBezierIntersectionClass::Disjoint,
            intersections: Vec::new(),
            algebraic_support_status: None,
            algebraic_support_roots: Vec::new(),
            support_overlap: Some(support_overlap),
        }),
        Ordering::Equal => {
            let Some(parameter) = cubic_line_image_parameter(curve, axis, &overlap_min, policy)
            else {
                return Some(LineCubicBezierIntersectionReport {
                    class: LineCubicBezierIntersectionClass::Unknown,
                    intersections: Vec::new(),
                    algebraic_support_status: None,
                    algebraic_support_roots: Vec::new(),
                    support_overlap: Some(support_overlap),
                });
            };
            let point = point_from_axis(axis, fixed, overlap_min);
            Some(LineCubicBezierIntersectionReport {
                class: LineCubicBezierIntersectionClass::OnePoint,
                intersections: vec![LineCubicBezierIntersection { parameter, point }],
                algebraic_support_status: None,
                algebraic_support_roots: Vec::new(),
                support_overlap: Some(support_overlap),
            })
        }
        Ordering::Less => {
            let Some(first_parameter) =
                cubic_line_image_parameter(curve, axis, &overlap_min, policy)
            else {
                return Some(LineCubicBezierIntersectionReport {
                    class: LineCubicBezierIntersectionClass::Unknown,
                    intersections: Vec::new(),
                    algebraic_support_status: None,
                    algebraic_support_roots: Vec::new(),
                    support_overlap: Some(support_overlap),
                });
            };
            let Some(second_parameter) =
                cubic_line_image_parameter(curve, axis, &overlap_max, policy)
            else {
                return Some(LineCubicBezierIntersectionReport {
                    class: LineCubicBezierIntersectionClass::Unknown,
                    intersections: Vec::new(),
                    algebraic_support_status: None,
                    algebraic_support_roots: Vec::new(),
                    support_overlap: Some(support_overlap),
                });
            };
            let mut intersections = vec![
                LineCubicBezierIntersection {
                    parameter: first_parameter,
                    point: point_from_axis(axis, fixed.clone(), overlap_min),
                },
                LineCubicBezierIntersection {
                    parameter: second_parameter,
                    point: point_from_axis(axis, fixed, overlap_max),
                },
            ];
            sort_cubic_intersections(&mut intersections, policy)?;
            Some(LineCubicBezierIntersectionReport {
                class: LineCubicBezierIntersectionClass::Overlap,
                intersections,
                algebraic_support_status: None,
                algebraic_support_roots: Vec::new(),
                support_overlap: Some(support_overlap),
            })
        }
    }
}

/// Decide whether a possibly reversing rational quadratic misses the closed
/// segment in a common scalar chart. The denominator is positive for the
/// admitted weights (1,w,1). Both endpoints must lie strictly beyond the
/// same boundary. Orient the weighted residual toward that side. Then
/// a(1−t)² + 2bt(1−t) + ct² has a,c > 0 and is strictly positive exactly
/// when b ≥ 0 or ac > b². Equality for b < 0 is an interior contact.
/// An undecided sign cannot certify a gap.
pub(crate) fn conic_image_misses_segment(
    [start, control, end]: &[Real; 3],
    weight: &Real,
    first: &Real,
    last: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    let (lo, hi) = match compare_reals(first, last, policy).value()? {
        Ordering::Greater => (last, first),
        _ => (first, last),
    };
    let (boundary, side) = if compare_reals(start, lo, policy).value()? == Ordering::Less {
        (lo, Ordering::Less)
    } else if compare_reals(start, hi, policy).value()? == Ordering::Greater {
        (hi, Ordering::Greater)
    } else {
        return Some(false);
    };
    if compare_reals(end, boundary, policy).value()? != side {
        return Some(false);
    }
    let b = weight * (control - boundary);
    if compare_reals(&b, &Real::zero(), policy).value()? != side.reverse() {
        return Some(true);
    }
    let ac = (start - boundary) * (end - boundary);
    Some(compare_reals(&ac, &(&b * &b), policy).value()? == Ordering::Greater)
}

/// Certify homogeneous support before comparing axial ranges. Preserve inverse
/// equations on unresolved traversal. On a monotone image, replay each clipped
/// boundary in affine coordinates.
fn rational_quadratic_line_overlap_report(
    segment: &LinePathSegment,
    curve: &RationalQuadraticBezier,
    axis: Axis,
    fixed: Real,
    policy: PredicatePolicy,
) -> Option<LineRationalQuadraticBezierIntersectionReport> {
    // A rational quadratic can lie exactly on the retained line support while
    // using a nonlinear projective parameterization. Yap's exact-computation
    // model requires us to keep that distinction: we promote overlap only when
    // a Bernstein-sign monotonicity certificate proves that each retained
    // coordinate value has a single replayable source parameter. The derivative
    // sign test uses the rational Bezier hodograph numerator
    // `N'(t)W(t)-N(t)W'(t)` in Bernstein form; see Farouki, *Pythagorean
    // Hodograph Curves* (2008), for the homogeneous rational-curve derivative.
    if !rational_quadratic_same_support(curve, axis, &fixed, policy)? {
        return None;
    }
    let support_overlap =
        match rational_quadratic_support_overlap(segment, curve, axis, fixed.clone(), policy) {
            Ok(overlap) => overlap,
            Err(reason) => {
                return Some(LineRationalQuadraticBezierIntersectionReport {
                    class: LineRationalQuadraticBezierIntersectionClass::ContactFailure(reason),
                    ..line_rational_quadratic_unknown_report()
                });
            }
        };
    if support_overlap.monotonicity
        != LineRationalQuadraticBezierSupportOverlapMonotonicity::Monotone
    {
        let separated = conic_image_misses_segment(
            &[
                varying_coordinate(curve.start(), axis),
                varying_coordinate(curve.control(), axis),
                varying_coordinate(curve.end(), axis),
            ],
            curve.control_weight(),
            &varying_coordinate(segment.start(), axis),
            &varying_coordinate(segment.end(), axis),
            policy,
        );
        return Some(LineRationalQuadraticBezierIntersectionReport {
            class: if separated == Some(true) {
                LineRationalQuadraticBezierIntersectionClass::Disjoint
            } else {
                LineRationalQuadraticBezierIntersectionClass::Unknown
            },
            intersections: Vec::new(),
            support_overlap: Some(support_overlap),
        });
    }

    let curve_a = varying_coordinate(curve.start(), axis);
    let curve_b = varying_coordinate(curve.end(), axis);
    let segment_a = varying_coordinate(segment.start(), axis);
    let segment_b = varying_coordinate(segment.end(), axis);
    let overlap_min = max_real(
        &min_real(&curve_a, &curve_b, policy)?,
        &min_real(&segment_a, &segment_b, policy)?,
        policy,
    )?;
    let overlap_max = min_real(
        &max_real(&curve_a, &curve_b, policy)?,
        &max_real(&segment_a, &segment_b, policy)?,
        policy,
    )?;
    match compare_reals(&overlap_min, &overlap_max, policy).value()? {
        Ordering::Greater => Some(LineRationalQuadraticBezierIntersectionReport {
            class: LineRationalQuadraticBezierIntersectionClass::Disjoint,
            intersections: Vec::new(),
            support_overlap: Some(support_overlap),
        }),
        Ordering::Equal => {
            let parameter =
                rational_quadratic_line_image_parameter(curve, axis, &overlap_min, policy)?;
            let point = point_from_axis(axis, fixed, overlap_min);
            Some(LineRationalQuadraticBezierIntersectionReport {
                class: LineRationalQuadraticBezierIntersectionClass::OnePoint,
                intersections: vec![LineRationalQuadraticBezierIntersection { parameter, point }],
                support_overlap: Some(support_overlap),
            })
        }
        Ordering::Less => {
            let mut intersections = vec![
                LineRationalQuadraticBezierIntersection {
                    parameter: rational_quadratic_line_image_parameter(
                        curve,
                        axis,
                        &overlap_min,
                        policy,
                    )?,
                    point: point_from_axis(axis, fixed.clone(), overlap_min),
                },
                LineRationalQuadraticBezierIntersection {
                    parameter: rational_quadratic_line_image_parameter(
                        curve,
                        axis,
                        &overlap_max,
                        policy,
                    )?,
                    point: point_from_axis(axis, fixed, overlap_max),
                },
            ];
            sort_rational_quadratic_intersections(&mut intersections, policy)?;
            Some(LineRationalQuadraticBezierIntersectionReport {
                class: LineRationalQuadraticBezierIntersectionClass::Overlap,
                intersections,
                support_overlap: Some(support_overlap),
            })
        }
    }
}

/// Test all weighted support determinants, then clip a monotone rational projection
/// to the segment. A nonmonotone projection can certify only a strict gap.
/// Require unique finite inverse visits for overlap and emit no axial record.
fn rational_quadratic_general_line_overlap_report(
    segment: &LinePathSegment,
    curve: &RationalQuadraticBezier,
    policy: PredicatePolicy,
) -> Option<LineRationalQuadraticBezierIntersectionReport> {
    // Non-axis same-support conics use the retained segment's normalized line
    // parameter as the scalar image:
    //
    //     s(t) = dot(C(t)-L0, L1-L0) / |L1-L0|^2.
    //
    // The same-support certificate is still denominator-free: every
    // homogeneous conic control must make the implicit line coefficient zero.
    // Only then do we promote overlap, and only when the rational scalar image
    // has a Bernstein-sign monotonicity certificate. This is Yap's exact
    // geometric-computation split in the non-axis setting: construct exact
    // overlap witnesses from replayable homogeneous equations, otherwise keep
    // uncertainty explicit. The rational derivative numerator is the standard
    // `N'W - NW'` form described by Farouki, *Pythagorean Hodograph Curves*
    // (2008), with Bernstein sign replay used as the monotonicity proof.
    if !rational_quadratic_general_same_support(segment, curve, policy)? {
        return None;
    }
    let scalar_controls = rational_quadratic_line_parameter_controls(segment, curve)?;
    let hodograph_controls =
        rational_quadratic_scalar_hodograph_numerator_controls(curve, &scalar_controls);
    if classify_rational_quadratic_hodograph_controls(&hodograph_controls, policy)
        != LineRationalQuadraticBezierSupportOverlapMonotonicity::Monotone
    {
        let separated = conic_image_misses_segment(
            &scalar_controls,
            curve.control_weight(),
            &Real::zero(),
            &Real::one(),
            policy,
        );
        return Some(LineRationalQuadraticBezierIntersectionReport {
            class: if separated == Some(true) {
                LineRationalQuadraticBezierIntersectionClass::Disjoint
            } else {
                LineRationalQuadraticBezierIntersectionClass::Unknown
            },
            intersections: Vec::new(),
            support_overlap: None,
        });
    }

    let curve_a = scalar_controls[0].clone();
    let curve_b = scalar_controls[2].clone();
    let overlap_min = max_real(
        &min_real(&curve_a, &curve_b, policy)?,
        &Real::zero(),
        policy,
    )?;
    let overlap_max = min_real(&max_real(&curve_a, &curve_b, policy)?, &Real::one(), policy)?;
    match compare_reals(&overlap_min, &overlap_max, policy).value()? {
        Ordering::Greater => Some(LineRationalQuadraticBezierIntersectionReport {
            class: LineRationalQuadraticBezierIntersectionClass::Disjoint,
            intersections: Vec::new(),
            support_overlap: None,
        }),
        Ordering::Equal => {
            let parameter = rational_quadratic_line_parameter_image_parameter(
                curve,
                &scalar_controls,
                &overlap_min,
                policy,
            )?;
            let point = point_from_line_parameter(segment, overlap_min);
            Some(LineRationalQuadraticBezierIntersectionReport {
                class: LineRationalQuadraticBezierIntersectionClass::OnePoint,
                intersections: vec![LineRationalQuadraticBezierIntersection { parameter, point }],
                support_overlap: None,
            })
        }
        Ordering::Less => {
            let mut intersections = vec![
                LineRationalQuadraticBezierIntersection {
                    parameter: rational_quadratic_line_parameter_image_parameter(
                        curve,
                        &scalar_controls,
                        &overlap_min,
                        policy,
                    )?,
                    point: point_from_line_parameter(segment, overlap_min),
                },
                LineRationalQuadraticBezierIntersection {
                    parameter: rational_quadratic_line_parameter_image_parameter(
                        curve,
                        &scalar_controls,
                        &overlap_max,
                        policy,
                    )?,
                    point: point_from_line_parameter(segment, overlap_max),
                },
            ];
            sort_rational_quadratic_intersections(&mut intersections, policy)?;
            Some(LineRationalQuadraticBezierIntersectionReport {
                class: LineRationalQuadraticBezierIntersectionClass::Overlap,
                intersections,
                support_overlap: None,
            })
        }
    }
}

/// Check the midpoint identity in both coordinates. This includes a constant image,
/// so inversion still needs a nonzero endpoint difference.
fn is_degree_elevated_line(curve: &QuadraticBezier, policy: PredicatePolicy) -> Option<bool> {
    let x_mid = Real::from(2) * curve.control().x.clone();
    let y_mid = Real::from(2) * curve.control().y.clone();
    let x_sum = curve.start().x.clone() + curve.end().x.clone();
    let y_sum = curve.start().y.clone() + curve.end().y.clone();
    Some(
        compare_reals(&x_mid, &x_sum, policy).value()? == Ordering::Equal
            && compare_reals(&y_mid, &y_sum, policy).value()? == Ordering::Equal,
    )
}

/// Accept an affine elevation directly. Otherwise require the two derivative controls
/// to have a common weak sign with at least one nonzero. Unknown signs leave the
/// traversal open.
fn quadratic_line_image_monotone(
    curve: &QuadraticBezier,
    axis: Axis,
    policy: PredicatePolicy,
) -> Option<bool> {
    // For a same-support quadratic Bezier, the varying coordinate has
    // derivative `2((p1-p0)(1-t) + (p2-p1)t)`. Certifying the two Bernstein
    // derivative controls have a common nonzero sign proves a one-dimensional
    // monotone image. This is the exact inverse condition used by
    // Farouki-Rajan Bernstein sign reasoning and the object/predicate split in
    // Yap (1997): a nonlinear overlap is accepted only when each retained
    // coordinate has a unique replayable source parameter.
    if is_degree_elevated_line(curve, policy)? {
        return Some(true);
    }
    let first = varying_coordinate(curve.control(), axis) - varying_coordinate(curve.start(), axis);
    let second = varying_coordinate(curve.end(), axis) - varying_coordinate(curve.control(), axis);
    let signs = [
        compare_reals(&first, &Real::zero(), policy).value()?,
        compare_reals(&second, &Real::zero(), policy).value()?,
    ];
    let nonnegative = signs.iter().all(|sign| *sign != Ordering::Less);
    let nonpositive = signs.iter().all(|sign| *sign != Ordering::Greater);
    let nonconstant = signs.iter().any(|sign| *sign != Ordering::Equal);
    Some(nonconstant && (nonnegative || nonpositive))
}

/// Certify strict monotonicity of a quadratic scalar coordinate on
/// the unit interval. Its derivative has Bernstein controls 2(s₁−s₀)
/// and 2(s₂−s₁). A common weak sign with at least one nonzero proves
/// every interior derivative has that strict sign. This both excludes
/// interior extrema and makes an admitted inverse unique.
pub(crate) fn quadratic_scalar_image_monotone(
    controls: &[Real; 3],
    policy: PredicatePolicy,
) -> Option<bool> {
    let first = controls[1].clone() - controls[0].clone();
    let second = controls[2].clone() - controls[1].clone();
    let signs = [
        compare_reals(&first, &Real::zero(), policy).value()?,
        compare_reals(&second, &Real::zero(), policy).value()?,
    ];
    let nonnegative = signs.iter().all(|sign| *sign != Ordering::Less);
    let nonpositive = signs.iter().all(|sign| *sign != Ordering::Greater);
    let nonconstant = signs.iter().any(|sign| *sign != Ordering::Equal);
    Some(nonconstant && (nonnegative || nonpositive))
}

/// Test both inner controls against the one-third and two-thirds points of the
/// directed chord without division.
fn is_degree_elevated_cubic_line(curve: &CubicBezier, policy: PredicatePolicy) -> Option<bool> {
    let three_x1 = Real::from(3) * curve.control0().x.clone();
    let three_y1 = Real::from(3) * curve.control0().y.clone();
    let three_x2 = Real::from(3) * curve.control1().x.clone();
    let three_y2 = Real::from(3) * curve.control1().y.clone();
    let first_x = Real::from(2) * curve.start().x.clone() + curve.end().x.clone();
    let first_y = Real::from(2) * curve.start().y.clone() + curve.end().y.clone();
    let second_x = curve.start().x.clone() + Real::from(2) * curve.end().x.clone();
    let second_y = curve.start().y.clone() + Real::from(2) * curve.end().y.clone();
    Some(
        compare_reals(&three_x1, &first_x, policy).value()? == Ordering::Equal
            && compare_reals(&three_y1, &first_y, policy).value()? == Ordering::Equal
            && compare_reals(&three_x2, &second_x, policy).value()? == Ordering::Equal
            && compare_reals(&three_y2, &second_y, policy).value()? == Ordering::Equal,
    )
}

/// Require all four fixed coordinates to equal the axial line value. An undecided
/// comparison prevents a support certificate.
pub(crate) fn cubic_same_support(
    curve: &CubicBezier,
    axis: Axis,
    fixed: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    Some(
        compare_reals(&support_coordinate(curve.start(), axis), fixed, policy).value()?
            == Ordering::Equal
            && compare_reals(&support_coordinate(curve.control0(), axis), fixed, policy).value()?
                == Ordering::Equal
            && compare_reals(&support_coordinate(curve.control1(), axis), fixed, policy).value()?
                == Ordering::Equal
            && compare_reals(&support_coordinate(curve.end(), axis), fixed, policy).value()?
                == Ordering::Equal,
    )
}

/// Require the three Bernstein coefficients of the line determinant to vanish. This
/// proves support coincidence before finite clipping.
fn quadratic_general_same_support(
    segment: &LinePathSegment,
    curve: &QuadraticBezier,
    policy: PredicatePolicy,
) -> Option<bool> {
    let q0 = implicit_line_support_coefficient(segment, curve.start());
    let q1 = implicit_line_support_coefficient(segment, curve.control());
    let q2 = implicit_line_support_coefficient(segment, curve.end());
    Some(
        compare_reals(&q0, &Real::zero(), policy).value()? == Ordering::Equal
            && compare_reals(&q1, &Real::zero(), policy).value()? == Ordering::Equal
            && compare_reals(&q2, &Real::zero(), policy).value()? == Ordering::Equal,
    )
}

/// Check all four implicit line values for exact zero. Collinear endpoints alone
/// cannot certify the cubic interior.
fn cubic_general_same_support(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    policy: PredicatePolicy,
) -> Option<bool> {
    let q0 = implicit_line_support_coefficient(segment, curve.start());
    let q1 = implicit_line_support_coefficient(segment, curve.control0());
    let q2 = implicit_line_support_coefficient(segment, curve.control1());
    let q3 = implicit_line_support_coefficient(segment, curve.end());
    Some(
        compare_reals(&q0, &Real::zero(), policy).value()? == Ordering::Equal
            && compare_reals(&q1, &Real::zero(), policy).value()? == Ordering::Equal
            && compare_reals(&q2, &Real::zero(), policy).value()? == Ordering::Equal
            && compare_reals(&q3, &Real::zero(), policy).value()? == Ordering::Equal,
    )
}

/// Keep hodograph and inverse evidence for both segment ends even when
/// direct clipping supplies all native visits. Return the first resource
/// failure without claiming a complete overlap.
fn cubic_support_overlap(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    axis: Axis,
    fixed: Real,
    policy: PredicatePolicy,
) -> Result<LineCubicBezierSupportOverlap, BezierContactFailure> {
    let hodograph_controls = cubic_hodograph_controls(curve, axis);
    let monotonicity = classify_cubic_hodograph_controls(&hodograph_controls, policy);
    let inverse_boundary_roots = cubic_inverse_boundary_roots(segment, curve, axis, policy)?;
    Ok(LineCubicBezierSupportOverlap {
        axis,
        fixed,
        hodograph_controls,
        monotonicity,
        inverse_boundary_roots,
    })
}

/// Differentiate the varying coordinate on a shared axial support.
pub(crate) fn cubic_hodograph_controls(curve: &CubicBezier, axis: Axis) -> [Real; 3] {
    let start = varying_coordinate(curve.start(), axis);
    let control0 = varying_coordinate(curve.control0(), axis);
    let control1 = varying_coordinate(curve.control1(), axis);
    let end = varying_coordinate(curve.end(), axis);
    [
        Real::from(3) * (control0.clone() - start),
        Real::from(3) * (control1.clone() - control0),
        Real::from(3) * (end - control1),
    ]
}

/// Take three times each adjacent difference of the projected line parameters.
fn cubic_scalar_hodograph_controls(controls: &[Real; 4]) -> [Real; 3] {
    [
        Real::from(3) * (controls[1].clone() - controls[0].clone()),
        Real::from(3) * (controls[2].clone() - controls[1].clone()),
        Real::from(3) * (controls[3].clone() - controls[2].clone()),
    ]
}

/// Test the quadratic derivative in Bernstein form. When the middle
/// control opposes both nonzero end controls, the derivative can retain
/// its sign exactly when the squared middle value is at most the product
/// of the ends. This follows by completing the square in (1−t) and t.
/// Equality permits one stationary parameter without a reversal.
fn classify_cubic_hodograph_controls(
    controls: &[Real; 3],
    policy: PredicatePolicy,
) -> LineCubicBezierSupportOverlapMonotonicity {
    let mut signs = Vec::with_capacity(3);
    for control in controls {
        let Some(sign) = compare_reals(control, &Real::zero(), policy).value() else {
            return LineCubicBezierSupportOverlapMonotonicity::Unknown;
        };
        signs.push(sign);
    }
    let nonnegative = signs.iter().all(|sign| *sign != Ordering::Less);
    let nonpositive = signs.iter().all(|sign| *sign != Ordering::Greater);
    let nonconstant = signs.iter().any(|sign| *sign != Ordering::Equal);
    if nonconstant && (nonnegative || nonpositive) {
        LineCubicBezierSupportOverlapMonotonicity::Monotone
    } else if signs[0] == signs[2] && signs[0] != Ordering::Equal {
        match compare_reals(
            &(controls[1].clone() * controls[1].clone()),
            &(controls[0].clone() * controls[2].clone()),
            policy,
        )
        .value()
        {
            Some(Ordering::Equal | Ordering::Less) => {
                LineCubicBezierSupportOverlapMonotonicity::Monotone
            }
            Some(Ordering::Greater) => LineCubicBezierSupportOverlapMonotonicity::NonMonotone,
            None => LineCubicBezierSupportOverlapMonotonicity::Unknown,
        }
    } else {
        LineCubicBezierSupportOverlapMonotonicity::NonMonotone
    }
}

/// Keep both endpoint equations in segment order and retain every inverse visit
/// separately even on a reversing cubic.
fn cubic_inverse_boundary_roots(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    axis: Axis,
    policy: PredicatePolicy,
) -> Result<Vec<LineCubicBezierInverseBoundaryRoots>, BezierContactFailure> {
    let boundaries = [
        (
            LineCubicBezierInverseBoundarySource::SegmentStart,
            varying_coordinate(segment.start(), axis),
        ),
        (
            LineCubicBezierInverseBoundarySource::SegmentEnd,
            varying_coordinate(segment.end(), axis),
        ),
    ];
    let mut retained = arrangement_buffer(boundaries.len())
        .map_err(|_| BezierContactFailure::StorageUnavailable)?;
    for (source, value) in boundaries {
        let (status, roots) = represent_cubic_varying_roots(curve, axis, value.clone(), policy)?;
        retained.push(LineCubicBezierInverseBoundaryRoots {
            source,
            status,
            roots,
            value,
        });
    }
    Ok(retained)
}

/// Isolate the varying coordinate minus the boundary value. Preserve extrapolated
/// roots with their own domain classifications. An empty list alone cannot certify
/// exclusion.
fn represent_cubic_varying_roots(
    curve: &CubicBezier,
    axis: Axis,
    value: Real,
    policy: PredicatePolicy,
) -> Result<
    (
        AlgebraicRootRepresentationStatus,
        Vec<LineCubicBezierAlgebraicInverseRoot>,
    ),
    BezierContactFailure,
> {
    let (a, b, c, d) = cubic_varying_coordinate_polynomial(curve, axis, value);
    let mut problem = contact_problem()?;
    let parameter = problem.add_variable("cubic_inverse_parameter", Real::zero());
    let t = Expr::symbol(parameter.into(), "cubic_inverse_parameter");
    let residual = Expr::real(d)
        + Expr::real(c) * t.clone()
        + Expr::real(b) * t.clone().powi(2)
        + Expr::real(a) * t.powi(3);
    problem.add_constraint(Constraint::equality(
        "cubic inverse boundary root",
        residual,
    ));
    contact_roots(&problem, policy, |root| {
        Ok(LineCubicBezierAlgebraicInverseRoot {
            parameter_domain: classify_algebraic_root_unit_domain(&root, policy)?,
            parameter: root,
        })
    })
}

/// Invert the varying coordinate of an affine quadratic by its endpoint displacement.
/// Decline a zero or undecided divisor or failed division.
fn line_image_parameter(
    curve: &QuadraticBezier,
    axis: Axis,
    value: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    let start = varying_coordinate(curve.start(), axis);
    let end = varying_coordinate(curve.end(), axis);
    let denominator = end - start.clone();
    match compare_reals(&denominator, &Real::zero(), policy).value()? {
        Ordering::Equal => None,
        Ordering::Less | Ordering::Greater => ((value.clone() - start) / denominator).ok(),
    }
}

/// Convert the varying ordinate minus a boundary value to power form and solve it
/// without clipping. An identity cannot select a unique visit.
fn solve_quadratic_varying_roots(
    curve: &QuadraticBezier,
    axis: Axis,
    fixed: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let p0 = varying_coordinate(curve.start(), axis);
    let p1 = varying_coordinate(curve.control(), axis);
    let p2 = varying_coordinate(curve.end(), axis);
    let a = p0.clone() - Real::from(2) * p1.clone() + p2.clone();
    let b = Real::from(2) * (p1 - p0.clone());
    let c = p0 - fixed;
    match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => solve_linear_root(b, c, policy),
        Ordering::Less | Ordering::Greater => solve_quadratic_roots(a, b, c, policy),
    }
}

/// Use direct division for affine elevations. Otherwise require one distinct inverse
/// root in the unit interval and decline undecidable membership or equality.
fn quadratic_line_image_parameter(
    curve: &QuadraticBezier,
    axis: Axis,
    value: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    if is_degree_elevated_line(curve, policy)? {
        return line_image_parameter(curve, axis, value, policy);
    }
    let roots = solve_quadratic_varying_roots(curve, axis, value.clone(), policy)?;
    let mut accepted: Vec<Real> = Vec::new();
    for root in roots {
        match parameter_in_unit_interval(&root, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return None,
        }
        let mut duplicate = false;
        for existing in &accepted {
            match compare_reals(existing, &root, policy).value()? {
                Ordering::Equal => {
                    duplicate = true;
                    break;
                }
                Ordering::Less | Ordering::Greater => {}
            }
        }
        if !duplicate {
            accepted.push(root);
        }
    }
    match accepted.len() {
        1 => accepted.pop(),
        _ => None,
    }
}

/// Solve for the supplied normalized segment position and return only a unique
/// in-domain parameter after value deduplication.
fn quadratic_scalar_image_parameter(
    controls: &[Real; 3],
    value: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    let a = controls[0].clone() - Real::from(2) * controls[1].clone() + controls[2].clone();
    let b = Real::from(2) * (controls[1].clone() - controls[0].clone());
    let c = controls[0].clone() - value.clone();
    let roots = match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => solve_linear_root(b, c, policy)?,
        Ordering::Less | Ordering::Greater => solve_quadratic_roots(a, b, c, policy)?,
    };
    let mut accepted: Vec<Real> = Vec::new();
    for root in roots {
        match parameter_in_unit_interval(&root, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return None,
        }
        if accepted.iter().try_fold(false, |duplicate, existing| {
            Some(duplicate || compare_reals(existing, &root, policy).value()? == Ordering::Equal)
        })? {
            continue;
        }
        accepted.push(root);
    }
    match accepted.len() {
        1 => accepted.pop(),
        _ => None,
    }
}

/// Prefer source endpoints and affine inversion. For a reduced equation replay each
/// unit root against the varying coordinate and require one distinct match. A genuine
/// cubic interior inverse remains unavailable here.
fn cubic_line_image_parameter(
    curve: &CubicBezier,
    axis: Axis,
    value: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    match compare_reals(value, &varying_coordinate(curve.start(), axis), policy).value()? {
        Ordering::Equal => return Some(Real::zero()),
        Ordering::Less | Ordering::Greater => {}
    }
    match compare_reals(value, &varying_coordinate(curve.end(), axis), policy).value()? {
        Ordering::Equal => return Some(Real::one()),
        Ordering::Less | Ordering::Greater => {}
    }
    let start = varying_coordinate(curve.start(), axis);
    let end = varying_coordinate(curve.end(), axis);
    let denominator = end - start.clone();
    if is_degree_elevated_cubic_line(curve, policy)? {
        return match compare_reals(&denominator, &Real::zero(), policy).value()? {
            Ordering::Equal => None,
            Ordering::Less | Ordering::Greater => ((value.clone() - start) / denominator).ok(),
        };
    }
    let roots = solve_cubic_varying_roots_up_to_quadratic(curve, axis, value.clone(), policy)?;
    let mut accepted: Vec<Real> = Vec::new();
    for root in roots {
        match parameter_in_unit_interval(&root, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return None,
        }
        let point = eval_cubic_at_real(curve, &root);
        match compare_reals(&varying_coordinate(&point, axis), value, policy).value()? {
            Ordering::Equal => {}
            Ordering::Less | Ordering::Greater => continue,
        }
        let mut duplicate = false;
        for existing in &accepted {
            match compare_reals(existing, &root, policy).value()? {
                Ordering::Equal => {
                    duplicate = true;
                    break;
                }
                Ordering::Less | Ordering::Greater => {}
            }
        }
        if !duplicate {
            accepted.push(root);
        }
    }
    match accepted.len() {
        1 => accepted.pop(),
        _ => None,
    }
}

/// Invert a projected monotone cubic at an endpoint or by affine division. Otherwise
/// accept only a degree-lowered solve with one distinct unit root.
fn cubic_scalar_image_parameter(
    controls: &[Real; 4],
    value: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    match compare_reals(value, &controls[0], policy).value()? {
        Ordering::Equal => return Some(Real::zero()),
        Ordering::Less | Ordering::Greater => {}
    }
    match compare_reals(value, &controls[3], policy).value()? {
        Ordering::Equal => return Some(Real::one()),
        Ordering::Less | Ordering::Greater => {}
    }
    if cubic_scalar_image_is_affine(controls, policy)? {
        let denominator = controls[3].clone() - controls[0].clone();
        return match compare_reals(&denominator, &Real::zero(), policy).value()? {
            Ordering::Equal => None,
            Ordering::Less | Ordering::Greater => {
                ((value.clone() - controls[0].clone()) / denominator).ok()
            }
        };
    }

    let roots = solve_cubic_scalar_roots_up_to_quadratic(controls, value.clone(), policy)?;
    let mut accepted: Vec<Real> = Vec::new();
    for root in roots {
        match parameter_in_unit_interval(&root, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return None,
        }
        if accepted.iter().try_fold(false, |duplicate, existing| {
            Some(duplicate || compare_reals(existing, &root, policy).value()? == Ordering::Equal)
        })? {
            continue;
        }
        accepted.push(root);
    }
    match accepted.len() {
        1 => accepted.pop(),
        _ => None,
    }
}

/// Certify that the projected inner controls trisect the interval between the
/// projected endpoints in traversal order.
fn cubic_scalar_image_is_affine(controls: &[Real; 4], policy: PredicatePolicy) -> Option<bool> {
    let first = Real::from(3) * controls[1].clone()
        - Real::from(2) * controls[0].clone()
        - controls[3].clone();
    let second = Real::from(3) * controls[2].clone()
        - controls[0].clone()
        - Real::from(2) * controls[3].clone();
    Some(
        compare_reals(&first, &Real::zero(), policy).value()? == Ordering::Equal
            && compare_reals(&second, &Real::zero(), policy).value()? == Ordering::Equal,
    )
}

/// Solve for a projected boundary value after verifying that the cubic term vanishes.
/// Decline genuine cubic equations and unresolved coefficient tests.
fn solve_cubic_scalar_roots_up_to_quadratic(
    controls: &[Real; 4],
    value: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let a = -controls[0].clone() + Real::from(3) * controls[1].clone()
        - Real::from(3) * controls[2].clone()
        + controls[3].clone();
    let b = Real::from(3) * controls[0].clone() - Real::from(6) * controls[1].clone()
        + Real::from(3) * controls[2].clone();
    let c = Real::from(3) * (controls[1].clone() - controls[0].clone());
    let d = controls[0].clone() - value;
    match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => match compare_reals(&b, &Real::zero(), policy).value()? {
            Ordering::Equal => solve_linear_root(c, d, policy),
            Ordering::Less | Ordering::Greater => solve_quadratic_roots(b, c, d, policy),
        },
        Ordering::Less | Ordering::Greater => None,
    }
}

/// Solve the axial inverse equation directly only if its degree drops below three. A
/// missing root list leaves the caller without a native interior cut.
fn solve_cubic_varying_roots_up_to_quadratic(
    curve: &CubicBezier,
    axis: Axis,
    value: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let (a, b, c, d) = cubic_varying_coordinate_polynomial(curve, axis, value);
    match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => match compare_reals(&b, &Real::zero(), policy).value()? {
            Ordering::Equal => solve_linear_root(c, d, policy),
            Ordering::Less | Ordering::Greater => solve_quadratic_roots(b, c, d, policy),
        },
        Ordering::Less | Ordering::Greater => None,
    }
}

/// Return descending powers of the varying ordinate minus a segment endpoint value.
/// The same equation feeds direct inversion and algebraic isolation.
fn cubic_varying_coordinate_polynomial(
    curve: &CubicBezier,
    axis: Axis,
    value: Real,
) -> (Real, Real, Real, Real) {
    let p0 = varying_coordinate(curve.start(), axis);
    let p1 = varying_coordinate(curve.control0(), axis);
    let p2 = varying_coordinate(curve.control1(), axis);
    let p3 = varying_coordinate(curve.end(), axis);
    let a = -p0.clone() + Real::from(3) * p1.clone() - Real::from(3) * p2.clone() + p3;
    let b = Real::from(3) * p0.clone() - Real::from(6) * p1.clone() + Real::from(3) * p2;
    let c = Real::from(3) * (p1 - p0.clone());
    let d = p0 - value;
    (a, b, c, d)
}

/// Test all three weighted fixed-coordinate residuals. The middle affine control may
/// lie off the support when its weight is zero.
fn rational_quadratic_same_support(
    curve: &RationalQuadraticBezier,
    axis: Axis,
    fixed: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    let q0 = rational_conic_support_coefficient(curve.start(), &Real::one(), axis, fixed);
    let q1 =
        rational_conic_support_coefficient(curve.control(), curve.control_weight(), axis, fixed);
    let q2 = rational_conic_support_coefficient(curve.end(), &Real::one(), axis, fixed);
    Some(
        compare_reals(&q0, &Real::zero(), policy).value()? == Ordering::Equal
            && compare_reals(&q1, &Real::zero(), policy).value()? == Ordering::Equal
            && compare_reals(&q2, &Real::zero(), policy).value()? == Ordering::Equal,
    )
}

/// Check the three homogeneous line determinants for exact zero before treating the
/// rational image as collinear.
fn rational_quadratic_general_same_support(
    segment: &LinePathSegment,
    curve: &RationalQuadraticBezier,
    policy: PredicatePolicy,
) -> Option<bool> {
    let q0 = rational_conic_implicit_line_coefficient(segment, curve.start(), &Real::one());
    let q1 =
        rational_conic_implicit_line_coefficient(segment, curve.control(), curve.control_weight());
    let q2 = rational_conic_implicit_line_coefficient(segment, curve.end(), &Real::one());
    Some(
        compare_reals(&q0, &Real::zero(), policy).value()? == Ordering::Equal
            && compare_reals(&q1, &Real::zero(), policy).value()? == Ordering::Equal
            && compare_reals(&q2, &Real::zero(), policy).value()? == Ordering::Equal,
    )
}

/// Retain the derivative coefficients and traversal classification. Construct both
/// endpoint inverse equations only if strict monotonicity was not established.
/// A refused proof on either boundary interrupts the overlap report.
fn rational_quadratic_support_overlap(
    segment: &LinePathSegment,
    curve: &RationalQuadraticBezier,
    axis: Axis,
    fixed: Real,
    policy: PredicatePolicy,
) -> Result<LineRationalQuadraticBezierSupportOverlap, BezierContactFailure> {
    let controls = rational_quadratic_hodograph_numerator_controls(curve, axis);
    let monotonicity = classify_rational_quadratic_hodograph_controls(&controls, policy);
    let inverse_boundary_roots =
        if monotonicity == LineRationalQuadraticBezierSupportOverlapMonotonicity::Monotone {
            Vec::new()
        } else {
            rational_quadratic_inverse_boundary_roots(segment, curve, axis, policy)?
        };
    Ok(LineRationalQuadraticBezierSupportOverlap {
        axis,
        fixed,
        monotonicity,
        hodograph_numerator_controls: controls,
        inverse_boundary_roots,
    })
}

/// Retain segment endpoint equations in traversal order. Skip a repeated boundary
/// only on proved equality.
fn rational_quadratic_inverse_boundary_roots(
    segment: &LinePathSegment,
    curve: &RationalQuadraticBezier,
    axis: Axis,
    policy: PredicatePolicy,
) -> Result<Vec<LineRationalQuadraticBezierInverseBoundaryRoots>, BezierContactFailure> {
    let boundaries = [
        (
            LineRationalQuadraticBezierInverseBoundarySource::SegmentStart,
            varying_coordinate(segment.start(), axis),
        ),
        (
            LineRationalQuadraticBezierInverseBoundarySource::SegmentEnd,
            varying_coordinate(segment.end(), axis),
        ),
    ];
    let mut retained = arrangement_buffer(boundaries.len())
        .map_err(|_| BezierContactFailure::StorageUnavailable)?;
    for (source, value) in boundaries {
        if retained.iter().any(
            |existing: &LineRationalQuadraticBezierInverseBoundaryRoots| {
                compare_reals(&existing.value, &value, policy).value() == Some(Ordering::Equal)
            },
        ) {
            continue;
        }
        let (status, roots) =
            represent_rational_quadratic_inverse_roots(curve, axis, value.clone(), policy)?;
        retained.push(LineRationalQuadraticBezierInverseBoundaryRoots {
            source,
            status,
            roots,
            value,
        });
    }
    Ok(retained)
}

/// Isolate N(t)−value·W(t) on the axial support and label each selected parameter
/// separately. Keep identity and uncertain coefficients distinct even
/// though neither can supply a finite list.
/// A resource refusal aborts both boundary equations.
fn represent_rational_quadratic_inverse_roots(
    curve: &RationalQuadraticBezier,
    axis: Axis,
    fixed: Real,
    policy: PredicatePolicy,
) -> Result<
    (
        AlgebraicRootRepresentationStatus,
        Vec<LineRationalQuadraticBezierAlgebraicInverseRoot>,
    ),
    BezierContactFailure,
> {
    // The inverse equation is formed in homogeneous coordinates:
    // `N_v(t) - value * W(t) == 0`. We retain represented algebraic roots even
    // when there are two branch candidates for the same segment boundary. That
    // keeps the data in Yap's exact-computation model: exact proposal first,
    // topology only after later predicates can order and split the branches.
    let q0 = rational_conic_varying_coefficient(curve.start(), &Real::one(), axis, &fixed);
    let q1 =
        rational_conic_varying_coefficient(curve.control(), curve.control_weight(), axis, &fixed);
    let q2 = rational_conic_varying_coefficient(curve.end(), &Real::one(), axis, &fixed);
    let a = q0.clone() - Real::from(2) * q1.clone() + q2.clone();
    let b = Real::from(2) * (q1 - q0.clone());
    let c = q0;
    let zero = Real::zero();
    let a_zero = compare_reals(&a, &zero, policy).value();
    let b_zero = compare_reals(&b, &zero, policy).value();
    let c_zero = compare_reals(&c, &zero, policy).value();
    if matches!(a_zero, Some(Ordering::Equal))
        && matches!(b_zero, Some(Ordering::Equal))
        && matches!(c_zero, Some(Ordering::Equal))
    {
        return Ok((
            AlgebraicRootRepresentationStatus::IdenticallyZero,
            Vec::new(),
        ));
    }
    if a_zero.is_none() || b_zero.is_none() || c_zero.is_none() {
        return Ok((
            AlgebraicRootRepresentationStatus::UnsupportedIsolationStatus,
            Vec::new(),
        ));
    }

    let mut problem = contact_problem()?;
    let parameter = problem.add_variable("line_conic_inverse_parameter", Real::zero());
    let t = Expr::symbol(parameter.into(), "line_conic_inverse_parameter");
    let residual = Expr::real(c) + Expr::real(b) * t.clone() + Expr::real(a) * t.clone().powi(2);
    problem.add_constraint(Constraint::equality(
        "line rational quadratic inverse root",
        residual,
    ));
    contact_roots(&problem, policy, |root| {
        Ok(LineRationalQuadraticBezierAlgebraicInverseRoot {
            parameter_domain: classify_rational_quadratic_inverse_root_domain(&root, policy)?,
            parameter: root,
        })
    })
}

/// Form the three weighted differences for half of N′W−NW′ in the varying coordinate.
/// The mixed coefficient uses the full endpoint displacement.
fn rational_quadratic_hodograph_numerator_controls(
    curve: &RationalQuadraticBezier,
    axis: Axis,
) -> [Real; 3] {
    let start = varying_coordinate(curve.start(), axis);
    let control = varying_coordinate(curve.control(), axis);
    let end = varying_coordinate(curve.end(), axis);
    [
        curve.control_weight().clone() * (control.clone() - start.clone()),
        end.clone() - start,
        curve.control_weight().clone() * (end - control),
    ]
}

/// Compute the coefficients of half the projected derivative numerator in (1−t)²,
/// (1−t)t and t². Apply the middle weight once to the two adjacent differences.
fn rational_quadratic_scalar_hodograph_numerator_controls(
    curve: &RationalQuadraticBezier,
    scalar_controls: &[Real; 3],
) -> [Real; 3] {
    [
        curve.control_weight().clone() * (scalar_controls[1].clone() - scalar_controls[0].clone()),
        scalar_controls[2].clone() - scalar_controls[0].clone(),
        curve.control_weight().clone() * (scalar_controls[2].clone() - scalar_controls[1].clone()),
    ]
}

/// A common weak sign and a nonzero term imply strict traversal. For an admitted
/// positive weight, opposite adjacent signs imply reversal. With zero weight only the
/// endpoint displacement can survive. A failed sign test leaves the result unknown.
fn classify_rational_quadratic_hodograph_controls(
    controls: &[Real; 3],
    policy: PredicatePolicy,
) -> LineRationalQuadraticBezierSupportOverlapMonotonicity {
    let mut signs = Vec::with_capacity(3);
    for control in controls {
        let Some(sign) = compare_reals(control, &Real::zero(), policy).value() else {
            return LineRationalQuadraticBezierSupportOverlapMonotonicity::Unknown;
        };
        signs.push(sign);
    }
    let nonnegative = signs.iter().all(|sign| *sign != Ordering::Less);
    let nonpositive = signs.iter().all(|sign| *sign != Ordering::Greater);
    let nonconstant = signs.iter().any(|sign| *sign != Ordering::Equal);
    if nonconstant && (nonnegative || nonpositive) {
        LineRationalQuadraticBezierSupportOverlapMonotonicity::Monotone
    } else {
        LineRationalQuadraticBezierSupportOverlapMonotonicity::NonMonotone
    }
}

/// Solve the homogeneous varying coordinate equation before projection. The caller
/// checks unit membership, finite evaluation and the requested ordinate.
fn solve_rational_quadratic_varying_roots(
    curve: &RationalQuadraticBezier,
    axis: Axis,
    fixed: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let q0 = rational_conic_varying_coefficient(curve.start(), &Real::one(), axis, &fixed);
    let q1 =
        rational_conic_varying_coefficient(curve.control(), curve.control_weight(), axis, &fixed);
    let q2 = rational_conic_varying_coefficient(curve.end(), &Real::one(), axis, &fixed);
    let a = q0.clone() - Real::from(2) * q1.clone() + q2.clone();
    let b = Real::from(2) * (q1 - q0.clone());
    let c = q0;
    match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => solve_linear_root(b, c, policy),
        Ordering::Less | Ordering::Greater => solve_quadratic_roots(a, b, c, policy),
    }
}

/// Weight the displacement along the line from a requested boundary value, retaining
/// a zero contribution from a zero-weight middle control.
fn rational_conic_varying_coefficient(
    point: &Point2,
    weight: &Real,
    axis: Axis,
    fixed: &Real,
) -> Real {
    weight.clone() * (varying_coordinate(point, axis) - fixed.clone())
}

/// Require one distinct unit root after affine projection and equality with the
/// requested axial ordinate. An undecidable comparison or denominator prevents
/// selection.
fn rational_quadratic_line_image_parameter(
    curve: &RationalQuadraticBezier,
    axis: Axis,
    value: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    let roots = solve_rational_quadratic_varying_roots(curve, axis, value.clone(), policy)?;
    let mut accepted: Vec<Real> = Vec::new();
    for root in roots {
        match parameter_in_unit_interval(&root, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return None,
        }
        let point = eval_rational_quadratic_at_real(curve, &root, policy)?;
        match compare_reals(&varying_coordinate(&point, axis), value, policy).value()? {
            Ordering::Equal => {}
            Ordering::Less | Ordering::Greater => continue,
        }
        let mut duplicate = false;
        for existing in &accepted {
            match compare_reals(existing, &root, policy).value()? {
                Ordering::Equal => {
                    duplicate = true;
                    break;
                }
                Ordering::Less | Ordering::Greater => {}
            }
        }
        if !duplicate {
            accepted.push(root);
        }
    }
    match accepted.len() {
        1 => accepted.pop(),
        _ => None,
    }
}

/// Invert the directed line position through the rational scalar controls. Replay
/// each unit root with its denominator and accept only one distinct matching visit.
fn rational_quadratic_line_parameter_image_parameter(
    curve: &RationalQuadraticBezier,
    scalar_controls: &[Real; 3],
    value: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    let roots =
        solve_rational_quadratic_scalar_image_roots(curve, scalar_controls, value.clone(), policy)?;
    let mut accepted: Vec<Real> = Vec::new();
    for root in roots {
        match parameter_in_unit_interval(&root, policy) {
            Some(true) => {}
            Some(false) => continue,
            None => return None,
        }
        let image = line_parameter_for_point_from_controls(curve, scalar_controls, &root, policy)?;
        match compare_reals(&image, value, policy).value()? {
            Ordering::Equal => {}
            Ordering::Less | Ordering::Greater => continue,
        }
        let mut duplicate = false;
        for existing in &accepted {
            match compare_reals(existing, &root, policy).value()? {
                Ordering::Equal => {
                    duplicate = true;
                    break;
                }
                Ordering::Less | Ordering::Greater => {}
            }
        }
        if !duplicate {
            accepted.push(root);
        }
    }
    match accepted.len() {
        1 => accepted.pop(),
        _ => None,
    }
}

/// Solve the weighted projected residual in increasing parameter degree up to two,
/// leaving chart membership to the caller.
fn solve_rational_quadratic_scalar_image_roots(
    curve: &RationalQuadraticBezier,
    scalar_controls: &[Real; 3],
    value: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    let q0 = scalar_controls[0].clone() - value.clone();
    let q1 = curve.control_weight().clone() * (scalar_controls[1].clone() - value.clone());
    let q2 = scalar_controls[2].clone() - value;
    let a = q0.clone() - Real::from(2) * q1.clone() + q2.clone();
    let b = Real::from(2) * (q1 - q0.clone());
    let c = q0;
    match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => solve_linear_root(b, c, policy),
        Ordering::Less | Ordering::Greater => solve_quadratic_roots(a, b, c, policy),
    }
}

/// Evaluate the projected conic by a weighted Bernstein quotient. A zero or
/// uncertified denominator and any division failure yield no line position.
fn line_parameter_for_point_from_controls(
    curve: &RationalQuadraticBezier,
    scalar_controls: &[Real; 3],
    parameter: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    let one_minus_t = Real::one() - parameter.clone();
    let w = one_minus_t.clone() * one_minus_t.clone()
        + Real::from(2) * one_minus_t.clone() * parameter.clone() * curve.control_weight().clone()
        + parameter.clone() * parameter.clone();
    match compare_reals(&w, &Real::zero(), policy).value()? {
        Ordering::Equal => None,
        Ordering::Less | Ordering::Greater => {
            let numerator = one_minus_t.clone() * one_minus_t * scalar_controls[0].clone()
                + Real::from(2)
                    * (Real::one() - parameter.clone())
                    * parameter.clone()
                    * curve.control_weight().clone()
                    * scalar_controls[1].clone()
                + parameter.clone() * parameter.clone() * scalar_controls[2].clone();
            (numerator / w).ok()
        }
    }
}

/// Project affine controls before applying the middle weight in the rational
/// equation. The projection stays defined even when that weight vanishes.
fn rational_quadratic_line_parameter_controls(
    segment: &LinePathSegment,
    curve: &RationalQuadraticBezier,
) -> Option<[Real; 3]> {
    Some([
        normalized_line_parameter(segment, curve.start())?,
        normalized_line_parameter(segment, curve.control())?,
        normalized_line_parameter(segment, curve.end())?,
    ])
}

/// Project all three controls onto the directed segment. Any unavailable projection
/// withholds the scalar quadratic.
fn quadratic_line_parameter_controls(
    segment: &LinePathSegment,
    curve: &QuadraticBezier,
) -> Option<[Real; 3]> {
    Some([
        normalized_line_parameter(segment, curve.start())?,
        normalized_line_parameter(segment, curve.control())?,
        normalized_line_parameter(segment, curve.end())?,
    ])
}

/// Project all four controls in source order. Positions may extend outside the
/// segment until the overlap is clipped.
fn cubic_line_parameter_controls(
    segment: &LinePathSegment,
    curve: &CubicBezier,
) -> Option<[Real; 4]> {
    Some([
        normalized_line_parameter(segment, curve.start())?,
        normalized_line_parameter(segment, curve.control0())?,
        normalized_line_parameter(segment, curve.control1())?,
        normalized_line_parameter(segment, curve.end())?,
    ])
}

/// Return dot(P−A,D)/dot(D,D) for origin A and direction D, declining a failed
/// division. Control weights belong to the later rational sum and never enter this
/// denominator.
fn normalized_line_parameter(segment: &LinePathSegment, point: &Point2) -> Option<Real> {
    let dx = segment.end().x.clone() - segment.start().x.clone();
    let dy = segment.end().y.clone() - segment.start().y.clone();
    let denominator = dx.clone() * dx.clone() + dy.clone() * dy.clone();
    let x = point.x.clone() - segment.start().x.clone();
    let y = point.y.clone() - segment.start().y.clone();
    ((x * dx + y * dy) / denominator).ok()
}

/// Map a normalized position back to the directed segment by affine interpolation.
/// Clipping is the responsibility of the caller.
fn point_from_line_parameter(segment: &LinePathSegment, parameter: Real) -> Point2 {
    let dx = segment.end().x.clone() - segment.start().x.clone();
    let dy = segment.end().y.clone() - segment.start().y.clone();
    Point2::new(
        segment.start().x.clone() + parameter.clone() * dx,
        segment.start().y.clone() + parameter * dy,
    )
}

/// Interpolate the two doubled control differences at the source parameter.
pub(crate) fn derivative_quadratic_real(curve: &QuadraticBezier, parameter: &Real) -> Point2 {
    polynomial_quadratic_derivative([curve.start(), curve.control(), curve.end()], parameter)
}

/// Interpolate the control differences of an ordinary quadratic or
/// unit-weight conic. A constant coordinate has two zero differences.
fn polynomial_quadratic_derivative(
    [start, control, end]: [&Point2; 3],
    parameter: &Real,
) -> Point2 {
    let one_minus_t = Real::one() - parameter.clone();
    let start_weight = Real::from(2) * one_minus_t;
    let end_weight = Real::from(2) * parameter.clone();
    Point2::new(
        (control.x.clone() - start.x.clone()) * start_weight.clone()
            + (end.x.clone() - control.x.clone()) * end_weight.clone(),
        (control.y.clone() - start.y.clone()) * start_weight
            + (end.y.clone() - control.y.clone()) * end_weight,
    )
}

/// Evaluate the quadratic Bernstein derivative from three scaled control differences.
/// Stationary parameters give a zero vector.
pub(crate) fn derivative_cubic_real(curve: &CubicBezier, parameter: &Real) -> Point2 {
    let one_minus_t = Real::one() - parameter.clone();
    let omt2 = one_minus_t.clone() * one_minus_t.clone();
    let t2 = parameter.clone() * parameter.clone();
    let middle = Real::from(6) * one_minus_t * parameter.clone();
    Point2::new(
        (curve.control0().x.clone() - curve.start().x.clone()) * Real::from(3) * omt2.clone()
            + (curve.control1().x.clone() - curve.control0().x.clone()) * middle.clone()
            + (curve.end().x.clone() - curve.control1().x.clone()) * Real::from(3) * t2.clone(),
        (curve.control0().y.clone() - curve.start().y.clone()) * Real::from(3) * omt2
            + (curve.control1().y.clone() - curve.control0().y.clone()) * middle
            + (curve.end().y.clone() - curve.control1().y.clone()) * Real::from(3) * t2,
    )
}

/// At a double support root the normal component has order exactly two.
/// If the velocity vanishes, the first nonzero displacement therefore
/// has a nonzero normal component. Such a visit is transverse even at a
/// turnaround or cusp. A point segment lacks a tangent direction even
/// when the cached axis selects a line tangent to a regular curve.
fn regular_double_contact(
    segment: &LinePathSegment,
    repeated: Option<bool>,
    policy: PredicatePolicy,
    velocity: impl FnOnce() -> Point2,
) -> Option<bool> {
    if !repeated? || point2_equal(segment.start(), segment.end(), policy).value()? {
        return Some(false);
    }
    Some(!components_are_zero(&velocity(), policy)?)
}

/// At the admitted affine point P, N′−PW′ equals W times the velocity.
/// The contact has already passed the nonzero denominator test.
fn scaled_conic_velocity(
    curve: &RationalQuadraticBezier,
    visit: &LineRationalQuadraticBezierIntersection,
) -> Point2 {
    let derivative = homogeneous_derivative_real(curve, &visit.parameter);
    Point2::new(
        derivative.x - visit.point.x.clone() * derivative.w.clone(),
        derivative.y - visit.point.y.clone() * derivative.w,
    )
}

/// Test the discriminant of the axial support equation. A linear equation has no
/// double root. Stationarity of the curve itself is a separate decision.
fn quadratic_has_double_root(
    curve: &QuadraticBezier,
    axis: Axis,
    segment: &LinePathSegment,
    policy: PredicatePolicy,
) -> Option<bool> {
    let fixed = match axis {
        Axis::X => segment.start().y.clone(),
        Axis::Y => segment.start().x.clone(),
    };
    let p0 = coordinate(curve.start(), axis);
    let p1 = coordinate(curve.control(), axis);
    let p2 = coordinate(curve.end(), axis);
    let a = p0.clone() - Real::from(2) * p1.clone() + p2.clone();
    let b = Real::from(2) * (p1 - p0.clone());
    let c = p0 - fixed;
    if compare_reals(&a, &Real::zero(), policy).value()? == Ordering::Equal {
        return Some(false);
    }
    let discriminant = b.clone() * b - Real::from(4) * a * c;
    Some(compare_reals(&discriminant, &Real::zero(), policy).value()? == Ordering::Equal)
}

/// Use the determinant polynomial to test for a repeated quadratic root on a general
/// line. Unresolved degree or discriminant leaves multiplicity open.
fn implicit_line_quadratic_has_double_root(
    segment: &LinePathSegment,
    curve: &QuadraticBezier,
    policy: PredicatePolicy,
) -> Option<bool> {
    let q0 = implicit_line_support_coefficient(segment, curve.start());
    let q1 = implicit_line_support_coefficient(segment, curve.control());
    let q2 = implicit_line_support_coefficient(segment, curve.end());
    let a = q0.clone() - Real::from(2) * q1.clone() + q2;
    let b = Real::from(2) * (q1 - q0.clone());
    let c = q0;
    if compare_reals(&a, &Real::zero(), policy).value()? == Ordering::Equal {
        return Some(false);
    }
    let discriminant = b.clone() * b - Real::from(4) * a * c;
    Some(compare_reals(&discriminant, &Real::zero(), policy).value()? == Ordering::Equal)
}

/// Check multiplicity of the homogeneous fixed-coordinate residual, after the caller
/// has certified a finite contact.
fn rational_quadratic_has_double_root(
    curve: &RationalQuadraticBezier,
    axis: Axis,
    segment: &LinePathSegment,
    policy: PredicatePolicy,
) -> Option<bool> {
    let fixed = match axis {
        Axis::X => segment.start().y.clone(),
        Axis::Y => segment.start().x.clone(),
    };
    let q0 = rational_conic_support_coefficient(curve.start(), &Real::one(), axis, &fixed);
    let q1 =
        rational_conic_support_coefficient(curve.control(), curve.control_weight(), axis, &fixed);
    let q2 = rational_conic_support_coefficient(curve.end(), &Real::one(), axis, &fixed);
    let a = q0.clone() - Real::from(2) * q1.clone() + q2.clone();
    let b = Real::from(2) * (q1 - q0.clone());
    let c = q0;
    if compare_reals(&a, &Real::zero(), policy).value()? == Ordering::Equal {
        return Some(false);
    }
    let discriminant = b.clone() * b - Real::from(4) * a * c;
    Some(compare_reals(&discriminant, &Real::zero(), policy).value()? == Ordering::Equal)
}

/// Check the discriminant of the weighted line determinant for a double parameter
/// root. The affine velocity still determines whether this is tangency.
fn implicit_line_rational_quadratic_has_double_root(
    segment: &LinePathSegment,
    curve: &RationalQuadraticBezier,
    policy: PredicatePolicy,
) -> Option<bool> {
    let q0 = rational_conic_implicit_line_coefficient(segment, curve.start(), &Real::one());
    let q1 =
        rational_conic_implicit_line_coefficient(segment, curve.control(), curve.control_weight());
    let q2 = rational_conic_implicit_line_coefficient(segment, curve.end(), &Real::one());
    let a = q0.clone() - Real::from(2) * q1.clone() + q2;
    let b = Real::from(2) * (q1 - q0.clone());
    let c = q0;
    if compare_reals(&a, &Real::zero(), policy).value()? == Ordering::Equal {
        return Some(false);
    }
    let discriminant = b.clone() * b - Real::from(4) * a * c;
    Some(compare_reals(&discriminant, &Real::zero(), policy).value()? == Ordering::Equal)
}

/// Require an exactly vanishing cubic term before testing the remaining axial
/// quadratic for a double root. A lower-degree contact is simple.
fn cubic_has_double_root_up_to_quadratic(
    curve: &CubicBezier,
    axis: Axis,
    segment: &LinePathSegment,
    policy: PredicatePolicy,
) -> Option<bool> {
    let fixed = match axis {
        Axis::X => segment.start().y.clone(),
        Axis::Y => segment.start().x.clone(),
    };
    let p0 = coordinate(curve.start(), axis);
    let p1 = coordinate(curve.control0(), axis);
    let p2 = coordinate(curve.control1(), axis);
    let p3 = coordinate(curve.end(), axis);
    let a = -p0.clone() + Real::from(3) * p1.clone() - Real::from(3) * p2.clone() + p3;
    let b = Real::from(3) * p0.clone() - Real::from(6) * p1.clone() + Real::from(3) * p2;
    let c = Real::from(3) * (p1 - p0.clone());
    let d = p0 - fixed;
    if compare_reals(&a, &Real::zero(), policy).value()? != Ordering::Equal {
        return None;
    }
    if compare_reals(&b, &Real::zero(), policy).value()? == Ordering::Equal {
        return Some(false);
    }
    let discriminant = c.clone() * c - Real::from(4) * b * d;
    Some(compare_reals(&discriminant, &Real::zero(), policy).value()? == Ordering::Equal)
}

/// Test the reduced determinant equation for a quadratic double root. Refuse a
/// genuine cubic or undecided degree.
fn implicit_line_cubic_has_double_root_up_to_quadratic(
    segment: &LinePathSegment,
    curve: &CubicBezier,
    policy: PredicatePolicy,
) -> Option<bool> {
    let (a, b, c, d) = cubic_implicit_line_polynomial(segment, curve);
    if compare_reals(&a, &Real::zero(), policy).value()? != Ordering::Equal {
        return None;
    }
    if compare_reals(&b, &Real::zero(), policy).value()? == Ordering::Equal {
        return Some(false);
    }
    let discriminant = c.clone() * c - Real::from(4) * b * d;
    Some(compare_reals(&discriminant, &Real::zero(), policy).value()? == Ordering::Equal)
}

/// Require both endpoint comparisons to certify closed unit membership or exclusion.
/// Return no decision if either comparison fails.
fn parameter_in_unit_interval(parameter: &Real, policy: PredicatePolicy) -> Option<bool> {
    let lower = compare_reals(parameter, &Real::zero(), policy).value()?;
    let upper = compare_reals(parameter, &Real::one(), policy).value()?;
    Some(!matches!(lower, Ordering::Less) && !matches!(upper, Ordering::Greater))
}

/// Check the closed Cartesian box independent of segment orientation. The caller
/// separately establishes incidence on the supporting line.
fn point_inside_segment_bounds(
    point: &Point2,
    segment: &LinePathSegment,
    policy: PredicatePolicy,
) -> Option<bool> {
    let x_min = min_real(&segment.start().x, &segment.end().x, policy)?;
    let x_max = max_real(&segment.start().x, &segment.end().x, policy)?;
    let y_min = min_real(&segment.start().y, &segment.end().y, policy)?;
    let y_max = max_real(&segment.start().y, &segment.end().y, policy)?;
    Some(
        compare_reals(&point.x, &x_min, policy).value()? != Ordering::Less
            && compare_reals(&point.x, &x_max, policy).value()? != Ordering::Greater
            && compare_reals(&point.y, &y_min, policy).value()? != Ordering::Less
            && compare_reals(&point.y, &y_max, policy).value()? != Ordering::Greater,
    )
}

/// Return the lesser value, keeping the first on a tie. An undecided comparison gives
/// no bound.
fn min_real(first: &Real, second: &Real, policy: PredicatePolicy) -> Option<Real> {
    match compare_reals(first, second, policy).value()? {
        Ordering::Less | Ordering::Equal => Some(first.clone()),
        Ordering::Greater => Some(second.clone()),
    }
}

/// Return the greater value, keeping the second on a tie. An undecided comparison
/// gives no bound.
fn max_real(first: &Real, second: &Real, policy: PredicatePolicy) -> Option<Real> {
    match compare_reals(first, second, policy).value()? {
        Ordering::Less | Ordering::Equal => Some(second.clone()),
        Ordering::Greater => Some(first.clone()),
    }
}

/// Count point images without discarding visits at distinct parameters.
/// The direct solvers produce at most two distinct roots. A double root
/// already has one witness. Genuine cubic roots use the algebraic reports.
fn distinct_contact_points<T>(
    events: &[T],
    point: impl Fn(&T) -> &Point2,
    policy: PredicatePolicy,
) -> Option<usize> {
    match events {
        [] | [_] => Some(events.len()),
        [a, b] => Some(if point2_equal(point(a), point(b), policy).value()? {
            1
        } else {
            2
        }),
        _ => None,
    }
}

/// Check parameter order before sorting the admitted quadratic visits. A tie in point
/// space does not merge parameters.
fn sort_line_quadratic_intersections(
    intersections: &mut [LineQuadraticBezierIntersection],
    policy: PredicatePolicy,
) -> Option<()> {
    for left in 0..intersections.len() {
        for right in (left + 1)..intersections.len() {
            compare_reals(
                &intersections[left].parameter,
                &intersections[right].parameter,
                policy,
            )
            .value()?;
        }
    }
    intersections.sort_by(|left, right| {
        compare_reals(&left.parameter, &right.parameter, policy)
            .value()
            .expect("pairwise line/quadratic parameter order was certified before sorting")
    });
    Some(())
}

/// Evaluate the Bernstein polynomial at a retained real parameter.
/// Callers check the parameter domain and any segment restrictions.
pub(crate) fn eval_quadratic_at_real(curve: &QuadraticBezier, parameter: &Real) -> Point2 {
    polynomial_quadratic_point([curve.start(), curve.control(), curve.end()], parameter)
}

/// The Bernstein basis sums to one. Retain a structurally shared
/// coordinate at symbolic cuts so expansion cannot hide a horizontal
/// or vertical tangent. A failed structural match proves nothing about
/// the values. Evaluate that coordinate with all three terms.
fn polynomial_quadratic_point([start, control, end]: [&Point2; 3], parameter: &Real) -> Point2 {
    let one_minus_t = Real::one() - parameter.clone();
    let start_weight = one_minus_t.clone() * one_minus_t.clone();
    let control_weight = Real::from(2) * one_minus_t * parameter.clone();
    let end_weight = parameter.clone() * parameter.clone();
    let coordinate = |a: &Real, b: &Real, c: &Real| {
        if !parameter.is_rational() && a == b && b == c {
            a.clone()
        } else {
            a * &start_weight + b * &control_weight + c * &end_weight
        }
    };
    Point2::new(
        coordinate(&start.x, &control.x, &end.x),
        coordinate(&start.y, &control.y, &end.y),
    )
}

/// Use the four Bernstein weights at a retained real root after parameter clipping.
fn eval_cubic_at_real(curve: &CubicBezier, parameter: &Real) -> Point2 {
    let one_minus_t = Real::one() - parameter.clone();
    let omt2 = one_minus_t.clone() * one_minus_t.clone();
    let omt3 = omt2.clone() * one_minus_t.clone();
    let t2 = parameter.clone() * parameter.clone();
    let t3 = t2.clone() * parameter.clone();
    let control0_weight = Real::from(3) * omt2 * parameter.clone();
    let control1_weight = Real::from(3) * one_minus_t * t2;
    Point2::new(
        curve.start().x.clone() * omt3.clone()
            + curve.control0().x.clone() * control0_weight.clone()
            + curve.control1().x.clone() * control1_weight.clone()
            + curve.end().x.clone() * t3.clone(),
        curve.start().y.clone() * omt3
            + curve.control0().y.clone() * control0_weight
            + curve.control1().y.clone() * control1_weight
            + curve.end().y.clone() * t3,
    )
}

/// Project the weighted Bernstein sum only after a nonzero denominator decision.
fn eval_rational_quadratic_at_real(
    curve: &RationalQuadraticBezier,
    parameter: &Real,
    policy: PredicatePolicy,
) -> Option<Point2> {
    let HomogeneousPoint2 { x, y, w } = homogeneous_eval_real(curve, parameter);
    if compare_reals(&w, &Real::zero(), policy).value()? == Ordering::Equal {
        return None;
    }
    Some(Point2::new((x / w.clone()).ok()?, (y / w).ok()?))
}

/// Order conic visits by parameter after checking every pair. A failed comparison
/// blocks the direct report.
fn sort_rational_quadratic_intersections(
    intersections: &mut [LineRationalQuadraticBezierIntersection],
    policy: PredicatePolicy,
) -> Option<()> {
    for left in 0..intersections.len() {
        for right in (left + 1)..intersections.len() {
            compare_reals(
                &intersections[left].parameter,
                &intersections[right].parameter,
                policy,
            )
            .value()?;
        }
    }
    intersections.sort_by(|left, right| {
        compare_reals(&left.parameter, &right.parameter, policy)
            .value()
            .expect("pairwise line/rational-quadratic parameter order was certified before sorting")
    });
    Some(())
}

/// Order concrete cubic visits only. Represented support roots retain separate order
/// evidence.
fn sort_cubic_intersections(
    intersections: &mut [LineCubicBezierIntersection],
    policy: PredicatePolicy,
) -> Option<()> {
    for left in 0..intersections.len() {
        for right in (left + 1)..intersections.len() {
            compare_reals(
                &intersections[left].parameter,
                &intersections[right].parameter,
                policy,
            )
            .value()?;
        }
    }
    intersections.sort_by(|left, right| {
        compare_reals(&left.parameter, &right.parameter, policy)
            .value()
            .expect("pairwise line/cubic parameter order was certified before sorting")
    });
    Some(())
}

/// Read the component perpendicular to the axial line direction for substitution into
/// the support equation.
fn coordinate(point: &Point2, axis: Axis) -> Real {
    match axis {
        Axis::X => point.y.clone(),
        Axis::Y => point.x.clone(),
    }
}

/// Read the fixed ordinate when testing all controls for coincidence with an axial
/// support.
fn support_coordinate(point: &Point2, axis: Axis) -> Real {
    coordinate(point, axis)
}

/// Read the component along the selected axis for clipping and inverse construction.
fn varying_coordinate(point: &Point2, axis: Axis) -> Real {
    match axis {
        Axis::X => point.x.clone(),
        Axis::Y => point.y.clone(),
    }
}

/// Reassemble a Cartesian witness from a certified support value and a position along
/// its axis.
fn point_from_axis(axis: Axis, fixed: Real, varying: Real) -> Point2 {
    match axis {
        Axis::X => Point2::new(varying, fixed),
        Axis::Y => Point2::new(fixed, varying),
    }
}

/// Return an unresolved relation without any accepted split visits.
fn line_quadratic_unknown_report() -> LineQuadraticBezierIntersectionReport {
    LineQuadraticBezierIntersectionReport {
        class: LineQuadraticBezierIntersectionClass::Unknown,
        intersections: Vec::new(),
    }
}

/// Report an unresolved direct cubic comparison with no retained root or overlap
/// evidence.
fn line_cubic_unknown_report() -> LineCubicBezierIntersectionReport {
    LineCubicBezierIntersectionReport {
        class: LineCubicBezierIntersectionClass::Unknown,
        intersections: Vec::new(),
        algebraic_support_status: None,
        algebraic_support_roots: Vec::new(),
        support_overlap: None,
    }
}

/// Decline a direct conic decision without supplying overlap or point witnesses.
fn line_rational_quadratic_unknown_report() -> LineRationalQuadraticBezierIntersectionReport {
    LineRationalQuadraticBezierIntersectionReport {
        class: LineRationalQuadraticBezierIntersectionClass::Unknown,
        intersections: Vec::new(),
        support_overlap: None,
    }
}
