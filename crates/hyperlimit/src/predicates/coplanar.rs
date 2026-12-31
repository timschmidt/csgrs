//! Coordinate projections, triangle degeneracy, and coplanar contact reports.
//!
//! A nonzero coordinate-plane orientation witnesses 3D noncollinearity. The
//! degeneracy predicate preserves its decision receipt and searches projections
//! by arithmetic stage. Coplanar contact classification instead assumes the
//! triangles already lie in one plane and selects a projection from the left
//! triangle before running 2D edge and vertex predicates.
//!
//! Projection selection qualifies its witness. Coplanar reports retain
//! aggregate certainty for their facts and distinguish a missing projection
//! from a failed edge or vertex test. Replay compares that qualification
//! along with the facts. Neither check proves 3D coplanarity.
//! Exact coordinate expressions alone do not certify the topology selected
//! using them; consumers must retain the necessary source and policy evidence.

use crate::classify::{SegmentIntersection, TriangleLocation};
use crate::geometry::{Point2, Point3};
use crate::predicate::{
    Certainty, Escalation, PredicateOutcome, PredicatePolicy, PredicateRefinement, Sign,
};
use crate::predicates::decision::{
    DecisionTrace, UnknownDecision, decided, max_certainty, max_stage,
};
use crate::predicates::order::compare_reals_with_policy;
use crate::predicates::ring::ring_area_sign_by;
use crate::predicates::segment::classify_segment_intersection_with_policy;
use crate::predicates::segment_plane::segment_parameter_from_axis_with_policy;
use crate::predicates::triangle::classify_point_triangle_with_policy;
use core::cmp::Ordering;
use hyperreal::{Problem, Real};

/// Coordinate plane selected by dropping one coordinate without rounding.
///
/// The enum alone does not establish that projection preserves the source plane's
/// incidence or that a projected triangle is nondegenerate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CoplanarProjection {
    /// Drop z and project to `(x, y)`.
    Xy,
    /// Drop y and project to `(x, z)`.
    Xz,
    /// Drop x and project to `(y, z)`.
    Yz,
}

/// Coarse contact label derived from projected edge and vertex decisions.
///
/// Keep the report for the certainty and stage of its decided facts.
/// For nondegenerate coplanar triangles, overlap includes shared edge intervals
/// as well as area. With unchecked degenerate inputs or arbitrary supplied facts,
/// the label is not independently a dimension or positive-area certificate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CoplanarTriangleRelation {
    /// The projected closed triangles are disjoint.
    Disjoint,
    /// For two certified nondegenerate triangles, exactly one common point.
    Touching,
    /// For two certified nondegenerate triangles, a common segment of
    /// positive length, including the case of shared area.
    Overlapping,
    /// Every coordinate projection of the left triangle had zero orientation.
    /// Only a certified report proves collinearity. No contact was classified.
    CollinearLeft,
    /// The first unresolved predicate blocking the contact classification.
    /// A later usable projection supersedes earlier projection refusals.
    Unknown(
        /// Capability and stage reported by the blocking predicate.
        PredicateRefinement,
    ),
}

impl CoplanarTriangleRelation {
    /// Retain every label except `Disjoint` for subsequent graph handling.
    ///
    /// This conservative test retains collinear and unresolved cases for
    /// further handling. It does not assert that a graph can be built.
    pub const fn needs_graph_construction(self) -> bool {
        !matches!(self, Self::Disjoint)
    }
}

/// Failure of local report-shape checks or field-for-field source replay.
///
/// Local checks do not establish that the supplied geometry is coplanar.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CoplanarTriangleValidationError {
    /// At least one source index is outside the supplied point slice.
    IndexOutOfRange,
    /// A disjoint, touching or overlapping label lacked a projection tag.
    DecidedRelationWithoutProjection,
    /// A projectionless report retained downstream facts.
    ProjectionlessReportHasFacts,
    /// A collinear left triangle was paired with a chosen projection.
    UnexpectedProjection,
    /// An unresolved projected report has a gap in its edge prefix or
    /// retains a vertex label despite incomplete classification.
    InvalidPartialFacts,
    /// A decided relation lacked at least one of nine edge labels.
    MissingEdgeIntersections,
    /// A decided relation did not retain all six vertex/triangle locations.
    MissingVertexLocations,
    /// Retained edge and vertex facts derive a different relation.
    RelationMismatch,
    /// Recomputing the classifier from supplied source triangles did not
    /// reproduce this retained report.
    SourceReplayMismatch,
}

/// Projected contact facts for triangles assumed to share a supporting plane.
///
/// Keep the aggregate receipt with the labels. For an unresolved report
/// it qualifies only the decisions already made, never a contact claim.
/// The failing predicate carries its own stage in the relation. All fields
/// are mutable claims. No source identity or coplanarity proof is stored.
#[derive(Clone, Debug, PartialEq)]
pub struct CoplanarTriangleClassification {
    /// Chosen coordinate plane, absent if selection failed or all turns were zero.
    pub projection: Option<CoplanarProjection>,
    /// Contact, left collinearity or the request that prevented a conclusion.
    pub relation: CoplanarTriangleRelation,
    /// Weakest certainty of the selected projection and decided contact
    /// tests, or of the all-zero proof. An empty trace starts at Exact.
    pub certainty: Certainty,
    /// Highest stage of those decisions, starting at Structural.
    pub stage: Escalation,
    /// Left-edge-major pairs (01, 12, 20 on each side). A failed edge
    /// leaves itself and all subsequent slots empty. Vertex failure keeps
    /// all nine labels. The array needs no heap allocation.
    pub edge_intersections: [Option<SegmentIntersection>; 9],
    /// Right vertices relative to the left triangle, in source order.
    /// The classifier clears all vertex labels if any vertex query is unresolved.
    pub right_vertices_in_left: [Option<TriangleLocation>; 3],
    /// Left vertices relative to the right triangle, in source order.
    /// Classifier-produced Unknown reports leave this array entirely `None`.
    pub left_vertices_in_right: [Option<TriangleLocation>; 3],
}

impl CoplanarTriangleClassification {
    /// Require the shape produced by the classifier and recompute complete labels.
    ///
    /// Projectionless reports must be fact-free. After projection, an unresolved
    /// report retains a contiguous edge prefix and no vertices. Local checks do
    /// not establish the receipt, order, incidence or geometric truth of facts.
    pub fn validate(&self) -> Result<(), CoplanarTriangleValidationError> {
        use CoplanarTriangleRelation::{CollinearLeft, Unknown};
        use CoplanarTriangleValidationError as Error;
        let has_vertices =
            || self.right_vertices_in_left != [None; 3] || self.left_vertices_in_right != [None; 3];
        if self.projection.is_none() {
            return if !matches!(self.relation, CollinearLeft | Unknown(_)) {
                Err(Error::DecidedRelationWithoutProjection)
            } else if self.edge_intersections != [None; 9] || has_vertices() {
                Err(Error::ProjectionlessReportHasFacts)
            } else {
                Ok(())
            };
        }
        if self.relation == CollinearLeft {
            return Err(Error::UnexpectedProjection);
        }
        if matches!(self.relation, Unknown(_)) {
            let mut edges = self.edge_intersections.iter();
            edges.find(|edge| edge.is_none());
            return if edges.any(Option::is_some) || has_vertices() {
                Err(Error::InvalidPartialFacts)
            } else {
                Ok(())
            };
        }
        if derive_coplanar_triangle_relation(
            &self.edge_intersections,
            self.right_vertices_in_left,
            self.left_vertices_in_right,
        )? == self.relation
        {
            Ok(())
        } else {
            Err(Error::RelationMismatch)
        }
    }

    /// Compare projected geometry and any refusal independently of the
    /// receipt. Spatial replay combines both qualifications separately.
    pub(super) fn matches_facts(&self, other: &Self) -> bool {
        self.projection == other.projection
            && self.relation == other.relation
            && self.edge_intersections == other.edge_intersections
            && self.right_vertices_in_left == other.right_vertices_in_left
            && self.left_vertices_in_right == other.left_vertices_in_right
    }

    /// Run local checks, bounds-check both index triples, and compare a fresh report.
    ///
    /// Replay includes aggregate certainty, stage and any unresolved request.
    /// Matching partial reports remain incomplete. A stronger proof on replay
    /// can change the stage and thus fail field equality. Matching reports
    /// identify neither unique sources nor a verified common plane.
    pub fn validate_against_sources(
        &self,
        points: &[Point3],
        left: [usize; 3],
        right: [usize; 3],
        policy: PredicatePolicy,
    ) -> Result<(), CoplanarTriangleValidationError> {
        self.validate()?;
        let replay = classify_coplanar_triangles_with_policy(points, left, right, policy)?;
        if self == &replay {
            Ok(())
        } else {
            Err(CoplanarTriangleValidationError::SourceReplayMismatch)
        }
    }
}

/// Collinearity label whose qualification is carried by its predicate outcome.
///
/// The label alone contains no certainty; inspect the enclosing receipt before
/// interpreting a policy-decided zero as exact collinearity.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TriangleDegeneracy {
    /// At least one coordinate orientation was decided nonzero; inspect its receipt.
    NonDegenerate,
    /// All three coordinate orientations were decided zero; terminal zeros can
    /// give this label with approximate certainty.
    Degenerate,
}

/// Classify 3D collinearity using XY, XZ, and YZ orientation witnesses.
///
/// All three zero determinants characterize collinearity; any nonzero one
/// suffices for nondegeneracy. Search is batched across projections by stage:
/// dyadic filter, checked-word kernel, rational filter, full rational kernel,
/// then policy-driven Real orientation on unresolved projections. Exact zeros
/// are retained so later stages skip those projections.
///
/// A nonzero witness returns its own receipt, even after an earlier unresolved
/// projection. All-zero completion joins the weakest zero certainty and latest
/// stage, starting at `Exact`; terminal approximate zeros remain qualified.
/// If no nonzero witness exists and some projections remain unresolved, return
/// the first unresolved outcome. This search order differs from the per-plane
/// search in [`crate::choose_coplanar_projection`].
#[inline]
pub fn classify_triangle3_degeneracy_with_policy(
    a: &Point3,
    b: &Point3,
    c: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<TriangleDegeneracy> {
    let coordinates = [[&a.x, &a.y, &a.z], [&b.x, &b.y, &b.z], [&c.x, &c.y, &c.z]];
    let projections = [[0, 1], [0, 2], [1, 2]].map(|[u, v]| {
        (
            [coordinates[0][u], coordinates[0][v]],
            [coordinates[1][u], coordinates[1][v]],
            [coordinates[2][u], coordinates[2][v]],
        )
    });
    let mut signs = [None; 3];
    let mut zero_certainty = Certainty::Exact;
    let mut zero_stage = Escalation::Exact;
    let mut unknown = None;

    for (a, b, c) in projections.iter().copied() {
        if let Some(sign) = super::orient::orient2d_certified_real_filter(a, b, c) {
            debug_assert_ne!(
                sign,
                Sign::Zero,
                "the floating filter declines exact boundaries"
            );
            return PredicateOutcome::decided(
                TriangleDegeneracy::NonDegenerate,
                Certainty::Exact,
                Escalation::Exact,
            );
        }
    }
    for (index, (a, b, c)) in projections.iter().copied().enumerate() {
        if signs[index].is_none()
            && let Some(sign) = super::orient::orient2d_exact_word_filter(a, b, c)
            && let Some(value) = record_exact_projection_sign(sign, &mut signs[index])
        {
            return PredicateOutcome::decided(value, Certainty::Exact, Escalation::Exact);
        }
    }
    for (index, (a, b, c)) in projections.iter().copied().enumerate() {
        if signs[index].is_none()
            && let Some(sign) = super::orient::orient2d_certified_rational_filter(a, b, c)
        {
            debug_assert_ne!(
                sign,
                Sign::Zero,
                "the certified rational filter declines exact boundaries"
            );
            return PredicateOutcome::decided(
                TriangleDegeneracy::NonDegenerate,
                Certainty::Exact,
                Escalation::Exact,
            );
        }
    }
    for (index, (a, b, c)) in projections.iter().copied().enumerate() {
        if signs[index].is_none()
            && let Some(sign) = super::exact::orient2d_coordinates(a, b, c)
            && let Some(value) = record_exact_projection_sign(sign, &mut signs[index])
        {
            return PredicateOutcome::decided(value, Certainty::Exact, Escalation::Exact);
        }
    }
    for (index, (a, b, c)) in projections.iter().copied().enumerate() {
        if signs[index].is_none() {
            let outcome = super::orient::orient2d_real_coordinates(a, b, c, policy);
            match outcome {
                PredicateOutcome::Decided {
                    value: Sign::Positive | Sign::Negative,
                    certainty,
                    stage,
                } => {
                    return PredicateOutcome::decided(
                        TriangleDegeneracy::NonDegenerate,
                        certainty,
                        stage,
                    );
                }
                PredicateOutcome::Decided {
                    value: Sign::Zero,
                    certainty,
                    stage,
                } => {
                    signs[index] = Some(Sign::Zero);
                    zero_certainty = max_certainty(zero_certainty, certainty);
                    zero_stage = max_stage(zero_stage, stage);
                }
                PredicateOutcome::Unknown { needed, stage } => {
                    unknown.get_or_insert((needed, stage));
                }
            }
        }
    }

    if signs.into_iter().all(|sign| sign == Some(Sign::Zero)) {
        PredicateOutcome::decided(TriangleDegeneracy::Degenerate, zero_certainty, zero_stage)
    } else {
        let (needed, stage) = unknown.expect(
            "every projection without a decided zero or nonzero sign records its uncertainty",
        );
        PredicateOutcome::unknown(needed, stage)
    }
}

/// Remember an exact zero, or return a sufficient nondegeneracy witness.
///
/// A nonzero sign leaves the slot untouched because its caller returns at once.
fn record_exact_projection_sign(sign: Sign, slot: &mut Option<Sign>) -> Option<TriangleDegeneracy> {
    if sign == Sign::Zero {
        *slot = Some(Sign::Zero);
        None
    } else {
        Some(TriangleDegeneracy::NonDegenerate)
    }
}

/// Classify indexed triangles under the caller's existing coplanarity assumption.
///
/// Reject either out-of-range triple before classification. Repeated indices
/// are allowed. See [`crate::classify_coplanar_triangle_points`] for the
/// projection and contact contract.
pub fn classify_coplanar_triangles_with_policy(
    points: &[Point3],
    left: [usize; 3],
    right: [usize; 3],
    policy: PredicatePolicy,
) -> Result<CoplanarTriangleClassification, CoplanarTriangleValidationError> {
    if !indices_in_range(points, left) || !indices_in_range(points, right) {
        return Err(CoplanarTriangleValidationError::IndexOutOfRange);
    }
    Ok(classify_coplanar_triangle_points_with_policy(
        left.map(|i| &points[i]),
        right.map(|i| &points[i]),
        policy,
    ))
}

/// Reduce projected contacts for triangles already known to share a plane.
///
/// Only the left triangle supplies the projection. All-zero orientations
/// yield [`CoplanarTriangleRelation::CollinearLeft`]. The right triangle
/// may be degenerate. Its edge labels still contribute, while degenerate
/// vertex queries provide no inside or boundary evidence.
///
/// Test edges in left-major order, stopping at the first refusal. Then
/// query all right vertices against the left triangle before the reverse,
/// retaining the first unresolved request if any. Only a complete set
/// yields a contact label. Scalar evaluation can allocate and refine
/// without a shared total-work bound.
pub fn classify_coplanar_triangle_points_with_policy(
    left: [&Point3; 3],
    right: [&Point3; 3],
    policy: PredicatePolicy,
) -> CoplanarTriangleClassification {
    let mut trace = DecisionTrace::default();
    let mut edges = [None; 9];
    let projection = match decided(
        choose_coplanar_projection_with_policy(left, policy),
        &mut trace,
    ) {
        Ok(Some(projection)) => projection,
        Ok(None) => {
            return incomplete_contact(None, CoplanarTriangleRelation::CollinearLeft, edges, trace);
        }
        Err(unknown) => return incomplete_contact(None, unresolved_contact(unknown), edges, trace),
    };

    let left2 = project_triangle3(left, projection);
    let right2 = project_triangle3(right, projection);
    for (i, [a, b]) in triangle_edges2(&left2).into_iter().enumerate() {
        for (j, [c, d]) in triangle_edges2(&right2).into_iter().enumerate() {
            let contact = classify_segment_intersection_with_policy(a, b, c, d, policy);
            match decided(contact, &mut trace) {
                Ok(value) => edges[3 * i + j] = Some(value),
                Err(unknown) => {
                    return incomplete_contact(
                        Some(projection),
                        unresolved_contact(unknown),
                        edges,
                        trace,
                    );
                }
            }
        }
    }

    let right_vertices = classify_vertices_in_triangle(&left2, &right2, policy);
    let left_vertices = classify_vertices_in_triangle(&right2, &left2, policy);
    finish_coplanar_triangle_classification(projection, edges, right_vertices, left_vertices, trace)
}

/// Join all six vertex outcomes in query order. Keep the first refusal
/// separate from the decided trace, and publish vertex facts only together.
fn finish_coplanar_triangle_classification(
    projection: CoplanarProjection,
    edges: [Option<SegmentIntersection>; 9],
    right: [PredicateOutcome<TriangleLocation>; 3],
    left: [PredicateOutcome<TriangleLocation>; 3],
    mut trace: DecisionTrace,
) -> CoplanarTriangleClassification {
    let mut first = None;
    let mut collect = |outcome| match decided(outcome, &mut trace) {
        Ok(value) => Some(value),
        Err(unknown) => {
            first.get_or_insert(unknown);
            None
        }
    };
    let right_vertices_in_left = right.map(&mut collect);
    let left_vertices_in_right = left.map(collect);
    if let Some(unknown) = first {
        return incomplete_contact(Some(projection), unresolved_contact(unknown), edges, trace);
    }
    let relation =
        derive_coplanar_triangle_relation(&edges, right_vertices_in_left, left_vertices_in_right)
            .expect("the nested edge loops and both vertex arrays completed without refusal");
    CoplanarTriangleClassification {
        projection: Some(projection),
        relation,
        certainty: trace.certainty,
        stage: trace.stage,
        edge_intersections: edges,
        right_vertices_in_left,
        left_vertices_in_right,
    }
}

/// Search XY, XZ, then YZ for a nonzero projected orientation.
///
/// A usable projection carries its own witness. It proves nothing about
/// earlier planes, which may have been unresolved or approximately zero.
/// If none succeeds, forward the first unresolved request or return a
/// decided `None` with the aggregate receipt of all three zero tests.
/// Only certified zeros establish collinearity. Coordinates are borrowed.
/// Scalar refinement may allocate. No common plane with other inputs is checked.
pub fn choose_coplanar_projection_with_policy(
    triangle: [&Point3; 3],
    policy: PredicatePolicy,
) -> PredicateOutcome<Option<CoplanarProjection>> {
    let mut zeros = DecisionTrace::default();
    let mut first = None;
    for projection in [
        CoplanarProjection::Xy,
        CoplanarProjection::Xz,
        CoplanarProjection::Yz,
    ] {
        let [a, b, c] = triangle.map(|p| projected_coordinates(p, projection));
        let outcome = super::orient::orient2d_coordinates_with_policy(a, b, c, policy);
        match outcome {
            PredicateOutcome::Decided {
                value: Sign::Positive | Sign::Negative,
                certainty,
                stage,
            } => return PredicateOutcome::decided(Some(projection), certainty, stage),
            _ => {
                if let Err(unknown) = decided(outcome, &mut zeros) {
                    first.get_or_insert(unknown);
                }
            }
        }
    }
    match first {
        Some(unknown) => unknown.into_outcome(),
        None => PredicateOutcome::decided(None, zeros.certainty, zeros.stage),
    }
}

/// Borrow the ordered coordinate pair used for both materialized points
/// and projected predicates. The omitted coordinate is never inspected.
fn projected_coordinates(point: &Point3, projection: CoplanarProjection) -> [&Real; 2] {
    match projection {
        CoplanarProjection::Xy => [&point.x, &point.y],
        CoplanarProjection::Xz => [&point.x, &point.z],
        CoplanarProjection::Yz => [&point.y, &point.z],
    }
}

/// Clone two exact coordinates in the selected plane, dropping the third.
///
/// This supplies no proof that projection preserves the source's incidence.
pub fn project_point3(point: &Point3, projection: CoplanarProjection) -> Point2 {
    let [x, y] = projected_coordinates(point, projection);
    Point2::new(x.clone(), y.clone())
}

/// Project three points in their supplied order, without validating a triangle.
pub fn project_triangle3(points: [&Point3; 3], projection: CoplanarProjection) -> [Point2; 3] {
    [
        project_point3(points[0], projection),
        project_point3(points[1], projection),
        project_point3(points[2], projection),
    ]
}

/// Return the sign of signed doubled projected area, preserving its receipt.
///
/// Borrow the two selected coordinates of each vertex. The cyclic
/// shoelace sum gives algebraic area, including for self-intersections.
/// No coplanarity, simplicity or nondegeneracy check is made. The sign
/// refers to the chosen coordinate order, including (x, z) for Xz.
///
/// Uses [`crate::RingView::area_sign`] semantics, including structural zero
/// for short walks. No projected point array is built. Wide arithmetic
/// and symbolic products can still allocate. A refused product buffer
/// returns [`crate::RefinementNeed::StorageUnavailable`].
pub fn projected_polygon_area2_sign_with_policy(
    points: &[Point3],
    projection: CoplanarProjection,
    policy: PredicatePolicy,
) -> crate::PredicateOutcome<Sign> {
    ring_area_sign_by(
        points.len(),
        |i| projected_coordinates(&points[i], projection),
        policy,
    )
}

/// Construct the exact signed doubled shoelace area in the selected plane.
///
/// The cyclic sum is zero for fewer than three points. Self-intersections
/// contribute algebraically, so oppositely wound lobes can cancel. The value
/// depends on the chosen coordinate pair and need not measure spatial area.
///
/// Call `.abs()` on the result for its exact magnitude. `Real::abs` can
/// represent an unresolved sign by the square root of a square. Construction
/// requires no policy decision and may allocate symbolic expressions. Use
/// [`crate::projected_polygon_area2_sign`] for a separate orientation decision.
///
/// ```
/// use hyperlimit::{CoplanarProjection, Point3, Real, projected_polygon_area2_value};
/// let point = |x: i32, y: i32| Point3::new(x.into(), y.into(), 0.into());
/// let ring = [point(0, 0), point(0, 3), point(4, 0)];
/// let twice_area = projected_polygon_area2_value(&ring, CoplanarProjection::Xy);
/// assert_eq!(twice_area, Real::from(-12));
/// assert_eq!(twice_area.abs(), Real::from(12));
/// ```
pub fn projected_polygon_area2_value(points: &[Point3], projection: CoplanarProjection) -> Real {
    if points.len() < 3 {
        return Real::from(0);
    }
    let mut sum = Real::from(0);
    for index in 0..points.len() {
        let current = project_point3(&points[index], projection);
        let next = project_point3(&points[(index + 1) % points.len()], projection);
        sum += current.x * next.y.clone() - current.y * next.x;
    }
    sum
}

/// Construct `(a + b) / 2` coordinatewise with an exact rational half.
///
/// No incidence or topology receipt is attached to the resulting point.
pub fn midpoint3(a: &Point3, b: &Point3) -> Point3 {
    let half = (Real::from(1) / &Real::from(2)).expect("2 is nonzero");
    Point3::new(
        (a.x.clone() + &b.x) * &half,
        (a.y.clone() + &b.y) * &half,
        (a.z.clone() + &b.z) * &half,
    )
}

/// Subtract projected coordinates to represent `to - from` as a `Point2`.
///
/// The vector is not normalized; a collapsed projection gives the zero vector.
pub fn projected_vector3(from: &Point3, to: &Point3, projection: CoplanarProjection) -> Point2 {
    let from = project_point3(from, projection);
    let to = project_point3(to, projection);
    Point2::new(to.x - &from.x, to.y - &from.y)
}

/// Compare the counterclockwise angles from `base` to two planar vectors.
///
/// Interpret each [`Point2`] as a displacement from the origin, for example
/// the result of [`crate::projected_vector3`]. Turns run from zero inclusive
/// to one revolution exclusive. `Some(Ordering::Less)` puts `left` first.
/// Positive multiples tie. Opposite directions differ by half a turn.
///
/// A decided `None` means that both cross and dot products with the base
/// compared equal to zero for one candidate. With certified comparisons
/// this proves that at least one input is zero and its angle is undefined.
/// The first unresolved comparison returns [`PredicateOutcome::Unknown`].
///
/// Locate the left direction in a half-turn before testing the right.
/// Only a shared half requires comparing the two candidates. The result
/// retains the weakest certainty and highest stage used. Approximate
/// comparisons can move a direction across the cut, create ties or hide
/// a nonzero vector. Use certified decisions for a consistent sort order.
/// Scalar expressions and refinement may allocate. No total work limit
/// or source projection validity check is provided.
pub fn compare_ccw_turns2_with_policy(
    base: &Point2,
    left: &Point2,
    right: &Point2,
    policy: PredicatePolicy,
) -> PredicateOutcome<Option<Ordering>> {
    let mut trace = DecisionTrace::default();
    let mut halves = [0; 2];
    for (half, candidate) in halves.iter_mut().zip([left, right]) {
        *half = match ccw_turn_half(base, candidate, policy, &mut trace) {
            Ok(Some(value)) => value,
            Ok(None) => return PredicateOutcome::decided(None, trace.certainty, trace.stage),
            Err(unknown) => return unknown.into_outcome(),
        };
    }
    let order = if halves[0] != halves[1] {
        halves[0].cmp(&halves[1])
    } else {
        // Within one half, a positive cross places left before right.
        let cross = compare_reals_with_policy(&cross2(left, right), &Real::zero(), policy);
        match decided(cross, &mut trace) {
            Ok(sign) => sign.reverse(),
            Err(unknown) => return unknown.into_outcome(),
        }
    };
    PredicateOutcome::decided(Some(order), trace.certainty, trace.stage)
}

/// Project the query and triangle, then preserve the 2D location outcome.
///
/// The chosen projection's validity and 3D coplanarity are not checked. The
/// returned receipt qualifies only the delegated projected classification.
pub fn classify_point_projected_triangle3_with_policy(
    point: &Point3,
    triangle: [&Point3; 3],
    projection: CoplanarProjection,
    policy: PredicatePolicy,
) -> PredicateOutcome<TriangleLocation> {
    let query = project_point3(point, projection);
    let a = project_point3(triangle[0], projection);
    let b = project_point3(triangle[1], projection);
    let c = project_point3(triangle[2], projection);
    classify_point_triangle_with_policy(&a, &b, &c, &query, policy)
}

/// Evaluate the first spatial support at the crossing of two projected lines.
///
/// Uses [`crate::projected_line_parameter3`] and forwards its denominator
/// receipt, scalar failure or unresolved decision. The dropped coordinate is
/// interpolated on the first support. The result can lie outside the segment
/// or off the second spatial line, even for a certified projected crossing.
pub fn point_at_projected_line_crossing3_with_policy(
    segment_start: &Point3,
    segment_end: &Point3,
    line_start: &Point3,
    line_end: &Point3,
    projection: CoplanarProjection,
    policy: PredicatePolicy,
) -> PredicateOutcome<Result<Point3, Problem>> {
    let parameter = projected_line_parameter3_with_policy(
        segment_start,
        segment_end,
        line_start,
        line_end,
        projection,
        policy,
    );
    crate::resolve::map_outcome(parameter, |result| {
        result.map(|t| weighted_point3(segment_start, segment_end, &t))
    })
}

/// Return the exact signed 2D orientation determinant.
///
/// This is the raw determinant value behind the orientation predicate. Callers
/// must still use [`crate::orient2`] or another certified sign classifier for
/// topology decisions; the value helper exists for exact construction
/// parameters that are consumed only after predicates have selected the
/// combinatorial case, preserving the predicate/construction boundary.
pub fn orient2d_value(a: &Point2, b: &Point2, c: &Point2) -> Real {
    (b.x.clone() - &a.x) * (c.y.clone() - &a.y) - (b.y.clone() - &a.y) * (c.x.clone() - &a.x)
}

/// Recover an affine parameter from the first usable projected coordinate.
///
/// Try the first projected coordinate, then the second only if the first
/// supplies no quotient. A usable axis suffices even if the other was
/// unresolved. Decided attempts contribute their weakest certainty and
/// highest stage, including a terminal refusal on the first axis.
///
/// With no usable axis, retain a scalar error other than division by zero
/// in axis order, then the first unresolved sign. Only two decided zero
/// denominators yield `Problem::DivideByZero`. An approximate refusal
/// does not prove collapse. The caller must establish collinearity and any
/// required parameter bounds separately, including agreement of the axes.
pub fn projected_segment_parameter3_with_policy(
    point: &Point3,
    start: &Point3,
    end: &Point3,
    projection: CoplanarProjection,
    policy: PredicatePolicy,
) -> PredicateOutcome<Result<Real, Problem>> {
    let point = project_point3(point, projection);
    let start = project_point3(start, projection);
    let end = project_point3(end, projection);
    let mut trace = DecisionTrace::default();
    let first = decided(
        segment_parameter_from_axis_with_policy(&point.x, &start.x, &end.x, policy),
        &mut trace,
    );
    if let Ok(Ok(t)) = first {
        return PredicateOutcome::decided(Ok(t), trace.certainty, trace.stage);
    }
    let second = decided(
        segment_parameter_from_axis_with_policy(&point.y, &start.y, &end.y, policy),
        &mut trace,
    );
    let result = match (first, second) {
        (_, Ok(Ok(t))) => Ok(t),
        (Ok(Err(e)), _) if e != Problem::DivideByZero => Err(e),
        (_, Ok(Err(e))) if e != Problem::DivideByZero => Err(e),
        (Err(unknown), _) | (_, Err(unknown)) => return unknown.into_outcome(),
        _ => Err(Problem::DivideByZero),
    };
    PredicateOutcome::decided(result, trace.certainty, trace.stage)
}

/// Construct `d0 / (d0 - d1)` from projected line-orientation determinants.
///
/// `d0` and `d1` evaluate the projected segment endpoints against the projected
/// supporting line. The parameter runs from zero at `segment_start` to one
/// at `segment_end` and can extrapolate. A certified zero denominator rules
/// out a unique projected crossing, including parallel, coincident and
/// collapsed inputs. An approximate zero only refuses this quotient.
/// [`crate::reciprocal_real`] supplies the receipt or unresolved request.
/// No segment bounds or spatial incidence are tested.
pub fn projected_line_parameter3_with_policy(
    segment_start: &Point3,
    segment_end: &Point3,
    line_start: &Point3,
    line_end: &Point3,
    projection: CoplanarProjection,
    policy: PredicatePolicy,
) -> PredicateOutcome<Result<Real, Problem>> {
    let a = project_point3(line_start, projection);
    let b = project_point3(line_end, projection);
    let p0 = project_point3(segment_start, projection);
    let p1 = project_point3(segment_end, projection);
    let d0 = orient2d_value(&a, &b, &p0);
    let d1 = orient2d_value(&a, &b, &p1);
    let denominator = d0.clone() - &d1;
    crate::predicates::order::divide_real_with_policy(&d0, &denominator, policy)
}

/// Evaluate `(1 - t) * start + t * end` on all original coordinates.
/// Keep the two weighted terms in this order, including for extrapolation,
/// to preserve the expression supplied to downstream predicates.
fn weighted_point3(start: &Point3, end: &Point3, t: &Real) -> Point3 {
    let one_minus_t = Real::from(1) - t;
    Point3::new(
        start.x.clone() * &one_minus_t + end.x.clone() * t,
        start.y.clone() * &one_minus_t + end.y.clone() * t,
        start.z.clone() * &one_minus_t + end.z.clone() * t,
    )
}

/// Return 0 for turns in `[0, π)` and 1 for `[π, 2π)`. At a zero cross,
/// the dot sign separates parallel and opposite rays. Two zero labels
/// leave the angle undefined. Join every decision into the caller's trace
/// and stop at the first unresolved sign.
fn ccw_turn_half(
    base: &Point2,
    candidate: &Point2,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<Option<u8>, UnknownDecision> {
    let cross = compare_reals_with_policy(&cross2(base, candidate), &Real::zero(), policy);
    match decided(cross, trace)? {
        Ordering::Greater => Ok(Some(0)),
        Ordering::Less => Ok(Some(1)),
        Ordering::Equal => {
            let dot = compare_reals_with_policy(&dot2(base, candidate), &Real::zero(), policy);
            match decided(dot, trace)? {
                Ordering::Greater => Ok(Some(0)),
                Ordering::Less => Ok(Some(1)),
                Ordering::Equal => Ok(None),
            }
        }
    }
}

/// Construct the exact planar determinant `left.x * right.y - left.y * right.x`.
fn cross2(left: &Point2, right: &Point2) -> Real {
    left.x.clone() * &right.y - left.y.clone() * &right.x
}

/// Construct the exact Euclidean dot product of the two coordinate vectors.
fn dot2(left: &Point2, right: &Point2) -> Real {
    left.x.clone() * &right.x + left.y.clone() * &right.y
}

/// Reduce supplied labels with overlap taking priority over touch and disjoint.
///
/// Require nine edge pairs and six vertex locations. A proper crossing,
/// common edge interval or inside vertex suffices for overlap. Two distinct
/// boundary points also suffice by convexity. Without a proper crossing,
/// the vertices of a positive-area intersection are input vertices. A
/// segment-only intersection of two proper triangles lies on both boundaries.
///
/// A shared vertex occurs in both location arrays, so count it once.
/// An OnEdge vertex lies strictly between the opposite edge endpoints.
/// If either triangle is degenerate, repeated vertices need not be distinct.
/// In that case use only the crossing, interval and inside witnesses above.
/// This reduction trusts the supplied labels and their common projection.
pub fn derive_coplanar_triangle_relation(
    edge_intersections: &[Option<SegmentIntersection>; 9],
    right_vertices_in_left: [Option<TriangleLocation>; 3],
    left_vertices_in_right: [Option<TriangleLocation>; 3],
) -> Result<CoplanarTriangleRelation, CoplanarTriangleValidationError> {
    let mut saw_touch = false;
    let mut saw_overlap = false;
    for edge in edge_intersections {
        let relation = edge.ok_or(CoplanarTriangleValidationError::MissingEdgeIntersections)?;
        saw_overlap |=
            relation.is_proper_crossing() || relation.is_collinear_overlap_or_identical();
        saw_touch |= relation.is_endpoint_touch();
    }
    let mut boundary_points = 0;
    let mut degenerate = false;
    for (i, location) in right_vertices_in_left
        .into_iter()
        .chain(left_vertices_in_right)
        .enumerate()
    {
        match location.ok_or(CoplanarTriangleValidationError::MissingVertexLocations)? {
            TriangleLocation::Inside => saw_overlap = true,
            TriangleLocation::OnEdge => boundary_points += 1,
            TriangleLocation::OnVertex if i < 3 => boundary_points += 1,
            TriangleLocation::OnVertex => saw_touch = true,
            TriangleLocation::Degenerate => degenerate = true,
            TriangleLocation::Outside => {}
        }
    }
    saw_touch |= boundary_points != 0;
    saw_overlap |= !degenerate && boundary_points >= 2;
    Ok(if saw_overlap {
        CoplanarTriangleRelation::Overlapping
    } else if saw_touch {
        CoplanarTriangleRelation::Touching
    } else {
        CoplanarTriangleRelation::Disjoint
    })
}

/// Check all three indices against the point count, allowing repeated indices.
fn indices_in_range(points: &[Point3], indices: [usize; 3]) -> bool {
    indices.iter().all(|&index| index < points.len())
}

/// Borrow directed edges 0→1, 1→2, and 2→0 in report traversal order.
pub(super) fn triangle_edges2(tri: &[Point2; 3]) -> [[&Point2; 2]; 3] {
    [[&tri[0], &tri[1]], [&tri[1], &tri[2]], [&tri[2], &tri[0]]]
}

/// Evaluate every query in source order, including after an unresolved
/// query. The caller joins both arrays before publishing any vertex facts.
fn classify_vertices_in_triangle(
    triangle: &[Point2; 3],
    query: &[Point2; 3],
    policy: PredicatePolicy,
) -> [PredicateOutcome<TriangleLocation>; 3] {
    query.each_ref().map(|q| {
        classify_point_triangle_with_policy(&triangle[0], &triangle[1], &triangle[2], q, policy)
    })
}

/// Preserve the original child request separately from decided prefix facts.
fn unresolved_contact(unknown: UnknownDecision) -> CoplanarTriangleRelation {
    CoplanarTriangleRelation::Unknown(PredicateRefinement {
        needed: unknown.needed,
        stage: unknown.stage,
    })
}

/// Keep the projection, ordered edge prefix and their qualification on
/// incomplete paths. No vertex array is published without its counterpart.
fn incomplete_contact(
    projection: Option<CoplanarProjection>,
    relation: CoplanarTriangleRelation,
    edge_intersections: [Option<SegmentIntersection>; 9],
    trace: DecisionTrace,
) -> CoplanarTriangleClassification {
    CoplanarTriangleClassification {
        projection,
        relation,
        certainty: trace.certainty,
        stage: trace.stage,
        edge_intersections,
        right_vertices_in_left: [None; 3],
        left_vertices_in_right: [None; 3],
    }
}

/// Finite controls for projections, degeneracy receipts, contact reports, and ratios.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::exact_normal_positive;
    use crate::{Real, RefinementNeed};
    use hyperreal::Rational;

    /// Terminal approximation policy used alongside strict controls in this module.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Keep the normalized trigonometric identity control and return a harder zero.
    ///
    /// The returned angle-addition expression supplies unresolved/terminal fixtures;
    /// the original squared-sine/cosine identity is separately asserted normalized.
    fn terminally_unresolved_zero() -> Real {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let original = &sine * &sine + &cosine * &cosine - Real::one();
        // Preserve the original identity as a newly certified proof case.
        assert_eq!(
            original.exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        // A separate angle-addition identity retains the terminal-policy control.
        crate::test_support::terminally_unresolved_zero()
    }

    /// Construct an exact integer-coordinate 3D point for the fixtures.
    fn p3(x: i64, y: i64, z: i64) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    /// Check nondegeneracy in each coordinate plane and a collinear integer triple.
    #[test]
    fn triangle3_degeneracy_uses_projected_orientations() {
        let xy =
            crate::classify_triangle3_degeneracy(&p3(0, 0, 0), &p3(1, 0, 0), &p3(0, 1, 0), APPROX);
        assert_eq!(xy.value(), Some(TriangleDegeneracy::NonDegenerate));

        let xz =
            crate::classify_triangle3_degeneracy(&p3(0, 0, 0), &p3(1, 0, 0), &p3(0, 0, 1), APPROX);
        assert_eq!(xz.value(), Some(TriangleDegeneracy::NonDegenerate));

        let yz =
            crate::classify_triangle3_degeneracy(&p3(0, 0, 0), &p3(0, 1, 0), &p3(0, 0, 1), APPROX);
        assert_eq!(yz.value(), Some(TriangleDegeneracy::NonDegenerate));

        let degenerate =
            crate::classify_triangle3_degeneracy(&p3(0, 0, 0), &p3(1, 1, 1), &p3(2, 2, 2), APPROX);
        assert_eq!(degenerate.value(), Some(TriangleDegeneracy::Degenerate));
    }

    /// Require Exact/Exact nondegeneracy for wide integer projections under both policies.
    #[test]
    fn triangle3_degeneracy_filters_rationals_beyond_word_kernel_exactly() {
        let word = Rational::new(i64::MAX);
        let square = &word * &word;
        let wide = Real::from(&square * &Rational::new(8));
        let zero = Real::zero();
        let a = Point3::new(zero.clone(), zero.clone(), zero.clone());
        let b = Point3::new(wide.clone(), zero.clone(), zero.clone());
        let c = Point3::new(zero.clone(), wide, zero);

        for policy in [PredicatePolicy::STRICT, APPROX] {
            assert_eq!(
                crate::classify_triangle3_degeneracy(&a, &b, &c, policy),
                PredicateOutcome::decided(
                    TriangleDegeneracy::NonDegenerate,
                    Certainty::Exact,
                    Escalation::Exact
                )
            );
        }
    }

    /// Check tiny dyadic filter declines and exact nondegeneracy under both policies.
    #[test]
    fn triangle3_degeneracy_replays_nonzero_underflowed_dyadic_projection() {
        let denominator = Rational::new(2)
            .powi(2048.into())
            .expect("the test power fits the exact eager budget");
        let tiny = Real::new(Rational::one() / denominator);
        let zero = Real::zero();
        let one = Real::one();
        let a = Point3::new(zero.clone(), zero.clone(), zero.clone());
        let b = Point3::new(one, zero.clone(), zero.clone());
        let c = Point3::new(zero.clone(), tiny, zero);
        let xy = ([&a.x, &a.y], [&b.x, &b.y], [&c.x, &c.y]);

        assert_eq!(
            super::super::orient::orient2d_certified_real_filter(xy.0, xy.1, xy.2),
            None
        );
        assert_eq!(
            super::super::orient::orient2d_exact_word_filter(xy.0, xy.1, xy.2),
            None
        );
        assert_eq!(
            super::super::orient::orient2d_certified_rational_filter(xy.0, xy.1, xy.2),
            None
        );
        for policy in [PredicatePolicy::STRICT, APPROX] {
            assert_eq!(
                classify_triangle3_degeneracy_with_policy(&a, &b, &c, policy),
                PredicateOutcome::decided(
                    TriangleDegeneracy::NonDegenerate,
                    Certainty::Exact,
                    Escalation::Exact,
                )
            );
        }
    }

    /// Check wide collinearity and the exact-zero versus nonzero slot bookkeeping.
    #[test]
    fn triangle3_degeneracy_covers_exact_boundary_and_projection_bookkeeping() {
        let word = Rational::new(i64::MAX);
        let square = &word * &word;
        let wide = &square * &Rational::new(8);
        let two_wide = &wide * &Rational::new(2);
        let four_wide = &wide * &Rational::new(4);
        let zero = Real::zero();
        let a = Point3::new(zero.clone(), zero.clone(), zero.clone());
        let b = Point3::new(
            Real::from(wide.clone()),
            Real::from(two_wide.clone()),
            zero.clone(),
        );
        let c = Point3::new(Real::from(two_wide), Real::from(four_wide), zero);

        assert_eq!(
            classify_triangle3_degeneracy_with_policy(&a, &b, &c, PredicatePolicy::STRICT).value(),
            Some(TriangleDegeneracy::Degenerate)
        );

        let mut slot = None;
        assert_eq!(record_exact_projection_sign(Sign::Zero, &mut slot), None);
        assert_eq!(slot, Some(Sign::Zero));
        assert_eq!(
            record_exact_projection_sign(Sign::Positive, &mut slot),
            Some(TriangleDegeneracy::NonDegenerate)
        );
    }

    /// Either vertex array can fail. Keep the earliest refusal and the
    /// weakest decided receipt even when later vertex facts are withheld.
    #[test]
    fn coplanar_completion_preserves_unknown_vertex_classifications_and_all_stage_ranks() {
        let outside = PredicateOutcome::decided(
            TriangleLocation::Outside,
            Certainty::Exact,
            Escalation::Exact,
        );
        let approx = PredicateOutcome::decided(
            TriangleLocation::Outside,
            Certainty::Approximate,
            Escalation::Refined,
        );
        let first =
            PredicateOutcome::unknown(crate::RefinementNeed::RealRefinement, Escalation::Undecided);
        let later =
            PredicateOutcome::unknown(crate::RefinementNeed::Unsupported, Escalation::Undecided);
        for (right, left) in [
            ([first, outside, outside], [outside, outside, approx]),
            ([outside; 3], [outside, first, approx]),
            ([first, outside, outside], [outside, later, approx]),
        ] {
            let report = finish_coplanar_triangle_classification(
                CoplanarProjection::Xy,
                [Some(SegmentIntersection::Disjoint); 9],
                right,
                left,
                DecisionTrace::default(),
            );
            assert_eq!(
                report.relation,
                CoplanarTriangleRelation::Unknown(crate::PredicateRefinement {
                    needed: RefinementNeed::RealRefinement,
                    stage: Escalation::Undecided
                })
            );
            assert_eq!(
                (report.certainty, report.stage),
                (Certainty::Approximate, Escalation::Refined)
            );
            assert_eq!(report.right_vertices_in_left, [None; 3]);
            assert_eq!(report.left_vertices_in_right, [None; 3]);
            assert_eq!(report.validate(), Ok(()));
        }

        assert_eq!(
            crate::predicates::decision::stage_rank(Escalation::Structural),
            0
        );
        assert_eq!(
            crate::predicates::decision::stage_rank(Escalation::Filter),
            1
        );
        assert_eq!(
            crate::predicates::decision::stage_rank(Escalation::Exact),
            2
        );
        assert_eq!(
            crate::predicates::decision::stage_rank(Escalation::Refined),
            3
        );
        assert_eq!(
            crate::predicates::decision::stage_rank(Escalation::Undecided),
            4
        );
        assert_eq!(
            max_certainty(Certainty::Exact, Certainty::Filtered),
            Certainty::Filtered
        );
    }

    /// Require strict uncertainty and an approximate degeneracy receipt for symbolic zero.
    #[test]
    fn triangle3_degeneracy_preserves_terminal_approximation_evidence() {
        let terminal_zero = terminally_unresolved_zero();
        let a = p3(0, 0, 0);
        let b = p3(1, 1, 0);
        let c = Point3::new(Real::from(2), Real::from(2) + terminal_zero, Real::zero());

        assert!(matches!(
            crate::classify_triangle3_degeneracy(&a, &b, &c, PredicatePolicy::STRICT),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            crate::classify_triangle3_degeneracy(&a, &b, &c, APPROX),
            PredicateOutcome::Decided {
                value: TriangleDegeneracy::Degenerate,
                certainty: Certainty::Approximate,
                ..
            }
        ));
    }

    /// With a proper left triangle, a collapsed right edge at a corner
    /// touches. Reversing the left base gives an identical edge with a
    /// common interval even when the right triangle has no area.
    #[test]
    fn projected_edge_identity_requires_the_whole_left_edge() {
        let points = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
        let left = [0, 1, 2];
        for policy in [PredicatePolicy::STRICT, APPROX] {
            for (right, edge, relation) in [
                (
                    [0, 0, 0],
                    SegmentIntersection::EndpointTouch,
                    CoplanarTriangleRelation::Touching,
                ),
                (
                    [1, 0, 0],
                    SegmentIntersection::Identical,
                    CoplanarTriangleRelation::Overlapping,
                ),
            ] {
                let report =
                    crate::classify_coplanar_triangles(&points, left, right, policy).unwrap();
                assert!(matches!(
                    report.certainty,
                    Certainty::Exact | Certainty::Filtered
                ));
                assert_eq!(report.edge_intersections[0], Some(edge));
                assert_eq!(report.relation, relation);
                report
                    .validate_against_sources(&points, left, right, policy)
                    .unwrap();
            }
        }
    }

    /// Check three planar contact labels, their replay, and rejection of changed sources.
    #[test]
    fn coplanar_triangle_classifier_distinguishes_disjoint_touching_and_overlap() {
        let disjoint_points = [
            p3(0, 0, 0),
            p3(4, 0, 0),
            p3(0, 4, 0),
            p3(5, 5, 0),
            p3(7, 5, 0),
            p3(5, 7, 0),
        ];
        let touching_points = [
            p3(0, 0, 0),
            p3(4, 0, 0),
            p3(0, 4, 0),
            p3(4, 0, 0),
            p3(6, 0, 0),
            p3(4, 2, 0),
        ];
        let overlapping_points = [
            p3(0, 0, 0),
            p3(4, 0, 0),
            p3(0, 4, 0),
            p3(1, 1, 0),
            p3(5, 1, 0),
            p3(1, 5, 0),
        ];

        let disjoint =
            crate::classify_coplanar_triangles(&disjoint_points, [0, 1, 2], [3, 4, 5], APPROX)
                .unwrap();
        let touching =
            crate::classify_coplanar_triangles(&touching_points, [0, 1, 2], [3, 4, 5], APPROX)
                .unwrap();
        let overlapping =
            crate::classify_coplanar_triangles(&overlapping_points, [0, 1, 2], [3, 4, 5], APPROX)
                .unwrap();

        assert_eq!(disjoint.relation, CoplanarTriangleRelation::Disjoint);
        assert_eq!(touching.relation, CoplanarTriangleRelation::Touching);
        assert_eq!(overlapping.relation, CoplanarTriangleRelation::Overlapping);
        disjoint
            .validate_against_sources(&disjoint_points, [0, 1, 2], [3, 4, 5], APPROX)
            .unwrap();
        touching
            .validate_against_sources(&touching_points, [0, 1, 2], [3, 4, 5], APPROX)
            .unwrap();
        overlapping
            .validate_against_sources(&overlapping_points, [0, 1, 2], [3, 4, 5], APPROX)
            .unwrap();
        assert_eq!(
            disjoint.validate_against_sources(&overlapping_points, [0, 1, 2], [3, 4, 5], APPROX,),
            Err(CoplanarTriangleValidationError::SourceReplayMismatch)
        );
    }

    /// Check exact half parameters from a projected point and projected line crossing.
    #[test]
    fn projected_parameters_preserve_exact_affine_ratios() {
        let start = p3(0, 0, 0);
        let end = p3(4, 0, 0);
        let midpoint = p3(2, 0, 0);
        let half = (Real::from(1) / &Real::from(2)).unwrap();

        assert_eq!(
            crate::projected_segment_parameter3(
                &midpoint,
                &start,
                &end,
                CoplanarProjection::Xy,
                APPROX
            ),
            PredicateOutcome::decided(Ok(half.clone()), Certainty::Exact, Escalation::Structural)
        );

        let crossing = crate::projected_line_parameter3(
            &p3(0, -2, 0),
            &p3(0, 2, 0),
            &p3(-1, 0, 0),
            &p3(1, 0, 0),
            CoplanarProjection::Xy,
            APPROX,
        );
        assert_eq!(
            crossing,
            PredicateOutcome::decided(Ok(half), Certainty::Exact, Escalation::Structural)
        );
    }

    /// Check qualified plane choices, coordinate order, collinearity and index refusal.
    #[test]
    fn projection_helpers_cover_all_coordinate_planes_and_degenerate_cases() {
        let xy = [p3(0, 0, 0), p3(1, 0, 0), p3(0, 1, 0)];
        let xz = [p3(0, 0, 0), p3(1, 0, 0), p3(0, 0, 1)];
        let yz = [p3(0, 0, 0), p3(0, 1, 0), p3(0, 0, 1)];
        let line = [p3(0, 0, 0), p3(1, 1, 1), p3(2, 2, 2)];

        assert_eq!(
            choose_coplanar_projection_with_policy([&xy[0], &xy[1], &xy[2]], APPROX),
            PredicateOutcome::decided(
                Some(CoplanarProjection::Xy),
                Certainty::Exact,
                Escalation::Exact
            )
        );
        assert_eq!(
            choose_coplanar_projection_with_policy([&xz[0], &xz[1], &xz[2]], APPROX),
            PredicateOutcome::decided(
                Some(CoplanarProjection::Xz),
                Certainty::Exact,
                Escalation::Exact
            )
        );
        assert_eq!(
            choose_coplanar_projection_with_policy([&yz[0], &yz[1], &yz[2]], APPROX),
            PredicateOutcome::decided(
                Some(CoplanarProjection::Yz),
                Certainty::Exact,
                Escalation::Exact
            )
        );
        assert_eq!(
            choose_coplanar_projection_with_policy([&line[0], &line[1], &line[2]], APPROX),
            PredicateOutcome::decided(None, Certainty::Exact, Escalation::Exact)
        );

        let point = p3(2, 3, 5);
        assert_eq!(
            project_point3(&point, CoplanarProjection::Xy),
            Point2::new(Real::from(2), Real::from(3))
        );
        assert_eq!(
            project_point3(&point, CoplanarProjection::Xz),
            Point2::new(Real::from(2), Real::from(5))
        );
        assert_eq!(
            project_point3(&point, CoplanarProjection::Yz),
            Point2::new(Real::from(3), Real::from(5))
        );
        assert_eq!(
            project_triangle3([&yz[0], &yz[1], &yz[2]], CoplanarProjection::Yz),
            [
                Point2::new(Real::from(0), Real::from(0)),
                Point2::new(Real::from(1), Real::from(0)),
                Point2::new(Real::from(0), Real::from(1)),
            ]
        );

        let classification = classify_coplanar_triangle_points_with_policy(
            [&line[0], &line[1], &line[2]],
            [&xy[0], &xy[1], &xy[2]],
            APPROX,
        );
        assert_eq!(
            classification.relation,
            CoplanarTriangleRelation::CollinearLeft
        );
        assert_eq!(classification.validate(), Ok(()));

        let indexed = classify_coplanar_triangles_with_policy(&xy, [0, 1, 2], [0, 1, 3], APPROX);
        assert_eq!(
            indexed,
            Err(CoplanarTriangleValidationError::IndexOutOfRange)
        );
    }

    /// Keep strict comparison with a known value after taking the magnitude
    /// of a symbolic clockwise triangle. The angle identity also supplies
    /// a zero and a nearby positive magnitude outside the old strict path.
    #[test]
    fn symbolic_area_magnitudes_remain_usable_in_exact_queries() {
        let magnitude = |height| {
            let ring = [
                p3(0, 0, 0),
                p3(1, 0, 0),
                Point3::new(1.into(), height, 0.into()),
            ];
            projected_polygon_area2_value(&ring, CoplanarProjection::Xy).abs()
        };
        let unit = Real::from(2).powi_i64(-3000).unwrap();
        for (signed, expected) in [
            (-exact_normal_positive(), unit.clone()),
            (crate::test_support::unit_circle_zero(), Real::zero()),
        ] {
            let area = magnitude(signed);
            assert_eq!(area.exact_rational_normal_form(), expected.exact_rational());
            assert!(matches!(
                crate::compare_reals(&area, &expected, PredicatePolicy::STRICT),
                PredicateOutcome::Decided {
                    value: Ordering::Equal,
                    certainty: Certainty::Exact,
                    ..
                }
            ));
        }
        let area = magnitude(crate::test_support::unit_circle_zero() - &unit);
        let [lo, hi] = area.certified_rational_interval(-3072).unwrap();
        let expected = unit.exact_rational().unwrap();
        assert!(Rational::zero() < lo && lo <= expected && expected <= hi);
    }

    /// Exercise signed area, turn ties, axis fallback, parallel lines, and symbolic ratios.
    #[test]
    fn projected_area_turn_and_parameter_helpers_cover_boundary_branches() {
        let clockwise = [p3(0, 0, 0), p3(0, 3, 0), p3(4, 3, 0), p3(4, 0, 0)];
        assert_eq!(
            projected_polygon_area2_sign_with_policy(&clockwise, CoplanarProjection::Xy, APPROX,)
                .value(),
            Some(Sign::Negative)
        );
        assert_eq!(
            projected_polygon_area2_value(&clockwise, CoplanarProjection::Xy),
            Real::from(-24)
        );
        assert_eq!(
            projected_polygon_area2_value(&clockwise, CoplanarProjection::Xy).abs(),
            Real::from(24)
        );
        assert_eq!(
            projected_polygon_area2_value(&[], CoplanarProjection::Xy),
            Real::from(0)
        );

        let base = Point2::new(Real::from(1), Real::from(0));
        let up = Point2::new(Real::from(0), Real::from(1));
        let down = Point2::new(Real::from(0), Real::from(-1));
        let northeast = Point2::new(Real::from(1), Real::from(1));
        for (left, right, expected) in [
            (&up, &down, Ordering::Less),
            (&down, &up, Ordering::Greater),
            (&northeast, &up, Ordering::Less),
            (&up, &northeast, Ordering::Greater),
            (&up, &up, Ordering::Equal),
            (
                &Point2::new(2.into(), 0.into()),
                &Point2::new((-1).into(), 0.into()),
                Ordering::Less,
            ),
        ] {
            assert_eq!(
                compare_ccw_turns2_with_policy(&base, left, right, APPROX),
                PredicateOutcome::decided(Some(expected), Certainty::Exact, Escalation::Exact),
            );
        }

        let start = p3(0, 0, 0);
        let end = p3(0, 4, 0);
        assert_eq!(
            projected_segment_parameter3_with_policy(
                &p3(0, 2, 0),
                &start,
                &end,
                CoplanarProjection::Xy,
                APPROX,
            ),
            PredicateOutcome::decided(
                Ok((Real::from(1) / Real::from(2)).unwrap()),
                Certainty::Exact,
                Escalation::Structural
            )
        );
        assert_eq!(
            projected_segment_parameter3_with_policy(
                &start,
                &start,
                &start,
                CoplanarProjection::Xy,
                APPROX,
            ),
            PredicateOutcome::decided(
                Err(Problem::DivideByZero),
                Certainty::Exact,
                Escalation::Structural
            )
        );
        assert_eq!(
            projected_line_parameter3_with_policy(
                &p3(0, 0, 0),
                &p3(4, 0, 0),
                &p3(0, 1, 0),
                &p3(4, 1, 0),
                CoplanarProjection::Xy,
                APPROX,
            ),
            PredicateOutcome::decided(
                Err(Problem::DivideByZero),
                Certainty::Exact,
                Escalation::Structural
            )
        );
        assert_eq!(
            point_at_projected_line_crossing3_with_policy(
                &p3(0, 0, 0),
                &p3(4, 0, 0),
                &p3(0, 1, 0),
                &p3(4, 1, 0),
                CoplanarProjection::Xy,
                APPROX,
            ),
            PredicateOutcome::decided(
                Err(Problem::DivideByZero),
                Certainty::Exact,
                Escalation::Structural
            )
        );

        let half = (Real::from(1) / Real::from(2)).unwrap();
        let deep_positive = exact_normal_positive();
        let segment_start = Point3::new(Real::zero(), deep_positive.clone() * &half, Real::zero());
        let segment_end = Point3::new(Real::zero(), -(deep_positive.clone() * &half), Real::zero());
        let parameter = projected_line_parameter3_with_policy(
            &segment_start,
            &segment_end,
            &p3(0, 0, 0),
            &p3(1, 0, 0),
            CoplanarProjection::Xy,
            PredicatePolicy::STRICT,
        )
        .value()
        .expect("strict decision")
        .expect("the exact-normal projected denominator should construct a parameter");
        assert_eq!(
            parameter.exact_rational_normal_form(),
            half.exact_rational()
        );
        let crossing = point_at_projected_line_crossing3_with_policy(
            &segment_start,
            &segment_end,
            &p3(0, 0, 0),
            &p3(1, 0, 0),
            CoplanarProjection::Xy,
            PredicatePolicy::STRICT,
        )
        .value()
        .expect("strict decision")
        .expect("the certified parameter should construct the projected crossing");
        assert_eq!(
            crate::compare_reals(&crossing.y, &Real::zero(), PredicatePolicy::STRICT).value(),
            Some(core::cmp::Ordering::Equal)
        );

        let unresolved = terminally_unresolved_zero();
        assert_eq!(
            projected_line_parameter3_with_policy(
                &Point3::new(Real::zero(), unresolved.clone(), Real::zero()),
                &Point3::new(Real::zero(), -unresolved, Real::zero()),
                &p3(0, 0, 0),
                &p3(1, 0, 0),
                CoplanarProjection::Xy,
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::unknown(crate::RefinementNeed::RealRefinement, Escalation::Undecided)
        );
    }

    /// Require Unknown with an XY projection for unresolved strict contact.
    ///
    /// The assertions validate the report shape, not the retained edge-prefix content.
    #[test]
    fn strict_coplanar_composition_keeps_unresolved_edge_evidence() {
        let left = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
        let right = [
            Point3::new(Real::from(1), terminally_unresolved_zero(), Real::from(0)),
            p3(5, 1, 0),
            p3(1, 5, 0),
        ];
        let report = classify_coplanar_triangle_points_with_policy(
            [&left[0], &left[1], &left[2]],
            [&right[0], &right[1], &right[2]],
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            report.relation,
            CoplanarTriangleRelation::Unknown(crate::PredicateRefinement {
                needed: RefinementNeed::RealRefinement,
                stage: Escalation::Undecided
            })
        );
        assert_eq!(report.projection, Some(CoplanarProjection::Xy));
        assert_eq!(report.validate(), Ok(()));
    }

    /// Check rational and translated symbolic nondegeneracy controls.
    ///
    /// These value assertions do not count dispatches or prove a particular stage ran.
    #[test]
    fn triangle3_degeneracy_exercises_each_exact_representation_stage() {
        let third = Real::new(Rational::fraction(1, 3).unwrap());
        let fifth = Real::new(Rational::fraction(1, 5).unwrap());
        let word_a = Point3::new(Real::zero(), Real::zero(), Real::zero());
        let word_b = Point3::new(third.clone(), Real::zero(), Real::zero());
        let word_c = Point3::new(Real::zero(), fifth, Real::zero());
        assert_eq!(
            classify_triangle3_degeneracy_with_policy(
                &word_a,
                &word_b,
                &word_c,
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(TriangleDegeneracy::NonDegenerate)
        );

        let word_late_b = Point3::new(third.clone(), Real::zero(), third.clone());
        let word_late_c = Point3::new(&third + &third, Real::zero(), Real::one());
        assert_eq!(
            classify_triangle3_degeneracy_with_policy(
                &word_a,
                &word_late_b,
                &word_late_c,
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(TriangleDegeneracy::NonDegenerate)
        );

        let limb = Rational::new(i64::MAX);
        let limb = Real::from(&limb * &limb * Rational::new(8));
        let wide_b = Point3::new(limb.clone(), Real::zero(), Real::zero());
        let wide_c = Point3::new(Real::zero(), limb, Real::zero());
        assert_eq!(
            classify_triangle3_degeneracy_with_policy(
                &word_a,
                &wide_b,
                &wide_c,
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(TriangleDegeneracy::NonDegenerate)
        );

        let pi = Real::pi();
        let symbolic_a = Point3::new(pi.clone(), Real::zero(), Real::zero());
        let symbolic_b = Point3::new(&pi + Real::one(), Real::zero(), Real::zero());
        let symbolic_c = Point3::new(pi, Real::one(), Real::zero());
        assert!(matches!(
            classify_triangle3_degeneracy_with_policy(
                &symbolic_a,
                &symbolic_b,
                &symbolic_c,
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Decided {
                value: TriangleDegeneracy::NonDegenerate,
                ..
            }
        ));
    }
}
