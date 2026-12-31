//! Supporting-plane and edge composition for closed 3D triangle pairs.
//!
//! Classify degeneracy, test both triangles against the opposite supporting
//! plane, then resolve coplanar pairs in projection or test all six edges.
//! Previously classified endpoint sides are reused by edge predicates. A
//! coplanar edge needs a further projected intersection query: lying in the
//! supporting plane alone does not establish contact with the triangle.
//!
//! The strict-first outcome and its report carry the same aggregate decision.
//! Ordered vertex sides allow local checks on each edge. Source replay joins
//! the stored and fresh qualifications and forwards an unresolved predicate.
//! Matching facts cannot establish the identity of the original coordinates.

use crate::classify::{
    PlaneSide, PlaneTriangleRelation, SegmentTriangleIntersection, TriangleLocation,
    TriangleTriangleIntersection,
};
use crate::geometry::Point3;
use crate::geometry::plane::{
    OrientedPlane3Evidence, classify_point_oriented_plane_with_evidence_and_policy,
    oriented_plane3_evidence,
};
use crate::predicate::{Certainty, Escalation, PredicateOutcome, PredicatePolicy, RefinementNeed};
use crate::predicates::coplanar::{
    CoplanarTriangleClassification, CoplanarTriangleRelation, TriangleDegeneracy,
    choose_coplanar_projection_with_policy, classify_coplanar_triangle_points_with_policy,
    classify_triangle3_degeneracy_with_policy, project_point3, project_triangle3, triangle_edges2,
};
use crate::predicates::decision::{
    DecisionTrace, UnknownDecision, decided, max_certainty, max_stage,
};
use crate::predicates::segment::classify_segment_intersection_with_policy;
use crate::predicates::triangle::{
    classify_point_triangle_with_policy,
    classify_segment_triangle3_intersection_with_preclassified_sides,
};
use crate::resolve::resolve_composite_policy;

/// Finite contact of a directed source edge with the opposite closed triangle.
///
/// A segment in the supporting plane requires a separate projected contact
/// test. The last two variants retain that test's answer. Qualification
/// belongs to the enclosing triangle-pair outcome.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TriangleEdgeContact {
    /// A segment outside the coplanar branch missed the triangle.
    Disjoint,
    /// An interior point of the segment crossed the triangle interior.
    Proper,
    /// A noncoplanar segment met the triangle at a boundary or endpoint.
    BoundaryTouch,
    /// Both endpoints lay in the supporting plane but the finite sets missed.
    CoplanarDisjoint,
    /// The segment lay in the supporting plane and met the finite triangle.
    /// This includes both a single point and a common interval.
    CoplanarContact,
}

/// Failure of retained report shape, contact reduction or source replay.
/// Local consistency alone establishes no incidence or source identity.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TriangleTriangleValidationError {
    /// The final Degenerate label disagrees with the retained degeneracy labels;
    /// source degeneracy itself is not recomputed by the local check.
    DegeneracyMismatch,
    /// A coplanar relation did not retain a coplanar classifier.
    MissingCoplanarClassification,
    /// A non-coplanar relation retained coplanar classification data.
    UnexpectedCoplanarClassification,
    /// The projection lacks a contact decision, disagrees with the final label, or
    /// fails its own local validation.
    CoplanarRelationMismatch,
    /// The vertex triples disagree with the branch or only one certified
    /// triple claims coplanarity for two nondegenerate triangles.
    PlaneReportMismatch,
    /// The edge branch lacked one or more of the six finite contact labels.
    MissingEdgeReports,
    /// A shortcut that performs no edge tests retained edge facts.
    UnexpectedEdgeReports,
    /// The reported edge branch contradicts its ordered endpoint sides.
    EdgeSideMismatch,
    /// The spatial receipt claims stronger evidence than the projected report.
    InconsistentReceipt,
    /// Retained edge and plane facts derive a different relation.
    RelationMismatch,
    /// Recomputing the classifier from supplied source triangles did not
    /// reproduce this retained report.
    SourceReplayMismatch,
}

/// Contact and the ordered decisions used to establish it.
///
/// Keep the aggregate certainty and stage with the labels. Neither local
/// checks nor replay can identify unique coordinates. Public fields are
/// mutable claims. An extracted edge or side has no separate qualification.
#[derive(Clone, Debug, PartialEq)]
pub struct TriangleTriangleClassification {
    /// Contact label for this pair, including a separate degeneracy exit.
    pub relation: TriangleTriangleIntersection,
    /// Weakest consumed certainty, including a terminal retry.
    pub certainty: Certainty,
    /// Highest stage consumed by this classification.
    pub stage: Escalation,
    /// Left triangle collinearity under the producing policy.
    pub left_degeneracy: TriangleDegeneracy,
    /// Right triangle collinearity under the producing policy.
    pub right_degeneracy: TriangleDegeneracy,
    /// Right vertices against the oriented left plane in input order.
    /// Absent on degeneracy. Map with [PlaneTriangleRelation::from] for the coarse label.
    pub right_vertex_sides: Option<[PlaneSide; 3]>,
    /// Left vertices against the oriented right plane in input order.
    /// Absent on degeneracy. The sign convention is that of [crate::orient3].
    pub left_vertex_sides: Option<[PlaneSide; 3]>,
    /// Finite contacts of left edges 01, 12, 20 with the right triangle.
    /// All slots are absent on degeneracy, plane separation and full coplanarity.
    pub left_edges_against_right: [Option<TriangleEdgeContact>; 3],
    /// Finite contacts of right edges with the left triangle in the same
    /// order. The two arrays are either both complete or both empty.
    pub right_edges_against_left: [Option<TriangleEdgeContact>; 3],
    /// Projected report for pairs with both plane relations Coplanar. This
    /// payload qualifies its planar tests independently of the plane checks.
    pub coplanar: Option<CoplanarTriangleClassification>,
}

impl TriangleTriangleClassification {
    /// Check branch-specific report shape and recompute the contact label.
    ///
    /// Degenerate inputs carry no plane, edge or projected facts. Otherwise
    /// require both triples of vertex sides. Two coplanar labels require a matching
    /// projected report. Strict plane separation skips all edge tests. All
    /// remaining cases require six finite edge contacts, including for a miss.
    /// Check edge branches against the endpoint sides. This structural check
    /// does not prove incidence or verify the producing history.
    pub fn validate(&self) -> Result<(), TriangleTriangleValidationError> {
        use TriangleTriangleValidationError as Error;
        let planes = (self.right_vertex_sides, self.left_vertex_sides);
        let check_no_edges = || {
            if self.edge_report_count() == 0 {
                Ok(())
            } else {
                Err(Error::UnexpectedEdgeReports)
            }
        };
        if self.left_degeneracy == TriangleDegeneracy::Degenerate
            || self.right_degeneracy == TriangleDegeneracy::Degenerate
        {
            if self.relation != TriangleTriangleIntersection::Degenerate {
                return Err(Error::DegeneracyMismatch);
            }
            if self.coplanar.is_some() {
                return Err(Error::UnexpectedCoplanarClassification);
            }
            if planes != (None, None) {
                return Err(Error::PlaneReportMismatch);
            }
            return check_no_edges();
        }
        if self.relation == TriangleTriangleIntersection::Degenerate {
            return Err(Error::DegeneracyMismatch);
        }
        let (Some(right_sides), Some(left_sides)) = planes else {
            return Err(Error::PlaneReportMismatch);
        };
        let right = PlaneTriangleRelation::from(right_sides);
        let left = PlaneTriangleRelation::from(left_sides);
        // Three noncollinear common points determine the same plane in
        // either order. A terminal zero need not give genuine incidence.
        if self.certainty != Certainty::Approximate
            && (right == PlaneTriangleRelation::Coplanar)
                != (left == PlaneTriangleRelation::Coplanar)
        {
            return Err(Error::PlaneReportMismatch);
        }
        if right == PlaneTriangleRelation::Coplanar && left == PlaneTriangleRelation::Coplanar {
            let report = self
                .coplanar
                .as_ref()
                .ok_or(Error::MissingCoplanarClassification)?;
            if relation_from_coplanar(report.relation) != Some(self.relation) {
                return Err(Error::CoplanarRelationMismatch);
            }
            report
                .validate()
                .map_err(|_| Error::CoplanarRelationMismatch)?;
            if self.certainty != max_certainty(self.certainty, report.certainty)
                || self.stage != max_stage(self.stage, report.stage)
            {
                return Err(Error::InconsistentReceipt);
            }
            return check_no_edges();
        }
        if self.coplanar.is_some() {
            return Err(Error::UnexpectedCoplanarClassification);
        }
        if separated_by_plane(right) || separated_by_plane(left) {
            check_no_edges()?;
        } else if self.edge_report_count() != 6 {
            return Err(Error::MissingEdgeReports);
        } else {
            for (sides, edges) in [
                (left_sides, self.left_edges_against_right),
                (right_sides, self.right_edges_against_left),
            ] {
                for ([a, b], edge) in triangle_edge_sides(sides).into_iter().zip(edges) {
                    use TriangleEdgeContact::*;
                    let valid = match (a, b) {
                        (PlaneSide::On, PlaneSide::On) => {
                            matches!(edge, Some(CoplanarDisjoint | CoplanarContact))
                        }
                        (PlaneSide::On, _) | (_, PlaneSide::On) => {
                            matches!(edge, Some(Disjoint | BoundaryTouch))
                        }
                        _ if a == b => edge == Some(Disjoint),
                        _ => matches!(edge, Some(Disjoint | BoundaryTouch | Proper)),
                    };
                    if !valid {
                        return Err(Error::EdgeSideMismatch);
                    }
                }
            }
        }
        if derive_non_coplanar_relation(
            Some(right),
            Some(left),
            self.left_edges_against_right,
            self.right_edges_against_left,
        ) == self.relation
        {
            Ok(())
        } else {
            Err(Error::RelationMismatch)
        }
    }

    /// Validate the report, then recompute from the ordered triangles.
    ///
    /// A fresh refusal retains its hint and stage. Both decisions qualify a
    /// match or mismatch. Compare ordered sides, edge labels, degeneracy and
    /// projected facts independently of which certified proof ran. The same
    /// facts can occur on different triangles. Replay does not authenticate
    /// stored metadata or establish an earlier policy history.
    pub fn validate_against_triangles(
        &self,
        left: [&Point3; 3],
        right: [&Point3; 3],
        policy: PredicatePolicy,
    ) -> PredicateOutcome<Result<(), TriangleTriangleValidationError>> {
        let mut trace = DecisionTrace {
            certainty: self.certainty,
            stage: self.stage,
        };
        if let Some(projected) = &self.coplanar {
            trace.certainty = max_certainty(trace.certainty, projected.certainty);
            trace.stage = max_stage(trace.stage, projected.stage);
        }
        if let Err(error) = self.validate() {
            return PredicateOutcome::decided(Err(error), trace.certainty, trace.stage);
        }
        let replay = match decided(
            classify_triangle_triangle3_points_with_policy(left, right, policy),
            &mut trace,
        ) {
            Ok(report) => report,
            Err(unknown) => return unknown.into_outcome(),
        };
        let same_projection = match (&self.coplanar, &replay.coplanar) {
            (None, None) => true,
            (Some(a), Some(b)) => a.matches_facts(b),
            _ => false,
        };
        let result = if same_projection
            && self.relation == replay.relation
            && self.left_degeneracy == replay.left_degeneracy
            && self.right_degeneracy == replay.right_degeneracy
            && self.right_vertex_sides == replay.right_vertex_sides
            && self.left_vertex_sides == replay.left_vertex_sides
            && self.left_edges_against_right == replay.left_edges_against_right
            && self.right_edges_against_left == replay.right_edges_against_left
        {
            Ok(())
        } else {
            Err(TriangleTriangleValidationError::SourceReplayMismatch)
        };
        PredicateOutcome::decided(result, trace.certainty, trace.stage)
    }

    /// Count present entries across both three-edge arrays, irrespective of relation.
    ///
    /// This is a number from zero through six, not a count of geometric intersections.
    pub fn edge_report_count(&self) -> usize {
        self.left_edges_against_right
            .iter()
            .chain(self.right_edges_against_left.iter())
            .filter(|entry| entry.is_some())
            .count()
    }
}

/// Classify two closed 3D triangles from six borrowed points under `policy`.
///
/// Delegate to [`crate::classify_triangle_triangle3_points`], preserving its
/// aggregate receipt, uncertainty, degeneracy handling, and report limitations.
pub fn classify_triangle_triangle3_with_policy(
    a0: &Point3,
    a1: &Point3,
    a2: &Point3,
    b0: &Point3,
    b1: &Point3,
    b2: &Point3,
    policy: PredicatePolicy,
) -> PredicateOutcome<TriangleTriangleClassification> {
    classify_triangle_triangle3_points_with_policy([a0, a1, a2], [b0, b1, b2], policy)
}

/// Classify two closed 3D triangles with an aggregate policy receipt.
///
/// For `APPROXIMATE_512`, first evaluate the entire composition under `STRICT`.
/// A decided strict result is returned unchanged; only strict uncertainty triggers
/// replay with terminal approximation, whose decided result is conservatively
/// marked Approximate/Refined. Success joins the qualification of all
/// consumed degeneracy, plane, edge and projection queries. No shared
/// work or precision budget is applied across the composition.
///
/// Decide left degeneracy, then right, before handling either degenerate input.
/// A degenerate pair receives a Degenerate report without asserting an intersection
/// of its lower-dimensional remnants. Otherwise classify right against left plane,
/// then left against right plane. Project when both triples are on the
/// opposite plane. Strict separation by either plane skips all edge reports.
/// Remaining cases evaluate left edges then right edges in order 01, 12, 20,
/// reusing endpoint sides. Proper crossing takes priority over boundary contact.
///
/// Child uncertainty exits the current evaluation without publishing partial
/// reports. Preserve unresolved projection, edge and vertex requests from
/// a coplanar report. Ordered plane sides are retained for replay.
pub fn classify_triangle_triangle3_points_with_policy(
    left: [&Point3; 3],
    right: [&Point3; 3],
    policy: PredicatePolicy,
) -> PredicateOutcome<TriangleTriangleClassification> {
    let mut result = resolve_composite_policy(policy, |policy| {
        classify_triangle_triangle3_points_impl(left, right, policy)
    });
    // A retry qualifies the whole pass even if cached proofs now suffice.
    if let PredicateOutcome::Decided {
        value,
        certainty,
        stage,
    } = &mut result
    {
        value.certainty = *certainty;
        value.stage = *stage;
    }
    result
}

/// Evaluate one policy pass without publishing incomplete labels.
fn classify_triangle_triangle3_points_impl(
    left: [&Point3; 3],
    right: [&Point3; 3],
    policy: PredicatePolicy,
) -> PredicateOutcome<TriangleTriangleClassification> {
    match classify_pair(left, right, policy) {
        Ok(report) => {
            let (certainty, stage) = (report.certainty, report.stage);
            PredicateOutcome::decided(report, certainty, stage)
        }
        Err(unknown) => unknown.into_outcome(),
    }
}

/// Check both degeneracies, both plane triples, then projection or all
/// directed edges. Stop on the first refusal in this order.
fn classify_pair(
    left: [&Point3; 3],
    right: [&Point3; 3],
    policy: PredicatePolicy,
) -> Result<TriangleTriangleClassification, UnknownDecision> {
    crate::trace_dispatch!("hyperlimit", "triangle_triangle3", "plane-edge-composition");
    let mut trace = DecisionTrace::default();
    let left_degeneracy = decided(
        classify_triangle3_degeneracy_with_policy(left[0], left[1], left[2], policy),
        &mut trace,
    )?;
    let right_degeneracy = decided(
        classify_triangle3_degeneracy_with_policy(right[0], right[1], right[2], policy),
        &mut trace,
    )?;
    let mut report = TriangleTriangleClassification {
        relation: TriangleTriangleIntersection::Degenerate,
        certainty: trace.certainty,
        stage: trace.stage,
        left_degeneracy,
        right_degeneracy,
        right_vertex_sides: None,
        left_vertex_sides: None,
        left_edges_against_right: [None; 3],
        right_edges_against_left: [None; 3],
        coplanar: None,
    };
    if left_degeneracy == TriangleDegeneracy::Degenerate
        || right_degeneracy == TriangleDegeneracy::Degenerate
    {
        return Ok(report);
    }

    let left_plane = oriented_plane3_evidence(left[0], left[1], left[2]);
    let right_plane = oriented_plane3_evidence(right[0], right[1], right[2]);
    let right_sides =
        classify_triangle_against_plane_evidence(&left_plane, right, policy, &mut trace)?;
    let left_sides =
        classify_triangle_against_plane_evidence(&right_plane, left, policy, &mut trace)?;
    report.right_vertex_sides = Some(right_sides);
    report.left_vertex_sides = Some(left_sides);
    let r = PlaneTriangleRelation::from(right_sides);
    let l = PlaneTriangleRelation::from(left_sides);

    if r == PlaneTriangleRelation::Coplanar && l == PlaneTriangleRelation::Coplanar {
        let projected = classify_coplanar_triangle_points_with_policy(left, right, policy);
        if let CoplanarTriangleRelation::Unknown(request) = projected.relation {
            return Err(UnknownDecision {
                needed: request.needed,
                stage: request.stage,
            });
        }
        report.relation = relation_from_coplanar(projected.relation).ok_or(UnknownDecision {
            needed: RefinementNeed::Unsupported,
            stage: Escalation::Undecided,
        })?;
        trace.certainty = max_certainty(trace.certainty, projected.certainty);
        trace.stage = max_stage(trace.stage, projected.stage);
        report.coplanar = Some(projected);
    } else if separated_by_plane(r) || separated_by_plane(l) {
        report.relation = TriangleTriangleIntersection::Disjoint;
    } else {
        crate::trace_dispatch!(
            "hyperlimit",
            "triangle_triangle3",
            "reuse-plane-sides-for-edges"
        );
        report.left_edges_against_right = classify_triangle_edges_against_triangle(
            left,
            left_sides,
            right,
            right_plane.plane(),
            policy,
            &mut trace,
        )?;
        report.right_edges_against_left = classify_triangle_edges_against_triangle(
            right,
            right_sides,
            left,
            left_plane.plane(),
            policy,
            &mut trace,
        )?;
        report.relation = derive_non_coplanar_relation(
            Some(r),
            Some(l),
            report.left_edges_against_right,
            report.right_edges_against_left,
        );
    }
    report.certainty = trace.certainty;
    report.stage = trace.stage;
    Ok(report)
}

/// Three optional edge labels in directed 01, 12, 20 source-edge order.
type TriangleEdgeReports = [Option<TriangleEdgeContact>; 3];

/// Evaluate edges 01, 12, 20 with corresponding retained endpoint-side pairs.
///
/// After each edge label, resolve any coplanar contact before storing the label.
/// Continue after contact witnesses so success contains all three labels. Unknown
/// aborts with no array. The caller supplies matching endpoint sides and plane.
fn classify_triangle_edges_against_triangle(
    source: [&Point3; 3],
    source_sides: [PlaneSide; 3],
    target: [&Point3; 3],
    target_plane: &crate::geometry::Plane3,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<TriangleEdgeReports, UnknownDecision> {
    let mut reports = [None; 3];
    for (slot, (edge, endpoint_sides)) in triangle_edges(source)
        .into_iter()
        .zip(triangle_edge_sides(source_sides))
        .enumerate()
    {
        reports[slot] = Some(edge_against_triangle(
            edge,
            endpoint_sides,
            target,
            target_plane,
            policy,
            trace,
        )?);
    }
    Ok(reports)
}

/// Use preclassified endpoint sides, resolving a coplanar segment against
/// the finite triangle before testing the next edge. The plane and sides
/// must belong to these inputs. Forward uncertainty from either query.
/// Include both tests in the running decision.
fn edge_against_triangle(
    edge: [&Point3; 2],
    endpoint_sides: [PlaneSide; 2],
    triangle: [&Point3; 3],
    plane: &crate::geometry::Plane3,
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<TriangleEdgeContact, UnknownDecision> {
    let relation = decided(
        classify_segment_triangle3_intersection_with_preclassified_sides(
            edge,
            triangle,
            endpoint_sides,
            plane,
            policy,
        ),
        trace,
    )?;
    Ok(match relation {
        SegmentTriangleIntersection::Disjoint => TriangleEdgeContact::Disjoint,
        SegmentTriangleIntersection::Proper => TriangleEdgeContact::Proper,
        SegmentTriangleIntersection::BoundaryTouch => TriangleEdgeContact::BoundaryTouch,
        SegmentTriangleIntersection::Coplanar => {
            if coplanar_segment_intersects_triangle(edge, triangle, policy, trace)? {
                TriangleEdgeContact::CoplanarContact
            } else {
                TriangleEdgeContact::CoplanarDisjoint
            }
        }
    })
}

/// Classify vertices in order against retained oriented-plane evidence.
///
/// Join the receipts of each decided side. Exit immediately on refusal.
fn classify_triangle_against_plane_evidence(
    plane: &OrientedPlane3Evidence,
    triangle: [&Point3; 3],
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<[PlaneSide; 3], UnknownDecision> {
    let mut sides = [PlaneSide::On; 3];
    for (slot, point) in sides.iter_mut().zip(triangle) {
        *slot = decided(
            classify_point_oriented_plane_with_evidence_and_policy(point, plane, policy),
            trace,
        )?;
    }
    Ok(sides)
}

/// Test contact in projection for a segment assumed to lie in the triangle plane.
///
/// Forward a projection refusal. All-zero turns are unsupported here because
/// the caller already checked nondegeneracy. Test the endpoints in order,
/// returning true for Inside/OnEdge/OnVertex. Otherwise test projected triangle
/// edges 01, 12, 20, returning on the first intersection. Unknown exits at the
/// first undecided query; only all completed misses yield false. Degenerate vertex
/// locations are not contact witnesses. Join the successful decisions without
/// independently checking 3D coplanarity.
fn coplanar_segment_intersects_triangle(
    segment: [&Point3; 2],
    triangle: [&Point3; 3],
    policy: PredicatePolicy,
    trace: &mut DecisionTrace,
) -> Result<bool, UnknownDecision> {
    let Some(projection) = decided(
        choose_coplanar_projection_with_policy(triangle, policy),
        trace,
    )?
    else {
        return Err(UnknownDecision {
            needed: RefinementNeed::Unsupported,
            stage: Escalation::Undecided,
        });
    };
    let segment2 = [
        project_point3(segment[0], projection),
        project_point3(segment[1], projection),
    ];
    let triangle2 = project_triangle3(triangle, projection);

    for endpoint in &segment2 {
        let value = decided(
            classify_point_triangle_with_policy(
                &triangle2[0],
                &triangle2[1],
                &triangle2[2],
                endpoint,
                policy,
            ),
            trace,
        )?;
        if matches!(
            value,
            TriangleLocation::Inside | TriangleLocation::OnEdge | TriangleLocation::OnVertex
        ) {
            return Ok(true);
        }
    }

    for edge in triangle_edges2(&triangle2) {
        let value = decided(
            classify_segment_intersection_with_policy(
                &segment2[0],
                &segment2[1],
                edge[0],
                edge[1],
                policy,
            ),
            trace,
        )?;
        if value.intersects() {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Reduce retained labels without querying their sources or checking completeness.
///
/// A separating plane wins, followed by proper crossing, then boundary
/// contact. A coplanar miss adds no contact. Callers must check which
/// slots should be present before relying on a disjoint conclusion.
fn derive_non_coplanar_relation(
    right_against_left_plane: Option<PlaneTriangleRelation>,
    left_against_right_plane: Option<PlaneTriangleRelation>,
    left_edges_against_right: [Option<TriangleEdgeContact>; 3],
    right_edges_against_left: [Option<TriangleEdgeContact>; 3],
) -> TriangleTriangleIntersection {
    if right_against_left_plane.is_some_and(separated_by_plane)
        || left_against_right_plane.is_some_and(separated_by_plane)
    {
        return TriangleTriangleIntersection::Disjoint;
    }
    let mut saw_boundary = false;
    let mut saw_crossing = false;
    for relation in left_edges_against_right
        .into_iter()
        .chain(right_edges_against_left)
        .flatten()
    {
        match relation {
            TriangleEdgeContact::Disjoint | TriangleEdgeContact::CoplanarDisjoint => {}
            TriangleEdgeContact::BoundaryTouch => saw_boundary = true,
            TriangleEdgeContact::Proper => saw_crossing = true,
            TriangleEdgeContact::CoplanarContact => saw_boundary = true,
        }
    }
    if saw_crossing {
        TriangleTriangleIntersection::NonCoplanarIntersection
    } else if saw_boundary {
        TriangleTriangleIntersection::BoundaryTouch
    } else {
        TriangleTriangleIntersection::Disjoint
    }
}

/// Translate contact labels. Collinearity and unresolved requests give no contact decision.
fn relation_from_coplanar(
    relation: CoplanarTriangleRelation,
) -> Option<TriangleTriangleIntersection> {
    match relation {
        CoplanarTriangleRelation::Disjoint => Some(TriangleTriangleIntersection::CoplanarDisjoint),
        CoplanarTriangleRelation::Touching => Some(TriangleTriangleIntersection::CoplanarTouching),
        CoplanarTriangleRelation::Overlapping => {
            Some(TriangleTriangleIntersection::CoplanarOverlapping)
        }
        CoplanarTriangleRelation::Unknown(_) | CoplanarTriangleRelation::CollinearLeft => None,
    }
}

/// Recognize only wholly Below or Above as strict supporting-plane separation.
fn separated_by_plane(relation: PlaneTriangleRelation) -> bool {
    matches!(
        relation,
        PlaneTriangleRelation::Below | PlaneTriangleRelation::Above
    )
}

/// Borrow directed 3D edges 01, 12, 20 in their classification/report order.
fn triangle_edges(points: [&Point3; 3]) -> [[&Point3; 2]; 3] {
    [
        [points[0], points[1]],
        [points[1], points[2]],
        [points[2], points[0]],
    ]
}

/// Pair vertex-side labels in the same 01, 12, 20 order as the source edges.
fn triangle_edge_sides(sides: [PlaneSide; 3]) -> [[PlaneSide; 2]; 3] {
    [
        [sides[0], sides[1]],
        [sides[1], sides[2]],
        [sides[2], sides[0]],
    ]
}

/// Finite triangle-pair controls for contact labels, retained facts, and uncertainty.
#[cfg(test)]
mod tests {
    use super::*;
    use hyperreal::Real;

    /// Approximation policy used by integer controls and selected helper calls.
    const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

    /// Construct an exact integer-coordinate point for triangle-pair fixtures.
    fn p3(x: i32, y: i32, z: i32) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    /// Assert the normalized trigonometric identity, then obtain a harder symbolic zero.
    ///
    /// The separate angle-addition control keeps strict-uncertainty paths exercised.
    fn terminal_zero() -> Real {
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

    /// Require the integer fixture to complete exactly with matching receipts.
    fn classify(left: [&Point3; 3], right: [&Point3; 3]) -> TriangleTriangleClassification {
        let PredicateOutcome::Decided {
            value,
            certainty: Certainty::Exact,
            stage,
        } = classify_triangle_triangle3_points_with_policy(left, right, APPROX)
        else {
            panic!("integer triangle pair should decide exactly")
        };
        assert_eq!((value.certainty, value.stage), (Certainty::Exact, stage));
        value
    }

    /// Check strict plane separation yields Disjoint with zero edge reports.
    #[test]
    fn triangle_triangle_rejects_plane_separated_pairs() {
        let a = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
        let b = [p3(0, 0, 2), p3(4, 0, 2), p3(0, 4, 2)];
        let report = classify([&a[0], &a[1], &a[2]], [&b[0], &b[1], &b[2]]);

        assert_eq!(report.relation, TriangleTriangleIntersection::Disjoint);
        assert_eq!(
            report.right_vertex_sides.map(PlaneTriangleRelation::from),
            Some(PlaneTriangleRelation::Below)
        );
        assert_eq!(report.edge_report_count(), 0);
        assert_eq!(report.validate(), Ok(()));
    }

    /// Check a transverse pair's crossing label, six edge reports, and source replay.
    #[test]
    fn triangle_triangle_detects_noncoplanar_crossing() {
        let a = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
        let b = [p3(1, 1, -1), p3(1, 1, 1), p3(3, 1, 0)];
        let report = classify([&a[0], &a[1], &a[2]], [&b[0], &b[1], &b[2]]);

        assert_eq!(
            report.relation,
            TriangleTriangleIntersection::NonCoplanarIntersection
        );
        assert!(report.edge_report_count() >= 6);
        assert_eq!(report.validate(), Ok(()));
        assert_eq!(
            report.validate_against_triangles([&a[0], &a[1], &a[2]], [&b[0], &b[1], &b[2]], APPROX),
            PredicateOutcome::decided(Ok(()), Certainty::Exact, Escalation::Exact)
        );
    }

    /// Check a noncoplanar shared-vertex pair yields a locally valid BoundaryTouch.
    #[test]
    fn triangle_triangle_detects_boundary_vertex_touch() {
        let a = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
        let b = [p3(4, 0, 0), p3(4, 0, 3), p3(4, 3, 0)];
        let report = classify([&a[0], &a[1], &a[2]], [&b[0], &b[1], &b[2]]);

        assert_eq!(report.relation, TriangleTriangleIntersection::BoundaryTouch);
        assert_eq!(report.validate(), Ok(()));
    }

    /// Check a planar overlap report and the projected edge traversal order.
    #[test]
    fn triangle_triangle_resolves_coplanar_positive_overlap() {
        let a = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
        let b = [p3(1, 1, 0), p3(5, 1, 0), p3(1, 5, 0)];
        let report = classify([&a[0], &a[1], &a[2]], [&b[0], &b[1], &b[2]]);

        assert_eq!(
            report.relation,
            TriangleTriangleIntersection::CoplanarOverlapping
        );
        assert!(report.coplanar.is_some());
        assert_eq!(report.validate(), Ok(()));

        let projected = project_triangle3(
            [&a[0], &a[1], &a[2]],
            crate::predicates::coplanar::CoplanarProjection::Xy,
        );
        let edges = triangle_edges2(&projected);
        assert_eq!(edges[0], [&projected[0], &projected[1]]);
        assert_eq!(edges[1], [&projected[1], &projected[2]]);
        assert_eq!(edges[2], [&projected[2], &projected[0]]);
    }

    /// Check a collinear input yields a locally valid Degenerate report.
    #[test]
    fn triangle_triangle_reports_degenerate_input() {
        let a = [p3(0, 0, 0), p3(1, 1, 1), p3(2, 2, 2)];
        let b = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
        let report = classify([&a[0], &a[1], &a[2]], [&b[0], &b[1], &b[2]]);

        assert_eq!(report.relation, TriangleTriangleIntersection::Degenerate);
        assert_eq!(report.validate(), Ok(()));
    }

    /// Check separated and shared-vertex planar pairs and their local validation.
    #[test]
    fn triangle_triangle_covers_coplanar_disjoint_and_touching_relations() {
        let a = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
        let disjoint = [p3(10, 10, 0), p3(14, 10, 0), p3(10, 14, 0)];
        let touching = [p3(4, 0, 0), p3(7, 0, 0), p3(4, 3, 0)];

        let report = classify(
            [&a[0], &a[1], &a[2]],
            [&disjoint[0], &disjoint[1], &disjoint[2]],
        );
        assert_eq!(
            report.relation,
            TriangleTriangleIntersection::CoplanarDisjoint
        );
        assert_eq!(report.validate(), Ok(()));

        let report = classify(
            [&a[0], &a[1], &a[2]],
            [&touching[0], &touching[1], &touching[2]],
        );
        assert_eq!(
            report.relation,
            TriangleTriangleIntersection::CoplanarTouching
        );
        assert_eq!(report.validate(), Ok(()));
    }

    /// Check a disjoint pair requires six edge labels despite neither plane separating.
    #[test]
    fn triangle_triangle_can_be_disjoint_without_plane_separation() {
        let horizontal = [p3(-2, 0, 0), p3(2, 0, 0), p3(0, 4, 0)];
        let vertical = [p3(0, 10, -2), p3(0, 10, 2), p3(0, 14, 0)];
        let report = classify(
            [&horizontal[0], &horizontal[1], &horizontal[2]],
            [&vertical[0], &vertical[1], &vertical[2]],
        );

        assert_eq!(report.relation, TriangleTriangleIntersection::Disjoint);
        assert_eq!(report.edge_report_count(), 6);
        assert!(
            !report
                .right_vertex_sides
                .map(PlaneTriangleRelation::from)
                .is_some_and(separated_by_plane)
        );
        assert!(
            !report
                .left_vertex_sides
                .map(PlaneTriangleRelation::from)
                .is_some_and(separated_by_plane)
        );
        assert_eq!(report.validate(), Ok(()));
    }

    /// Check endpoint contact, edge crossing, a miss, and unsupported degenerate projection.
    #[test]
    fn coplanar_segment_helper_covers_endpoint_edge_and_disjoint_paths() {
        let triangle = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
        let inside = [p3(1, 1, 0), p3(6, 1, 0)];
        let crossing = [p3(-1, 1, 0), p3(5, 1, 0)];
        let outside = [p3(6, 6, 0), p3(8, 6, 0)];

        assert!(matches!(
            coplanar_segment_intersects_triangle(
                [&inside[0], &inside[1]],
                [&triangle[0], &triangle[1], &triangle[2]],
                APPROX,
                &mut DecisionTrace::default(),
            ),
            Ok(true)
        ));
        assert!(matches!(
            coplanar_segment_intersects_triangle(
                [&crossing[0], &crossing[1]],
                [&triangle[0], &triangle[1], &triangle[2]],
                APPROX,
                &mut DecisionTrace::default(),
            ),
            Ok(true)
        ));
        assert!(matches!(
            coplanar_segment_intersects_triangle(
                [&outside[0], &outside[1]],
                [&triangle[0], &triangle[1], &triangle[2]],
                APPROX,
                &mut DecisionTrace::default(),
            ),
            Ok(false)
        ));

        let degenerate = [p3(0, 0, 0), p3(1, 1, 1), p3(2, 2, 2)];
        assert!(matches!(
            coplanar_segment_intersects_triangle(
                [&inside[0], &inside[1]],
                [&degenerate[0], &degenerate[1], &degenerate[2]],
                APPROX,
                &mut DecisionTrace::default(),
            ),
            Err(UnknownDecision {
                needed: RefinementNeed::Unsupported,
                stage: Escalation::Undecided,
            })
        ));
    }

    /// Check all five plane/triangle labels plus strict uncertainty at a symbolic vertex.
    #[test]
    fn plane_triangle_helper_classifies_every_coarse_side_relation() {
        let plane_points = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
        let plane = oriented_plane3_evidence(&plane_points[0], &plane_points[1], &plane_points[2]);
        let cases = [
            (
                [p3(0, 0, 2), p3(1, 0, 2), p3(0, 1, 2)],
                PlaneTriangleRelation::Below,
            ),
            (
                [p3(0, 0, -2), p3(1, 0, -2), p3(0, 1, -2)],
                PlaneTriangleRelation::Above,
            ),
            (
                [p3(0, 0, 0), p3(1, 0, 0), p3(0, 1, 0)],
                PlaneTriangleRelation::Coplanar,
            ),
            (
                [p3(0, 0, -1), p3(1, 0, 1), p3(0, 1, 0)],
                PlaneTriangleRelation::Split,
            ),
            (
                [p3(0, 0, 0), p3(1, 0, 1), p3(0, 1, 1)],
                PlaneTriangleRelation::BoundaryTouch,
            ),
        ];

        for (triangle, expected) in cases {
            let outcome = classify_triangle_against_plane_evidence(
                &plane,
                [&triangle[0], &triangle[1], &triangle[2]],
                APPROX,
                &mut DecisionTrace::default(),
            );
            assert!(matches!(outcome, Ok(sides) if PlaneTriangleRelation::from(sides) == expected));
        }

        let unresolved = [
            Point3::new(Real::from(0), Real::from(0), terminal_zero()),
            p3(1, 0, 1),
            p3(0, 1, 1),
        ];
        assert!(matches!(
            classify_triangle_against_plane_evidence(
                &plane,
                [&unresolved[0], &unresolved[1], &unresolved[2]],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default(),
            ),
            Err(UnknownDecision { .. })
        ));
    }

    /// Check projected-label mapping and selected noncoplanar label-reducer branches.
    ///
    /// These synthetic facts do not establish geometric completeness or source validity.
    #[test]
    fn retained_relation_helpers_cover_all_collapsed_outcomes() {
        assert_eq!(
            relation_from_coplanar(CoplanarTriangleRelation::Disjoint),
            Some(TriangleTriangleIntersection::CoplanarDisjoint)
        );
        assert_eq!(
            relation_from_coplanar(CoplanarTriangleRelation::Touching),
            Some(TriangleTriangleIntersection::CoplanarTouching)
        );
        assert_eq!(
            relation_from_coplanar(CoplanarTriangleRelation::Overlapping),
            Some(TriangleTriangleIntersection::CoplanarOverlapping)
        );
        assert_eq!(
            relation_from_coplanar(CoplanarTriangleRelation::CollinearLeft),
            None
        );
        assert_eq!(
            relation_from_coplanar(CoplanarTriangleRelation::Unknown(
                crate::PredicateRefinement {
                    needed: RefinementNeed::RealRefinement,
                    stage: Escalation::Undecided
                }
            )),
            None
        );

        let none = [None; 3];
        assert_eq!(
            derive_non_coplanar_relation(Some(PlaneTriangleRelation::Above), None, none, none,),
            TriangleTriangleIntersection::Disjoint
        );
        assert_eq!(
            derive_non_coplanar_relation(
                Some(PlaneTriangleRelation::Split),
                Some(PlaneTriangleRelation::Split),
                [Some(TriangleEdgeContact::BoundaryTouch), None, None],
                none,
            ),
            TriangleTriangleIntersection::BoundaryTouch
        );
        assert_eq!(
            derive_non_coplanar_relation(
                None,
                None,
                [Some(TriangleEdgeContact::Proper), None, None],
                [Some(TriangleEdgeContact::CoplanarContact), None, None],
            ),
            TriangleTriangleIntersection::NonCoplanarIntersection
        );
        assert_eq!(
            derive_non_coplanar_relation(None, None, none, none),
            TriangleTriangleIntersection::Disjoint
        );
    }

    /// Check two forged reports fail degeneracy and coplanar-relation consistency.
    #[test]
    fn retained_report_rejects_false_degeneracy_and_unknown_coplanar_relation() {
        let a = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
        let b = [p3(0, 0, 2), p3(4, 0, 2), p3(0, 4, 2)];
        let mut report = classify([&a[0], &a[1], &a[2]], [&b[0], &b[1], &b[2]]);
        report.relation = TriangleTriangleIntersection::Degenerate;
        assert_eq!(
            report.validate(),
            Err(TriangleTriangleValidationError::DegeneracyMismatch)
        );

        let coplanar_b = [p3(1, 1, 0), p3(5, 1, 0), p3(1, 5, 0)];
        let mut report = classify(
            [&a[0], &a[1], &a[2]],
            [&coplanar_b[0], &coplanar_b[1], &coplanar_b[2]],
        );
        report
            .coplanar
            .as_mut()
            .expect("coplanar pair should retain its projected report")
            .relation = CoplanarTriangleRelation::Unknown(crate::PredicateRefinement {
            needed: RefinementNeed::RealRefinement,
            stage: Escalation::Undecided,
        });
        assert_eq!(
            report.validate(),
            Err(TriangleTriangleValidationError::CoplanarRelationMismatch)
        );
    }

    /// Distinguish proved projected separation from unresolved
    /// degeneracy, plane, edge and projected contact decisions.
    ///
    /// The fixtures mostly call internal strict helpers and assert Unknown without
    /// requiring a specific need/stage. One helper call deliberately supplies
    /// inconsistent endpoint sides under APPROX. These controls do not test the
    /// public wrapper's approximate receipt or exhaust all uncertainty paths.
    #[test]
    fn strict_composition_propagates_each_preconstruction_uncertainty_stage() {
        let planar = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
        let uncertain_triangle = [
            p3(0, 0, 0),
            p3(1, 0, 0),
            Point3::new(Real::from(0), terminal_zero(), Real::from(0)),
        ];
        assert!(matches!(
            classify_triangle_triangle3_points_impl(
                [
                    &uncertain_triangle[0],
                    &uncertain_triangle[1],
                    &uncertain_triangle[2]
                ],
                [&planar[0], &planar[1], &planar[2]],
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            classify_triangle_triangle3_points_impl(
                [&planar[0], &planar[1], &planar[2]],
                [
                    &uncertain_triangle[0],
                    &uncertain_triangle[1],
                    &uncertain_triangle[2]
                ],
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        let translated_z = terminal_zero();
        let parallel_unknown = [
            Point3::new(Real::from(0), Real::from(0), translated_z.clone()),
            Point3::new(Real::from(1), Real::from(0), translated_z.clone()),
            Point3::new(Real::from(0), Real::from(1), translated_z),
        ];
        assert_eq!(
            classify_triangle3_degeneracy_with_policy(
                &parallel_unknown[0],
                &parallel_unknown[1],
                &parallel_unknown[2],
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(TriangleDegeneracy::NonDegenerate)
        );
        assert!(matches!(
            classify_triangle_triangle3_points_impl(
                [&planar[0], &planar[1], &planar[2]],
                [
                    &parallel_unknown[0],
                    &parallel_unknown[1],
                    &parallel_unknown[2]
                ],
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        let translated_x = terminal_zero();
        let vertical_unknown = [
            Point3::new(translated_x.clone(), Real::from(0), Real::from(-1)),
            Point3::new(translated_x.clone(), Real::from(1), Real::from(1)),
            Point3::new(translated_x, Real::from(-1), Real::from(1)),
        ];
        assert_eq!(
            classify_triangle3_degeneracy_with_policy(
                &vertical_unknown[0],
                &vertical_unknown[1],
                &vertical_unknown[2],
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(TriangleDegeneracy::NonDegenerate)
        );
        assert!(matches!(
            classify_triangle_triangle3_points_impl(
                [&planar[0], &planar[1], &planar[2]],
                [
                    &vertical_unknown[0],
                    &vertical_unknown[1],
                    &vertical_unknown[2]
                ],
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        let plane = oriented_plane3_evidence(&planar[0], &planar[1], &planar[2]);
        assert!(matches!(
            edge_against_triangle(
                [&p3(0, 0, 1), &p3(1, 0, 1)],
                [PlaneSide::Below, PlaneSide::Above],
                [&planar[0], &planar[1], &planar[2]],
                plane.plane(),
                APPROX,
                &mut DecisionTrace::default(),
            ),
            Err(UnknownDecision { .. })
        ));

        let endpoint_unknown = Point3::new(Real::from(1), terminal_zero(), Real::from(0));
        assert!(matches!(
            coplanar_segment_intersects_triangle(
                [&endpoint_unknown, &p3(6, 1, 0)],
                [&planar[0], &planar[1], &planar[2]],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default(),
            ),
            Err(UnknownDecision { .. })
        ));

        let edge_unknown = terminal_zero();
        let outside_start = Point3::new(edge_unknown.clone(), Real::from(-1), Real::from(0));
        let outside_end = Point3::new(
            &edge_unknown + &Real::from(1),
            Real::from(-1),
            Real::from(0),
        );
        // The first endpoint has undecided side relative to x = 0.
        // Both endpoints lie on y = -1, below the entire triangle.
        let xy = |p: &Point3| crate::geometry::Point2::new(p.x.clone(), p.y.clone());
        assert!(matches!(
            crate::orient2(
                &xy(&planar[2]),
                &xy(&planar[0]),
                &xy(&outside_start),
                PredicatePolicy::STRICT
            ),
            PredicateOutcome::Unknown {
                needed: RefinementNeed::RealRefinement,
                ..
            }
        ));
        let mut trace = DecisionTrace::default();
        for segment in [
            [&outside_start, &outside_end],
            [&outside_end, &outside_start],
        ] {
            assert!(matches!(
                coplanar_segment_intersects_triangle(
                    segment,
                    [&planar[0], &planar[1], &planar[2]],
                    PredicatePolicy::STRICT,
                    &mut trace,
                ),
                Ok(false)
            ));
            assert_ne!(trace.certainty, Certainty::Approximate);
        }

        let shared_shift = terminal_zero();
        let coplanar_unknown = [
            Point3::new(&Real::from(4) + &shared_shift, 0.into(), 0.into()),
            Point3::new(&Real::from(5) + &shared_shift, 0.into(), 0.into()),
            Point3::new(&Real::from(4) + &shared_shift, 1.into(), 0.into()),
        ];
        assert!(matches!(
            classify_triangle_triangle3_points_impl(
                [&planar[0], &planar[1], &planar[2]],
                [
                    &coplanar_unknown[0],
                    &coplanar_unknown[1],
                    &coplanar_unknown[2],
                ],
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));

        let vertex_shift = terminal_zero();
        let tangent_start = Point3::new(
            Real::from(-1),
            &Real::from(1) + &vertex_shift,
            Real::from(0),
        );
        let tangent_end = Point3::new(
            &Real::from(1) + &vertex_shift,
            Real::from(-1),
            Real::from(0),
        );
        assert!(matches!(
            coplanar_segment_intersects_triangle(
                [&tangent_start, &tangent_end],
                [&planar[0], &planar[1], &planar[2]],
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default(),
            ),
            Err(UnknownDecision { .. })
        ));

        let plane = oriented_plane3_evidence(&planar[0], &planar[1], &planar[2]);
        assert!(matches!(
            classify_triangle_edges_against_triangle(
                [&endpoint_unknown, &p3(6, 1, 0), &p3(7, 1, 0)],
                [PlaneSide::On; 3],
                [&planar[0], &planar[1], &planar[2]],
                plane.plane(),
                PredicatePolicy::STRICT,
                &mut DecisionTrace::default(),
            ),
            Err(UnknownDecision { .. })
        ));

        let edge_shift = terminal_zero();
        let vertical_edge_unknown = [
            Point3::new(1.into(), edge_shift.clone(), (-1).into()),
            Point3::new(1.into(), edge_shift.clone(), 1.into()),
            Point3::new(1.into(), &Real::from(1) + &edge_shift, 0.into()),
        ];
        assert_eq!(
            classify_triangle3_degeneracy_with_policy(
                &vertical_edge_unknown[0],
                &vertical_edge_unknown[1],
                &vertical_edge_unknown[2],
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(TriangleDegeneracy::NonDegenerate)
        );
        assert!(matches!(
            classify_triangle_triangle3_points_impl(
                [&planar[0], &planar[1], &planar[2]],
                [
                    &vertical_edge_unknown[0],
                    &vertical_edge_unknown[1],
                    &vertical_edge_unknown[2],
                ],
                PredicatePolicy::STRICT,
            ),
            PredicateOutcome::Unknown { .. }
        ));
    }
}
