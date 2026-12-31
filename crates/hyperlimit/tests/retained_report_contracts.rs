//! Selected structural-validation and source-replay regressions for retained reports.
//!
//! Synthetic ring and coplanar records exercise accepted field shapes and specific
//! error branches; integer triangle fixtures exercise source replay. These tests
//! do not prove that every public-field forgery is rejected, that accepted labels
//! are geometrically true, or that receipts survive report extraction. Each
//! fixture covers a finite set of accepted reports and rejected mutations.

use hyperlimit::{
    Certainty, CoplanarProjection, CoplanarTriangleClassification, CoplanarTriangleRelation,
    CoplanarTriangleValidationError, Escalation, PlaneSide, Point2, Point3, PointSegmentLocation,
    PredicateOutcome, PredicatePolicy, RefinementNeed, RingEvenOddEdgeReport, RingEvenOddReport,
    RingEvenOddValidationError, RingPointLocation, SegmentIntersection, Sign, TriangleDegeneracy,
    TriangleLocation, TrianglePlaneRelation, TrianglePlaneReportValidationError,
    TriangleTriangleIntersection, TriangleTriangleValidationError,
    classify_point_ring_even_odd_report, classify_triangle_against_oriented_plane,
    classify_triangle_triangle3, triangle_plane_relation_from_sides,
};
use hyperreal::Real;

#[path = "support/certified.rs"]
mod receipt;
use receipt::certified;

/// Approximation-permitted policy used by the integer replay fixtures.
///
/// Choosing this policy alone does not establish whether a terminal was consumed;
/// these tests generally assert labels and errors rather than certainty receipts.
const POLICY: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

/// Construct an exact integer-coordinate planar point for ring fixtures.
fn p2(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Construct an exact integer-coordinate spatial point for replay fixtures.
fn p3(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(Real::from(x), Real::from(y), Real::from(z))
}

/// Extract a fixture's decided value, panicking on Unknown and dropping its receipt.
fn decided<T>(outcome: PredicateOutcome<T>) -> T {
    outcome.value().expect("integer predicate should decide")
}

/// Build synthetic off-line metadata with both endpoints at or below query height.
///
/// The index is caller supplied. No source geometry establishes the labels; the
/// record exists to isolate local report-shape and crossing checks.
fn nonstraddling_edge(edge_index: usize) -> RingEvenOddEdgeReport {
    RingEvenOddEdgeReport {
        edge_index,
        segment_location: PointSegmentLocation::OffLine,
        a_above: Some(false),
        b_above: Some(false),
        upward: None,
        orientation: None,
        crosses_right: false,
    }
}

/// Check selected short-ring, complete nonstraddling, and partial boundary reports.
///
/// Mutations exercise edge count/index bounds, missing or unexpected straddle
/// metadata, boundary metadata, crossing counts, and coarse-location mismatch.
/// A real square report is replayed against a changed query to require mismatch.
/// This is not exhaustive validation of source geometry, index uniqueness/order,
/// or every accepted edge-field combination. The changed query must yield
/// an exact mismatch under the terminal-enabled policy.
#[test]
fn ring_reports_validate_boundary_parity_and_each_edge_shape() {
    let short = RingEvenOddReport {
        location: RingPointLocation::Outside,
        edge_count: 2,
        crossing_count: 0,
        boundary_edge: None,
        edges: Vec::new(),
    };
    assert_eq!(short.validate(), Ok(()));

    let mut forged = short.clone();
    forged.edges.push(nonstraddling_edge(0));
    assert_eq!(
        forged.validate(),
        Err(RingEvenOddValidationError::EdgeCountMismatch)
    );
    let mut forged = short;
    forged.location = RingPointLocation::Inside;
    assert_eq!(
        forged.validate(),
        Err(RingEvenOddValidationError::LocationMismatch)
    );

    let outside = RingEvenOddReport {
        location: RingPointLocation::Outside,
        edge_count: 3,
        crossing_count: 0,
        boundary_edge: None,
        edges: (0..3).map(nonstraddling_edge).collect(),
    };
    assert_eq!(outside.validate(), Ok(()));

    let boundary_edge = RingEvenOddEdgeReport {
        edge_index: 0,
        segment_location: PointSegmentLocation::OnEndpoint,
        a_above: None,
        b_above: None,
        upward: None,
        orientation: None,
        crosses_right: false,
    };
    let boundary = RingEvenOddReport {
        location: RingPointLocation::Boundary,
        edge_count: 3,
        crossing_count: 0,
        boundary_edge: Some(0),
        edges: vec![boundary_edge.clone()],
    };
    assert_eq!(boundary.validate(), Ok(()));

    let mut forged = boundary.clone();
    forged.edges[0].upward = Some(true);
    assert_eq!(
        forged.validate(),
        Err(RingEvenOddValidationError::BoundaryMismatch)
    );

    let mut forged = outside.clone();
    forged.edges[0].a_above = None;
    assert_eq!(
        forged.validate(),
        Err(RingEvenOddValidationError::MissingStraddleFacts)
    );

    let mut forged = outside.clone();
    forged.edges[0].orientation = Some(Sign::Positive);
    assert_eq!(
        forged.validate(),
        Err(RingEvenOddValidationError::UnexpectedStraddleFacts)
    );

    let mut straddling = nonstraddling_edge(0);
    straddling.b_above = Some(true);
    let mut forged = outside.clone();
    forged.edges[0] = straddling.clone();
    assert_eq!(
        forged.validate(),
        Err(RingEvenOddValidationError::MissingStraddleFacts)
    );

    straddling.upward = Some(true);
    straddling.orientation = Some(Sign::Positive);
    straddling.crosses_right = false;
    let mut forged = outside.clone();
    forged.edges[0] = straddling;
    assert_eq!(
        forged.validate(),
        Err(RingEvenOddValidationError::CrossingMismatch)
    );

    let mut forged = outside.clone();
    forged.edges[0].edge_index = 3;
    assert_eq!(
        forged.validate(),
        Err(RingEvenOddValidationError::EdgeCountMismatch)
    );
    let mut forged = outside.clone();
    forged.boundary_edge = Some(0);
    assert_eq!(
        forged.validate(),
        Err(RingEvenOddValidationError::BoundaryMismatch)
    );
    let mut forged = outside.clone();
    forged.crossing_count = 1;
    assert_eq!(
        forged.validate(),
        Err(RingEvenOddValidationError::CrossingMismatch)
    );
    let mut forged = outside;
    forged.location = RingPointLocation::Inside;
    assert_eq!(
        forged.validate(),
        Err(RingEvenOddValidationError::LocationMismatch)
    );

    let square = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
    let actual = decided(classify_point_ring_even_odd_report(
        &square,
        &p2(2, 2),
        POLICY,
    ));
    assert_eq!(
        actual.replay(hyperlimit::RingView::direct(&square), &p2(5, 2), POLICY),
        PredicateOutcome::decided(
            Err(RingEvenOddValidationError::SourceReplayMismatch),
            hyperlimit::Certainty::Exact,
            hyperlimit::Escalation::Exact
        )
    );
}

/// Check fact-free Unknown, partial projected Unknown, and complete Disjoint shapes.
///
/// Selected mutations require projection/fact completeness and relation errors.
/// Indexed replay also rejects an out-of-range vertex. Synthetic accepted labels
/// have no geometric sources here; this does not check projection validity, all
/// Unknown field shapes, or successful coplanar source replay.
#[test]
fn coplanar_reports_validate_projection_completeness_and_derived_relation() {
    let projectionless = CoplanarTriangleClassification {
        projection: None,
        relation: CoplanarTriangleRelation::Unknown(hyperlimit::PredicateRefinement {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        }),
        certainty: hyperlimit::Certainty::Exact,
        stage: hyperlimit::Escalation::Structural,
        edge_intersections: [None; 9],
        right_vertices_in_left: [None; 3],
        left_vertices_in_right: [None; 3],
    };
    assert_eq!(projectionless.validate(), Ok(()));

    let mut forged = projectionless.clone();
    forged.edge_intersections[0] = Some(SegmentIntersection::Disjoint);
    assert_eq!(
        forged.validate(),
        Err(CoplanarTriangleValidationError::ProjectionlessReportHasFacts)
    );
    let mut forged = projectionless.clone();
    forged.relation = CoplanarTriangleRelation::Disjoint;
    assert_eq!(
        forged.validate(),
        Err(CoplanarTriangleValidationError::DecidedRelationWithoutProjection)
    );

    let partial_unknown = CoplanarTriangleClassification {
        projection: Some(CoplanarProjection::Xy),
        edge_intersections: core::array::from_fn(|i| {
            (i == 0).then_some(SegmentIntersection::Disjoint)
        }),
        ..projectionless.clone()
    };
    assert_eq!(partial_unknown.validate(), Ok(()));

    for count in 0..=9 {
        let mut prefix = partial_unknown.clone();
        prefix.edge_intersections =
            core::array::from_fn(|i| (i < count).then_some(SegmentIntersection::Disjoint));
        assert_eq!(prefix.validate(), Ok(()));
        for gap in 0..count.saturating_sub(1) {
            let mut forged = prefix.clone();
            forged.edge_intersections[gap] = None;
            assert_eq!(
                forged.validate(),
                Err(CoplanarTriangleValidationError::InvalidPartialFacts)
            );
        }
        prefix.left_vertices_in_right[0] = Some(TriangleLocation::Inside);
        assert_eq!(
            prefix.validate(),
            Err(CoplanarTriangleValidationError::InvalidPartialFacts)
        );
    }
    let mut forged = partial_unknown.clone();
    forged.relation = CoplanarTriangleRelation::CollinearLeft;
    assert_eq!(
        forged.validate(),
        Err(CoplanarTriangleValidationError::UnexpectedProjection)
    );

    let complete = CoplanarTriangleClassification {
        projection: Some(CoplanarProjection::Xy),
        relation: CoplanarTriangleRelation::Disjoint,
        edge_intersections: [Some(SegmentIntersection::Disjoint); 9],
        certainty: hyperlimit::Certainty::Exact,
        stage: hyperlimit::Escalation::Exact,
        right_vertices_in_left: [Some(TriangleLocation::Outside); 3],
        left_vertices_in_right: [Some(TriangleLocation::Outside); 3],
    };
    assert_eq!(complete.validate(), Ok(()));

    let mut forged = complete.clone();
    forged.edge_intersections[8] = None;
    assert_eq!(
        forged.validate(),
        Err(CoplanarTriangleValidationError::MissingEdgeIntersections)
    );
    let mut forged = complete.clone();
    forged.right_vertices_in_left[0] = None;
    assert_eq!(
        forged.validate(),
        Err(CoplanarTriangleValidationError::MissingVertexLocations)
    );
    let mut forged = complete.clone();
    forged.relation = CoplanarTriangleRelation::Touching;
    assert_eq!(
        forged.validate(),
        Err(CoplanarTriangleValidationError::RelationMismatch)
    );

    let points = [p3(0, 0, 0), p3(1, 0, 0), p3(0, 1, 0)];
    assert_eq!(
        projectionless.validate_against_sources(&points, [0, 1, 2], [0, 1, 3], POLICY),
        Err(CoplanarTriangleValidationError::IndexOutOfRange)
    );
}

/// The triangles lie on opposite sides of their common reversed edge.
/// Check every pair and vertex against its expected incidence, including
/// the same configuration in the two vertical coordinate planes.
#[test]
fn coplanar_shared_edge_is_overlap_without_shared_interior() {
    use CoplanarProjection::{Xy, Xz, Yz};
    use SegmentIntersection::{Disjoint, EndpointTouch, Identical};
    use hyperlimit::{
        Certainty, Escalation, classify_coplanar_triangles, derive_coplanar_triangle_relation,
    };
    let expected_edges = [
        Identical,
        EndpointTouch,
        EndpointTouch,
        EndpointTouch,
        Disjoint,
        EndpointTouch,
        EndpointTouch,
        EndpointTouch,
        Disjoint,
    ]
    .map(Some);
    let vertices = [
        TriangleLocation::OnVertex,
        TriangleLocation::OnVertex,
        TriangleLocation::Outside,
    ]
    .map(Some);
    for projection in [Xy, Xz, Yz] {
        let points =
            [(0, 0), (4, 0), (0, 4), (4, 0), (0, 0), (0, -4)].map(|(u, v)| match projection {
                Xy => p3(u, v, 0),
                Xz => p3(u, 0, v),
                Yz => p3(0, u, v),
            });
        for policy in [PredicatePolicy::STRICT, POLICY] {
            let (l, r) = ([0, 1, 2], [3, 4, 5]);
            let report = classify_coplanar_triangles(&points, l, r, policy).unwrap();
            assert_eq!(report.projection, Some(projection));
            assert_eq!(report.relation, CoplanarTriangleRelation::Overlapping);
            assert_eq!(
                (report.certainty, report.stage),
                (Certainty::Exact, Escalation::Exact)
            );
            assert_eq!(report.edge_intersections, expected_edges);
            assert_eq!(report.left_vertices_in_right, vertices);
            assert_eq!(report.right_vertices_in_left, vertices);
            assert_eq!(
                report.validate_against_sources(&points, l, r, policy),
                Ok(())
            );
            let mut forged = report;
            forged.edge_intersections.swap(1, 4);
            assert_eq!(forged.validate(), Ok(()));
            assert_eq!(
                forged.validate_against_sources(&points, l, r, policy),
                Err(CoplanarTriangleValidationError::SourceReplayMismatch)
            );
            assert_eq!(
                classify_coplanar_triangles(&points, [usize::MAX, 1, 2], r, policy),
                Err(CoplanarTriangleValidationError::IndexOutOfRange)
            );
            let line = classify_coplanar_triangles(&points, [0, 1, 0], r, policy).unwrap();
            assert_eq!(line.relation, CoplanarTriangleRelation::CollinearLeft);
            assert_eq!(
                line.validate_against_sources(&points, [0, 1, 0], r, policy),
                Ok(())
            );
        }
    }
    let mut edges = expected_edges;
    edges[8] = None;
    assert_eq!(
        derive_coplanar_triangle_relation(&edges, vertices, vertices),
        Err(CoplanarTriangleValidationError::MissingEdgeIntersections)
    );
    assert_eq!(
        derive_coplanar_triangle_relation(&expected_edges, vertices, [None; 3]),
        Err(CoplanarTriangleValidationError::MissingVertexLocations)
    );
}

/// Check five side-array reductions, borrowed-source replay, and selected failures.
///
/// The reductions cover uniform Above/Below/On, a mixed-side triple, and a missing
/// side. A changed coarse relation fails local validation. Indexed replay rejects
/// an out-of-range query, then the same index after it is filled with a point on
/// the opposite side. Successful indexed replay and exhaustive side combinations
/// are not asserted by this fixture.
#[test]
fn triangle_plane_reports_replay_borrowed_and_indexed_sources() {
    let side = |label| PredicateOutcome::decided(label, Certainty::Exact, Escalation::Exact);
    use PlaneSide::{Above, Below, On};
    for (sides, relation) in [
        ([Above; 3], TrianglePlaneRelation::StrictlyAbove),
        ([Below; 3], TrianglePlaneRelation::StrictlyBelow),
        ([On; 3], TrianglePlaneRelation::Coplanar),
        ([Above, Below, On], TrianglePlaneRelation::Straddling),
    ] {
        assert_eq!(
            triangle_plane_relation_from_sides(sides.map(side)),
            PredicateOutcome::decided(relation, Certainty::Exact, Escalation::Exact)
        );
    }
    assert_eq!(
        triangle_plane_relation_from_sides([
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided),
            side(On),
            side(On)
        ]),
        PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided)
    );

    let plane = [p3(0, 0, 0), p3(1, 0, 0), p3(0, 1, 0)];
    let query = [p3(0, 0, 2), p3(1, 0, 2), p3(0, 1, 2)];
    let report = classify_triangle_against_oriented_plane(
        [&plane[0], &plane[1], &plane[2]],
        [&query[0], &query[1], &query[2]],
        POLICY,
    );
    assert_eq!(
        report.validate_against_triangles(
            [&plane[0], &plane[1], &plane[2]],
            [&query[0], &query[1], &query[2]],
            POLICY,
        ),
        Ok(())
    );

    let mut forged = report.clone();
    let PredicateOutcome::Decided { value, .. } = &mut forged.relation else {
        panic!("integer orientations must decide")
    };
    *value = TrianglePlaneRelation::Coplanar;
    assert_eq!(
        forged.validate(),
        Err(TrianglePlaneReportValidationError::RelationMismatch)
    );

    let mut points = plane.to_vec();
    points.extend(query.clone());
    assert_eq!(
        report.validate_against_sources(&points, [0, 1, 2], [3, 4, 6], POLICY),
        Err(TrianglePlaneReportValidationError::SourceReplayMismatch)
    );
    points.push(p3(0, 0, -2));
    assert_eq!(
        report.validate_against_sources(&points, [0, 1, 2], [3, 4, 6], POLICY),
        Err(TrianglePlaneReportValidationError::SourceReplayMismatch)
    );
}

/// Check selected forged triangle-pair reports against valid integer controls.
///
/// Crossing, coplanar, and degenerate reports first pass local validation; crossing
/// retains six edges and the degenerate pair retains the expected input labels.
/// Mutations exercise degeneracy mismatch, missing edges, inconsistent final
/// relation, and missing/unexpected/mismatched coplanar data. Replay against a
/// separated pair must fail. This does not enumerate all publicly forgeable
/// shapes or certify the validators' completeness.
#[test]
fn triangle_triangle_reports_reject_each_publicly_forgeable_shape() {
    let left = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
    let crossing = [p3(1, 1, -1), p3(1, 1, 1), p3(3, 1, 0)];
    let coplanar = [p3(1, 1, 0), p3(5, 1, 0), p3(1, 5, 0)];
    let degenerate = [p3(0, 0, 0), p3(1, 1, 1), p3(2, 2, 2)];

    let crossing_report = decided(classify_triangle_triangle3(
        &left[0],
        &left[1],
        &left[2],
        &crossing[0],
        &crossing[1],
        &crossing[2],
        POLICY,
    ));
    let coplanar_report = decided(classify_triangle_triangle3(
        &left[0],
        &left[1],
        &left[2],
        &coplanar[0],
        &coplanar[1],
        &coplanar[2],
        POLICY,
    ));
    let degenerate_report = decided(classify_triangle_triangle3(
        &left[0],
        &left[1],
        &left[2],
        &degenerate[0],
        &degenerate[1],
        &degenerate[2],
        POLICY,
    ));

    assert_eq!(crossing_report.edge_report_count(), 6);
    assert_eq!(crossing_report.validate(), Ok(()));
    assert_eq!(coplanar_report.validate(), Ok(()));
    assert_eq!(degenerate_report.validate(), Ok(()));
    assert_eq!(
        degenerate_report.left_degeneracy,
        TriangleDegeneracy::NonDegenerate
    );
    assert_eq!(
        degenerate_report.right_degeneracy,
        TriangleDegeneracy::Degenerate
    );

    let mut extra = degenerate_report.clone();
    extra.right_vertex_sides = crossing_report.right_vertex_sides;
    assert_eq!(
        extra.validate(),
        Err(TriangleTriangleValidationError::PlaneReportMismatch)
    );
    let mut extra = degenerate_report.clone();
    extra.coplanar = coplanar_report.coplanar.clone();
    assert_eq!(
        extra.validate(),
        Err(TriangleTriangleValidationError::UnexpectedCoplanarClassification)
    );
    let mut extra = coplanar_report.clone();
    extra.left_edges_against_right = crossing_report.left_edges_against_right;
    assert_eq!(
        extra.validate(),
        Err(TriangleTriangleValidationError::UnexpectedEdgeReports)
    );
    let mut extra = crossing_report.clone();
    extra.right_vertex_sides = None;
    assert_eq!(
        extra.validate(),
        Err(TriangleTriangleValidationError::PlaneReportMismatch)
    );

    let mut forged = degenerate_report.clone();
    forged.relation = TriangleTriangleIntersection::Disjoint;
    assert_eq!(
        forged.validate(),
        Err(TriangleTriangleValidationError::DegeneracyMismatch)
    );

    let mut forged = crossing_report.clone();
    forged.left_edges_against_right[0] = None;
    assert_eq!(
        forged.validate(),
        Err(TriangleTriangleValidationError::MissingEdgeReports)
    );

    let mut forged = crossing_report.clone();
    forged.relation = TriangleTriangleIntersection::Disjoint;
    assert_eq!(
        forged.validate(),
        Err(TriangleTriangleValidationError::RelationMismatch)
    );

    let mut forged = crossing_report.clone();
    forged.coplanar = coplanar_report.coplanar.clone();
    assert_eq!(
        forged.validate(),
        Err(TriangleTriangleValidationError::UnexpectedCoplanarClassification)
    );

    let mut forged = coplanar_report.clone();
    forged.coplanar = None;
    assert_eq!(
        forged.validate(),
        Err(TriangleTriangleValidationError::MissingCoplanarClassification)
    );

    let mut forged = coplanar_report;
    forged.relation = TriangleTriangleIntersection::CoplanarTouching;
    assert_eq!(
        forged.validate(),
        Err(TriangleTriangleValidationError::CoplanarRelationMismatch)
    );

    let separated = [p3(0, 0, 2), p3(4, 0, 2), p3(0, 4, 2)];
    assert_eq!(
        certified(crossing_report.validate_against_triangles(
            [&left[0], &left[1], &left[2]],
            [&separated[0], &separated[1], &separated[2]],
            POLICY,
        )),
        Err(TriangleTriangleValidationError::SourceReplayMismatch)
    );
}

/// Changing both height flags on a non-straddling edge keeps its local
/// crossing decision intact. The neighboring edges still refer to the
/// same vertices, including the last-to-first pair on a closed walk.
#[test]
fn parity_checks_shared_heights_before_geometric_replay() {
    use hyperlimit::{Certainty, Escalation, RingView};
    let ring = [p2(0, 0), p2(4, 0), p2(4, 4), p2(0, 4)];
    let query = p2(2, 7);
    for policy in [PredicatePolicy::STRICT, POLICY] {
        let report = decided(classify_point_ring_even_odd_report(&ring, &query, policy));
        let reject = |altered: &RingEvenOddReport| {
            let diagnostic = Err(RingEvenOddValidationError::CrossingMismatch);
            assert_eq!(altered.validate(), diagnostic);
            assert_eq!(
                altered.replay(RingView::direct(&ring), &query, policy),
                PredicateOutcome::decided(diagnostic, Certainty::Exact, Escalation::Structural)
            );
        };
        for (first, last) in [(0, 0), (3, 3), (1, 2), (0, 2), (1, 3)] {
            let mut altered = report.clone();
            for edge in &mut altered.edges[first..=last] {
                edge.a_above = Some(true);
                edge.b_above = Some(true);
            }
            reject(&altered);
        }
        // Isolate the wrap comparison. Every interior pair still agrees.
        let mut seam = report.clone();
        let last = seam.edges.last_mut().unwrap();
        last.b_above = Some(true);
        last.upward = Some(true);
        last.orientation = Some(Sign::Negative);
        reject(&seam);

        // A boundary prefix has no closing height flags, but its two
        // preceding edges must agree on their shared vertex.
        let mut prefix = decided(classify_point_ring_even_odd_report(
            &ring,
            &p2(2, 4),
            policy,
        ));
        assert_eq!(prefix.boundary_edge, Some(2));
        assert_eq!(prefix.validate(), Ok(()));
        prefix.edges[0].a_above = Some(true);
        prefix.edges[0].b_above = Some(true);
        reject(&prefix);
    }
}

/// Two perpendicular planes share the x axis. The horizontal triangle
/// occupies `[0,4]` on that line. Move the vertical edge through a gap, a
/// single common endpoint and a shared interval, then exchange the operands.
#[test]
fn coplanar_edges_of_spatial_triangles_replay_finite_contact() {
    use hyperlimit::{
        Certainty, Escalation, TriangleEdgeContact, classify_triangle_triangle3_points,
    };
    let horizontal = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
    for policy in [PredicatePolicy::STRICT, POLICY] {
        for x in [6, 4, 2] {
            let vertical = [p3(x, 0, 0), p3(x + 1, 0, 0), p3(x, 0, 1)];
            for (left, right) in [(&horizontal, &vertical), (&vertical, &horizontal)] {
                let l = left.each_ref();
                let r = right.each_ref();
                let PredicateOutcome::Decided {
                    value: report,
                    certainty: Certainty::Exact,
                    stage: Escalation::Exact,
                } = classify_triangle_triangle3_points(l, r, policy)
                else {
                    panic!("integer edge contacts must certify")
                };
                let (expected, edge) = if x > 4 {
                    (
                        TriangleTriangleIntersection::Disjoint,
                        TriangleEdgeContact::CoplanarDisjoint,
                    )
                } else {
                    (
                        TriangleTriangleIntersection::BoundaryTouch,
                        TriangleEdgeContact::CoplanarContact,
                    )
                };
                assert_eq!(report.relation, expected);
                assert_eq!(report.edge_report_count(), 6);
                assert_eq!(report.left_edges_against_right[0], Some(edge));
                assert_eq!(report.right_edges_against_left[0], Some(edge));
                assert_eq!(report.validate(), Ok(()));
                assert_eq!(
                    certified(report.validate_against_triangles(l, r, policy)),
                    Ok(())
                );
                let mut missing = report.clone();
                missing.left_edges_against_right[0] = None;
                assert_eq!(
                    missing.validate(),
                    Err(TriangleTriangleValidationError::MissingEdgeReports)
                );
                let mut forged = report;
                forged.left_edges_against_right[0] = Some(if x > 4 {
                    TriangleEdgeContact::CoplanarContact
                } else {
                    TriangleEdgeContact::CoplanarDisjoint
                });
                if x > 4 {
                    assert_eq!(
                        forged.validate(),
                        Err(TriangleTriangleValidationError::RelationMismatch)
                    );
                } else {
                    assert_eq!(forged.validate(), Ok(()));
                    assert_eq!(
                        certified(forged.validate_against_triangles(l, r, policy)),
                        Err(TriangleTriangleValidationError::SourceReplayMismatch)
                    );
                }
            }
        }
    }
}

/// Retaining finite coplanar contact must not add predicate calls to
/// the original three forward spatial queries under either policy.
#[cfg(feature = "dispatch-trace")]
#[test]
fn coplanar_edge_reports_preserve_spatial_dispatch() {
    use hyperreal::dispatch_trace as trace;
    let l = [p3(0, 0, 0), p3(4, 0, 0), p3(0, 4, 0)];
    for policy in [PredicatePolicy::STRICT, POLICY] {
        trace::reset();
        trace::with_recording(|| {
            for x in [6, 4, 2] {
                let r = [p3(x, 0, 0), p3(x + 1, 0, 0), p3(x, 0, 1)];
                assert!(matches!(
                    hyperlimit::classify_triangle_triangle3_points(
                        l.each_ref(),
                        r.each_ref(),
                        policy
                    ),
                    PredicateOutcome::Decided {
                        certainty: hyperlimit::Certainty::Exact,
                        ..
                    }
                ));
            }
        });
        let counts = trace::take_trace();
        let expected = [
            ("classify_point_plane", "evidence-exact-product-sum", 12),
            ("classify_point_plane", "real-dot", 12),
            ("compare_reals", "exact-rational", 47),
            ("decide_real_sign", "known-sign", 12),
            ("orient2d", "certified-real-det2-filter", 52),
            ("orient2d", "exact-word-rational-det2-filter", 31),
            ("orient3d", "exact-word-rational-det3-filter", 12),
            ("oriented_plane3_evidence", "certified-real-det3-filter", 6),
            ("oriented_plane3_evidence", "derive", 6),
            ("real", "known-sign", 12),
            ("real_op", "add-ref", 84),
            ("real_op", "mul-ref", 378),
            ("real_op", "sub-ref", 474),
            ("resolve_real_sign", "structural-real-facts", 12),
            ("resolve_real_sign_direct", "structural-real-facts", 72),
            ("triangle_triangle3", "plane-edge-composition", 3),
            ("triangle_triangle3", "reuse-plane-sides-for-edges", 3),
        ];
        assert_eq!(
            counts
                .dispatch
                .iter()
                .filter(|entry| entry.layer == "hyperlimit")
                .count(),
            expected.len()
        );
        for (operation, path, count) in expected {
            assert_eq!(
                counts.path_count("hyperlimit", operation, path),
                count,
                "{operation}/{path}"
            );
        }
    }
}

/// All three midpoints are on edges, yet their convex hull has area 9/2.
/// A shared corner is counted once. A shared base has positive length
/// even with opposite interiors. Exercise each projection and both windings.
#[test]
fn coplanar_triangle_overlap_includes_inscribed_area() {
    use CoplanarTriangleRelation::{Overlapping, Touching};
    use TriangleTriangleIntersection::{CoplanarOverlapping, CoplanarTouching};
    use hyperlimit::{classify_coplanar_triangle_points, classify_triangle_triangle3_points};
    for projection in [
        CoplanarProjection::Xy,
        CoplanarProjection::Xz,
        CoplanarProjection::Yz,
    ] {
        let lift = |(x, y)| match projection {
            CoplanarProjection::Xy => p3(x, y, 0),
            CoplanarProjection::Xz => p3(x, 0, y),
            CoplanarProjection::Yz => p3(0, x, y),
        };
        let outer = [(0, 0), (6, 0), (0, 6)].map(lift);
        for (other, projected, spatial) in [
            ([(3, 0), (3, 3), (0, 3)], Overlapping, CoplanarOverlapping),
            ([(6, 0), (7, 0), (6, 1)], Touching, CoplanarTouching),
            ([(6, 0), (0, 0), (0, -6)], Overlapping, CoplanarOverlapping),
            ([(3, 0), (2, -1), (4, -1)], Touching, CoplanarTouching),
            ([(1, 0), (0, 1), (-1, -1)], Overlapping, CoplanarOverlapping),
        ] {
            let mut other = other.map(lift);
            for _ in 0..2 {
                for (left, right) in [(&other, &outer), (&outer, &other)] {
                    let (l, r) = (left.each_ref(), right.each_ref());
                    for policy in [PredicatePolicy::STRICT, POLICY] {
                        let plane = classify_coplanar_triangle_points(l, r, policy);
                        assert_eq!(plane.projection, Some(projection));
                        assert_eq!(plane.certainty, Certainty::Exact);
                        assert_eq!(plane.relation, projected);
                        plane.validate().unwrap();
                        let report = certified(classify_triangle_triangle3_points(l, r, policy));
                        assert_eq!(report.relation, spatial);
                        assert_eq!(report.coplanar.as_ref(), Some(&plane));
                        certified(report.validate_against_triangles(l, r, policy)).unwrap();
                    }
                }
                other.swap(1, 2);
            }
        }
    }
}

/// The two plane cuts split both supporting triangles but their intervals
/// are disjoint. Reversing the vertical triangle changes vertex signs
/// without changing either split or any of the six edge misses.
#[test]
fn triangle_replay_checks_ordered_sides_and_edge_branches() {
    use hyperlimit::{
        PlaneTriangleRelation, TriangleEdgeContact, classify_triangle_triangle3_points,
    };
    let a = [p3(-2, 0, 0), p3(2, 0, 0), p3(0, 4, 0)];
    let b = [p3(0, 10, -2), p3(0, 10, 2), p3(0, 14, 0)];
    let (l, r) = (a.each_ref(), b.each_ref());
    for policy in [PredicatePolicy::STRICT, POLICY] {
        let mut report = certified(classify_triangle_triangle3_points(l, r, policy));
        assert_eq!(report.relation, TriangleTriangleIntersection::Disjoint);
        assert_eq!(
            report.right_vertex_sides,
            Some([PlaneSide::Above, PlaneSide::Below, PlaneSide::On])
        );
        for sides in [report.left_vertex_sides, report.right_vertex_sides] {
            assert_eq!(
                sides.map(PlaneTriangleRelation::from),
                Some(PlaneTriangleRelation::Split)
            );
        }
        certified(report.validate_against_triangles(l, r, policy)).unwrap();
        assert_eq!(
            certified(report.validate_against_triangles(l, [r[1], r[0], r[2]], policy)),
            Err(TriangleTriangleValidationError::SourceReplayMismatch)
        );
        let mut one_sided = report.clone();
        one_sided.left_vertex_sides = Some([PlaneSide::On; 3]);
        assert_eq!(
            one_sided.validate(),
            Err(TriangleTriangleValidationError::PlaneReportMismatch)
        );
        report.right_edges_against_left[1] = Some(TriangleEdgeContact::Proper);
        report.relation = TriangleTriangleIntersection::NonCoplanarIntersection;
        assert_eq!(
            report.validate(),
            Err(TriangleTriangleValidationError::EdgeSideMismatch)
        );
    }
}

/// Independently classify two proper integer triangles on the 3 by 3 grid.
/// The separating axis theorem tests both sets of supporting halfplanes.
/// If the opposite maximum is zero, all common points lie on that edge.
/// Compare the two exposed intervals along the edge to distinguish an
/// empty intersection, a singleton and a segment. Products fit in i32.
fn grid_contact(a: [(i32, i32); 3], b: [(i32, i32); 3]) -> CoplanarTriangleRelation {
    use CoplanarTriangleRelation::{Disjoint, Overlapping, Touching};
    for (triangle, other) in [(a, b), (b, a)] {
        for i in 0..3 {
            let (x, y) = triangle[i];
            let (u, v) = triangle[(i + 1) % 3];
            let (dx, dy) = (u - x, v - y);
            let normal = |(p, q)| dx * (q - y) - dy * (p - x);
            let side = normal(triangle[(i + 2) % 3]).signum();
            let heights = other.map(|p| normal(p) * side);
            let maximum = *heights.iter().max().unwrap();
            if maximum < 0 {
                return Disjoint;
            }
            if maximum == 0 {
                let mut support = other
                    .into_iter()
                    .zip(heights)
                    .filter(|(_, height)| *height == 0)
                    .map(|((p, q), _)| dx * (p - x) + dy * (q - y));
                let first = support.next().unwrap();
                let (lo, hi) = support.fold((first, first), |(lo, hi), t| (lo.min(t), hi.max(t)));
                return match lo.max(0).cmp(&hi.min(dx * dx + dy * dy)) {
                    std::cmp::Ordering::Greater => Disjoint,
                    std::cmp::Ordering::Equal => Touching,
                    std::cmp::Ordering::Less => Overlapping,
                };
            }
        }
    }
    Overlapping
}

/// Check every ordered pair of noncollinear triples on the grid, with
/// one index order per triple. The separate midpoint fixture reverses
/// winding and exercises all projection choices.
#[test]
fn coplanar_triangles_match_integer_support_intervals() {
    use hyperlimit::classify_coplanar_triangle_points;
    let vertex = |i: i32| (i % 3, i / 3);
    let mut triangles = Vec::new();
    for i in 0..9 {
        for j in i + 1..9 {
            for k in j + 1..9 {
                let tri = [i, j, k].map(vertex);
                let [(x, y), (u, v), (p, q)] = tri;
                if (u - x) * (q - y) != (v - y) * (p - x) {
                    triangles.push((tri, tri.map(|(a, b)| p3(a.into(), b.into(), 0))));
                }
            }
        }
    }
    assert_eq!(triangles.len(), 76);
    for (a, l) in &triangles {
        for (b, r) in &triangles {
            let expected = grid_contact(*a, *b);
            for policy in [PredicatePolicy::STRICT, POLICY] {
                let report = classify_coplanar_triangle_points(l.each_ref(), r.each_ref(), policy);
                assert_eq!(report.certainty, Certainty::Exact);
                assert_eq!(report.relation, expected, "{a:?} and {b:?}");
                report.validate().unwrap();
            }
        }
    }
}
