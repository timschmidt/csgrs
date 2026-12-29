//! Native contour admission, cyclic traversal, winding and filled-point queries.
mod support;
use hypercurve::{
    BulgeVertex2, Classification, Contour2, ContourPointLocation, CurveError, FillRule,
    PredicatePolicy, Real, Segment2, SegmentKindCounts, UncertaintyReason,
};

/// Lift an integer coordinate or bulge without rounding.
fn s(value: i32) -> Real {
    value.into()
}

/// Build an exact Cartesian test point.
fn p(x: i32, y: i32) -> hypercurve::Point2 {
    hypercurve::Point2::new(s(x), s(y))
}

/// Attach an integer bulge to the outgoing edge of a fixture vertex.
fn vertex(x: i32, y: i32, bulge: i32) -> BulgeVertex2 {
    BulgeVertex2::new(p(x, y), s(bulge))
}

/// Require a native directed line with the specified endpoints.
fn assert_line(segment: &Segment2, start: hypercurve::Point2, end: hypercurve::Point2) {
    let Segment2::Line(line) = segment else {
        panic!("expected line segment");
    };
    assert_eq!(line.start(), &start);
    assert_eq!(line.end(), &end);
}

/// Use strict predicates for the classified fixture queries.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

/// Build the positively oriented square `[0, 4]²`.
fn rectangle() -> Contour2 {
    Contour2::from_bulge_vertices(&[
        vertex(0, 0, 0),
        vertex(4, 0, 0),
        vertex(4, 4, 0),
        vertex(0, 4, 0),
    ])
    .unwrap()
}

/// Start the same positive square at the opposite corner.
fn rotated_rectangle() -> Contour2 {
    Contour2::from_bulge_vertices(&[
        vertex(4, 4, 0),
        vertex(0, 4, 0),
        vertex(0, 0, 0),
        vertex(4, 0, 0),
    ])
    .unwrap()
}

/// Build the clockwise traversal of the square.
fn reversed_rectangle() -> Contour2 {
    Contour2::from_bulge_vertices(&[
        vertex(0, 0, 0),
        vertex(0, 4, 0),
        vertex(4, 4, 0),
        vertex(4, 0, 0),
    ])
    .unwrap()
}

/// Four zero bulges give a four-line, nonzero-winding cycle.
#[test]
fn contour_builds_closed_bulge_loop() {
    let contour = rectangle();

    assert_eq!(contour.len(), 4);
    assert_eq!(contour.fill_rule(), FillRule::NonZero);
    assert!(
        contour
            .segments()
            .iter()
            .all(|segment| matches!(segment, Segment2::Line(_)))
    );
}

/// Two adjacent unit intervals still lack the return to their starting point.
#[test]
fn contour_rejects_open_segment_chain() {
    let segments = vec![
        vertex(0, 0, 0).segment_to(&vertex(1, 0, 0)).unwrap(),
        vertex(1, 0, 0).segment_to(&vertex(2, 0, 0)).unwrap(),
    ];

    let err = Contour2::try_new(segments).expect_err("open chain is not a contour");
    assert_eq!(err, CurveError::DisconnectedCurveString);
}
/// Require the directed bottom edge after removing its middle subdivision.
#[test]
fn contour_merge_adjacent_collinear_lines() {
    let contour = Contour2::from_bulge_vertices(&[
        vertex(0, 0, 0),
        vertex(2, 0, 0),
        vertex(4, 0, 0),
        vertex(4, 4, 0),
        vertex(0, 4, 0),
    ])
    .unwrap();

    let merged = match crate::support::under_classified_result(&policy(), || {
        contour.merge_adjacent_collinear_lines()
    })
    .unwrap()
    {
        Classification::Decided(contour) => contour,
        other => panic!("expected a merged contour, got {other:?}"),
    };

    assert_eq!(merged.len(), 4);
    assert_eq!(merged.fill_rule(), FillRule::NonZero);
    assert_line(&merged.segments()[0], p(0, 0), p(4, 0));
    assert_line(&merged.segments()[1], p(4, 0), p(4, 4));
}

/// Retain the semicircle between the two directed lines.
#[test]
fn contour_line_merge_preserves_mixed_segment_kinds() {
    let contour = Contour2::try_new(vec![
        Segment2::Line(hypercurve::LineSeg2::try_new(p(0, 0), p(1, 0)).unwrap()),
        Segment2::Arc(hypercurve::CircularArc2::from_bulge(p(1, 0), p(3, 0), s(1)).unwrap()),
        Segment2::Line(hypercurve::LineSeg2::try_new(p(3, 0), p(0, 0)).unwrap()),
    ])
    .unwrap();

    let merged = match crate::support::under_classified_result(&policy(), || {
        contour.merge_adjacent_collinear_lines()
    })
    .unwrap()
    {
        Classification::Decided(contour) => contour,
        other => panic!("expected an unchanged mixed contour, got {other:?}"),
    };

    assert_eq!(merged.len(), 3);
    assert!(matches!(merged.segments()[0], Segment2::Line(_)));
    assert!(matches!(merged.segments()[1], Segment2::Arc(_)));
    assert!(matches!(merged.segments()[2], Segment2::Line(_)));
}

/// Join the two halves of a straight side across index zero and check traversal.
#[test]
fn contour_merge_adjacent_collinear_lines_merges_wraparound_run() {
    let contour = Contour2::from_bulge_vertices(&[
        vertex(2, 0, 0),
        vertex(4, 0, 0),
        vertex(4, 4, 0),
        vertex(0, 4, 0),
        vertex(0, 0, 0),
    ])
    .unwrap();

    let merged = match crate::support::under_classified_result(&policy(), || {
        contour.merge_adjacent_collinear_lines()
    })
    .unwrap()
    {
        Classification::Decided(contour) => contour,
        other => panic!("expected a wraparound merge, got {other:?}"),
    };

    assert_eq!(merged.len(), 4);
    assert_line(&merged.segments()[0], p(0, 0), p(4, 0));
    assert_line(&merged.segments()[1], p(4, 0), p(4, 4));
    assert_line(&merged.segments()[3], p(0, 4), p(0, 0));
}
/// Distinguish a strict interior point, an exterior point, an edge and a vertex.
#[test]
fn rectangle_classifies_inside_outside_and_boundary() {
    let contour = rectangle();

    assert_eq!(
        crate::support::under_classified(&policy(), || contour.classify_point(&p(1, 1))),
        Classification::Decided(ContourPointLocation::Inside)
    );
    assert_eq!(
        crate::support::under_classified(&policy(), || contour.classify_point(&p(-1, 1))),
        Classification::Decided(ContourPointLocation::Outside)
    );
    assert_eq!(
        crate::support::under_classified(&policy(), || contour.classify_point(&p(4, 2))),
        Classification::Decided(ContourPointLocation::Boundary)
    );
    assert_eq!(
        crate::support::under_classified(&policy(), || contour.classify_point(&p(0, 0))),
        Classification::Decided(ContourPointLocation::Boundary)
    );
}

/// Compare all five batch results with individual square queries and check the line inventory.
#[test]
fn batched_contour_classification_matches_scalar_classification() {
    let contour = rectangle();
    let points = [p(1, 1), p(-1, 1), p(4, 2), p(0, 0), p(9, 2)];
    let facts = hypercurve::Contour2::structural_facts(&contour).unwrap();
    assert_eq!(facts.segment_kinds, SegmentKindCounts { lines: 4, arcs: 0 });
    let batched = contour.classify_points(&points).unwrap();
    assert_eq!(
        batched,
        points
            .iter()
            .map(|point| contour.classify_point(point))
            .collect::<Vec<_>>()
    );
}

/// Check batch and single results at shared heights of a subdivided diamond.
#[test]
fn batched_line_contour_classification_preserves_half_open_vertex_cases() {
    let contour = Contour2::from_bulge_vertices(&[
        vertex(0, 2, 0),
        vertex(1, 1, 0),
        vertex(2, 0, 0),
        vertex(1, -1, 0),
        vertex(0, -2, 0),
        vertex(-1, -1, 0),
        vertex(-2, 0, 0),
        vertex(-1, 1, 0),
    ])
    .unwrap();
    let points = [
        p(0, 0),
        p(0, 1),
        p(0, 2),
        p(1, 1),
        p(2, 0),
        p(3, 0),
        p(3, 1),
        p(3, 2),
        p(0, -2),
    ];
    let batched = contour.classify_points(&points).unwrap();
    assert_eq!(
        batched,
        points
            .iter()
            .map(|point| contour.classify_point(point))
            .collect::<Vec<_>>()
    );
}

/// Require zero winding, exterior location and no boundary hit to the right of the square.
#[test]
fn contour_aabb_miss_classifies_outside_and_zero_winding() {
    let contour = rectangle();

    assert_eq!(
        crate::support::under_classified(&policy(), || contour.point_on_boundary(&p(9, 2))),
        Classification::Decided(false)
    );
    assert_eq!(
        crate::support::under_classified(&policy(), || contour.winding_number(&p(9, 2))),
        Classification::Decided(0)
    );
    assert_eq!(
        crate::support::under_classified(&policy(), || contour.classify_point(&p(9, 2))),
        Classification::Decided(ContourPointLocation::Outside)
    );
}

/// Require boundary membership at a point on the maximum-x box face.
#[test]
fn contour_aabb_edge_hit_still_checks_boundary() {
    let contour = rectangle();

    assert_eq!(
        crate::support::under_classified(&policy(), || contour.point_on_boundary(&p(4, 2))),
        Classification::Decided(true)
    );
    assert_eq!(
        crate::support::under_classified(&policy(), || contour.classify_point(&p(4, 2))),
        Classification::Decided(ContourPointLocation::Boundary)
    );
}

/// Check winding one in the interior and a boundary diagnostic on the edge.
#[test]
fn rectangle_winding_is_positive_inside_and_boundary_is_explicit() {
    let contour = rectangle();

    assert_eq!(
        crate::support::under_classified(&policy(), || contour.winding_number(&p(2, 2))),
        Classification::Decided(1)
    );
    assert_eq!(
        crate::support::under_classified(&policy(), || contour.winding_number(&p(4, 2))),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}

/// Test structural cycle equality across rotation, reversal, fill-rule change and changed coordinates.
#[test]
fn exact_boundary_equality_ignores_closed_start_and_direction() {
    let contour = rectangle();
    let rotated = rotated_rectangle();
    let reversed = reversed_rectangle();
    let even_odd = Contour2::from_bulge_vertices_with_fill_rule(
        &[
            vertex(0, 0, 0),
            vertex(4, 0, 0),
            vertex(4, 4, 0),
            vertex(0, 4, 0),
        ],
        FillRule::EvenOdd,
    )
    .unwrap();
    let different = Contour2::from_bulge_vertices(&[
        vertex(0, 0, 0),
        vertex(5, 0, 0),
        vertex(5, 4, 0),
        vertex(0, 4, 0),
    ])
    .unwrap();

    assert!(contour.has_same_exact_boundary(&rotated));
    assert!(contour.has_same_exact_boundary(&reversed));
    assert!(!contour.has_same_exact_boundary(&even_odd));
    assert!(!contour.has_same_exact_boundary(&different));
}

/// Two circular turns have winding two and leave the center outside the even-odd fill.
#[test]
fn even_odd_fill_uses_winding_parity() {
    let twice = Contour2::from_bulge_vertices_with_fill_rule(
        &[
            vertex(0, 0, 1),
            vertex(2, 0, 1),
            vertex(0, 0, 1),
            vertex(2, 0, 1),
        ],
        FillRule::EvenOdd,
    )
    .unwrap();

    assert_eq!(
        crate::support::under_classified(&policy(), || twice.winding_number(&p(1, 0))),
        Classification::Decided(2)
    );
    assert_eq!(
        crate::support::under_classified(&policy(), || twice.classify_point(&p(1, 0))),
        Classification::Decided(ContourPointLocation::Outside)
    );
}

/// Verify winding signs for opposite traversals of the same two-semicircle disk.
#[test]
fn circular_contour_winds_positive_semicircle_counter_clockwise() {
    let contour = Contour2::from_bulge_vertices(&[vertex(0, 0, 1), vertex(2, 0, 1)]).unwrap();

    assert_eq!(
        crate::support::under_classified(&policy(), || contour.winding_number(&p(1, 0))),
        Classification::Decided(1)
    );
    assert_eq!(
        crate::support::under_classified(&policy(), || contour.classify_point(&p(3, 0))),
        Classification::Decided(ContourPointLocation::Outside)
    );

    let reversed = Contour2::from_bulge_vertices(&[vertex(2, 0, -1), vertex(0, 0, -1)]).unwrap();
    assert_eq!(
        crate::support::under_classified(&policy(), || reversed.winding_number(&p(1, 0))),
        Classification::Decided(-1)
    );
}

/// Unchecked open geometry must fail before an exterior box rejection, segment
/// intersection, empty event replay, region admission or display-ring closure.
#[test]
fn open_contour_cannot_publish_closed_topology() {
    use hypercurve::{
        ContourIntersectionSet, ContourOperand, CurveOperation2, CurveRegion2, CurveString2,
        ExactCurveError, FiniteProjectionOptions,
    };

    let segments = rectangle().segments()[..3].to_vec();
    let open = Contour2::new_unchecked(CurveString2::try_new(segments).unwrap(), FillRule::NonZero);
    let closed = rectangle();
    let events = ContourIntersectionSet::default();
    let points = [p(2, 2), p(8, 2), p(4, 2)];
    let invalid = |operation| ExactCurveError::Invalid {
        operation,
        family: None,
        cause: CurveError::DisconnectedCurveString,
    };
    let check = || {
        for point in &points {
            assert_eq!(
                open.winding_number(point),
                Err(invalid(CurveOperation2::Classification))
            );
            assert_eq!(
                open.classify_point(point),
                Err(invalid(CurveOperation2::Classification))
            );
            assert_eq!(
                open.point_on_boundary(point),
                Err(invalid(CurveOperation2::Classification))
            );
        }
        assert_eq!(
            open.classify_points(&points),
            Err(invalid(CurveOperation2::Classification))
        );
        assert_eq!(
            open.classify_points(&[]),
            Err(invalid(CurveOperation2::Classification))
        );
        assert_eq!(
            open.has_self_contacts(),
            Err(invalid(CurveOperation2::Classification))
        );
        for result in [
            open.intersect_contour(&closed),
            closed.intersect_contour(&open),
            open.intersect_self(),
        ] {
            assert_eq!(result.unwrap_err(), invalid(CurveOperation2::Intersection));
        }
        for result in [
            open.split_at_self_intersections(&events),
            open.split_at_intersections(&events, ContourOperand::First),
        ] {
            assert_eq!(result.unwrap_err(), invalid(CurveOperation2::Subdivision));
        }
        for result in [
            CurveRegion2::try_from_native_material_contours(vec![open.clone()]),
            CurveRegion2::try_from_native_boundary_contours(
                std::slice::from_ref(&open),
                FillRule::NonZero,
            ),
        ] {
            assert_eq!(result.unwrap_err(), invalid(CurveOperation2::Construction));
        }
        assert_eq!(
            open.project_to_finite_ring(&FiniteProjectionOptions::try_new(0.1).unwrap()),
            Err(CurveError::DisconnectedCurveString)
        );
    };
    check();
    hypercurve::provisional(check).certified().unwrap();
}

/// Reflect the upper unit half disk across its diameter. Its orientation and
/// signed area reverse, and a second reflection restores the original bulge.
#[test]
fn reflected_bulge_keeps_directed_area_and_primitive_provenance() {
    let source = Contour2::from_bulge_vertices(&[vertex(1, 0, 1), vertex(-1, 0, 0)]).unwrap();
    let mirror =
        hypercurve::Similarity2::try_from_real_affine(s(1), s(0), s(0), s(-1), s(0), s(0)).unwrap();
    let half_pi = (Real::pi() / s(2)).unwrap();
    let reflected = source.transform_similarity(&mirror).unwrap();
    assert_eq!(reflected.signed_area().unwrap(), Some(-half_pi.clone()));
    let direct = source.segments()[0].transform_similarity(&mirror).unwrap();
    let Segment2::Arc(arc) = &direct else {
        panic!("expected reflected arc");
    };
    assert_eq!(
        arc.bulge().map(|view| view.value().into_owned()),
        Some(s(-1))
    );
    assert_eq!(reflected.segments()[0], direct);
    assert_eq!(reflected.transform_similarity(&mirror).unwrap(), source);
    assert_eq!(source.signed_area().unwrap(), Some(half_pi));
}

/// A nonsingular transform preserves unequal junctions. An unchecked gap
/// between the first and second edges cannot be snapped closed on admission.
#[test]
fn similarity_preserves_an_unchecked_internal_gap() {
    let string = hypercurve::CurveString2::new_unchecked(vec![
        Segment2::from_bulge(p(0, 0), p(2, 0), s(0)).unwrap(),
        Segment2::from_bulge(p(3, 0), p(0, 2), s(0)).unwrap(),
        Segment2::from_bulge(p(0, 2), p(0, 0), s(0)).unwrap(),
    ]);
    let map =
        hypercurve::Similarity2::try_from_real_affine(s(2), s(0), s(0), s(2), s(3), s(4)).unwrap();
    assert_eq!(
        string.transform_similarity(&map),
        Err(CurveError::DisconnectedCurveString)
    );
    let contour = Contour2::new_unchecked(string, FillRule::NonZero);
    assert_eq!(
        contour.transform_similarity(&map),
        Err(CurveError::DisconnectedCurveString)
    );
}
