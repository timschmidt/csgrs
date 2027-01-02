//! Native line and circular-arc string editing, exact region trims and finite display regressions.

mod support;
use hypercurve::{
    BulgeVertex2, CircularArc2, Classification, Contour2, CurveError, CurvePath2,
    CurvePathRegionTrim2, CurveRegion2, CurveString2, CurveStringEndpoint2, CurveStringTrimPoint2,
    ExactCurveError, LineSeg2, Point2, PredicatePolicy, Real, Segment2, SegmentKindCounts,
    UncertaintyReason,
};

/// Lift an integer coordinate or bulge into the exact scalar domain.
fn s(value: i32) -> Real {
    value.into()
}

/// Construct a rational trim parameter or coordinate with a nonzero denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Pair two exact integer coordinates for a planar fixture.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(s(x), s(y))
}

/// Join distinct integer endpoints by a directed line segment.
fn line_segment(start_x: i32, start_y: i32, end_x: i32, end_y: i32) -> Segment2 {
    Segment2::Line(LineSeg2::try_new(p(start_x, start_y), p(end_x, end_y)).unwrap())
}

/// Build the counterclockwise rectangular loop with zero bulges on all four edges.
fn rectangle(xmin: i32, ymin: i32, xmax: i32, ymax: i32) -> Contour2 {
    Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(p(xmin, ymin), s(0)),
        BulgeVertex2::new(p(xmax, ymin), s(0)),
        BulgeVertex2::new(p(xmax, ymax), s(0)),
        BulgeVertex2::new(p(xmin, ymax), s(0)),
    ])
    .unwrap()
}

/// Admit one rectangle as material under strict predicates.
fn rectangle_region(xmin: i32, ymin: i32, xmax: i32, ymax: i32) -> CurveRegion2 {
    crate::support::under(&policy(), || {
        CurveRegion2::try_from_native_material_contours(vec![rectangle(xmin, ymin, xmax, ymax)])
    })
    .unwrap()
    .into_value()
}

/// Require a line and compare its two directed endpoints independently.
fn assert_line(segment: &Segment2, start: Point2, end: Point2) {
    let Segment2::Line(line) = segment else {
        panic!("expected line segment");
    };
    assert_eq!(line.start(), &start);
    assert_eq!(line.end(), &end);
}

/// Require one retained trim fragment and compare its evaluated traversal endpoints.
fn assert_trim_path_line(path: &CurvePathRegionTrim2, start: Point2, end: Point2) {
    let [fragment] = path.fragments() else {
        panic!("expected one retained fragment");
    };
    let curve = fragment.trim_fragment().curve();
    assert_eq!(curve.start(), start.into());
    assert_eq!(curve.end(), end.into());
}

/// Select strict predicates for editing, incidence and region queries.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

/// Pass an unchecked zero-length segment through both checked constructors and require the
/// line error.
#[test]
fn curve_string_and_contour_reject_forged_zero_length_segments() {
    let zero = Segment2::Line(LineSeg2::new_unchecked(p(0, 0), p(0, 0)));

    assert_eq!(
        CurveString2::try_new(vec![zero.clone()]).unwrap_err(),
        CurveError::ZeroLengthLine
    );
    assert_eq!(
        Contour2::try_new(vec![
            line_segment(0, 0, 1, 0),
            line_segment(1, 0, 0, 1),
            zero,
        ])
        .unwrap_err(),
        CurveError::ZeroLengthLine
    );
}

/// Check area, first moment and inside/outside winding for a translated full turn in both
/// directions.
#[test]
fn full_circle_segments_retain_area_moment_and_winding_in_native_contours() {
    for clockwise in [false, true] {
        let arc = CircularArc2::try_from_center(p(5, -2), p(5, -2), p(3, -2), clockwise).unwrap();
        let segment = Segment2::Arc(arc);
        let path =
            CurveString2::try_new(vec![segment.clone(), line_segment(5, -2, 7, -2)]).unwrap();
        assert_eq!(path.len(), 2);
        let contour = Contour2::try_new(vec![segment]).unwrap();
        assert_eq!(contour.len(), 1);
        let sign = if clockwise { -1 } else { 1 };
        assert_eq!(
            contour.signed_area().unwrap(),
            Some(Real::from(sign * 4) * Real::pi())
        );
        assert_eq!(
            contour.signed_x_first_moment().unwrap(),
            Some(Real::from(sign * 12) * Real::pi())
        );
        assert_eq!(
            crate::support::under_classified_result(&policy(), || contour
                .winding_number(&p(3, -2)))
            .unwrap(),
            Classification::Decided(sign)
        );
        assert_eq!(
            crate::support::under_classified_result(&policy(), || contour
                .winding_number(&p(6, -2)))
            .unwrap(),
            Classification::Decided(0)
        );
    }
}

/// Compose a radius-two disk with itself, its unit dilation and a subsequent unit erosion, checking
/// exact areas including the annulus.
#[test]
fn full_circle_native_regions_boolean_offset_and_repeat_exactly() {
    let contour = Contour2::try_new(vec![Segment2::Arc(
        CircularArc2::try_from_center(p(2, 0), p(2, 0), p(0, 0), false).unwrap(),
    )])
    .unwrap();
    let region = crate::support::under(&policy(), || {
        CurveRegion2::try_from_native_material_contours(vec![contour])
    })
    .unwrap()
    .into_value();
    let area = |region: &CurveRegion2| {
        crate::support::under(&policy(), || region.signed_area())
            .unwrap()
            .into_value()
    };
    assert_eq!(area(&region), Some(Real::from(4) * Real::pi()));
    for op in [
        hypercurve::BooleanOp::Union,
        hypercurve::BooleanOp::Intersection,
    ] {
        let same = crate::support::under(&policy(), || region.boolean_region(&region, op))
            .unwrap()
            .into_value();
        assert_eq!(area(&same), Some(Real::from(4) * Real::pi()));
    }
    let offset = crate::support::under(&policy(), || {
        region.offset(Real::one(), &hypercurve::OffsetCornerStyle2::Round)
    })
    .unwrap()
    .into_value();
    assert_eq!(area(&offset), Some(Real::from(9) * Real::pi()));
    let ring = crate::support::under(&policy(), || {
        offset.boolean_region(&region, hypercurve::BooleanOp::Difference)
    })
    .unwrap()
    .into_value();
    assert_eq!(area(&ring), Some(Real::from(5) * Real::pi()));
    let back = crate::support::under(&policy(), || {
        offset.offset(-Real::one(), &hypercurve::OffsetCornerStyle2::Round)
    })
    .unwrap()
    .into_value();
    assert_eq!(area(&back), Some(Real::from(4) * Real::pi()));
}

/// Classify the end of one horizontal segment as the start of the next.
#[test]
fn curve_string_endpoint_connection_classifies_exactly() {
    let first = CurveString2::try_new(vec![line_segment(0, 0, 1, 0)]).unwrap();
    let second = CurveString2::try_new(vec![line_segment(1, 0, 2, 0)]).unwrap();

    assert_eq!(
        crate::support::under_classified_result(&policy(), || first.endpoint_connection(
            &second,
            CurveStringEndpoint2::End,
            CurveStringEndpoint2::Start
        ))
        .unwrap(),
        Classification::Decided(true)
    );
}
/// Count three native lines, three decided segment bounds and a decided box for their chain.
#[test]
fn curve_string_structural_facts_include_segment_box_counts() {
    let curve = CurveString2::try_new(vec![
        line_segment(0, 0, 2, 0),
        line_segment(2, 0, 2, 3),
        line_segment(2, 3, 5, 3),
    ])
    .unwrap();
    let facts = hypercurve::CurveString2::structural_facts(&curve).unwrap();

    assert_eq!(facts.segment_kinds, SegmentKindCounts { lines: 3, arcs: 0 });
    assert_eq!(facts.decided_segment_box_count, 3);
    assert!(facts.has_decided_curve_box);
}

/// Count all four rectangular edges and their bounds on the closed contour.
#[test]
fn contour_structural_facts_include_segment_box_counts() {
    let contour = Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(p(0, 0), s(0)),
        BulgeVertex2::new(p(4, 0), s(0)),
        BulgeVertex2::new(p(4, 3), s(0)),
        BulgeVertex2::new(p(0, 3), s(0)),
    ])
    .unwrap();
    let facts = hypercurve::Contour2::structural_facts(&contour).unwrap();

    assert_eq!(facts.segment_kinds, SegmentKindCounts { lines: 4, arcs: 0 });
    assert_eq!(facts.decided_segment_box_count, 4);
    assert!(facts.has_decided_curve_box);
}

/// Combine each forward collinear run while retaining the intervening right angle.
#[test]
fn curve_string_merge_adjacent_collinear_lines() {
    let curve = CurveString2::try_new(vec![
        line_segment(0, 0, 2, 0),
        line_segment(2, 0, 5, 0),
        line_segment(5, 0, 5, 2),
        line_segment(5, 2, 5, 6),
    ])
    .unwrap();

    let merged = match crate::support::under_classified_result(&policy(), || {
        curve.merge_adjacent_collinear_lines()
    })
    .unwrap()
    {
        Classification::Decided(curve) => curve,
        other => panic!("expected merged line runs, got {other:?}"),
    };

    assert_eq!(merged.len(), 2);
    assert_line(&merged.segments()[0], p(0, 0), p(5, 0));
    assert_line(&merged.segments()[1], p(5, 0), p(5, 6));
}

/// Keep both directed edges of a right angle through line merging.
#[test]
fn curve_string_merge_adjacent_collinear_lines_preserves_corners() {
    let curve =
        CurveString2::try_new(vec![line_segment(0, 0, 2, 0), line_segment(2, 0, 2, 3)]).unwrap();

    let merged = match crate::support::under_classified_result(&policy(), || {
        curve.merge_adjacent_collinear_lines()
    })
    .unwrap()
    {
        Classification::Decided(curve) => curve,
        other => panic!("expected preserved corner, got {other:?}"),
    };

    assert_eq!(merged.len(), 2);
    assert_line(&merged.segments()[0], p(0, 0), p(2, 0));
    assert_line(&merged.segments()[1], p(2, 0), p(2, 3));
}

/// Keep a semicircle following a line when merging straight runs.
#[test]
fn curve_string_line_merge_preserves_mixed_segment_kinds() {
    let curve = CurveString2::try_new(vec![
        line_segment(0, 0, 1, 0),
        Segment2::Arc(CircularArc2::from_bulge(p(1, 0), p(3, 0), s(1)).unwrap()),
    ])
    .unwrap();

    let merged = match crate::support::under_classified_result(&policy(), || {
        curve.merge_adjacent_collinear_lines()
    })
    .unwrap()
    {
        Classification::Decided(curve) => curve,
        other => panic!("expected preserved mixed segments, got {other:?}"),
    };

    assert_eq!(merged.len(), 2);
    assert!(matches!(merged.segments()[0], Segment2::Line(_)));
    assert!(matches!(merged.segments()[1], Segment2::Arc(_)));
}

/// Retain the vertex where collinear traversal turns back over part of the line.
#[test]
fn curve_string_merge_adjacent_collinear_lines_preserves_reversal() {
    let curve =
        CurveString2::try_new(vec![line_segment(0, 0, 2, 0), line_segment(2, 0, 1, 0)]).unwrap();

    let merged = match crate::support::under_classified_result(&policy(), || {
        curve.merge_adjacent_collinear_lines()
    })
    .unwrap()
    {
        Classification::Decided(curve) => curve,
        other => panic!("expected preserved reversal, got {other:?}"),
    };

    assert_eq!(merged.len(), 2);
    assert_line(&merged.segments()[0], p(0, 0), p(2, 0));
    assert_line(&merged.segments()[1], p(2, 0), p(1, 0));
}

/// Cancel a line and its exact reverse while preserving the unrelated prefix and suffix.
#[test]
fn curve_string_remove_adjacent_reversed_duplicates() {
    let curve = CurveString2::try_new(vec![
        line_segment(0, 0, 1, 0),
        line_segment(1, 0, 2, 0),
        line_segment(2, 0, 1, 0),
        line_segment(1, 0, 3, 0),
    ])
    .unwrap();

    let deduped = match curve.remove_adjacent_reversed_duplicates().unwrap() {
        Classification::Decided(curve) => curve,
        other => panic!("expected partial duplicate removal, got {other:?}"),
    };

    assert_eq!(deduped.len(), 2);
    assert_line(&deduped.segments()[0], p(0, 0), p(1, 0));
    assert_line(&deduped.segments()[1], p(1, 0), p(3, 0));
}

/// Cancel reversed arcs and newly adjacent reversed lines, leaving one directed segment.
#[test]
fn curve_string_remove_adjacent_reversed_duplicates_handles_mixed_segment_kinds() {
    let arc = Segment2::Arc(CircularArc2::from_bulge(p(1, 0), p(3, 0), s(1)).unwrap());
    let curve = CurveString2::try_new(vec![
        line_segment(0, 0, 1, 0),
        arc.clone(),
        arc.reversed().unwrap(),
        line_segment(1, 0, 0, 0),
        line_segment(0, 0, -1, 0),
    ])
    .unwrap();

    let deduped = match curve.remove_adjacent_reversed_duplicates().unwrap() {
        Classification::Decided(curve) => curve,
        other => panic!("expected mixed duplicate removal, got {other:?}"),
    };

    assert_eq!(deduped.len(), 1);
    assert_line(&deduped.segments()[0], p(0, 0), p(-1, 0));
}

/// Report the boundary blocker when all segment pairs cancel.
#[test]
fn curve_string_remove_adjacent_reversed_duplicates_evidence_empty_output_as_boundary() {
    let curve = CurveString2::try_new(vec![
        line_segment(0, 0, 1, 0),
        line_segment(1, 0, 2, 0),
        line_segment(2, 0, 1, 0),
        line_segment(1, 0, 0, 0),
    ])
    .unwrap();

    assert_eq!(
        curve.remove_adjacent_reversed_duplicates().unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}

/// Preserve a partial backtrack whose endpoints differ from those of the forward edge.
#[test]
fn curve_string_remove_adjacent_reversed_duplicates_keeps_partial_backtrack() {
    let curve =
        CurveString2::try_new(vec![line_segment(0, 0, 3, 0), line_segment(3, 0, 1, 0)]).unwrap();

    let deduped = match curve.remove_adjacent_reversed_duplicates().unwrap() {
        Classification::Decided(curve) => curve,
        other => panic!("expected preserved partial backtrack, got {other:?}"),
    };

    assert_eq!(deduped.len(), 2);
    assert_line(&deduped.segments()[0], p(0, 0), p(3, 0));
    assert_line(&deduped.segments()[1], p(3, 0), p(1, 0));
}
/// Link a line to a semicircle at their common endpoint and preserve both families.
#[test]
fn curve_string_link_preserves_mixed_segment_kinds() {
    let first = CurveString2::try_new(vec![line_segment(0, 0, 1, 0)]).unwrap();
    let second = CurveString2::try_new(vec![Segment2::Arc(
        CircularArc2::from_bulge(p(1, 0), p(3, 0), s(1)).unwrap(),
    )])
    .unwrap();

    let Classification::Decided(Some(linked)) =
        crate::support::under_classified_result(&policy(), || {
            first.link_connected_endpoints(&second)
        })
        .unwrap()
    else {
        panic!("exact endpoint link should materialize");
    };
    assert!(matches!(
        linked.segments(),
        [Segment2::Line(_), Segment2::Arc(_)]
    ));
}

/// Reverse the second segment when the two supplied ends meet.
#[test]
fn curve_string_link_reverses_second_curve_for_end_to_end_match() {
    let first = CurveString2::try_new(vec![line_segment(0, 0, 2, 0)]).unwrap();
    let second = CurveString2::try_new(vec![line_segment(4, 0, 2, 0)]).unwrap();

    let Classification::Decided(Some(linked)) =
        crate::support::under_classified_result(&policy(), || {
            first.link_connected_endpoints(&second)
        })
        .unwrap()
    else {
        panic!("end-to-end link should materialize");
    };
    assert_line(&linked.segments()[0], p(0, 0), p(2, 0));
    assert_line(&linked.segments()[1], p(2, 0), p(4, 0));
}

/// Join an ordered chain with its middle segment reversed and compare owned and cloned-
/// iterator inputs.
#[test]
fn curve_string_ordered_link_materializes_multistep_chain() {
    let curves = vec![
        CurveString2::try_new(vec![line_segment(0, 0, 1, 0)]).unwrap(),
        CurveString2::try_new(vec![line_segment(2, 0, 1, 0)]).unwrap(),
        CurveString2::try_new(vec![line_segment(2, 0, 3, 0)]).unwrap(),
    ];
    let Classification::Decided(linked) =
        crate::support::under_classified_result(&policy(), || {
            CurveString2::link_ordered_connected_endpoints(curves.clone())
        })
        .unwrap()
    else {
        panic!("ordered link should materialize");
    };
    assert_eq!(linked.len(), 3);
    assert_eq!(linked.start(), Some(&p(0, 0)));
    assert_eq!(linked.end(), Some(&p(3, 0)));

    let Classification::Decided(borrowed) =
        crate::support::under_classified_result(&policy(), || {
            CurveString2::link_ordered_connected_endpoints(curves.iter().cloned())
        })
        .unwrap()
    else {
        panic!("borrowed ordered link should materialize");
    };
    assert_eq!(borrowed, linked);
}

/// Report a boundary blocker when the next ordered segment is disconnected.
#[test]
fn curve_string_ordered_link_evidence_disconnected_step() {
    let curves = vec![
        CurveString2::try_new(vec![line_segment(0, 0, 1, 0)]).unwrap(),
        CurveString2::try_new(vec![line_segment(2, 0, 3, 0)]).unwrap(),
    ];
    assert_eq!(
        crate::support::under_classified_result(&policy(), || {
            CurveString2::link_ordered_connected_endpoints(curves)
        })
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}

/// Insert a directed line across a gap while retaining the following circular arc.
#[test]
fn curve_string_connect_materializes_connector_and_preserves_geometry() {
    let first = CurveString2::try_new(vec![line_segment(0, 0, 1, 0)]).unwrap();
    let second = CurveString2::try_new(vec![Segment2::Arc(
        CircularArc2::from_bulge(p(3, 0), p(5, 0), s(1)).unwrap(),
    )])
    .unwrap();
    let Classification::Decided(connected) =
        crate::support::under_classified_result(&policy(), || {
            first.connect_end_to_start_with_line(&second)
        })
        .unwrap()
    else {
        panic!("connector should materialize");
    };
    assert_eq!(connected.len(), 3);
    assert_line(&connected.segments()[1], p(1, 0), p(3, 0));
    assert!(matches!(connected.segments()[2], Segment2::Arc(_)));
}

/// Require an ambiguous boundary outcome for equally near connector endpoints.
#[test]
fn curve_string_connect_nearest_endpoints_evidence_tie_boundary() {
    let first = CurveString2::try_new(vec![line_segment(0, 0, 2, 0)]).unwrap();
    let second = CurveString2::try_new(vec![line_segment(1, 3, 1, 5)]).unwrap();
    assert_eq!(
        crate::support::under_classified_result(&policy(), || first
            .connect_nearest_endpoints_with_line(&second))
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}

/// Reject a redundant connector between already coincident endpoints.
#[test]
fn curve_string_connect_end_to_start_blocks_already_connected_endpoints() {
    let first = CurveString2::try_new(vec![line_segment(0, 0, 1, 0)]).unwrap();
    let second = CurveString2::try_new(vec![line_segment(1, 0, 2, 0)]).unwrap();
    assert_eq!(
        crate::support::under_classified_result(&policy(), || first
            .connect_end_to_start_with_line(&second))
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}

/// Require the typed empty-string cause for both endpoint classification and connection.
#[test]
fn curve_string_connect_and_endpoint_classification_reject_empty_input() {
    let empty = CurveString2::new_unchecked(Vec::new());
    let nonempty = CurveString2::try_new(vec![line_segment(0, 0, 1, 0)]).unwrap();
    assert!(matches!(
        crate::support::under_classified_result(&policy(), || empty
            .connect_end_to_start_with_line(&nonempty))
        .unwrap_err(),
        ExactCurveError::Invalid {
            cause: CurveError::EmptyCurveString,
            ..
        }
    ));
    assert!(matches!(
        crate::support::under_classified_result(&policy(), || empty.endpoint_connection(
            &nonempty,
            CurveStringEndpoint2::Start,
            CurveStringEndpoint2::Start
        ))
        .unwrap_err(),
        ExactCurveError::Invalid {
            cause: CurveError::EmptyCurveString,
            ..
        }
    ));
}

/// Extend the first horizontal edge backwards while retaining the terminal vertex of the
/// second edge.
#[test]

fn curve_string_extend_line_start_to_exact_target() {
    let curve =
        CurveString2::try_new(vec![line_segment(0, 0, 2, 0), line_segment(2, 0, 2, 2)]).unwrap();

    let Classification::Decided(extended) =
        crate::support::under_classified_result(&policy(), || {
            curve.extend_endpoint_to_point(CurveStringEndpoint2::Start, p(-3, 0))
        })
        .unwrap()
    else {
        panic!("start line extension should materialize");
    };

    assert_eq!(extended.len(), 2);
    assert_eq!(extended.start(), Some(&p(-3, 0)));
    assert_eq!(extended.end(), Some(&p(2, 2)));
}

/// Reject a line extension whose target lies inside the existing segment.
#[test]
fn curve_string_extend_line_evidence_interior_target_boundary() {
    let curve = CurveString2::try_new(vec![line_segment(0, 0, 4, 0)]).unwrap();
    assert_eq!(
        crate::support::under_classified_result(&policy(), || curve
            .extend_endpoint_to_point(CurveStringEndpoint2::End, p(1, 0)))
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}

/// Reject an extension whose proposed target leaves the supporting line.
#[test]
fn curve_string_extend_line_evidence_off_support_boundary() {
    let curve = CurveString2::try_new(vec![line_segment(0, 0, 4, 0)]).unwrap();
    assert_eq!(
        crate::support::under_classified_result(&policy(), || curve
            .extend_endpoint_to_point(CurveStringEndpoint2::End, p(5, 1)))
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}
/// Reject a semicircle extension to a point on a different radius.
#[test]
fn curve_string_extend_arc_endpoint_evidence_off_circle_boundary() {
    let curve = CurveString2::try_new(vec![Segment2::Arc(
        CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap(),
    )])
    .unwrap();
    assert_eq!(
        crate::support::under_classified_result(&policy(), || curve
            .extend_endpoint_to_point(CurveStringEndpoint2::End, p(3, 0)))
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}

/// Reject an arc extension to a point already contained in the sweep.
#[test]
fn curve_string_extend_arc_endpoint_blocks_existing_arc_point() {
    let curve = CurveString2::try_new(vec![Segment2::Arc(
        CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap(),
    )])
    .unwrap();
    assert_eq!(
        crate::support::under_classified_result(&policy(), || curve
            .extend_endpoint_to_point(CurveStringEndpoint2::End, p(1, -1)))
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}
/// Trim across three lines from the middle of the first edge to the middle of the last.
#[test]
fn curve_string_trim_materializes_across_line_segments_with_source_ranges() {
    let curve = CurveString2::try_new(vec![
        line_segment(0, 0, 4, 0),
        line_segment(4, 0, 4, 4),
        line_segment(4, 4, 8, 4),
    ])
    .unwrap();

    let Classification::Decided(trimmed) =
        crate::support::under_classified_result(&policy(), || {
            curve.trim_between_parameters(
                CurveStringTrimPoint2::new(0, q(1, 2)),
                CurveStringTrimPoint2::new(2, q(1, 2)),
            )
        })
        .unwrap()
    else {
        panic!("line-chain trim should materialize");
    };
    assert_eq!(trimmed.len(), 3);
    assert_eq!(trimmed.start(), Some(&p(2, 0)));
    assert_eq!(trimmed.end(), Some(&p(6, 4)));
}

/// Preserve the original semicircle when trimming its complete parameter interval.
#[test]
fn curve_string_trim_preserves_whole_arc_segment() {
    let arc = Segment2::Arc(CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap());
    let curve = CurveString2::try_new(vec![arc.clone()]).unwrap();

    let Classification::Decided(trimmed) =
        crate::support::under_classified_result(&policy(), || {
            curve.trim_between_parameters(
                CurveStringTrimPoint2::new(0, s(0)),
                CurveStringTrimPoint2::new(0, s(1)),
            )
        })
        .unwrap()
    else {
        panic!("whole-arc trim should materialize");
    };

    assert_eq!(trimmed.segments(), &[arc]);
}

/// Trim the middle half of a semicircle and check its radical endpoints, center, radius and
/// orientation.
#[test]
fn curve_string_trim_materializes_exact_partial_arc_from_sweep_parameters() {
    let curve = CurveString2::try_new(vec![Segment2::Arc(
        CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap(),
    )])
    .unwrap();
    let half_sqrt_two = (Real::from(2_u8).sqrt().unwrap() / Real::from(2_u8)).unwrap();
    let expected_start = Point2::new(Real::one() - &half_sqrt_two, -half_sqrt_two.clone());
    let expected_end = Point2::new(Real::one() + &half_sqrt_two, -half_sqrt_two);

    let Classification::Decided(trimmed) =
        crate::support::under_classified_result(&policy(), || {
            curve.trim_between_parameters(
                CurveStringTrimPoint2::new(0, q(1, 4)),
                CurveStringTrimPoint2::new(0, q(3, 4)),
            )
        })
        .unwrap()
    else {
        panic!("arc trim should materialize");
    };
    assert_eq!(trimmed.start(), Some(&expected_start));
    assert_eq!(trimmed.end(), Some(&expected_end));
    let [Segment2::Arc(trimmed_arc)] = trimmed.segments() else {
        panic!("arc trim should preserve the circular-arc family");
    };
    assert_eq!(trimmed_arc.center(), &p(1, 0));
    assert_eq!(trimmed_arc.radius_squared(), Real::one());
    assert!(!trimmed_arc.is_clockwise());
}

/// Track seventh fractions of the source sweep through repeated and nested trims,
/// including shared conic decomposition.
#[test]
fn curve_string_trim_retains_non_cardinal_arc_parameter_lineage() {
    let source_arc = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap();
    let curve = CurveString2::try_new(vec![Segment2::Arc(source_arc.clone())]).unwrap();
    let policy = policy();
    let start_fraction = q(1, 7);
    let end_fraction = q(5, 7);
    let midpoint_fraction = q(3, 7);
    let Classification::Decided(expected_start) =
        crate::support::under_classified_result(&policy, || {
            source_arc.point_at_sweep_fraction(&start_fraction)
        })
        .unwrap()
    else {
        panic!("source start fraction should evaluate exactly");
    };
    let Classification::Decided(expected_end) =
        crate::support::under_classified_result(&policy, || {
            source_arc.point_at_sweep_fraction(&end_fraction)
        })
        .unwrap()
    else {
        panic!("source end fraction should evaluate exactly");
    };
    let Classification::Decided(expected_midpoint) =
        crate::support::under_classified_result(&policy, || {
            source_arc.point_at_sweep_fraction(&midpoint_fraction)
        })
        .unwrap()
    else {
        panic!("source midpoint fraction should evaluate exactly");
    };

    let Classification::Decided(trimmed) = crate::support::under_classified_result(&policy, || {
        curve.trim_between_parameters(
            CurveStringTrimPoint2::new(0, start_fraction),
            CurveStringTrimPoint2::new(0, end_fraction),
        )
    })
    .unwrap() else {
        panic!("exact arc trim should materialize");
    };
    let [Segment2::Arc(trimmed_arc)] = trimmed.segments() else {
        panic!("arc trim should preserve the circular-arc family");
    };

    assert_eq!(trimmed_arc.start(), &expected_start);
    assert_eq!(trimmed_arc.end(), &expected_end);
    assert_eq!(
        crate::support::under_classified(&policy, || trimmed_arc
            .contains_point(trimmed_arc.start())),
        Classification::Decided(true)
    );
    assert_eq!(
        crate::support::under_classified(&policy, || trimmed_arc.contains_point(trimmed_arc.end())),
        Classification::Decided(true)
    );
    assert_eq!(
        crate::support::under_classified_result(&policy, || trimmed_arc
            .point_at_sweep_fraction(&q(1, 2)))
        .unwrap(),
        Classification::Decided(expected_midpoint.clone())
    );
    assert_eq!(
        crate::support::under_classified_result(&policy, || trimmed_arc.representative_point())
            .unwrap(),
        Classification::Decided(expected_midpoint.clone())
    );

    let Classification::Decided(repeated_trim) =
        crate::support::under_classified_result(&policy, || {
            curve.trim_between_parameters(
                CurveStringTrimPoint2::new(0, q(1, 7)),
                CurveStringTrimPoint2::new(0, q(5, 7)),
            )
        })
        .unwrap()
    else {
        panic!("repeated exact arc trim should materialize");
    };
    let [Segment2::Arc(repeated_arc)] = repeated_trim.segments() else {
        panic!("repeated arc trim should preserve the circular-arc family");
    };
    assert!(std::ptr::eq(
        crate::support::under(&policy, || trimmed_arc.rational_bezier_decomposition())
            .unwrap()
            .into_value(),
        crate::support::under(&policy, || repeated_arc.rational_bezier_decomposition())
            .unwrap()
            .into_value()
    ));

    let nested_curve = CurveString2::try_new(vec![Segment2::Arc(trimmed_arc.clone())]).unwrap();
    let Classification::Decided(nested_trim) =
        crate::support::under_classified_result(&policy, || {
            nested_curve.trim_between_parameters(
                CurveStringTrimPoint2::new(0, q(1, 4)),
                CurveStringTrimPoint2::new(0, q(3, 4)),
            )
        })
        .unwrap()
    else {
        panic!("nested exact arc trim should materialize");
    };
    let [Segment2::Arc(nested_arc)] = nested_trim.segments() else {
        panic!("nested arc trim should preserve the circular-arc family");
    };
    assert_eq!(
        crate::support::under_classified_result(&policy, || nested_arc
            .point_at_sweep_fraction(&q(1, 2)))
        .unwrap(),
        Classification::Decided(expected_midpoint)
    );
}

/// Distinguish a reversed trim range from a parameter outside the unit interval.
#[test]
fn curve_string_trim_rejects_reversed_and_out_of_domain_ranges() {
    let curve = CurveString2::try_new(vec![line_segment(0, 0, 4, 0)]).unwrap();

    assert!(matches!(
        crate::support::under_classified_result(&policy(), || curve.trim_between_parameters(
            CurveStringTrimPoint2::new(0, q(3, 4)),
            CurveStringTrimPoint2::new(0, q(1, 4))
        ))
        .unwrap_err(),
        ExactCurveError::Invalid {
            cause: CurveError::InvalidCurveRange,
            ..
        }
    ));
    assert!(matches!(
        crate::support::under_classified_result(&policy(), || curve.trim_between_parameters(
            CurveStringTrimPoint2::new(0, s(-1)),
            CurveStringTrimPoint2::new(0, q(1, 4))
        ))
        .unwrap_err(),
        ExactCurveError::Invalid {
            cause: CurveError::InvalidCurveParameter,
            ..
        }
    ));
}
/// Restrict a semicircle to two on-arc points and retain its native supporting circle.
#[test]
fn curve_string_trim_between_points_materializes_partial_arc() {
    let curve = CurveString2::try_new(vec![Segment2::Arc(
        CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap(),
    )])
    .unwrap();

    let Classification::Decided(trimmed) =
        crate::support::under_classified_result(&policy(), || {
            curve.trim_between_points(&p(0, 0), &p(1, -1))
        })
        .unwrap()
    else {
        panic!("point-bearing arc trim should materialize");
    };
    assert_eq!(trimmed.start(), Some(&p(0, 0)));
    assert_eq!(trimmed.end(), Some(&p(1, -1)));
    let Segment2::Arc(arc) = &trimmed.segments()[0] else {
        panic!("partial point trim should preserve arc topology");
    };
    assert_eq!(arc.center(), &p(1, 0));
    assert_eq!(arc.radius_squared(), s(1));
}

/// Use a shared polyline vertex once when selecting the last edge by points.
#[test]
fn curve_string_trim_between_points_accepts_shared_vertex_once() {
    let curve =
        CurveString2::try_new(vec![line_segment(0, 0, 2, 0), line_segment(2, 0, 2, 2)]).unwrap();

    let Classification::Decided(trimmed) =
        crate::support::under_classified_result(&policy(), || {
            curve.trim_between_points(&p(2, 0), &p(2, 2))
        })
        .unwrap()
    else {
        panic!("shared vertex trim should materialize");
    };
    assert_eq!(trimmed.len(), 1);
    assert_eq!(trimmed.start(), Some(&p(2, 0)));
    assert_eq!(trimmed.end(), Some(&p(2, 2)));
}

/// Report ambiguity when the selected start point occurs at nonadjacent path positions.
#[test]
fn curve_string_trim_between_points_evidence_repeated_nonadjacent_point_boundary() {
    let curve = CurveString2::try_new(vec![
        line_segment(0, 0, 1, 0),
        line_segment(1, 0, 0, 0),
        line_segment(0, 0, 0, 1),
    ])
    .unwrap();

    assert_eq!(
        crate::support::under_classified_result(&policy(), || curve
            .trim_between_points(&p(0, 0), &p(0, 1)))
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}
/// Require a boundary blocker when one cutter supplies two distinct trim candidates.
#[test]
fn curve_string_trim_between_curve_intersections_evidence_ambiguous_cutter_hits() {
    let curve = CurveString2::try_new(vec![line_segment(0, 0, 10, 0)]).unwrap();
    let ambiguous_cutter = CurveString2::try_new(vec![
        line_segment(2, -1, 2, 1),
        line_segment(2, 1, 8, 1),
        line_segment(8, 1, 8, -1),
    ])
    .unwrap();
    let end_cutter = CurveString2::try_new(vec![line_segment(9, -1, 9, 1)]).unwrap();

    assert_eq!(
        crate::support::under_classified_result(&policy(), || curve
            .trim_between_curve_intersections(&ambiguous_cutter, &end_cutter))
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
}

/// Preserve the unsupported overlap outcome when a cutter lies along the path.
#[test]
fn curve_string_trim_between_curve_intersections_evidence_overlap_blocker() {
    let curve = CurveString2::try_new(vec![line_segment(0, 0, 10, 0)]).unwrap();
    let overlapping_cutter = CurveString2::try_new(vec![line_segment(2, 0, 4, 0)]).unwrap();
    let end_cutter = CurveString2::try_new(vec![line_segment(8, -1, 8, 1)]).unwrap();

    assert_eq!(
        crate::support::under_classified_result(&policy(), || curve
            .trim_between_curve_intersections(&overlapping_cutter, &end_cutter))
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
}
/// Clip a line to two disjoint rectangles and check the two retained intervals independently.
#[test]
fn curve_path_trim_inside_region_splits_disconnected_inside_windows() {
    let curve = CurvePath2::try_new(vec![
        LineSeg2::try_new(p(-2, 1), p(8, 1))
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    let region = crate::support::under(&policy(), || {
        CurveRegion2::try_from_native_material_contours(vec![
            rectangle(0, 0, 2, 2),
            rectangle(4, 0, 6, 2),
        ])
    })
    .unwrap()
    .into_value();

    let trimmed = crate::support::under(&policy(), || curve.trim_inside_region(&region))
        .unwrap()
        .into_value();

    assert_eq!(trimmed.len(), 2);
    assert_trim_path_line(&trimmed[0], p(0, 1), p(2, 1));
    assert_trim_path_line(&trimmed[1], p(4, 1), p(6, 1));
}

/// Exclude the hole from a horizontal trim and check both surviving directed intervals.
#[test]
fn curve_path_trim_inside_region_respects_holes() {
    let region = crate::support::under(&policy(), || {
        CurveRegion2::try_from_native_contours(
            vec![rectangle(0, 0, 10, 4)],
            vec![rectangle(4, 0, 6, 4)],
        )
    })
    .unwrap()
    .into_value();
    let curve = CurvePath2::try_new(vec![
        LineSeg2::try_new(p(1, 2), p(9, 2))
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();

    let trimmed = crate::support::under(&policy(), || curve.trim_inside_region(&region))
        .unwrap()
        .into_value();

    assert_trim_path_line(&trimmed[0], p(1, 2), p(4, 2));
    assert_trim_path_line(&trimmed[1], p(6, 2), p(9, 2));
}

/// Retain the complete bottom edge and a source-boundary contact at each endpoint.
#[test]
fn curve_path_trim_inside_region_retains_boundary_overlap() {
    let region = rectangle_region(0, 0, 4, 4);
    let curve = CurvePath2::try_new(vec![
        LineSeg2::try_new(p(0, 0), p(4, 0))
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();

    let trimmed = crate::support::under(&policy(), || curve.trim_inside_region(&region))
        .unwrap()
        .into_value();
    let [path] = trimmed.as_slice() else {
        panic!("the shared bottom edge must remain one exact path");
    };
    assert_trim_path_line(path, p(0, 0), p(4, 0));
    let [fragment] = path.fragments() else {
        unreachable!("the asserted path has one fragment");
    };
    assert!(
        fragment
            .trim_fragment()
            .start_boundary_contacts()
            .iter()
            .any(|contact| contact.carrier().fragment_index() == 0)
    );
    assert!(
        fragment
            .trim_fragment()
            .end_boundary_contacts()
            .iter()
            .any(|contact| contact.carrier().fragment_index() == 0)
    );
}

/// A circle must traverse each quadrant in order, including its return to the
/// seam, whether projected alone or followed by a line.
#[test]
fn finite_arc_full_circle_keeps_traversal() {
    let options = hypercurve::FiniteProjectionOptions::try_new(0.125).unwrap();
    for clockwise in [false, true] {
        let arc = CircularArc2::try_from_center(p(5, -2), p(5, -2), p(3, -2), clockwise).unwrap();
        let contour = Contour2::try_new(vec![Segment2::Arc(arc.clone())]).unwrap();
        let ring = contour.project_to_finite_ring(&options).unwrap();
        let sign = if clockwise { -1.0 } else { 1.0 };
        let mut vertices = ring.points().iter();
        for cardinal in [
            [5.0, -2.0],
            [3.0, -2.0 + 2.0 * sign],
            [1.0, -2.0],
            [3.0, -2.0 - 2.0 * sign],
            [5.0, -2.0],
        ] {
            assert!(vertices.any(|v| *v == cardinal), "missing {cardinal:?}");
        }
        let path =
            CurveString2::try_new(vec![Segment2::Arc(arc), line_segment(5, -2, 7, -2)]).unwrap();
        let sampled = path.project_to_finite_polyline(&options).unwrap();
        assert_eq!(
            &sampled.points()[..sampled.points().len() - 1],
            ring.points()
        );
        assert_eq!(sampled.points().last(), Some(&[7.0, -2.0]));
    }
}

/// The midpoint of every chord of this short unit-circle sweep must lie
/// within its requested sagitta of the circle.
#[test]
fn finite_arc_small_angle_respects_requested_chord_error() {
    let end = Point2::new(q(1048575, 1048577), q(2048, 1048577));
    let arc = CircularArc2::try_from_center(p(1, 0), end, p(0, 0), false).unwrap();
    let error = 1.0e-7;
    let path = CurveString2::try_new(vec![Segment2::Arc(arc)]).unwrap();
    let sampled = path
        .project_to_finite_polyline(&hypercurve::FiniteProjectionOptions::try_new(error).unwrap())
        .unwrap();
    assert!(sampled.points().len() >= 2);
    for pair in sampled.points().windows(2) {
        let x = pair[0][0].midpoint(pair[1][0]);
        let y = pair[0][1].midpoint(pair[1][1]);
        let sagitta = 1.0 - x.hypot(y);
        assert!(sagitta <= error, "sagitta {sagitta}");
    }
}

/// A positive dyadic radius below machine epsilon still admits distinct
/// binary64 endpoints and an ordinary relative display tolerance.
#[test]
fn finite_arc_sub_epsilon_radius_retains_endpoints() {
    let radius = 2.0_f64.powi(-60);
    let r = Real::try_from(radius).unwrap();
    let arc = CircularArc2::try_from_center(
        Point2::new(r.clone(), s(0)),
        Point2::new(s(0), r),
        p(0, 0),
        false,
    )
    .unwrap();
    let path = CurveString2::try_new(vec![Segment2::Arc(arc)]).unwrap();
    let sampled = path
        .project_to_finite_polyline(
            &hypercurve::FiniteProjectionOptions::try_new(radius / 8.0).unwrap(),
        )
        .unwrap();
    assert_eq!(sampled.points().first(), Some(&[radius, 0.0]));
    assert_eq!(sampled.points().last(), Some(&[0.0, radius]));
    assert!(sampled.points().len() > 2);
}

/// A near-half turn has an ordinary geometric sampling cost even when its
/// native half-angle tangent is enormous. The minor and major sweeps pass
/// through opposite vertical half-planes.
#[test]
fn finite_arc_near_antipodal_sweeps_remain_resolvable() {
    let k = Real::from(1_u64 << 63) * s(4);
    let square = &k * &k;
    let den = &square + Real::one();
    let end = Point2::new(
        ((Real::one() - &square) / &den).unwrap(),
        ((s(2) * k) / den).unwrap(),
    );
    let options = hypercurve::FiniteProjectionOptions::try_new(0.05).unwrap();
    for clockwise in [false, true] {
        let arc = CircularArc2::try_from_center(p(1, 0), end.clone(), p(0, 0), clockwise).unwrap();
        let path = CurveString2::try_new(vec![Segment2::Arc(arc)]).unwrap();
        let image = path.project_to_finite_polyline(&options).unwrap();
        let height = if clockwise { -1.0 } else { 1.0 };
        assert!(image.points().iter().any(|v| v[1] * height > 0.95));
        assert_eq!(
            image.points().last(),
            Some(&[
                end.x().to_f64_lossy().unwrap(),
                end.y().to_f64_lossy().unwrap()
            ])
        );
    }
}

/// Refusing the requested subdivision depth or an active solver budget must
/// leave the arc available for a complete projection on retry.
#[test]
fn finite_arc_exhaustion_preserves_retry() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let path = CurveString2::try_new(vec![Segment2::Arc(
        CircularArc2::try_from_center(p(1, 0), p(0, 1), p(0, 0), false).unwrap(),
    )])
    .unwrap();
    let sample = |error| {
        path.project_to_finite_polyline(
            &hypercurve::FiniteProjectionOptions::try_new(error).unwrap(),
        )
    };
    let refusal = CurveError::Blocked {
        reason: UncertaintyReason::BudgetExhausted,
    };
    assert_eq!(sample(1e-100).unwrap_err(), refusal);
    let denied = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::RootRefinement, 1).unwrap_err();
        assert_eq!(sample(0.05).unwrap_err(), refusal);
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let image = sample(0.05).unwrap();
    assert_eq!(image.points().first(), Some(&[1.0, 0.0]));
    assert_eq!(image.points().last(), Some(&[0.0, 1.0]));
}

/// The quarter-turn determinant for radius 2⁻⁶⁰⁰ underflows in binary64.
/// Its displayed endpoints and tolerance are still representable in a preview.
#[test]
fn finite_arc_preview_keeps_a_representable_tiny_quarter_turn() {
    let radius = 2.0_f64.powi(-600);
    let r = Real::try_from(radius).unwrap();
    let arc = CircularArc2::try_from_center(
        Point2::new(r.clone(), Real::zero()),
        Point2::new(Real::zero(), r),
        p(0, 0),
        false,
    )
    .unwrap();
    let path = CurveString2::try_new(vec![Segment2::Arc(arc)]).unwrap();
    let options = hypercurve::FiniteProjectionOptions::try_new(radius / 8.0).unwrap();
    let preview = hypercurve::CurvePreviewOptions::try_strict(1e-7, 1e-7).unwrap();
    let project = || path.project_to_finite_polyline(&options).unwrap();
    let projected = preview.evaluate(project);
    assert_eq!(projected.points().first(), Some(&[radius, 0.0]));
    assert_eq!(projected.points().last(), Some(&[0.0, radius]));
    assert!(projected.points().len() > 2);
    assert_eq!(projected, project());
}

/// Warming native decomposition in preview must preserve the exact major
/// sweep. Its determinant rounds to zero while its negative dot product
/// remains representable, which would misclassify a cold preview as a half turn.
#[test]
fn finite_arc_preview_cannot_publish_a_false_semicircle() {
    let radius = Real::try_from(2.0_f64.powi(-515)).unwrap();
    let k = Real::from(1_u64 << 60);
    let square = &k * &k;
    let den = Real::one() + &square;
    let end = Point2::new(
        (&radius * (Real::one() - square) / &den).unwrap(),
        (&radius * s(2) * k / den).unwrap(),
    );
    let arc = CircularArc2::try_from_center(Point2::new(radius, Real::zero()), end, p(0, 0), true)
        .unwrap();
    let preview = hypercurve::CurvePreviewOptions::try_strict(1e-7, 1e-7).unwrap();
    let _ = preview.evaluate(|| arc.rational_bezier_decomposition().unwrap());
    assert_eq!(
        arc.rational_bezier_decomposition().unwrap().spans().len(),
        3
    );
}

/// Leading line edges and neighboring circle charts do not consume a second
/// circular segment’s allowance. Check the exact cutoff and retry on the same string.
#[test]
fn finite_arc_chord_limit_counts_each_circular_segment() {
    let first = CircularArc2::try_from_center(p(1, 0), p(0, 1), p(0, 0), false).unwrap();
    let second = CircularArc2::try_from_center(p(0, 1), p(-1, 0), p(0, 0), false).unwrap();
    let options = hypercurve::FiniteProjectionOptions::try_new(0.05).unwrap();
    let quarter = CurveString2::try_new(vec![Segment2::Arc(first.clone())]).unwrap();
    let count = quarter
        .project_to_finite_polyline(&options)
        .unwrap()
        .points()
        .len()
        - 1;
    let path = CurveString2::try_new(vec![
        line_segment(3, 0, 1, 0),
        Segment2::Arc(first),
        Segment2::Arc(second),
    ])
    .unwrap();
    for limit in [0, count - 1] {
        assert_eq!(
            path.project_to_finite_polyline(&options.with_arc_chord_limit(limit))
                .unwrap_err(),
            CurveError::Blocked {
                reason: UncertaintyReason::BudgetExhausted
            }
        );
    }
    let result = path
        .project_to_finite_polyline(&options.with_arc_chord_limit(count))
        .unwrap();
    assert_eq!(result.points().len(), 2 + 2 * count);
    assert_eq!(result.points().first(), Some(&[3.0, 0.0]));
    assert_eq!(result.points().last(), Some(&[-1.0, 0.0]));
}

/// The forward cut from the antipode to the seam uses the final visit.
/// Its reverse choice of cuts traverses the other half of the same circle.
/// A seam-to-seam interval on this one turn has only one positive width.
#[test]
fn full_turn_point_trims_keep_both_seam_visits() {
    let seam = p(2, 0);
    let opposite = p(-2, 0);
    for clockwise in [false, true] {
        let lap = Segment2::Arc(
            CircularArc2::try_from_center(seam.clone(), seam.clone(), p(0, 0), clockwise).unwrap(),
        );
        let ring = CurveString2::try_new(vec![lap.clone()]).unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            hypercurve::evaluate_under(policy, || {
                let sign = if clockwise { -1 } else { 1 };
                for (a, b, t0, t1, height) in [
                    (&opposite, &seam, 1, 2, -2 * sign),
                    (&seam, &opposite, 0, 1, 2 * sign),
                ] {
                    let explicit = ring
                        .trim_between_parameters(
                            CurveStringTrimPoint2::new(0, q(t0, 2)),
                            CurveStringTrimPoint2::new(0, q(t1, 2)),
                        )
                        .unwrap();
                    let by_point = ring.trim_between_points(a, b).unwrap();
                    for part in [by_point, explicit] {
                        let [Segment2::Arc(arc)] = part.segments() else {
                            panic!("expected a half turn")
                        };
                        assert_eq!((arc.start(), arc.end()), (a, b));
                        assert_eq!(arc.center(), &p(0, 0));
                        assert_eq!(arc.radius_squared(), s(4));
                        assert_eq!(arc.is_clockwise(), clockwise);
                        let middle = p(0, height);
                        assert_eq!(arc.point_at_sweep_fraction(&q(1, 2)).unwrap(), middle);
                        let again = part.trim_between_points(&middle, b).unwrap();
                        assert_eq!((again.start(), again.end()), (Some(&middle), Some(b)));
                    }
                }
                assert_eq!(ring.trim_between_points(&seam, &seam).unwrap(), ring);
            })
            .certified()
            .unwrap();
        }
    }
}

/// The tail offers two different positive trims to the seam. Explicit
/// locations select either the short line or the line and the whole turn.
#[test]
fn full_turn_tail_cut_requires_a_visit() {
    let seam = p(2, 0);
    let lap = Segment2::Arc(
        CircularArc2::try_from_center(seam.clone(), seam.clone(), p(0, 0), false).unwrap(),
    );
    let tail = line_segment(4, 0, 2, 0);
    let path = CurveString2::try_new(vec![tail, lap.clone()]).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy,|| {
            let start=CurveStringTrimPoint2::new(0,q(1,2));
            for visit in 0..=1 {
                let result=path.trim_between_parameters(start.clone(),CurveStringTrimPoint2::new(1,s(visit))).unwrap();
                assert_eq!(result.len(),1+visit as usize);
                assert_line(&result.segments()[0],p(3,0),seam.clone());
                if visit==1 {assert_eq!(result.segments()[1],lap);}
            }
            let result = path.trim_between_points(&p(3, 0), &seam);
            assert!(matches!(
                result, Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::Boundary
            ));
        }).certified().unwrap();
    }
}

/// A join on either side of a lap aliases just one of its visits.
/// Neither a second lap nor a nonadjacent visit is such a join.
#[test]
fn full_turn_joins_and_cutters_keep_visit_identity() {
    let seam = p(2, 0);
    let opposite = p(-2, 0);
    let lap = Segment2::Arc(
        CircularArc2::try_from_center(seam.clone(), seam.clone(), p(0, 0), false).unwrap(),
    );
    let ring = CurveString2::try_new(vec![lap.clone()]).unwrap();
    let tail = line_segment(4, 0, 2, 0);
    let exit = line_segment(2, 0, 2, 2);
    let path = CurveString2::try_new(vec![tail.clone(), lap.clone(), exit.clone()]).unwrap();
    let twice = CurveString2::try_new(vec![lap.clone(), lap.clone()]).unwrap();
    let revisit = CurveString2::try_new(vec![lap, exit, line_segment(2, 2, 4, 0), tail]).unwrap();
    let tangent = |x| CurveString2::try_new(vec![line_segment(x, -1, x, 1)]).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            let Segment2::Arc(circle) = &ring.segments()[0] else {
                unreachable!()
            };
            assert_eq!(circle.sweep_fraction(&seam).unwrap(), Real::zero());
            assert_eq!(circle.point_at_sweep_fraction(&Real::one()).unwrap(), seam);
            assert_eq!(path.trim_between_points(&seam, &seam).unwrap(), ring);
            for (a, b, x, y) in [(&seam, &opposite, 2, -2), (&opposite, &seam, -2, 2)] {
                let cut = path.trim_between_points(a, b).unwrap();
                assert_eq!((cut.start(), cut.end()), (Some(a), Some(b)));
                assert_eq!(cut.len(), 1);
                assert_eq!(
                    ring.trim_between_curve_intersections(&tangent(x), &tangent(y))
                        .unwrap(),
                    cut
                );
            }
            for (source, b) in [
                (&path, p(2, 1)),
                (&twice, seam.clone()),
                (&revisit, opposite.clone()),
            ] {
                let result = source.trim_between_points(&seam, &b);
                assert!(matches!(
                    result, Err(ExactCurveError::Blocked(blocker))
                        if blocker.reason() == UncertaintyReason::Boundary
                ));
            }
        })
        .certified()
        .unwrap();
    }
}
