//! Contour cut provenance, marker admission and line/arc event retention under strict and preview policies.

#![allow(clippy::too_many_arguments)]
mod support;

use hypercurve::{
    ArcArcIntersection, BulgeVertex2, CircularArc2, Classification, Contour2, ContourFragment,
    ContourFragmentSet, ContourIntersection, ContourOperand, ContourSplitMarkers, CurveError,
    CurvePreviewOptions, ExactCurveError, LineArcIntersection, LineLineIntersection, LineSeg2,
    ParamRange, Point2, PredicatePolicy, Real, Segment2, SegmentIntersection, SegmentSplitMarker,
};
use proptest::prelude::*;

/// Convert an integer fixture coordinate or parameter to an exact scalar.
fn s(value: i32) -> Real {
    value.into()
}

/// Construct a rational marker parameter from integers with a nonzero denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (s(numerator) / s(denominator)).unwrap()
}

/// Construct a point on the integer fixture grid.
fn p(x: i32, y: i32) -> hypercurve::Point2 {
    hypercurve::Point2::new(s(x), s(y))
}

/// Set the start point and outgoing bulge of a closed contour edge.
fn vertex(x: i32, y: i32, bulge: i32) -> BulgeVertex2 {
    BulgeVertex2::new(p(x, y), s(bulge))
}

/// Close a sequence of bulge vertices and require valid fixture geometry.
fn contour(vertices: &[BulgeVertex2]) -> Contour2 {
    Contour2::from_bulge_vertices(vertices).unwrap()
}

/// Traverse four straight sides starting at the lower left of an ordered box.
fn rectangle(xmin: i32, ymin: i32, xmax: i32, ymax: i32) -> Contour2 {
    contour(&[
        vertex(xmin, ymin, 0),
        vertex(xmax, ymin, 0),
        vertex(xmax, ymax, 0),
        vertex(xmin, ymax, 0),
    ])
}

/// Close a quarter circle centered at (1, 0) with two straight edges.
fn arc_overlap_cutter() -> Contour2 {
    Contour2::try_new(vec![
        Segment2::Arc(CircularArc2::try_from_center(p(1, -1), p(2, 0), p(1, 0), false).unwrap()),
        Segment2::Line(LineSeg2::try_new(p(2, 0), p(2, -2)).unwrap()),
        Segment2::Line(LineSeg2::try_new(p(2, -2), p(1, -1)).unwrap()),
    ])
    .unwrap()
}

/// Select strict topology for exact contour fixtures.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

/// Evaluate with absolute and relative edge-preview tolerances of 1e-7.
fn preview<T>(evaluate: impl FnOnce() -> T) -> T {
    CurvePreviewOptions::try_strict(1e-7, 1e-7)
        .unwrap()
        .evaluate(evaluate)
}

/// Select the topology contract for one generated contour query.
#[derive(Clone, Copy)]
enum FragmentMode {
    /// Use strict predicates without display tolerances.
    Strict,
    /// Apply explicit display tolerances to the principal operation.
    Preview,
}

impl FragmentMode {
    /// Enter preview inside the explicit-policy scope so its tolerances reach the operation.
    fn evaluate<T>(self, operation: impl FnOnce() -> T) -> T {
        match self {
            Self::Strict => operation(),
            Self::Preview => preview(operation),
        }
    }

    /// Return the value or failure of a fixture intersection or split.
    fn value<T>(
        self,
        operation: impl FnOnce() -> hypercurve::ExactCurveResult<T>,
    ) -> hypercurve::ExactCurveResult<T> {
        crate::support::under_value(&PredicatePolicy::STRICT, || self.evaluate(operation))
    }

    /// Preserve split uncertainty and propagate invalid geometry to its assertion.
    fn classified<T>(
        self,
        operation: impl FnOnce() -> hypercurve::ExactCurveResult<T>,
    ) -> hypercurve::ExactCurveResult<Classification<T>> {
        crate::support::under_classified_result(&PredicatePolicy::STRICT, || {
            self.evaluate(operation)
        })
    }
}

/// Require the principal API to identify invalid topology with its kernel cause.
fn assert_exact_topology_error<T>(result: hypercurve::ExactCurveResult<T>) {
    match result {
        Err(ExactCurveError::Invalid {
            cause: CurveError::Topology(_),
            ..
        }) => {}
        Ok(_) => panic!("expected topology error"),
        Err(error) => panic!("expected topology error, got {error:?}"),
    }
}

/// Require a topology error directly from a fragment constructor.
fn assert_topology_error<T>(result: hypercurve::CurveResult<T>) {
    match result {
        Err(CurveError::Topology(_)) => {}
        Ok(_) => panic!("expected topology error"),
        Err(error) => panic!("expected topology error, got {error:?}"),
    }
}

/// Build a directed nonzero straight edge from integer coordinates.
fn line_segment(x0: i32, y0: i32, x1: i32, y1: i32) -> Segment2 {
    Segment2::Line(LineSeg2::try_new(p(x0, y0), p(x1, y1)).unwrap())
}

/// Two crossings partition the bottom edge of a rectangle at x = 1 and x = 3. Check the original edge and parameter range.
#[test]
fn contour_fragments_split_line_segments_at_point_events() {
    let a = rectangle(0, 0, 4, 4);
    let b = contour(&[
        vertex(3, -1, 0),
        vertex(3, 1, 0),
        vertex(1, 1, 0),
        vertex(1, -1, 0),
    ]);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    let fragments = crate::support::under_classified_result(&policy(), || {
        a.split_at_intersections(&events, ContourOperand::First)
    })
    .unwrap();
    let Classification::Decided(fragments) = fragments else {
        panic!("expected decided fragments");
    };

    assert_eq!(fragments.len(), 6);
    assert_eq!(fragments.fragments()[0].source_segment_index, 0);
    assert_eq!(fragments.fragments()[0].source_segment_start_point, p(0, 0));
    assert_eq!(fragments.fragments()[0].source_segment_end_point, p(4, 0));
    assert_eq!(fragments.fragments()[0].source_range.start(), &s(0));
    assert_eq!(fragments.fragments()[0].source_range.end(), &q(1, 4));
    assert_line(&fragments.fragments()[0].segment, p(0, 0), p(1, 0));
    assert_eq!(fragments.fragments()[1].source_segment_start_point, p(0, 0));
    assert_eq!(fragments.fragments()[1].source_segment_end_point, p(4, 0));
    assert_line(&fragments.fragments()[1].segment, p(1, 0), p(3, 0));
    assert_line(&fragments.fragments()[2].segment, p(3, 0), p(4, 0));
}

/// Accept an empty set and distinct cuts of one source, then reject a repeated cut.
#[test]
fn contour_fragment_set_constructor_rejects_duplicate_fragments() {
    ContourFragmentSet::new(Vec::new()).unwrap();

    let a = rectangle(0, 0, 4, 4);
    let b = contour(&[
        vertex(3, -1, 0),
        vertex(3, 1, 0),
        vertex(1, 1, 0),
        vertex(1, -1, 0),
    ]);
    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    let Classification::Decided(fragments) =
        crate::support::under_classified_result(&policy(), || {
            a.split_at_intersections(&events, ContourOperand::First)
        })
        .unwrap()
    else {
        panic!("expected decided fragments");
    };
    let first = fragments.fragments()[0].clone();
    let second = fragments.fragments()[1].clone();
    ContourFragmentSet::new(vec![first.clone(), second]).unwrap();
    assert_topology_error(ContourFragmentSet::new(vec![first.clone(), first]));
}

/// Replace the first operand index with the contour length and require a topology error.
#[test]
fn contour_split_rejects_events_outside_supplied_contour() {
    let a = rectangle(0, 0, 4, 4);
    let b = contour(&[
        vertex(3, -1, 0),
        vertex(3, 1, 0),
        vertex(1, 1, 0),
        vertex(1, -1, 0),
    ]);
    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    let mut forged_events = events.events().to_vec();
    match &mut forged_events[0] {
        ContourIntersection::Point(point) => point.a_segment_index = a.len(),
        ContourIntersection::Overlap(overlap) => overlap.a_segment_index = a.len(),
        ContourIntersection::Uncertain(uncertain) => uncertain.a_segment_index = a.len(),
    }
    let forged = hypercurve::ContourIntersectionSet::new(forged_events).unwrap();

    assert_exact_topology_error(crate::support::under_classified_result(&policy(), || {
        a.split_at_intersections(&forged, ContourOperand::First)
    }));
}

/// Reject an off-line midpoint even though its marker parameter lies in the source range.
#[test]
fn contour_fragments_reject_forged_line_split_marker_geometry() {
    let contour = rectangle(0, 0, 4, 4);
    let markers = ContourSplitMarkers::new(vec![
        vec![
            SegmentSplitMarker {
                segment_index: 0,
                param: s(0),
                point: p(0, 0),
            },
            SegmentSplitMarker {
                segment_index: 0,
                param: q(1, 2),
                point: p(2, 1),
            },
            SegmentSplitMarker {
                segment_index: 0,
                param: s(1),
                point: p(4, 0),
            },
        ],
        vec![
            SegmentSplitMarker {
                segment_index: 1,
                param: s(0),
                point: p(4, 0),
            },
            SegmentSplitMarker {
                segment_index: 1,
                param: s(1),
                point: p(4, 4),
            },
        ],
        vec![
            SegmentSplitMarker {
                segment_index: 2,
                param: s(0),
                point: p(4, 4),
            },
            SegmentSplitMarker {
                segment_index: 2,
                param: s(1),
                point: p(0, 4),
            },
        ],
        vec![
            SegmentSplitMarker {
                segment_index: 3,
                param: s(0),
                point: p(0, 4),
            },
            SegmentSplitMarker {
                segment_index: 3,
                param: s(1),
                point: p(0, 0),
            },
        ],
    ])
    .unwrap();

    assert_exact_topology_error(crate::support::under_classified_result(&policy(), || {
        ContourFragmentSet::from_split_markers(&contour, &markers)
    }));
}

/// Adjacent same-edge ranges may meet at one parameter. Reject reversed, empty, overlapping and out-of-domain ranges.
#[test]
fn contour_fragment_set_constructor_validates_source_ranges() {
    let base = ContourFragment {
        source_segment_index: 0,
        source_segment_start_point: p(0, 0),
        source_segment_end_point: p(4, 0),
        source_range: ParamRange::new(s(0), q(1, 2)),
        segment: line_segment(0, 0, 2, 0),
    };
    let adjacent = ContourFragment {
        source_segment_index: 0,
        source_segment_start_point: p(0, 0),
        source_segment_end_point: p(4, 0),
        source_range: ParamRange::new(q(1, 2), s(1)),
        segment: line_segment(2, 0, 4, 0),
    };
    ContourFragmentSet::new(vec![base.clone(), adjacent]).unwrap();

    let mut outside = base.clone();
    outside.source_range = ParamRange::new(s(-1), q(1, 2));
    assert_topology_error(ContourFragmentSet::new(vec![outside]));

    let mut zero = base.clone();
    zero.source_range = ParamRange::new(q(1, 2), q(1, 2));
    assert_topology_error(ContourFragmentSet::new(vec![zero]));

    let mut reversed = base.clone();
    reversed.source_range = ParamRange::new(q(1, 2), s(0));
    assert_topology_error(ContourFragmentSet::new(vec![reversed]));

    let overlapping = ContourFragment {
        source_segment_index: 0,
        source_segment_start_point: p(0, 0),
        source_segment_end_point: p(4, 0),
        source_range: ParamRange::new(q(1, 4), q(3, 4)),
        segment: line_segment(1, 0, 3, 0),
    };
    assert_topology_error(ContourFragmentSet::new(vec![base.clone(), overlapping]));

    let same_range_different_source = ContourFragment {
        source_segment_index: 1,
        source_segment_start_point: p(0, 1),
        source_segment_end_point: p(4, 1),
        source_range: base.source_range.clone(),
        segment: line_segment(0, 1, 2, 1),
    };
    ContourFragmentSet::new(vec![base, same_range_different_source]).unwrap();
}

/// Clip a horizontal overlap to the first rectangle and verify both resulting bottom-edge pieces.
#[test]
fn contour_fragments_split_line_segments_at_overlap_endpoints() {
    let a = rectangle(0, 0, 4, 4);
    let b = contour(&[
        vertex(2, 0, 0),
        vertex(6, 0, 0),
        vertex(6, -2, 0),
        vertex(2, -2, 0),
    ]);

    let events = crate::support::under_value(&policy(), || a.intersect_contour(&b)).unwrap();
    let Classification::Decided(fragments) =
        crate::support::under_classified_result(&policy(), || {
            a.split_at_intersections(&events, ContourOperand::First)
        })
        .unwrap()
    else {
        panic!("expected decided fragments");
    };

    assert_eq!(fragments.len(), 5);
    assert_line(&fragments.fragments()[0].segment, p(0, 0), p(2, 0));
    assert_line(&fragments.fragments()[1].segment, p(2, 0), p(4, 0));
}

/// A vertical diameter cuts two semicircles into four arcs with their original center.
#[test]
fn contour_fragments_split_arc_segments_at_event_points() {
    let circle = contour(&[vertex(0, 0, 1), vertex(2, 0, 1)]);
    let cutter = contour(&[
        vertex(1, -2, 0),
        vertex(1, 2, 0),
        vertex(3, 2, 0),
        vertex(3, -2, 0),
    ]);

    let events =
        crate::support::under_value(&policy(), || circle.intersect_contour(&cutter)).unwrap();
    let Classification::Decided(fragments) =
        crate::support::under_classified_result(&policy(), || {
            circle.split_at_intersections(&events, ContourOperand::First)
        })
        .unwrap()
    else {
        panic!("expected decided fragments");
    };

    assert_eq!(fragments.len(), 4);
    assert_arc(&fragments.fragments()[0].segment, p(0, 0), p(1, -1));
    assert_arc(&fragments.fragments()[1].segment, p(1, -1), p(2, 0));
    assert_arc(&fragments.fragments()[2].segment, p(2, 0), p(1, 1));
    assert_arc(&fragments.fragments()[3].segment, p(1, 1), p(0, 0));
}

/// Reject a midpoint on the opposite semicircle of the same supporting circle.
#[test]
fn contour_fragments_reject_forged_arc_split_marker_geometry() {
    let contour = contour(&[vertex(0, 0, 1), vertex(2, 0, 1)]);
    let markers = ContourSplitMarkers::new(vec![
        vec![
            SegmentSplitMarker {
                segment_index: 0,
                param: s(0),
                point: p(0, 0),
            },
            SegmentSplitMarker {
                segment_index: 0,
                param: q(1, 2),
                point: p(1, 1),
            },
            SegmentSplitMarker {
                segment_index: 0,
                param: s(1),
                point: p(2, 0),
            },
        ],
        vec![
            SegmentSplitMarker {
                segment_index: 1,
                param: s(0),
                point: p(2, 0),
            },
            SegmentSplitMarker {
                segment_index: 1,
                param: s(1),
                point: p(0, 0),
            },
        ],
    ])
    .unwrap();

    assert_exact_topology_error(crate::support::under_classified_result(&policy(), || {
        ContourFragmentSet::from_split_markers(&contour, &markers)
    }));
}

/// A quarter-circle overlap splits the lower semicircle once and preserves the upper one.
#[test]
fn contour_fragments_split_arc_segments_at_overlap_endpoints() {
    let circle = contour(&[vertex(0, 0, 1), vertex(2, 0, 1)]);
    let cutter = arc_overlap_cutter();

    let events =
        crate::support::under_value(&policy(), || circle.intersect_contour(&cutter)).unwrap();
    let Classification::Decided(fragments) =
        crate::support::under_classified_result(&policy(), || {
            circle.split_at_intersections(&events, ContourOperand::First)
        })
        .unwrap()
    else {
        panic!("expected decided arc overlap fragments");
    };

    assert_eq!(fragments.len(), 3);
    assert_arc(&fragments.fragments()[0].segment, p(0, 0), p(1, -1));
    assert_arc(&fragments.fragments()[1].segment, p(1, -1), p(2, 0));
    assert_arc(&fragments.fragments()[2].segment, p(2, 0), p(0, 0));
}

/// An off-circle marker is admissible only with active preview tolerances. Check its coordinates and the two arc pieces.
#[test]
fn explicit_arc_preview_uses_source_radius_for_near_circle_split_points() {
    let contour = Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(Point2::new(af(1.0), af(0.0)), af(1.0)),
        BulgeVertex2::new(Point2::new(af(-1.0), af(0.0)), af(1.0)),
    ])
    .unwrap();
    let almost_top = Point2::new(af(0.0), af(1.0 + 1e-12));
    let markers = ContourSplitMarkers::new(vec![
        vec![
            SegmentSplitMarker {
                segment_index: 0,
                param: af(0.0),
                point: Point2::new(af(1.0), af(0.0)),
            },
            SegmentSplitMarker {
                segment_index: 0,
                param: af(0.5),
                point: almost_top.clone(),
            },
            SegmentSplitMarker {
                segment_index: 0,
                param: af(1.0),
                point: Point2::new(af(-1.0), af(0.0)),
            },
        ],
        vec![
            SegmentSplitMarker {
                segment_index: 1,
                param: af(0.0),
                point: Point2::new(af(-1.0), af(0.0)),
            },
            SegmentSplitMarker {
                segment_index: 1,
                param: af(1.0),
                point: Point2::new(af(1.0), af(0.0)),
            },
        ],
    ])
    .unwrap();

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert_exact_topology_error(crate::support::under_value(&policy, || {
            ContourFragmentSet::from_split_markers(&contour, &markers)
        }));
        assert_exact_topology_error(preview(|| {
            crate::support::under_value(&policy, || {
                ContourFragmentSet::from_split_markers(&contour, &markers)
            })
        }));
    }

    let split = || ContourFragmentSet::from_split_markers(&contour, &markers);
    assert_exact_topology_error(FragmentMode::Strict.classified(split));
    let fragments = FragmentMode::Preview.value(split).unwrap();
    assert!(matches!(
        FragmentMode::Preview.classified(split).unwrap(),
        Classification::Decided(_)
    ));

    assert_eq!(fragments.len(), 3);
    assert_arc_approx(
        &fragments.fragments()[0].segment,
        (1.0, 0.0),
        (0.0, 1.0 + 1e-12),
    );
    assert_arc_approx(
        &fragments.fragments()[1].segment,
        (0.0, 1.0 + 1e-12),
        (-1.0, 0.0),
    );
}

/// Split both the lower semicircle and its nonadjacent vertical cutter at (1, -1).
#[test]
fn contour_self_fragments_split_nonadjacent_line_arc_crossing() {
    let contour = contour(&[
        vertex(0, 0, 1),
        vertex(2, 0, 0),
        vertex(3, 2, 0),
        vertex(1, 2, 0),
        vertex(1, -2, 0),
        vertex(3, -3, 0),
        vertex(-1, -3, 0),
    ]);

    let events = crate::support::under_value(&policy(), || contour.intersect_self()).unwrap();
    let Classification::Decided(fragments) =
        crate::support::under_classified_result(&policy(), || {
            contour.split_at_self_intersections(&events)
        })
        .unwrap()
    else {
        panic!("expected decided self-intersection fragments");
    };

    assert_eq!(fragments.len(), 9);
    assert_eq!(count_source_fragments(&fragments, 0), 2);
    assert_eq!(count_source_fragments(&fragments, 3), 2);
    assert_arc(&fragments.fragments()[0].segment, p(0, 0), p(1, -1));
    assert_arc(&fragments.fragments()[1].segment, p(1, -1), p(2, 0));
    assert_line(&fragments.fragments()[4].segment, p(1, 2), p(1, -1));
    assert_line(&fragments.fragments()[5].segment, p(1, -1), p(1, -2));
}

/// Reject a self-intersection referencing a nonexistent second segment.
#[test]
fn contour_self_split_rejects_events_outside_supplied_contour() {
    let contour = contour(&[
        vertex(0, 0, 1),
        vertex(2, 0, 0),
        vertex(3, 2, 0),
        vertex(1, 2, 0),
        vertex(1, -2, 0),
        vertex(3, -3, 0),
        vertex(-1, -3, 0),
    ]);
    let events = crate::support::under_value(&policy(), || contour.intersect_self()).unwrap();
    let mut forged_events = events.events().to_vec();
    match &mut forged_events[0] {
        ContourIntersection::Point(point) => point.b_segment_index = contour.len(),
        ContourIntersection::Overlap(overlap) => overlap.b_segment_index = contour.len(),
        ContourIntersection::Uncertain(uncertain) => uncertain.b_segment_index = contour.len(),
    }
    let forged = hypercurve::ContourIntersectionSet::new(forged_events).unwrap();

    assert_exact_topology_error(crate::support::under_classified_result(&policy(), || {
        contour.split_at_self_intersections(&forged)
    }));
}

/// Preserve the interior crossing of adjacent edges after filtering their shared endpoint.
#[test]
fn contour_self_fragments_split_adjacent_line_arc_extra_crossing() {
    let contour = contour(&[
        vertex(0, 0, 1),
        vertex(2, 0, 0),
        vertex(0, -2, 0),
        vertex(-1, 0, 0),
    ]);

    let events = crate::support::under_value(&policy(), || contour.intersect_self()).unwrap();
    let Classification::Decided(fragments) =
        crate::support::under_classified_result(&policy(), || {
            contour.split_at_self_intersections(&events)
        })
        .unwrap()
    else {
        panic!("expected decided self-intersection fragments");
    };

    assert_eq!(fragments.len(), 6);
    assert_eq!(count_source_fragments(&fragments, 0), 2);
    assert_eq!(count_source_fragments(&fragments, 1), 2);
    assert_arc(&fragments.fragments()[0].segment, p(0, 0), p(1, -1));
    assert_arc(&fragments.fragments()[1].segment, p(1, -1), p(2, 0));
    assert_line(&fragments.fragments()[2].segment, p(2, 0), p(1, -1));
    assert_line(&fragments.fragments()[3].segment, p(1, -1), p(0, -2));
}

/// Replay the fixed rotated arc pair and require a direct intersection and a contour event for the same indices.
#[test]
fn edge_preview_retains_rotated_arc_arc_event_regression() {
    let (first, second) = approx_mixed_pair_contours(
        2,
        49.85461434726879,
        0.9197730594020808,
        true,
        0.0,
        0.2,
        2.25,
        0.7165237049786178,
        2.861460986580769,
        0.45,
        false,
        2.9892002795974872,
        0.0,
        0.0,
    );
    for mode in [FragmentMode::Strict, FragmentMode::Preview] {
        let direct = mode
            .value(|| first.segments()[0].intersect_segment(&second.segments()[0]))
            .unwrap();
        assert!(
            relation_has_evidenceable_intersection(&direct),
            "direct arc-arc relation should retain the preview hit: {direct:?}"
        );

        let events = mode.value(|| first.intersect_contour(&second)).unwrap();
        assert!(
            events
                .events()
                .iter()
                .any(|event| event_on_pair(event, 0, 0)),
            "contour event pipeline should retain the preview arc-arc hit"
        );
    }
}

/// Replay both minimized fragment inputs in separate contours and in one
/// self-crossing contour. Each retained hit must split both source edges
/// under strict predicates and under the explicit preview policy.
#[test]
fn saved_arc_pair_and_rotated_secant_retain_source_fragments() {
    let check = |(first, second): (Contour2, Contour2), single: Contour2| {
        for mode in [FragmentMode::Strict, FragmentMode::Preview] {
            let pair = mode.value(|| first.intersect_contour(&second)).unwrap();
            assert!(pair.events().iter().any(|e| point_event_on_pair(e, 0, 0)));
            for (contour, operand) in [
                (&first, ContourOperand::First),
                (&second, ContourOperand::Second),
            ] {
                let pieces = mode
                    .value(|| contour.split_at_intersections(&pair, operand))
                    .unwrap();
                assert!(count_source_fragments(&pieces, 0) >= 2);
            }
            let events = mode.value(|| single.intersect_self()).unwrap();
            assert!(events.events().iter().any(|e| point_event_on_pair(e, 0, 3)));
            let pieces = mode
                .value(|| single.split_at_self_intersections(&events))
                .unwrap();
            for edge in [0, 3] {
                assert!(count_source_fragments(&pieces, edge) >= 2);
            }
        }
    };
    /// Give both contour constructors the identical binary64 inputs.
    macro_rules! replay {
        ($pair:ident, $single:ident, $($arg:expr),+ $(,)?) => {
            check($pair($($arg),+), $single($($arg),+))
        };
    }
    replay!(
        approx_mixed_pair_contours,
        approx_mixed_self_contour,
        2,
        44.932717281916645,
        0.8639468257903299,
        true,
        0.0,
        0.2,
        3.2461260606189586,
        0.45,
        5.463482337011447,
        2.2170557174465455,
        true,
        0.0,
        0.0,
        0.0
    );
    replay!(
        approx_rotated_secant_pair_contours,
        approx_rotated_secant_self_contour,
        24.469387006802453,
        0.5261053270399695,
        true,
        0.42961429501704784,
        13.358864590789569,
        4.302625430158791,
        0.0,
        0.10164849403853762
    );
}

/// Keep each generator's original case and shrink limits and read the
/// sibling corpus explicitly even without a crate root in this directory.
fn fragment_config(cases: u32) -> ProptestConfig {
    ProptestConfig {
        cases,
        max_shrink_iters: cases,
        failure_persistence: Some(Box::new(
            proptest::test_runner::FileFailurePersistence::WithSource("proptest-regressions"),
        )),
        ..ProptestConfig::default()
    }
}

proptest! {
    #![proptest_config(fragment_config(512))]

    /// Check that neither intersection nor splitting reports a radius mismatch on generated radial contours. Other declines are permitted here.
    #[test]
    fn approximate_arc_heavy_slices_do_not_surface_radius_mismatch(
        vertex_count in 3_usize..9,
        first_radii in proptest::collection::vec(0.7_f64..1.35, 8),
        second_radii in proptest::collection::vec(0.7_f64..1.35, 8),
        first_bulges in proptest::collection::vec(-0.85_f64..0.85, 8),
        second_bulges in proptest::collection::vec(-0.85_f64..0.85, 8),
        dx in -3.5_f64..3.5,
        dy in -3.5_f64..3.5,
        angle_shift in 0.0_f64..0.8,
    ) {
        let first = approx_radial_contour(vertex_count, &first_radii, &first_bulges, 0.0, 0.0, 0.0);
        let second = approx_radial_contour(vertex_count, &second_radii, &second_bulges, dx, dy, angle_shift);
        for mode in [FragmentMode::Strict, FragmentMode::Preview] {
            let events = match mode.value(|| first.intersect_contour(&second)) {
                Ok(events) => events,
                Err(error) => {
                    let no_radius_mismatch = !matches!(
                        error,
                        ExactCurveError::Invalid {
                            cause: CurveError::RadiusMismatch,
                            ..
                        }
                    );
                    prop_assert!(no_radius_mismatch);
                    continue;
                }
            };

            for (contour, operand) in [
                (&first, ContourOperand::First),
                (&second, ContourOperand::Second),
            ] {
                let split = mode.classified(|| contour.split_at_intersections(&events, operand));
                let no_radius_mismatch = !matches!(split, Err(ExactCurveError::Invalid { cause: CurveError::RadiusMismatch, .. }));
                prop_assert!(no_radius_mismatch,
                    "split returned RadiusMismatch for {operand:?}");
            }
        }
    }

    /// Require a point event on nonadjacent edges and multiple pieces on both sources whenever the split is decided.
    #[test]
    fn self_line_arc_slices_fuzz_nonadjacent_crossings(
        radius in 0.75_f64..30.0,
        x_fraction in 0.15_f64..0.85,
        top_scale in 1.1_f64..3.0,
        bottom_scale in 1.1_f64..3.0,
    ) {
        let x = 2.0 * radius * x_fraction;
        let contour = approx_self_line_arc_contour(
            radius,
            x,
            radius * top_scale,
            -radius * bottom_scale,
        );
        for mode in [FragmentMode::Strict, FragmentMode::Preview] {
            let events = mode.value(|| contour.intersect_self()).unwrap();

            prop_assert!(
                events.events().iter().any(|event| point_event_on_pair(event, 0, 3)),
                "expected a retained self line-arc point between arc segment 0 and line segment 3"
            );

            let split = mode.classified(|| contour.split_at_self_intersections(&events));
            let no_radius_mismatch = !matches!(split, Err(ExactCurveError::Invalid { cause: CurveError::RadiusMismatch, .. }));
            prop_assert!(no_radius_mismatch,
                "self split returned RadiusMismatch");
            let Classification::Decided(fragments) = split.unwrap() else {
                continue;
            };

            prop_assert!(count_source_fragments(&fragments, 0) >= 2);
            prop_assert!(count_source_fragments(&fragments, 3) >= 2);
        }
    }

    /// A scaled adjacent cutter must retain its interior crossing and cut both sources on a decided split.
    #[test]
    fn self_line_arc_slices_fuzz_adjacent_crossings(radius in 0.75_f64..30.0) {
        let contour = approx_adjacent_self_line_arc_contour(radius);
        for mode in [FragmentMode::Strict, FragmentMode::Preview] {
            let events = mode.value(|| contour.intersect_self()).unwrap();

            prop_assert!(
                events.events().iter().any(|event| point_event_on_pair(event, 0, 1)),
                "expected the interior adjacent line-arc crossing to remain after endpoint filtering"
            );

            let split = mode.classified(|| contour.split_at_self_intersections(&events));
            let no_radius_mismatch = !matches!(split, Err(ExactCurveError::Invalid { cause: CurveError::RadiusMismatch, .. }));
            prop_assert!(no_radius_mismatch,
                "adjacent self split returned RadiusMismatch");
            let Classification::Decided(fragments) = split.unwrap() else {
                continue;
            };

            prop_assert!(count_source_fragments(&fragments, 0) >= 2);
            prop_assert!(count_source_fragments(&fragments, 1) >= 2);
        }
    }
}

proptest! {
    #![proptest_config(fragment_config(1024))]

    /// Rotate and translate a semicircle with a secant in one contour and check the source indices of the cut.
    #[test]
    fn self_line_arc_slices_fuzz_rotated_secants(
        radius in 0.5_f64..60.0,
        arc_fraction in 0.01_f64..0.99,
        upper_arc in any::<bool>(),
        secant_offset in -0.85_f64..0.85,
        line_len_scale in 2.25_f64..16.0,
        rotation in 0.0_f64..std::f64::consts::TAU,
        tx in -75.0_f64..75.0,
        ty in -75.0_f64..75.0,
    ) {
        let contour = approx_rotated_secant_self_contour(
            radius,
            arc_fraction,
            upper_arc,
            secant_offset,
            line_len_scale,
            rotation,
            tx,
            ty,
        );
        for mode in [FragmentMode::Strict, FragmentMode::Preview] {
            let events = mode.value(|| contour.intersect_self()).unwrap();

            prop_assert!(
                events.events().iter().any(|event| point_event_on_pair(event, 0, 3)),
                "expected a retained rotated line-arc self-slice event on arc 0 and cutter 3"
            );

            let split = mode.classified(|| contour.split_at_self_intersections(&events));
            let no_radius_mismatch = !matches!(split, Err(ExactCurveError::Invalid { cause: CurveError::RadiusMismatch, .. }));
            prop_assert!(no_radius_mismatch,
                "rotated self split returned RadiusMismatch");
            let Classification::Decided(fragments) = split.unwrap() else {
                continue;
            };

            prop_assert!(count_source_fragments(&fragments, 0) >= 2);
            prop_assert!(count_source_fragments(&fragments, 3) >= 2);
        }
    }

    /// Check the secant event between two contours and both sets of source pieces when both splits complete.
    #[test]
    fn pair_line_arc_slices_fuzz_rotated_secants(
        radius in 0.5_f64..60.0,
        arc_fraction in 0.01_f64..0.99,
        upper_arc in any::<bool>(),
        secant_offset in -0.85_f64..0.85,
        line_len_scale in 2.25_f64..16.0,
        rotation in 0.0_f64..std::f64::consts::TAU,
        tx in -75.0_f64..75.0,
        ty in -75.0_f64..75.0,
    ) {
        let (arc_contour, cutter_contour) = approx_rotated_secant_pair_contours(
            radius,
            arc_fraction,
            upper_arc,
            secant_offset,
            line_len_scale,
            rotation,
            tx,
            ty,
        );
        for mode in [FragmentMode::Strict, FragmentMode::Preview] {
            let events =
                mode.value(|| arc_contour.intersect_contour(&cutter_contour)).unwrap();

            prop_assert!(
                events.events().iter().any(|event| point_event_on_pair(event, 0, 0)),
                "expected a retained rotated line-arc pair-slice event on arc 0 and cutter 0"
            );

            let first_split = mode.classified(|| arc_contour.split_at_intersections(&events, ContourOperand::First));
            let no_radius_mismatch = !matches!(first_split, Err(ExactCurveError::Invalid { cause: CurveError::RadiusMismatch, .. }));
            prop_assert!(no_radius_mismatch,
                "rotated pair split returned RadiusMismatch for first contour");
            let second_split = mode.classified(|| cutter_contour.split_at_intersections(&events, ContourOperand::Second));
            let no_radius_mismatch = !matches!(second_split, Err(ExactCurveError::Invalid { cause: CurveError::RadiusMismatch, .. }));
            prop_assert!(no_radius_mismatch,
                "rotated pair split returned RadiusMismatch for second contour");

            let Classification::Decided(first_fragments) = first_split.unwrap() else {
                continue;
            };
            let Classification::Decided(second_fragments) = second_split.unwrap() else {
                continue;
            };

            prop_assert!(count_source_fragments(&first_fragments, 0) >= 2);
            prop_assert!(count_source_fragments(&second_fragments, 0) >= 2);
        }
    }
}

proptest! {
    #![proptest_config(fragment_config(1024))]

    /// Require an intersecting generated pair and a contour event referencing it for each of the three segment combinations.
    #[test]
    fn contour_event_fuzz_retains_direct_mixed_segment_hits(
        segment_kind in 0_u8..3,
        radius in 0.75_f64..75.0,
        arc_fraction in 0.02_f64..0.98,
        upper_arc in any::<bool>(),
        secant_offset in -0.85_f64..0.85,
        line_angle in 0.2_f64..(std::f64::consts::PI - 0.2),
        line_len_scale in 2.25_f64..18.0,
        second_radius_scale in 0.45_f64..1.75,
        second_center_angle in 0.1_f64..(std::f64::consts::TAU - 0.1),
        second_sweep in 0.45_f64..2.7,
        second_clockwise in any::<bool>(),
        rotation in 0.0_f64..std::f64::consts::TAU,
        tx in -95.0_f64..95.0,
        ty in -95.0_f64..95.0,
    ) {
        let (first, second) = approx_mixed_pair_contours(
            segment_kind,
            radius,
            arc_fraction,
            upper_arc,
            secant_offset,
            line_angle,
            line_len_scale,
            second_radius_scale,
            second_center_angle,
            second_sweep,
            second_clockwise,
            rotation,
            tx,
            ty,
        );
        for mode in [FragmentMode::Strict, FragmentMode::Preview] {
            let direct = mode.value(|| first.segments()[0].intersect_segment(&second.segments()[0]))
            .unwrap();

            prop_assert!(
                relation_has_evidenceable_intersection(&direct),
                "mixed pair generator should place a direct segment hit: {direct:?}"
            );

            let events = mode.value(|| first.intersect_contour(&second)).unwrap();
            prop_assert!(
                events.events().iter().any(|event| event_on_pair(event, 0, 0)),
                "contour event pipeline lost a direct mixed segment hit: {direct:?}"
            );
        }
    }

    /// Track the generated hit on edges zero and three through self-intersection and any decided self-split.
    #[test]
    fn self_event_fuzz_retains_direct_mixed_segment_hits(
        segment_kind in 0_u8..3,
        radius in 0.75_f64..75.0,
        arc_fraction in 0.02_f64..0.98,
        upper_arc in any::<bool>(),
        secant_offset in -0.85_f64..0.85,
        line_angle in 0.2_f64..(std::f64::consts::PI - 0.2),
        line_len_scale in 2.25_f64..18.0,
        second_radius_scale in 0.45_f64..1.75,
        second_center_angle in 0.1_f64..(std::f64::consts::TAU - 0.1),
        second_sweep in 0.45_f64..2.7,
        second_clockwise in any::<bool>(),
        rotation in 0.0_f64..std::f64::consts::TAU,
        tx in -95.0_f64..95.0,
        ty in -95.0_f64..95.0,
    ) {
        let contour = approx_mixed_self_contour(
            segment_kind,
            radius,
            arc_fraction,
            upper_arc,
            secant_offset,
            line_angle,
            line_len_scale,
            second_radius_scale,
            second_center_angle,
            second_sweep,
            second_clockwise,
            rotation,
            tx,
            ty,
        );
        for mode in [FragmentMode::Strict, FragmentMode::Preview] {
            let direct = mode.value(|| contour.segments()[0].intersect_segment(&contour.segments()[3]))
            .unwrap();

            prop_assert!(
                relation_has_evidenceable_intersection(&direct),
                "mixed self generator should place a direct segment hit: {direct:?}"
            );

            let events = mode.value(|| contour.intersect_self()).unwrap();
            prop_assert!(
                events.events().iter().any(|event| event_on_pair(event, 0, 3)),
                "self event pipeline lost a direct mixed segment hit: {direct:?}"
            );

            let split = mode.classified(|| contour.split_at_self_intersections(&events));
            let no_radius_mismatch = !matches!(split, Err(ExactCurveError::Invalid { cause: CurveError::RadiusMismatch, .. }));
            prop_assert!(no_radius_mismatch,
                "mixed self split returned RadiusMismatch");
            let Classification::Decided(fragments) = split.unwrap() else {
                continue;
            };

            prop_assert!(count_source_fragments(&fragments, 0) >= 2);
            prop_assert!(count_source_fragments(&fragments, 3) >= 2);
        }
    }
}

/// Check that a fragment remains a line between the expected traversal endpoints.
fn assert_line(segment: &Segment2, start: hypercurve::Point2, end: hypercurve::Point2) {
    let Segment2::Line(line) = segment else {
        panic!("expected line fragment");
    };
    assert_eq!(line.start(), &start);
    assert_eq!(line.end(), &end);
}

/// Check traversal endpoints and the original supporting center (1, 0).
fn assert_arc(segment: &Segment2, start: hypercurve::Point2, end: hypercurve::Point2) {
    let Segment2::Arc(arc) = segment else {
        panic!("expected arc fragment");
    };
    assert_eq!(arc.start(), &start);
    assert_eq!(arc.end(), &end);
    assert_eq!(arc.center(), &p(1, 0));
}

/// Count output pieces attributed to one source segment index.
fn count_source_fragments(fragments: &ContourFragmentSet, source_segment_index: usize) -> usize {
    fragments
        .fragments()
        .iter()
        .filter(|fragment| fragment.source_segment_index == source_segment_index)
        .count()
}

/// Import the exact binary value of a finite generated floating-point input.
fn af(value: f64) -> Real {
    Real::try_from(value).unwrap()
}

/// Import the two finite generated coordinates of a point.
fn ap(x: f64, y: f64) -> Point2 {
    Point2::new(af(x), af(y))
}

/// Import a generated point and the bulge of its outgoing contour edge.
fn av(x: f64, y: f64, bulge: f64) -> BulgeVertex2 {
    BulgeVertex2::new(ap(x, y), af(bulge))
}

/// Close a lower semicircle and a nonadjacent vertical cutter through the interior of its diameter.
fn approx_self_line_arc_contour(radius: f64, x: f64, top: f64, bottom: f64) -> Contour2 {
    Contour2::from_bulge_vertices(&[
        av(0.0, 0.0, 1.0),
        av(2.0 * radius, 0.0, 0.0),
        av(3.0 * radius, top, 0.0),
        av(x, top, 0.0),
        av(x, bottom, 0.0),
        av(3.0 * radius, bottom - radius, 0.0),
        av(-radius, bottom - radius, 0.0),
    ])
    .unwrap()
}

/// Follow the semicircle with a diagonal cutter that meets it again away from their join.
fn approx_adjacent_self_line_arc_contour(radius: f64) -> Contour2 {
    Contour2::from_bulge_vertices(&[
        av(0.0, 0.0, 1.0),
        av(2.0 * radius, 0.0, 0.0),
        av(0.0, -2.0 * radius, 0.0),
        av(-radius, 0.0, 0.0),
    ])
    .unwrap()
}

/// Cartesian generator coordinates before exact binary-value import into the geometry model.
#[derive(Clone, Copy, Debug)]
struct FPoint {
    /// Horizontal generator coordinate.
    x: f64,
    /// Vertical generator coordinate.
    y: f64,
}

/// Embed the transformed semicircle and secant at indices zero and three of one closed contour.
fn approx_rotated_secant_self_contour(
    radius: f64,
    arc_fraction: f64,
    upper_arc: bool,
    secant_offset: f64,
    line_len_scale: f64,
    rotation: f64,
    tx: f64,
    ty: f64,
) -> Contour2 {
    let data = rotated_secant_geometry(
        radius,
        arc_fraction,
        upper_arc,
        secant_offset,
        line_len_scale,
        rotation,
        tx,
        ty,
    );
    let route = route_scale(radius, line_len_scale);
    let c1 = transform_point(FPoint { x: route, y: route }, rotation, tx, ty);
    let c2 = transform_point(
        FPoint {
            x: -route,
            y: route,
        },
        rotation,
        tx,
        ty,
    );

    Contour2::from_bulge_vertices(&[
        av(data.arc_start.x, data.arc_start.y, data.bulge),
        av(data.arc_end.x, data.arc_end.y, 0.0),
        av(c1.x, c1.y, 0.0),
        av(data.line_start.x, data.line_start.y, 0.0),
        av(data.line_end.x, data.line_end.y, 0.0),
        av(c2.x, c2.y, 0.0),
    ])
    .unwrap()
}

/// Make the transformed target arc part of a circle and the secant the first edge of a narrow rectangle.
fn approx_rotated_secant_pair_contours(
    radius: f64,
    arc_fraction: f64,
    upper_arc: bool,
    secant_offset: f64,
    line_len_scale: f64,
    rotation: f64,
    tx: f64,
    ty: f64,
) -> (Contour2, Contour2) {
    let data = rotated_secant_geometry(
        radius,
        arc_fraction,
        upper_arc,
        secant_offset,
        line_len_scale,
        rotation,
        tx,
        ty,
    );
    let width = radius * 0.2 + 0.25;
    let normal = FPoint {
        x: -data.line_dir.y * width,
        y: data.line_dir.x * width,
    };
    let cutter_offset_end = FPoint {
        x: data.line_end.x + normal.x,
        y: data.line_end.y + normal.y,
    };
    let cutter_offset_start = FPoint {
        x: data.line_start.x + normal.x,
        y: data.line_start.y + normal.y,
    };

    let arc_contour = Contour2::from_bulge_vertices(&[
        av(data.arc_start.x, data.arc_start.y, data.bulge),
        av(data.arc_end.x, data.arc_end.y, data.bulge),
    ])
    .unwrap();
    let cutter_contour = Contour2::from_bulge_vertices(&[
        av(data.line_start.x, data.line_start.y, 0.0),
        av(data.line_end.x, data.line_end.y, 0.0),
        av(cutter_offset_end.x, cutter_offset_end.y, 0.0),
        av(cutter_offset_start.x, cutter_offset_start.y, 0.0),
    ])
    .unwrap();

    (arc_contour, cutter_contour)
}

/// Build two contours whose leading edges form a line pair, an arc and secant, or an arc pair.
fn approx_mixed_pair_contours(
    segment_kind: u8,
    radius: f64,
    arc_fraction: f64,
    upper_arc: bool,
    secant_offset: f64,
    line_angle: f64,
    line_len_scale: f64,
    second_radius_scale: f64,
    second_center_angle: f64,
    second_sweep: f64,
    second_clockwise: bool,
    rotation: f64,
    tx: f64,
    ty: f64,
) -> (Contour2, Contour2) {
    match segment_kind % 3 {
        0 => approx_line_line_pair_contours(
            radius,
            arc_fraction,
            line_angle,
            line_len_scale,
            rotation,
            tx,
            ty,
        ),
        1 => approx_rotated_secant_pair_contours(
            radius,
            arc_fraction,
            upper_arc,
            secant_offset,
            line_len_scale,
            rotation,
            tx,
            ty,
        ),
        _ => approx_arc_arc_pair_contours(
            radius,
            arc_fraction,
            upper_arc,
            line_len_scale,
            second_radius_scale,
            second_center_angle,
            second_sweep,
            second_clockwise,
            rotation,
            tx,
            ty,
        ),
    }
}

/// Place one of the three target edge combinations at indices zero and three of the same contour.
fn approx_mixed_self_contour(
    segment_kind: u8,
    radius: f64,
    arc_fraction: f64,
    upper_arc: bool,
    secant_offset: f64,
    line_angle: f64,
    line_len_scale: f64,
    second_radius_scale: f64,
    second_center_angle: f64,
    second_sweep: f64,
    second_clockwise: bool,
    rotation: f64,
    tx: f64,
    ty: f64,
) -> Contour2 {
    match segment_kind % 3 {
        0 => approx_line_line_self_contour(
            radius,
            arc_fraction,
            line_angle,
            line_len_scale,
            rotation,
            tx,
            ty,
        ),
        1 => approx_rotated_secant_self_contour(
            radius,
            arc_fraction,
            upper_arc,
            secant_offset,
            line_len_scale,
            rotation,
            tx,
            ty,
        ),
        _ => approx_arc_arc_self_contour(
            radius,
            arc_fraction,
            upper_arc,
            line_len_scale,
            second_radius_scale,
            second_center_angle,
            second_sweep,
            second_clockwise,
            rotation,
            tx,
            ty,
        ),
    }
}

/// Close each crossing line with a separate offset return path before applying the rigid transform.
fn approx_line_line_pair_contours(
    radius: f64,
    crossing_fraction: f64,
    line_angle: f64,
    line_len_scale: f64,
    rotation: f64,
    tx: f64,
    ty: f64,
) -> (Contour2, Contour2) {
    let (a_start, a_end, b_start, b_end) =
        line_line_targets(radius, crossing_fraction, line_angle, line_len_scale);
    let route = route_scale(radius, line_len_scale);
    (
        transformed_target_contour(a_start, a_end, 0.0, route, rotation, tx, ty),
        transformed_target_contour(b_start, b_end, 0.0, route * 0.75, rotation, tx, ty),
    )
}

/// Join the two crossing lines through distant vertices while keeping their target indices fixed.
fn approx_line_line_self_contour(
    radius: f64,
    crossing_fraction: f64,
    line_angle: f64,
    line_len_scale: f64,
    rotation: f64,
    tx: f64,
    ty: f64,
) -> Contour2 {
    let (a_start, a_end, b_start, b_end) =
        line_line_targets(radius, crossing_fraction, line_angle, line_len_scale);
    let route = route_scale(radius, line_len_scale);
    Contour2::from_bulge_vertices(&[
        transformed_vertex(a_start, 0.0, rotation, tx, ty),
        transformed_vertex(a_end, 0.0, rotation, tx, ty),
        transformed_vertex(FPoint { x: route, y: route }, 0.0, rotation, tx, ty),
        transformed_vertex(b_start, 0.0, rotation, tx, ty),
        transformed_vertex(b_end, 0.0, rotation, tx, ty),
        transformed_vertex(
            FPoint {
                x: -route,
                y: -route,
            },
            0.0,
            rotation,
            tx,
            ty,
        ),
    ])
    .unwrap()
}

/// Center the oblique cutter at the requested interior fraction of the horizontal diameter.
fn line_line_targets(
    radius: f64,
    crossing_fraction: f64,
    line_angle: f64,
    line_len_scale: f64,
) -> (FPoint, FPoint, FPoint, FPoint) {
    let a_start = FPoint { x: -radius, y: 0.0 };
    let a_end = FPoint { x: radius, y: 0.0 };
    let crossing = FPoint {
        x: -radius + 2.0 * radius * crossing_fraction,
        y: 0.0,
    };
    let len = radius * line_len_scale + 1.0;
    let dir = FPoint {
        x: line_angle.cos(),
        y: line_angle.sin(),
    };
    let b_start = FPoint {
        x: crossing.x - len * dir.x,
        y: crossing.y - len * dir.y,
    };
    let b_end = FPoint {
        x: crossing.x + len * dir.x,
        y: crossing.y + len * dir.y,
    };
    (a_start, a_end, b_start, b_end)
}

/// Close the target arcs separately using their signed bulges and offset return paths.
fn approx_arc_arc_pair_contours(
    radius: f64,
    arc_fraction: f64,
    upper_arc: bool,
    line_len_scale: f64,
    second_radius_scale: f64,
    second_center_angle: f64,
    second_sweep: f64,
    second_clockwise: bool,
    rotation: f64,
    tx: f64,
    ty: f64,
) -> (Contour2, Contour2) {
    let data = arc_arc_targets(
        radius,
        arc_fraction,
        upper_arc,
        second_radius_scale,
        second_center_angle,
        second_sweep,
        second_clockwise,
    );
    let route = route_scale(radius, line_len_scale);
    let first_width = if upper_arc { -route } else { route };
    let second_width = if second_clockwise {
        -route * 0.75
    } else {
        route * 0.75
    };
    (
        transformed_target_contour(
            data.first_start,
            data.first_end,
            data.first_bulge,
            first_width,
            rotation,
            tx,
            ty,
        ),
        transformed_target_contour(
            data.second_start,
            data.second_end,
            data.second_bulge,
            second_width,
            rotation,
            tx,
            ty,
        ),
    )
}

/// Place the two intersecting bulged edges in one contour with straight return edges.
fn approx_arc_arc_self_contour(
    radius: f64,
    arc_fraction: f64,
    upper_arc: bool,
    line_len_scale: f64,
    second_radius_scale: f64,
    second_center_angle: f64,
    second_sweep: f64,
    second_clockwise: bool,
    rotation: f64,
    tx: f64,
    ty: f64,
) -> Contour2 {
    let data = arc_arc_targets(
        radius,
        arc_fraction,
        upper_arc,
        second_radius_scale,
        second_center_angle,
        second_sweep,
        second_clockwise,
    );
    let route = route_scale(radius, line_len_scale);
    Contour2::from_bulge_vertices(&[
        transformed_vertex(data.first_start, data.first_bulge, rotation, tx, ty),
        transformed_vertex(data.first_end, 0.0, rotation, tx, ty),
        transformed_vertex(FPoint { x: route, y: route }, 0.0, rotation, tx, ty),
        transformed_vertex(data.second_start, data.second_bulge, rotation, tx, ty),
        transformed_vertex(data.second_end, 0.0, rotation, tx, ty),
        transformed_vertex(
            FPoint {
                x: -route,
                y: -route,
            },
            0.0,
            rotation,
            tx,
            ty,
        ),
    ])
    .unwrap()
}

/// Endpoints and signed bulges for two arcs sharing a constructed target point.
#[derive(Clone, Copy, Debug)]
struct ArcArcTargets {
    /// Left diameter endpoint of the first circle.
    first_start: FPoint,
    /// Right diameter endpoint of the first circle.
    first_end: FPoint,
    /// Sign selecting the upper or lower semicircle.
    first_bulge: f64,
    /// Point half a signed sweep before the target.
    second_start: FPoint,
    /// Point half a signed sweep after the target.
    second_end: FPoint,
    /// Tangent of one quarter of the signed second sweep.
    second_bulge: f64,
}

/// Place the center of the second circle relative to a point on the first semicircle and center its signed sweep on that point.
fn arc_arc_targets(
    radius: f64,
    arc_fraction: f64,
    upper_arc: bool,
    second_radius_scale: f64,
    second_center_angle: f64,
    second_sweep: f64,
    second_clockwise: bool,
) -> ArcArcTargets {
    let target_x = -radius + 2.0 * radius * arc_fraction;
    let target_y = if upper_arc { 1.0 } else { -1.0 }
        * (radius.mul_add(radius, -(target_x * target_x)))
            .max(0.0)
            .sqrt();
    let target_angle = target_y.atan2(target_x);
    let second_radius = radius * second_radius_scale + 0.25;
    let second_target_angle = target_angle + second_center_angle;
    let second_center = FPoint {
        x: target_x - second_radius * second_target_angle.cos(),
        y: target_y - second_radius * second_target_angle.sin(),
    };
    let signed_sweep = if second_clockwise {
        -second_sweep
    } else {
        second_sweep
    };
    let second_start_angle = second_target_angle - signed_sweep * 0.5;
    let second_end_angle = second_target_angle + signed_sweep * 0.5;

    ArcArcTargets {
        first_start: FPoint { x: -radius, y: 0.0 },
        first_end: FPoint { x: radius, y: 0.0 },
        first_bulge: if upper_arc { -1.0 } else { 1.0 },
        second_start: FPoint {
            x: second_center.x + second_radius * second_start_angle.cos(),
            y: second_center.y + second_radius * second_start_angle.sin(),
        },
        second_end: FPoint {
            x: second_center.x + second_radius * second_end_angle.cos(),
            y: second_center.y + second_radius * second_end_angle.sin(),
        },
        second_bulge: (signed_sweep * 0.25).tan(),
    }
}

/// Close an edge with three straight sides on its signed normal side, then rotate and translate each vertex.
fn transformed_target_contour(
    start: FPoint,
    end: FPoint,
    bulge: f64,
    signed_width: f64,
    rotation: f64,
    tx: f64,
    ty: f64,
) -> Contour2 {
    let dx = end.x - start.x;
    let dy = end.y - start.y;
    let len = dx.hypot(dy);
    let normal = FPoint {
        x: -dy / len,
        y: dx / len,
    };
    let route_end = FPoint {
        x: end.x + normal.x * signed_width,
        y: end.y + normal.y * signed_width,
    };
    let route_start = FPoint {
        x: start.x + normal.x * signed_width,
        y: start.y + normal.y * signed_width,
    };

    Contour2::from_bulge_vertices(&[
        transformed_vertex(start, bulge, rotation, tx, ty),
        transformed_vertex(end, 0.0, rotation, tx, ty),
        transformed_vertex(route_end, 0.0, rotation, tx, ty),
        transformed_vertex(route_start, 0.0, rotation, tx, ty),
    ])
    .unwrap()
}

/// Rigidly transform one generator point while preserving its outgoing bulge.
fn transformed_vertex(point: FPoint, bulge: f64, rotation: f64, tx: f64, ty: f64) -> BulgeVertex2 {
    let point = transform_point(point, rotation, tx, ty);
    av(point.x, point.y, bulge)
}

/// Transformed diameter, directed secant and semicircle orientation for a prescribed crossing.
#[derive(Clone, Copy, Debug)]
struct SecantGeometry {
    /// Transformed left endpoint of the diameter.
    arc_start: FPoint,
    /// Transformed right endpoint of the diameter.
    arc_end: FPoint,
    /// Transformed secant endpoint before the crossing.
    line_start: FPoint,
    /// Transformed secant endpoint after the crossing.
    line_end: FPoint,
    /// Rotated unit direction used to offset the cutter.
    line_dir: FPoint,
    /// Signed unit bulge selecting the target semicircle.
    bulge: f64,
}

/// Choose a point on the specified half circle, tilt its radius to form the secant and transform the whole fixture.
fn rotated_secant_geometry(
    radius: f64,
    arc_fraction: f64,
    upper_arc: bool,
    secant_offset: f64,
    line_len_scale: f64,
    rotation: f64,
    tx: f64,
    ty: f64,
) -> SecantGeometry {
    let local_arc_start = FPoint { x: -radius, y: 0.0 };
    let local_arc_end = FPoint { x: radius, y: 0.0 };
    let target_x = -radius + (2.0 * radius * arc_fraction);
    let target_y = if upper_arc { 1.0 } else { -1.0 }
        * (radius.mul_add(radius, -(target_x * target_x)))
            .max(0.0)
            .sqrt();
    let radial_angle = target_y.atan2(target_x);
    let line_angle = radial_angle + secant_offset;
    let line_len = radius * line_len_scale + 1.0;
    let dir = FPoint {
        x: line_angle.cos(),
        y: line_angle.sin(),
    };
    let local_line_start = FPoint {
        x: target_x - line_len * dir.x,
        y: target_y - line_len * dir.y,
    };
    let local_line_end = FPoint {
        x: target_x + line_len * dir.x,
        y: target_y + line_len * dir.y,
    };

    let rotated_dir = FPoint {
        x: dir.x * rotation.cos() - dir.y * rotation.sin(),
        y: dir.x * rotation.sin() + dir.y * rotation.cos(),
    };

    SecantGeometry {
        arc_start: transform_point(local_arc_start, rotation, tx, ty),
        arc_end: transform_point(local_arc_end, rotation, tx, ty),
        line_start: transform_point(local_line_start, rotation, tx, ty),
        line_end: transform_point(local_line_end, rotation, tx, ty),
        line_dir: rotated_dir,
        bulge: if upper_arc { -1.0 } else { 1.0 },
    }
}

/// Size the return path from the circle radius and relative cutter length.
fn route_scale(radius: f64, line_len_scale: f64) -> f64 {
    radius * (line_len_scale + 4.0) + 10.0
}

/// Rotate about the generator origin and then translate in world coordinates.
fn transform_point(point: FPoint, rotation: f64, tx: f64, ty: f64) -> FPoint {
    FPoint {
        x: point.x * rotation.cos() - point.y * rotation.sin() + tx,
        y: point.x * rotation.sin() + point.y * rotation.cos() + ty,
    }
}

/// Match a finite point event attributed to the requested segment pair.
fn point_event_on_pair(event: &ContourIntersection, first: usize, second: usize) -> bool {
    matches!(
        event,
        ContourIntersection::Point(point)
            if point.a_segment_index == first && point.b_segment_index == second
    )
}

/// Match the segment indices of a point, overlap or uncertain event.
fn event_on_pair(event: &ContourIntersection, first: usize, second: usize) -> bool {
    match event {
        ContourIntersection::Point(point) => {
            point.a_segment_index == first && point.b_segment_index == second
        }
        ContourIntersection::Overlap(overlap) => {
            overlap.a_segment_index == first && overlap.b_segment_index == second
        }
        ContourIntersection::Uncertain(uncertain) => {
            uncertain.a_segment_index == first && uncertain.b_segment_index == second
        }
    }
}

/// Require an explicit point or positive-length overlap in the direct segment relation.
fn relation_has_evidenceable_intersection(relation: &SegmentIntersection) -> bool {
    match relation {
        SegmentIntersection::LineLine(LineLineIntersection::None)
        | SegmentIntersection::LineLine(LineLineIntersection::Uncertain { .. }) => false,
        SegmentIntersection::LineLine(
            LineLineIntersection::Point { .. } | LineLineIntersection::Overlap { .. },
        ) => true,
        SegmentIntersection::LineArc { result, .. } => matches!(
            result,
            LineArcIntersection::Point(_) | LineArcIntersection::TwoPoints { .. }
        ),
        SegmentIntersection::ArcArc(ArcArcIntersection::None)
        | SegmentIntersection::ArcArc(ArcArcIntersection::Uncertain { .. }) => false,
        SegmentIntersection::ArcArc(
            ArcArcIntersection::Point(_)
            | ArcArcIntersection::TwoPoints { .. }
            | ArcArcIntersection::Overlap { .. }
            | ArcArcIntersection::OverlapAndPoint { .. }
            | ArcArcIntersection::TwoOverlaps(_),
        ) => true,
    }
}

/// Place vertices on sampled radial rays and choose a mix of bulged and straight edges near zero bulge.
fn approx_radial_contour(
    vertex_count: usize,
    radii: &[f64],
    bulges: &[f64],
    dx: f64,
    dy: f64,
    angle_shift: f64,
) -> Contour2 {
    let vertices: Vec<_> = (0..vertex_count)
        .map(|index| {
            let angle = angle_shift + index as f64 * std::f64::consts::TAU / vertex_count as f64;
            let radius = 10.0 * radii[index];
            let raw_bulge = bulges[index];
            let bulge = if raw_bulge.abs() < 0.05 {
                if index % 3 == 0 { 0.0 } else { 0.2 }
            } else {
                raw_bulge
            };
            BulgeVertex2::new(
                Point2::new(af(dx + radius * angle.cos()), af(dy + radius * angle.sin())),
                af(bulge),
            )
        })
        .collect();

    Contour2::from_bulge_vertices(&vertices).unwrap()
}

/// Check the arc variant and both preview endpoints in traversal order.
fn assert_arc_approx(segment: &Segment2, start: (f64, f64), end: (f64, f64)) {
    let Segment2::Arc(arc) = segment else {
        panic!("expected approximate arc fragment");
    };
    assert_approx_point(arc.start(), start);
    assert_approx_point(arc.end(), end);
}

/// Compare the displayed coordinates component by component with absolute tolerance 1e-9.
fn assert_approx_point(point: &Point2, expected: (f64, f64)) {
    let x = point.x().to_f64_lossy().unwrap();
    let y = point.y().to_f64_lossy().unwrap();
    assert!((x - expected.0).abs() <= 1e-9, "x mismatch: {x}");
    assert!((y - expected.1).abs() <= 1e-9, "y mismatch: {y}");
}
