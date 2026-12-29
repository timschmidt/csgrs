//! Exercise native contour admission, unordered arrangements, point location and
//! measurements, including empty regions and open boundaries.

use crate::CurveCertainty;
use crate::{
    BulgeVertex2, CircularArc2, Classification, Contour2, CurveContext, CurveError, CurveRegion2,
    CurveString2, ExactCurveError, ExactCurveResult, FillRule, FiniteProjectionOptions, Real,
    RegionPointLocation, Segment2, SegmentKindCounts, UncertaintyReason,
    finite_polyline_vertex_centroid, finite_ring_signed_area,
};
use proptest::prelude::*;

use crate::test_support::{certified, point as p, scalar as s};

/// Make an integer vertex with zero bulge so the outgoing edge is straight.
fn vertex(x: i32, y: i32) -> BulgeVertex2 {
    BulgeVertex2::new(p(x, y), s(0))
}

/// Build a counterclockwise rectangle from strictly ordered integer extrema.
fn rectangle(xmin: i32, ymin: i32, xmax: i32, ymax: i32) -> Contour2 {
    Contour2::from_bulge_vertices(&[
        vertex(xmin, ymin),
        vertex(xmax, ymin),
        vertex(xmax, ymax),
        vertex(xmin, ymax),
    ])
    .unwrap()
}

/// Traverse the same rectangle clockwise to reverse its winding contribution.
fn reversed_rectangle(xmin: i32, ymin: i32, xmax: i32, ymax: i32) -> Contour2 {
    Contour2::from_bulge_vertices(&[
        vertex(xmin, ymin),
        vertex(xmin, ymax),
        vertex(xmax, ymax),
        vertex(xmax, ymin),
    ])
    .unwrap()
}

/// Require distinct integer endpoints and construct the oriented segment between them.
fn line(start_x: i32, start_y: i32, end_x: i32, end_y: i32) -> crate::LineSeg2 {
    crate::LineSeg2::try_new(p(start_x, start_y), p(end_x, end_y)).unwrap()
}

/// Interpret a nonzero integer bulge on an ordered pair of distinct endpoints. Invalid
/// arc data fails the fixture.
fn arc_bulge(start_x: i32, start_y: i32, end_x: i32, end_y: i32, bulge: i32) -> CircularArc2 {
    CircularArc2::from_bulge(p(start_x, start_y), p(end_x, end_y), s(bulge)).unwrap()
}

/// Require strict predicates for native region construction and queries.
fn policy() -> CurveContext {
    CurveContext::STRICT
}

/// Admit the supplied material and hole contours under strict predicates and require a
/// certified region.
fn region(material: Vec<Contour2>, holes: Vec<Contour2>) -> CurveRegion2 {
    CurveRegion2::try_from_native_contours_with_policy(material, holes, &policy())
        .map(certified)
        .unwrap()
}

/// Check the strict location receipt while leaving boundary, interior, exterior and
/// uncertainty visible to the caller.
fn classify(region: &CurveRegion2, point: &crate::Point2) -> Classification<RegionPointLocation> {
    region
        .classify_point_with_policy(&point.clone().into(), &policy())
        .map(certified)
        .unwrap()
}

/// Require certified area evaluation, preserving the distinction between an unavailable
/// measure and an undecided predicate.
fn filled_area(region: &CurveRegion2) -> Classification<Option<Real>> {
    region
        .filled_area_with_policy(&policy())
        .map(certified)
        .unwrap()
}

/// Promote directed lines to segments without changing order or orientation and arrange
/// them with the requested fill rule.
fn arrange_lines(
    segments: Vec<crate::LineSeg2>,
    fill_rule: FillRule,
) -> ExactCurveResult<CurveRegion2> {
    arrange_segments(
        segments.into_iter().map(Segment2::Line).collect(),
        fill_rule,
    )
}

/// Arrange unordered edges strictly. Require certification on success and return
/// construction errors intact for negative cases.
fn arrange_segments(
    segments: Vec<Segment2>,
    fill_rule: FillRule,
) -> ExactCurveResult<CurveRegion2> {
    CurveRegion2::arrange_unordered_segments_with_policy(&segments, fill_rule, &policy())
        .map(certified)
}

/// Require an open endpoint graph to block construction specifically because the boundary
/// is incomplete.
fn assert_boundary_blocked(result: ExactCurveResult<CurveRegion2>) {
    let Err(ExactCurveError::Blocked(blocker)) = result else {
        panic!("an open endpoint graph must retain its boundary blocker");
    };
    assert_eq!(blocker.operation(), crate::CurveOperation2::Construction);
    assert_eq!(blocker.reason(), UncertaintyReason::Boundary);
}

/// The canonical empty region has no loops and classifies the origin as outside.
#[test]
fn empty_region_classifies_everything_outside() {
    let region = CurveRegion2::empty();
    assert!(region.is_empty());
    assert_eq!(
        classify(&region, &p(0, 0)),
        Classification::Decided(RegionPointLocation::Outside)
    );
}

/// An empty list of native boundaries produces a certified empty set under both
/// policies. Its origin query still decides outside.
#[test]
fn empty_native_boundary_input_constructs_an_exact_empty_region() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let outcome = CurveRegion2::try_from_native_boundary_contours_with_policy(
            &[],
            FillRule::EvenOdd,
            &policy,
        )
        .expect("empty boundary input represents the empty set");
        assert_eq!(outcome.certainty, CurveCertainty::Certified);
        let region = outcome.into_value();
        assert!(region.is_empty());
        assert_eq!(
            region
                .classify_point_with_policy(&p(0, 0).into(), &policy)
                .unwrap()
                .into_value(),
            Classification::Decided(RegionPointLocation::Outside)
        );
    }
}

/// Probe the interior, exterior and right edge of a ten-unit square.
#[test]
fn material_contour_classifies_inside_outside_and_boundary() {
    let region = region(vec![rectangle(0, 0, 10, 10)], Vec::new());
    assert_eq!(
        classify(&region, &p(1, 1)),
        Classification::Decided(RegionPointLocation::Inside)
    );
    assert_eq!(
        classify(&region, &p(11, 1)),
        Classification::Decided(RegionPointLocation::Outside)
    );
    assert_eq!(
        classify(&region, &p(10, 5)),
        Classification::Decided(RegionPointLocation::Boundary)
    );
}

/// Separate three material components and a hole. Distinguish a remote boundary from the
/// exterior and the excluded center.
#[test]
fn sparse_region_and_hole_classification_are_exact() {
    let region = region(
        vec![
            rectangle(0, 0, 10, 10),
            rectangle(20, 20, 24, 24),
            rectangle(40, 40, 44, 44),
        ],
        vec![rectangle(3, 3, 7, 7)],
    );
    assert_eq!(
        classify(&region, &p(21, 21)),
        Classification::Decided(RegionPointLocation::Inside)
    );
    assert_eq!(
        classify(&region, &p(100, 100)),
        Classification::Decided(RegionPointLocation::Outside)
    );
    assert_eq!(
        classify(&region, &p(20, 22)),
        Classification::Decided(RegionPointLocation::Boundary)
    );
    assert_eq!(
        classify(&region, &p(5, 5)),
        Classification::Decided(RegionPointLocation::Outside)
    );
}

/// Walk inward through material, a square hole and its island, checking the hole edge
/// separately.
#[test]
fn material_island_inside_hole_restores_membership() {
    let region = region(
        vec![rectangle(0, 0, 10, 10), rectangle(4, 4, 6, 6)],
        vec![rectangle(2, 2, 8, 8)],
    );
    for (point, expected_location) in [
        (p(1, 1), RegionPointLocation::Inside),
        (p(3, 3), RegionPointLocation::Outside),
        (p(5, 5), RegionPointLocation::Inside),
    ] {
        assert_eq!(
            classify(&region, &point),
            Classification::Decided(expected_location)
        );
    }
    assert_eq!(
        classify(&region, &p(2, 5)),
        Classification::Decided(RegionPointLocation::Boundary)
    );
}

/// Even-odd fill of two nested squares assigns one material loop and one hole despite
/// equal traversal orientations.
#[test]
fn boundary_contour_fill_assigns_disjoint_nested_roles() {
    let region = CurveRegion2::try_from_native_boundary_contours_with_policy(
        &[rectangle(0, 0, 10, 10), rectangle(3, 3, 7, 7)],
        FillRule::EvenOdd,
        &policy(),
    )
    .unwrap()
    .into_value();
    assert_eq!(
        region
            .loop_role_counts_with_policy(&policy())
            .unwrap()
            .into_value(),
        Classification::Decided((1, 1))
    );
    assert_eq!(
        classify(&region, &p(1, 1)),
        Classification::Decided(RegionPointLocation::Inside)
    );
    assert_eq!(
        classify(&region, &p(5, 5)),
        Classification::Decided(RegionPointLocation::Outside)
    );
}

/// Compare parity with nonzero winding in crossings, remove shared edges and retain
/// corner touches. Rebuild native contours, check empty XOR and offset across the
/// removed seam.
#[test]
fn boundary_contour_fill_regularizes_crossings_and_touches() {
    use crate::{BooleanOp, OffsetCornerStyle2};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for fill in [FillRule::EvenOdd, FillRule::NonZero] {
            for (contours, probes) in [
                (
                    vec![rectangle(0, 0, 4, 4), rectangle(2, -1, 6, 3)],
                    vec![
                        (p(1, 1), RegionPointLocation::Inside),
                        (
                            p(3, 1),
                            if fill == FillRule::EvenOdd {
                                RegionPointLocation::Outside
                            } else {
                                RegionPointLocation::Inside
                            },
                        ),
                        (p(5, 1), RegionPointLocation::Inside),
                        (p(7, 1), RegionPointLocation::Outside),
                    ],
                ),
                (
                    vec![rectangle(0, 0, 4, 4), rectangle(4, 0, 8, 4)],
                    vec![
                        (p(4, 2), RegionPointLocation::Inside),
                        (p(8, 2), RegionPointLocation::Boundary),
                    ],
                ),
                (
                    vec![rectangle(0, 0, 4, 4), rectangle(4, 4, 8, 8)],
                    vec![
                        (p(4, 4), RegionPointLocation::Boundary),
                        (p(6, 6), RegionPointLocation::Inside),
                        (p(6, 2), RegionPointLocation::Outside),
                    ],
                ),
            ] {
                let outcome = CurveRegion2::try_from_native_boundary_contours_with_policy(
                    &contours, fill, &policy,
                )
                .unwrap();
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                let region = outcome.into_value();
                let Classification::Decided(native) = region
                    .native_contours_fast_path_with_policy(&policy)
                    .unwrap()
                    .into_value()
                else {
                    panic!("line boundaries retain a native view");
                };
                let boundaries = native
                    .material_contours()
                    .iter()
                    .chain(native.hole_contours())
                    .cloned()
                    .collect::<Vec<_>>();
                let restored = CurveRegion2::try_from_native_boundary_contours_with_policy(
                    &boundaries,
                    fill,
                    &policy,
                )
                .unwrap()
                .into_value();
                for (point, expected) in probes {
                    for result in [&region, &restored] {
                        assert_eq!(
                            result
                                .classify_point_with_policy(&point.clone().into(), &policy)
                                .unwrap()
                                .into_value(),
                            Classification::Decided(expected)
                        );
                    }
                }
                assert!(
                    region
                        .boolean_region_with_policy(&restored, BooleanOp::Xor, &policy)
                        .unwrap()
                        .into_value()
                        .is_empty()
                );
            }
            let joined = CurveRegion2::try_from_native_boundary_contours_with_policy(
                &[rectangle(0, 0, 4, 4), rectangle(4, 0, 8, 4)],
                fill,
                &policy,
            )
            .unwrap()
            .into_value();
            let grown = joined
                .offset_with_policy(Real::one(), &OffsetCornerStyle2::Round, &policy)
                .unwrap()
                .into_value();
            for (point, expected) in [
                (p(4, 0), RegionPointLocation::Inside),
                (p(4, -1), RegionPointLocation::Boundary),
                (p(4, -2), RegionPointLocation::Outside),
            ] {
                assert_eq!(
                    grown
                        .classify_point_with_policy(&point.into(), &policy)
                        .unwrap()
                        .into_value(),
                    Classification::Decided(expected)
                );
            }
        }
    }
}

/// The global rule sees both turns of a doubled contour and cancels opposite traversals.
/// Five nested rings yield three material loops and two holes in either input order
/// under parity.
#[test]
fn native_boundary_global_fill_retains_winding_and_recursive_islands() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for contour_fill in [FillRule::EvenOdd, FillRule::NonZero] {
            let outer = rectangle(0, 0, 10, 10);
            let doubled = Contour2::try_new_with_fill_rule(
                outer
                    .segments()
                    .iter()
                    .chain(outer.segments())
                    .cloned()
                    .collect(),
                contour_fill,
            )
            .unwrap();
            for fill in [FillRule::EvenOdd, FillRule::NonZero] {
                let contours = [doubled.clone(), reversed_rectangle(2, 2, 8, 8)];
                let region = CurveRegion2::try_from_native_boundary_contours_with_policy(
                    &contours, fill, &policy,
                )
                .unwrap()
                .into_value();
                for (point, expected) in [
                    (
                        p(1, 1),
                        if fill == FillRule::EvenOdd {
                            RegionPointLocation::Outside
                        } else {
                            RegionPointLocation::Inside
                        },
                    ),
                    (p(5, 5), RegionPointLocation::Inside),
                    (p(11, 5), RegionPointLocation::Outside),
                ] {
                    assert_eq!(
                        region
                            .classify_point_with_policy(&point.into(), &policy)
                            .unwrap()
                            .into_value(),
                        Classification::Decided(expected)
                    );
                }
                let opposite = Contour2::try_new(
                    outer
                        .segments()
                        .iter()
                        .rev()
                        .map(|segment| segment.reversed().unwrap())
                        .collect(),
                )
                .unwrap();
                assert!(
                    CurveRegion2::try_from_native_boundary_contours_with_policy(
                        &[outer.clone(), opposite],
                        fill,
                        &policy
                    )
                    .unwrap()
                    .into_value()
                    .is_empty()
                );
            }
        }
        let mut nested = (0..5)
            .map(|i| rectangle(i * 2, i * 2, 20 - i * 2, 20 - i * 2))
            .collect::<Vec<_>>();
        for reverse_order in [false, true] {
            if reverse_order {
                nested.reverse();
            }
            let region = CurveRegion2::try_from_native_boundary_contours_with_policy(
                &nested,
                FillRule::EvenOdd,
                &policy,
            )
            .unwrap()
            .into_value();
            assert_eq!(
                region
                    .loop_role_counts_with_policy(&policy)
                    .unwrap()
                    .into_value(),
                Classification::Decided((3, 2))
            );
            for i in 0..5 {
                let expected = if i % 2 == 0 {
                    RegionPointLocation::Inside
                } else {
                    RegionPointLocation::Outside
                };
                assert_eq!(
                    region
                        .classify_point_with_policy(&p(2 * i + 1, 10).into(), &policy)
                        .unwrap()
                        .into_value(),
                    Classification::Decided(expected)
                );
            }
        }
    }
}

/// Probe the overlap or tangency of radius-two disks before and after self-intersection.
/// Check both fills and require empty XOR with the original.
#[test]
fn native_boundary_circle_fills_reenter_exact_boolean_operations() {
    use crate::BooleanOp;
    let circle = |x| {
        Contour2::try_new(vec![
            Segment2::Arc(arc_bulge(x - 2, 0, x + 2, 0, 1)),
            Segment2::Arc(arc_bulge(x + 2, 0, x - 2, 0, 1)),
        ])
        .unwrap()
    };
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for fill in [FillRule::EvenOdd, FillRule::NonZero] {
            for separation in [2, 4] {
                let region = CurveRegion2::try_from_native_boundary_contours_with_policy(
                    &[circle(0), circle(separation)],
                    fill,
                    &policy,
                )
                .unwrap()
                .into_value();
                let expected = if separation == 4 {
                    RegionPointLocation::Boundary
                } else if fill == FillRule::NonZero {
                    RegionPointLocation::Inside
                } else {
                    RegionPointLocation::Outside
                };
                assert_eq!(
                    region
                        .classify_point_with_policy(&p(separation / 2, 0).into(), &policy)
                        .unwrap()
                        .into_value(),
                    Classification::Decided(expected)
                );
                let restored = region
                    .boolean_region_with_policy(&region, BooleanOp::Intersection, &policy)
                    .unwrap()
                    .into_value();
                assert_eq!(
                    restored
                        .classify_point_with_policy(&p(separation / 2, 0).into(), &policy)
                        .unwrap()
                        .into_value(),
                    Classification::Decided(expected)
                );
                assert!(
                    restored
                        .boolean_region_with_policy(&region, BooleanOp::Xor, &policy)
                        .unwrap()
                        .into_value()
                        .is_empty()
                );
            }
        }
    }
}

/// Recover one four-edge square from unordered segments with mixed directions and check
/// its center.
#[test]
fn unordered_lines_materialize_one_authoritative_region() {
    let built = arrange_lines(
        vec![
            line(0, 0, 4, 0),
            line(0, 4, 4, 4),
            line(0, 0, 0, 4),
            line(4, 0, 4, 4),
        ],
        FillRule::NonZero,
    )
    .unwrap();
    assert_eq!(built.len(), 1);
    assert_eq!(
        built
            .boundary_loops()
            .iter()
            .map(|loop_| loop_.len())
            .sum::<usize>(),
        4
    );
    let region = &built;
    assert_eq!(
        classify(region, &p(2, 2)),
        Classification::Decided(RegionPointLocation::Inside)
    );
}

/// Disjoint open edges cannot supply a closed walk. Require a construction blocker for
/// the boundary.
#[test]
fn unordered_open_lines_retain_a_boundary_blocker() {
    assert_boundary_blocked(arrange_lines(
        vec![line(0, 0, 1, 0), line(3, 0, 4, 0)],
        FillRule::NonZero,
    ));
}

/// An interior crossing or partial overlap cannot close either open endpoint graph.
#[test]
fn unordered_crossing_and_overlapping_lines_remain_explicit_blockers() {
    for lines in [
        vec![line(0, 0, 4, 4), line(0, 4, 4, 0)],
        vec![line(0, 0, 4, 0), line(2, 0, 6, 0)],
    ] {
        assert_boundary_blocked(arrange_lines(lines, FillRule::NonZero));
    }
}

/// A closed bow-tie walk yields two filled lobes under either rule. The space beside the
/// crossing stays outside.
#[test]
fn unordered_self_crossing_walk_uses_the_authoritative_curve_arrangement() {
    let source = vec![
        line(4, 4, 0, 4),
        line(4, 0, 0, 0),
        line(0, 4, 4, 0),
        line(0, 0, 4, 4),
    ];
    for fill_rule in [FillRule::NonZero, FillRule::EvenOdd] {
        let built = arrange_lines(source.clone(), fill_rule).unwrap();
        assert_eq!(built.len(), 2);
        let region = &built;
        for (point, expected) in [
            (p(2, 3), RegionPointLocation::Inside),
            (p(2, 1), RegionPointLocation::Inside),
            (p(0, 2), RegionPointLocation::Outside),
        ] {
            assert_eq!(classify(region, &point), Classification::Decided(expected));
        }
    }
}

/// Assemble two crossing rectangles independently. Across unordered walks parity
/// excludes their common interior for either per-walk fill rule.
#[test]
fn unordered_crossing_walks_are_regularized_by_global_parity() {
    let source = vec![
        line(4, 4, 0, 4),
        line(0, 0, 4, 0),
        line(0, 4, 0, 0),
        line(4, 0, 4, 4),
        line(6, 3, 2, 3),
        line(2, -1, 6, -1),
        line(2, 3, 2, -1),
        line(6, -1, 6, 3),
    ];
    for fill_rule in [FillRule::NonZero, FillRule::EvenOdd] {
        let built = arrange_lines(source.clone(), fill_rule).unwrap();
        let region = &built;
        for (point, expected) in [
            (p(1, 1), RegionPointLocation::Inside),
            (p(3, 1), RegionPointLocation::Outside),
            (p(5, 1), RegionPointLocation::Inside),
            (p(8, 1), RegionPointLocation::Outside),
        ] {
            assert_eq!(classify(region, &point), Classification::Decided(expected));
        }
    }
}

/// An arc returning to its start after a full turn closes a walk by itself. Probe both
/// sides of its radius.
#[test]
fn unordered_single_full_circle_is_a_closed_walk() {
    let start = p(2, 0);
    let circle = CircularArc2::try_from_center(start.clone(), start, p(0, 0), false).unwrap();
    let built = arrange_segments(vec![Segment2::Arc(circle)], FillRule::NonZero).unwrap();
    let region = &built;
    assert_eq!(built.len(), 1);
    assert_eq!(
        classify(region, &p(0, 0)),
        Classification::Decided(RegionPointLocation::Inside)
    );
    assert_eq!(
        classify(region, &p(3, 0)),
        Classification::Decided(RegionPointLocation::Outside)
    );
}

/// The lower half-disk retains one material loop with a diameter and two native arc
/// spans.
#[test]
fn unordered_line_arc_segments_recover_the_exact_native_view() {
    let built = arrange_segments(
        vec![
            Segment2::Line(line(4, 0, 0, 0)),
            Segment2::Arc(arc_bulge(0, 0, 4, 0, 1)),
        ],
        FillRule::NonZero,
    )
    .unwrap();
    let region = &built;
    assert_eq!(
        classify(region, &p(2, -1)),
        Classification::Decided(RegionPointLocation::Inside)
    );
    let Classification::Decided(facts) = region
        .structural_facts_with_policy(&policy())
        .unwrap()
        .into_value()
    else {
        panic!("the exact line and circular spans expose native facts");
    };
    assert_eq!(facts.material_contour_count, 1);
    assert_eq!(facts.hole_contour_count, 0);
    assert_eq!(facts.segment_kinds, SegmentKindCounts { lines: 1, arcs: 2 });
}

/// Two coincident semicircles can form a walk enclosing no material. Open line–arc and
/// arc–arc crossings instead report boundary blockers.
#[test]
fn native_overlap_regularizes_empty_and_open_crossings_remain_blocked() {
    let coincident = arrange_segments(
        vec![
            Segment2::Arc(arc_bulge(0, 0, 4, 0, 1)),
            Segment2::Arc(arc_bulge(0, 0, 4, 0, 1)),
        ],
        FillRule::NonZero,
    )
    .unwrap();
    assert!(coincident.is_empty());

    let cases = [
        vec![
            Segment2::Arc(arc_bulge(0, 0, 4, 0, 1)),
            Segment2::Line(line(2, -3, 2, 1)),
        ],
        vec![
            Segment2::Arc(
                CircularArc2::try_from_center(p(5, 0), p(-5, 0), p(0, 0), false).unwrap(),
            ),
            Segment2::Arc(CircularArc2::try_from_center(p(3, 0), p(13, 0), p(8, 0), true).unwrap()),
        ],
    ];
    for segments in cases {
        assert_boundary_blocked(arrange_segments(segments, FillRule::NonZero));
    }
}

/// Check that each disjoint material loop owns its enclosed hole and retains the
/// corresponding source indices.
#[test]
fn contour_profiles_group_holes_with_their_exact_material_owner() {
    let region = region(
        vec![rectangle(0, 0, 10, 10), rectangle(20, 0, 30, 10)],
        vec![rectangle(2, 2, 4, 4), rectangle(22, 2, 24, 4)],
    );
    let profiles = region
        .boundary_profiles_with_policy(&policy())
        .unwrap()
        .into_value();
    let Classification::Decided(profiles) = profiles else {
        panic!("profile ownership should be decided: {profiles:?}");
    };
    assert_eq!(profiles.len(), 2);
    assert!(profiles.iter().all(|profile| profile.holes().len() == 1));
    assert_eq!(profiles[0].material_loop_index(), 0);
    assert_eq!(profiles[0].hole_loop_indices(), &[2]);
    assert_eq!(profiles[1].material_loop_index(), 1);
    assert_eq!(profiles[1].hole_loop_indices(), &[3]);
}

/// A lone hole without a containing material loop contributes no boundary profile.
#[test]
fn contour_profiles_remove_holes_without_a_material_owner() {
    let region = region(Vec::new(), vec![rectangle(2, 2, 4, 4)]);
    assert_eq!(
        region
            .boundary_profiles_with_policy(&policy())
            .unwrap()
            .into_value(),
        Classification::Decided(Vec::new())
    );
}

/// A projected ten-unit square repeats its first vertex once. Check finite area and
/// vertex centroid on that closed ring.
#[test]
fn contour_projection_closes_finite_ring_without_owning_topology() {
    let ring = rectangle(0, 0, 10, 10)
        .project_to_finite_ring(&FiniteProjectionOptions::try_new(0.01).unwrap())
        .unwrap();
    assert!(ring.is_closed());
    assert_eq!(ring.points().first(), ring.points().last());
    assert_eq!(ring.points().len(), 5);
    assert_eq!(ring.signed_ring_area().unwrap(), 100.0);
    assert_eq!(finite_ring_signed_area(ring.points()).unwrap(), 100.0);
    assert_eq!(ring.vertex_centroid().unwrap(), Some([5.0, 5.0]));
}

/// Validate even short inputs before returning zero. Neither a nonfinite
/// point nor an overflowing determinant can supply a projected statistic.
#[test]
fn finite_projection_checked_measurements_reject_nonfinite_or_overflow() {
    for points in [
        &[[f64::NAN, 0.0]][..],
        &[[0.0, 0.0], [f64::INFINITY, 1.0]],
        &[[0.0, 0.0], [f64::NAN, 1.0], [1.0, 0.0]],
    ] {
        assert_eq!(
            finite_ring_signed_area(points),
            Err(CurveError::NonFiniteProjectionPoint)
        );
        assert_eq!(
            finite_polyline_vertex_centroid(points),
            Err(CurveError::NonFiniteProjectionPoint)
        );
    }
    for points in [
        [[1.0e308, 0.0], [0.0, 1.0e308], [0.0, 0.0]],
        [[0., 0.], [f64::MAX, 0.], [0., 2.]],
    ] {
        assert_eq!(
            finite_ring_signed_area(&points),
            Err(CurveError::NonFiniteProjectionPoint)
        );
    }
}

/// A projected semicircle needs interior samples. The following straight tail remains
/// open with both outer endpoints unchanged.
#[test]
fn curve_string_projection_subdivides_arcs_and_keeps_exact_endpoints() {
    let start = crate::Point2::new(Real::one(), Real::zero());
    let end = crate::Point2::new(-Real::one(), Real::zero());
    let center = crate::Point2::new(Real::zero(), Real::zero());
    let arc = CircularArc2::try_from_center(start, end.clone(), center, false).unwrap();
    let tail = crate::LineSeg2::try_new(end, p(-2, 0)).unwrap();
    let curve = CurveString2::try_new(vec![Segment2::Arc(arc), Segment2::Line(tail)]).unwrap();
    let polyline = curve
        .project_to_finite_polyline(&FiniteProjectionOptions::try_new(0.05).unwrap())
        .unwrap();
    assert!(!polyline.is_closed());
    assert!(polyline.points().len() > 3);
    assert_eq!(polyline.points().first(), Some(&[1.0, 0.0]));
    assert_eq!(polyline.points().last(), Some(&[-2.0, 0.0]));
}

/// Even with finite defining coordinates, sampling a large arc can overflow. Reject the
/// nonfinite projection.
#[test]
fn curve_string_projection_rejects_nonfinite_arc_samples() {
    let huge = Real::try_from(1.1e308).unwrap();
    let arc = CircularArc2::try_from_center(
        crate::Point2::new(Real::zero(), Real::zero()),
        crate::Point2::new(huge.clone(), huge.clone()),
        crate::Point2::new(huge, Real::zero()),
        false,
    )
    .unwrap();
    let curve = CurveString2::try_new(vec![Segment2::Arc(arc)]).unwrap();
    assert_eq!(
        curve
            .project_to_finite_polyline(&FiniteProjectionOptions::try_new(0.01).unwrap())
            .unwrap_err(),
        CurveError::NonFiniteProjectionPoint
    );
}

/// Keep each projected square paired with its own hole, preserving signed ring areas and
/// filled area 96 per profile.
#[test]
fn unified_finite_profiles_preserve_material_hole_bins_and_ownership() {
    let region = region(
        vec![rectangle(0, 0, 10, 10), rectangle(20, 0, 30, 10)],
        vec![rectangle(2, 2, 4, 4), rectangle(22, 2, 24, 4)],
    );
    let profiles = region
        .project_to_finite_profiles_exact_with_policy(
            &FiniteProjectionOptions::try_new(0.01).unwrap(),
            &policy(),
        )
        .unwrap()
        .into_value();
    let Classification::Decided(profiles) = profiles else {
        panic!("finite profile ownership should be decided: {profiles:?}");
    };
    assert_eq!(profiles.len(), 2);
    assert!(profiles.iter().all(|profile| profile.holes().len() == 1));
    assert_eq!(profiles[0].material().points()[0], [0.0, 0.0]);
    assert!(profiles[0].holes()[0].points().contains(&[2.0, 2.0]));
    assert_eq!(profiles[0].holes()[0].signed_ring_area().unwrap(), -4.0);
    assert_eq!(profiles[1].material().points()[0], [20.0, 0.0]);
    assert!(profiles[1].holes()[0].points().contains(&[22.0, 2.0]));
    assert_eq!(profiles[1].holes()[0].signed_ring_area().unwrap(), -4.0);
    assert_eq!(profiles[0].projected_filled_area().unwrap(), 96.0);
    assert_eq!(profiles[1].projected_filled_area().unwrap(), 96.0);
}

/// Rotate and translate a quarter arc, then check that reflection reverses an arc's
/// orientation and that shear fails similarity admission.
#[test]
fn similarity_transform_preserves_arcs_and_reflection_flips_orientation() {
    let arc = CircularArc2::try_from_center(p(1, 0), p(0, 1), p(0, 0), false).unwrap();
    let curve = CurveString2::try_new(vec![Segment2::Arc(arc)]).unwrap();
    let transform =
        crate::Similarity2::try_from_f64_affine(0.0, -1.0, 1.0, 0.0, 3.0, -2.0, 1e-9).unwrap();
    let transformed = curve.transform_similarity(&transform).unwrap();
    let [Segment2::Arc(transformed_arc)] = transformed.segments() else {
        panic!("similarity should preserve an arc");
    };
    assert_eq!(transformed_arc.start(), &crate::Point2::from_values(3, -1));
    assert_eq!(transformed_arc.end(), &crate::Point2::from_values(2, -2));
    assert!(!transformed_arc.is_clockwise());

    let contour = Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(p(1, 0), Real::one()),
        BulgeVertex2::new(p(-1, 0), Real::zero()),
    ])
    .unwrap();
    let reflection =
        crate::Similarity2::try_from_f64_affine(-1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1e-9).unwrap();
    let transformed = contour.transform_similarity(&reflection).unwrap();
    let Segment2::Arc(arc) = &transformed.segments()[0] else {
        panic!("reflection should retain an arc");
    };
    assert!(arc.is_clockwise());
    assert!(reflection.reverses_orientation());
    assert_eq!(
        crate::Similarity2::try_from_f64_affine(1.0, 0.5, 0.0, 1.0, 0.0, 0.0, 1e-9),
        Err(CurveError::InvalidSimilarityTransform)
    );
}

/// Explicit material and hole roles give area 84 despite reversed traversal. Adding an
/// island inside the larger hole gives 68.
#[test]
fn filled_area_uses_roles_not_orientation_and_counts_nested_islands() {
    let simple = region(
        vec![reversed_rectangle(0, 0, 10, 10)],
        vec![rectangle(3, 3, 7, 7)],
    );
    assert_eq!(
        filled_area(&simple),
        Classification::Decided(Some(Real::from(84_i8)))
    );
    let nested = region(
        vec![rectangle(0, 0, 10, 10), reversed_rectangle(4, 4, 6, 6)],
        vec![reversed_rectangle(2, 2, 8, 8)],
    );
    assert_eq!(
        filled_area(&nested),
        Classification::Decided(Some(Real::from(68_i8)))
    );
}

/// Two center-defined unit semicircles give an exact filled area of π.
#[test]
fn filled_area_is_exact_for_center_defined_circle() {
    let top = CircularArc2::try_from_center(p(1, 0), p(-1, 0), p(0, 0), false).unwrap();
    let bottom = CircularArc2::try_from_center(p(-1, 0), p(1, 0), p(0, 0), false).unwrap();
    let contour = Contour2::try_new(vec![Segment2::Arc(top), Segment2::Arc(bottom)]).unwrap();
    assert_eq!(
        filled_area(&region(vec![contour], Vec::new())),
        Classification::Decided(Some(Real::pi()))
    );
}

/// For a square with one square hole both policies decide the same interior point and
/// area 84.
#[test]
fn strict_and_approximate_512_share_the_unified_policy_terminal() {
    let region = region(vec![rectangle(0, 0, 10, 10)], vec![rectangle(3, 3, 7, 7)]);
    for context in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_eq!(
            region
                .classify_point_with_policy(&p(1, 1).into(), &context)
                .unwrap()
                .into_value(),
            Classification::Decided(RegionPointLocation::Inside)
        );
        assert_eq!(
            region
                .filled_area_with_policy(&context)
                .unwrap()
                .into_value(),
            Classification::Decided(Some(Real::from(84_i8)))
        );
    }
}

/// An unresolved endpoint join needs the terminal policy. A subsequent bounds
/// query must retain that qualification and reject a strict replay.
#[test]
fn unordered_native_arrangement_obeys_the_approximate_512_terminal() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let unresolved_zero = &sine * &sine + &cosine * &cosine - Real::one();
    // Preserve the original identity as a newly certified proof case.
    assert_eq!(
        unresolved_zero.exact_rational_normal_form(),
        Some(hyperreal::Rational::zero())
    );
    // A separate angle-addition identity retains the terminal-policy control.
    let unresolved_zero = crate::test_support::terminally_unresolved_zero();
    let first_sum = sine;
    let second_sum = first_sum.clone() + unresolved_zero;
    let lines = vec![
        crate::LineSeg2::try_new(
            crate::Point2::new(Real::zero(), Real::zero()),
            crate::Point2::new(first_sum.clone(), Real::zero()),
        )
        .unwrap(),
        crate::LineSeg2::try_new(
            crate::Point2::new(second_sum.clone(), Real::zero()),
            crate::Point2::new(first_sum.clone(), Real::one()),
        )
        .unwrap(),
        crate::LineSeg2::try_new(
            crate::Point2::new(second_sum, Real::one()),
            crate::Point2::new(Real::zero(), Real::one()),
        )
        .unwrap(),
        crate::LineSeg2::try_new(
            crate::Point2::new(Real::zero(), Real::one()),
            crate::Point2::new(Real::zero(), Real::zero()),
        )
        .unwrap(),
    ];

    let segments = lines.into_iter().map(Segment2::Line).collect::<Vec<_>>();
    let strict = CurveRegion2::arrange_unordered_segments_with_policy(
        &segments,
        FillRule::NonZero,
        &CurveContext::STRICT,
    );
    assert!(matches!(strict, Err(ExactCurveError::Blocked(_))));

    let approximate = CurveRegion2::arrange_unordered_segments_with_policy(
        &segments,
        FillRule::NonZero,
        &CurveContext::APPROXIMATE_512,
    )
    .unwrap();
    assert_eq!(
        approximate.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert!(!approximate.value.is_empty());
    let qualified = approximate
        .value
        .bounds_with_policy(&CurveContext::APPROXIMATE_512)
        .unwrap();
    assert_eq!(qualified.certainty, CurveCertainty::Approximate512Consumed);
    assert!(matches!(
        approximate.value.bounds_with_policy(&CurveContext::STRICT),
        Err(CurveError::IncompatiblePredicatePolicy)
    ));
}

proptest! {
    /// Vary integer bounds, edge order and individual reversals. The assembled rectangle
    /// retains four sides and an interior point one unit from its lower and left edges.
    #[test]
    fn generated_unordered_line_rectangles_build_unified_regions(
        xmin in -50_i32..50,
        ymin in -50_i32..50,
        width in 2_i32..80,
        height in 2_i32..80,
        order_variant in 0_usize..4,
        reverse_mask in 0_u8..16,
    ) {
        let xmax = xmin + width;
        let ymax = ymin + height;
        let mut lines = vec![
            line(xmin, ymin, xmax, ymin),
            line(xmax, ymin, xmax, ymax),
            line(xmax, ymax, xmin, ymax),
            line(xmin, ymax, xmin, ymin),
        ];
        for (index, segment) in lines.iter_mut().enumerate() {
            if reverse_mask & (1 << index) != 0 {
                *segment = segment.reversed();
            }
        }
        match order_variant {
            0 => {}
            1 => lines.swap(0, 2),
            2 => lines.rotate_left(1),
            _ => lines.reverse(),
        }
        let built = arrange_lines(lines, FillRule::NonZero).unwrap();
                prop_assert_eq!(built.len(), 1);
        prop_assert_eq!(built.boundary_loops().iter().map(|loop_| loop_.len()).sum::<usize>(), 4);
        prop_assert_eq!(
            classify(&built, &p(xmin + 1, ymin + 1)),
            Classification::Decided(RegionPointLocation::Inside)
        );
    }

    /// Generate either semicircle, shuffle its diameter and reverse segments
    /// independently. Check the native span counts and the material side selected by the
    /// original bulge.
    #[test]
    fn generated_unordered_line_arc_semicircles_build_unified_regions(
        xmin in -50_i32..50,
        ymin in -50_i32..50,
        width in 4_i32..80,
        bulge_sign in any::<bool>(),
        order_variant in 0_usize..2,
        reverse_mask in 0_u8..4,
    ) {
        let xmax = xmin + width;
        let bulge = if bulge_sign { 1 } else { -1 };
        let inside_y = if bulge_sign { ymin - 1 } else { ymin + 1 };
        let mut segments = vec![
            Segment2::Line(line(xmax, ymin, xmin, ymin)),
            Segment2::Arc(arc_bulge(xmin, ymin, xmax, ymin, bulge)),
        ];
        for (index, segment) in segments.iter_mut().enumerate() {
            if reverse_mask & (1 << index) != 0 {
                *segment = segment.reversed().unwrap();
            }
        }
        if order_variant == 1 {
            segments.swap(0, 1);
        }
        let built = arrange_segments(segments, FillRule::NonZero).unwrap();
                prop_assert_eq!(
            built.structural_facts_with_policy(&policy()).unwrap().into_value().map(|facts| facts.segment_kinds),
            Classification::Decided(SegmentKindCounts { lines: 1, arcs: 2 })
        );
        prop_assert_eq!(
            classify(
                &built,
                &p(xmin + width / 2, inside_y),
            ),
            Classification::Decided(RegionPointLocation::Inside)
        );
    }

    /// Keep a one-unit margin around each generated rectangular hole. Subtract its area
    /// even when both contours run clockwise.
    #[test]
    fn generated_rectangle_hole_area_uses_roles_not_orientation(
        width in 3_i32..80,
        height in 3_i32..80,
        hole_width in 1_i32..20,
        hole_height in 1_i32..20,
    ) {
        let hole_width = hole_width.min(width - 2);
        let hole_height = hole_height.min(height - 2);
        let region = region(
            vec![reversed_rectangle(0, 0, width, height)],
            vec![reversed_rectangle(1, 1, 1 + hole_width, 1 + hole_height)],
        );
        prop_assert_eq!(
            filled_area(&region),
            Classification::Decided(Some(Real::from(
                width * height - hole_width * hole_height,
            )))
        );
    }
}

/// A material island and its surroundings have twelve line spans and a decided box.
/// Compare batched and individual location queries including the hole edge.
#[test]
fn batched_classifier_and_structural_facts_use_the_unified_surface() {
    let region = region(
        vec![rectangle(0, 0, 10, 10), rectangle(4, 4, 6, 6)],
        vec![rectangle(2, 2, 8, 8)],
    );
    let Classification::Decided(facts) = region
        .structural_facts_with_policy(&policy())
        .unwrap()
        .into_value()
    else {
        panic!("native specialization should expose structural facts");
    };
    assert!(facts.has_decided_region_box);
    assert_eq!(facts.material_contour_count, 2);
    assert_eq!(facts.hole_contour_count, 1);
    assert_eq!(
        facts.segment_kinds,
        SegmentKindCounts { lines: 12, arcs: 0 }
    );

    let points = [p(1, 1), p(3, 3), p(5, 5), p(11, 1), p(100, 100), p(2, 5)];
    let queries = points
        .each_ref()
        .map(|point| crate::CurvePoint2::from(point.clone()));
    let batched = region
        .classify_points_with_policy(&queries, &policy())
        .unwrap()
        .into_value();
    assert_eq!(
        crate::test_support::decided(batched),
        points
            .iter()
            .map(|point| crate::test_support::decided(classify(&region, point)))
            .collect::<Vec<_>>()
    );
}

/// Use a certified empty arrangement on both sides of all four Booleans and erode it.
/// Verify membership, boundary and certainty for both policies and fills.
#[test]
fn empty_unordered_arrangement_reenters_exact_set_operations() {
    use crate::BooleanOp;
    let material = region(vec![rectangle(0, 0, 4, 4)], Vec::new());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for fill_rule in [FillRule::EvenOdd, FillRule::NonZero] {
            let outcome =
                CurveRegion2::arrange_unordered_segments_with_policy(&[], fill_rule, &policy)
                    .expect("an empty arrangement represents the empty set");
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            let empty = outcome.into_value();
            assert!(empty.is_empty());
            for (operation, empty_first_filled, empty_second_filled) in [
                (BooleanOp::Union, true, true),
                (BooleanOp::Intersection, false, false),
                (BooleanOp::Difference, false, true),
                (BooleanOp::Xor, true, true),
            ] {
                for (first, second, filled) in [
                    (&empty, &material, empty_first_filled),
                    (&material, &empty, empty_second_filled),
                ] {
                    let result = first
                        .boolean_region_with_policy(second, operation, &policy)
                        .unwrap();
                    assert_eq!(result.certainty, CurveCertainty::Certified);
                    let result = result.into_value();
                    assert_eq!(result.is_empty(), !filled);
                    for (point, expected) in [
                        (
                            p(2, 2),
                            if filled {
                                RegionPointLocation::Inside
                            } else {
                                RegionPointLocation::Outside
                            },
                        ),
                        (
                            p(4, 2),
                            if filled {
                                RegionPointLocation::Boundary
                            } else {
                                RegionPointLocation::Outside
                            },
                        ),
                        (p(5, 2), RegionPointLocation::Outside),
                    ] {
                        assert_eq!(
                            result
                                .classify_point_with_policy(&point.into(), &policy)
                                .unwrap()
                                .into_value(),
                            Classification::Decided(expected)
                        );
                    }
                }
            }
            let offset = empty
                .offset_with_policy(Real::from(-1), &crate::OffsetCornerStyle2::Round, &policy)
                .unwrap();
            assert_eq!(offset.certainty, CurveCertainty::Certified);
            assert!(offset.value.is_empty());
        }
    }
}

/// Offset authored, subtracted and collapsed empty regions with all three corner styles,
/// including symbolic zero. Invalid miter limits must still fail.
#[test]
fn empty_region_offsets_preserve_set_and_policy_identity() {
    use crate::{BooleanOp, ExactCurveError, OffsetCornerStyle2};
    let material = region(vec![rectangle(0, 0, 4, 4)], Vec::new());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let difference = material
            .boolean_region_with_policy(&material, BooleanOp::Difference, &policy)
            .unwrap()
            .into_value();
        let collapsed = material
            .offset_with_policy(Real::from(-3), &OffsetCornerStyle2::Bevel, &policy)
            .unwrap()
            .into_value();
        assert!(difference.is_empty());
        assert!(collapsed.is_empty());
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let symbolic_zero = &sine * &sine + &cosine * &cosine - Real::one();
        for empty in [CurveRegion2::empty(), difference, collapsed] {
            for style in [
                OffsetCornerStyle2::Round,
                OffsetCornerStyle2::Bevel,
                OffsetCornerStyle2::Miter {
                    limit: Real::from(4),
                },
            ] {
                for distance in [
                    Real::from(-1),
                    Real::zero(),
                    Real::one(),
                    symbolic_zero.clone(),
                ] {
                    let result = empty.offset_with_policy(distance, &style, &policy).unwrap();
                    assert_eq!(result.certainty, CurveCertainty::Certified);
                    assert!(result.value.is_empty());
                }
            }
            assert!(matches!(
                empty.offset_with_policy(
                    Real::one(),
                    &OffsetCornerStyle2::Miter {
                        limit: Real::from(-1)
                    },
                    &policy
                ),
                Err(ExactCurveError::Invalid {
                    cause: CurveError::InvalidOffsetOptions,
                    ..
                })
            ));
        }
    }
}

/// Immediately grow an assembled square or disk, probe the new boundary and recover the
/// original by intersection and empty XOR.
#[test]
fn unordered_native_regions_reenter_operations_without_summary_queries() {
    use crate::{BooleanOp, OffsetCornerStyle2};
    let full_circle = CircularArc2::try_from_center(p(2, 0), p(2, 0), p(0, 0), false).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for fill in [FillRule::NonZero, FillRule::EvenOdd] {
            for (segments, boundary, outside) in [
                (
                    rectangle(0, 0, 4, 4).segments().to_vec(),
                    p(-1, 2),
                    p(-2, 2),
                ),
                (vec![Segment2::Arc(full_circle.clone())], p(3, 0), p(4, 0)),
            ] {
                let outcome =
                    CurveRegion2::arrange_unordered_segments_with_policy(&segments, fill, &policy)
                        .unwrap();
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                let region = outcome.into_value();
                // The next operation is deliberately the first consumer.
                let grown = region
                    .offset_with_policy(Real::one(), &OffsetCornerStyle2::Round, &policy)
                    .unwrap()
                    .into_value();
                assert_eq!(
                    grown
                        .classify_point_with_policy(&boundary.into(), &policy)
                        .unwrap()
                        .into_value(),
                    Classification::Decided(RegionPointLocation::Boundary)
                );
                assert_eq!(
                    grown
                        .classify_point_with_policy(&outside.into(), &policy)
                        .unwrap()
                        .into_value(),
                    Classification::Decided(RegionPointLocation::Outside)
                );
                let original = grown
                    .boolean_region_with_policy(&region, BooleanOp::Intersection, &policy)
                    .unwrap()
                    .into_value();
                assert!(
                    original
                        .boolean_region_with_policy(&region, BooleanOp::Xor, &policy)
                        .unwrap()
                        .into_value()
                        .is_empty()
                );
            }
        }
    }
}

/// The diagonal strip is √2 units wide. A unit disk cannot fit, while erosion by a
/// half-unit disk retains material.
#[test]
fn round_erosion_of_regions_narrower_than_its_diameter_is_empty() {
    use crate::OffsetCornerStyle2;
    // A diagonal strip of width sqrt(2): a disk of radius 1 cannot fit, while
    // one of radius 1/2 can, so only the smaller erosion keeps material.
    let strip = region(
        vec![
            Contour2::from_bulge_vertices(&[
                vertex(0, 0),
                vertex(10, 10),
                vertex(9, 11),
                vertex(-1, 1),
            ])
            .unwrap(),
        ],
        Vec::new(),
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let collapsed = strip
            .offset_with_policy(Real::from(-1), &OffsetCornerStyle2::Round, &policy)
            .unwrap();
        assert_eq!(collapsed.certainty, CurveCertainty::Certified);
        assert!(collapsed.value.is_empty());
        let retained = strip
            .offset_with_policy(r!(-1 / 2), &OffsetCornerStyle2::Round, &policy)
            .unwrap()
            .into_value();
        assert!(!retained.is_empty());
    }
}

/// Clip a diamond using a height with an unresolved zero. The bounds retain the
/// approximate receipt even where projected extrema match the ideal half-diamond.
#[test]
fn approximate_region_bounds_order_approximately_coincident_representations() {
    use crate::BooleanOp;
    // The clip's sides pass through the diamond's exact vertices (±1, 0), and
    // its bottom lies at an exact zero that refinement cannot certify. The
    // approximate Boolean joins the cut edge's own endpoint expressions to
    // those exact vertices.
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let height = &sine * &sine + &cosine * &cosine - Real::one();
    // Preserve the original identity as a newly certified proof case.
    assert_eq!(
        height.exact_rational_normal_form(),
        Some(hyperreal::Rational::zero())
    );
    // A separate angle-addition identity retains the terminal-policy control.
    let height = crate::test_support::terminally_unresolved_zero();
    let diamond = region(
        vec![
            Contour2::from_bulge_vertices(&[
                vertex(1, 0),
                vertex(0, 1),
                vertex(-1, 0),
                vertex(0, -1),
            ])
            .unwrap(),
        ],
        Vec::new(),
    );
    let upper = region(
        vec![
            Contour2::from_bulge_vertices(&[
                BulgeVertex2::new(crate::Point2::new(s(-1), Real::zero() - &height), s(0)),
                BulgeVertex2::new(crate::Point2::new(s(1), Real::zero() - &height), s(0)),
                vertex(1, 2),
                vertex(-1, 2),
            ])
            .unwrap(),
        ],
        Vec::new(),
    );
    let policy = CurveContext::APPROXIMATE_512;
    let clipped = diamond
        .boolean_region_with_policy(&upper, BooleanOp::Intersection, &policy)
        .unwrap()
        .into_value();
    let bounds = clipped.bounds_with_policy(&policy).unwrap();
    assert_eq!(bounds.certainty, CurveCertainty::Approximate512Consumed);
    let Classification::Decided(bounds) = bounds.value else {
        panic!(
            "approximate bounds must decide the ordering: {:?}",
            bounds.value
        );
    };
    assert_eq!(bounds.max_y(), &Real::one());
    assert_eq!(bounds.min_x().to_f64_lossy(), Some(-1.0));
    assert_eq!(bounds.max_x().to_f64_lossy(), Some(1.0));
    assert_eq!(bounds.min_y().to_f64_lossy().map(f64::abs), Some(0.0));
}

/// Empty inputs admit the empty set under both policies. Each constructor
/// must still stop when its caller's work scope has already refused work.
#[test]
fn empty_boundary_constructors_preserve_work_refusal() {
    use crate::CurveOperation2::Construction;
    for context in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for fill in [FillRule::EvenOdd, FillRule::NonZero] {
            let build = || {
                [
                    CurveRegion2::arrange_unordered_segments_with_policy(&[], fill, &context),
                    CurveRegion2::try_from_native_contours_with_policy(vec![], vec![], &context),
                    CurveRegion2::try_from_native_boundary_contours_with_policy(
                        &[],
                        fill,
                        &context,
                    ),
                    CurveRegion2::try_from_boundary_paths_with_policy(&[], fill, &context),
                    CurveRegion2::try_from_boundary_paths_with_loop_semantics_with_policy(
                        &[],
                        &[],
                        &[],
                        &context,
                    ),
                ]
            };
            let check = || {
                for result in build() {
                    let region = certified(result.unwrap());
                    assert!(region.is_empty());
                    assert_eq!(
                        classify(&region, &p(0, 0)),
                        Classification::Decided(RegionPointLocation::Outside)
                    );
                }
            };
            check();
            crate::test_support::after_denial(|| {
                assert_eq!(build().map(|result|matches!(result,Err(ExactCurveError::Blocked(b))
                    if b.reason()==UncertaintyReason::BudgetExhausted && b.operation()==Construction)),[true;5]);
            });
            check();
        }
    }
}

/// A cached view or a vacuous loop must not supply an answer once work has
/// been denied. Retry the same queries on both the empty set and a square.
#[test]
fn empty_and_warmed_region_queries_preserve_work_refusal() {
    use crate::{CurveOperation2, OffsetCornerStyle2};
    for (region, count, location) in [
        (CurveRegion2::empty(), 0, RegionPointLocation::Outside),
        (
            region(vec![rectangle(-2, -2, 2, 2)], vec![]),
            1,
            RegionPointLocation::Inside,
        ),
    ] {
        let point = crate::CurvePoint2::from(p(0, 0));
        let check = || {
            assert_eq!(region.loop_roles().unwrap().len(), count);
            assert_eq!(region.loop_role_counts().unwrap(), (count, 0));
            assert_eq!(region.boundary_profiles().unwrap().len(), count);
            assert_eq!(region.material_components().unwrap().len(), count);
            assert_eq!(
                region
                    .native_contours_fast_path()
                    .unwrap()
                    .unwrap()
                    .material_contours()
                    .len(),
                count
            );
            assert_eq!(region.boundary_paths().unwrap().len(), count);
            assert_eq!(region.classify_point(&point).unwrap(), location);
            assert_eq!(
                region
                    .classify_points(std::slice::from_ref(&point))
                    .unwrap(),
                vec![location]
            );
            assert!(region.classify_points(&[]).unwrap().is_empty());
            assert_eq!(
                region.structural_facts().unwrap().material_contour_count,
                count
            );
            assert_eq!(
                region
                    .offset(Real::zero(), &OffsetCornerStyle2::Round)
                    .unwrap()
                    .len(),
                count
            );
        };
        check();
        crate::test_support::after_denial(|| {
            use CurveOperation2::{
                Classification, Construction, Evaluation, NativeTopology, Offset,
            };
            let refused = |err, op| {
                matches!(err,Some(ExactCurveError::Blocked(b))
                if b.reason()==UncertaintyReason::BudgetExhausted && b.operation()==op)
            };
            assert_eq!(
                [
                    refused(region.loop_roles().err(), Classification),
                    refused(region.loop_role_counts().err(), Classification),
                    refused(region.boundary_profiles().err(), Classification),
                    refused(region.material_components().err(), Construction),
                    refused(region.native_contours_fast_path().err(), NativeTopology),
                    refused(region.boundary_paths().err(), Evaluation),
                    refused(region.classify_point(&point).err(), Classification),
                    refused(
                        region.classify_points(std::slice::from_ref(&point)).err(),
                        Classification
                    ),
                    refused(region.classify_points(&[]).err(), Classification),
                    refused(region.structural_facts().err(), Classification),
                    refused(
                        region
                            .offset(Real::zero(), &OffsetCornerStyle2::Round)
                            .err(),
                        Offset
                    )
                ],
                [true; 11],
                "loop count {count}"
            );
        });
        check();
    }
}

/// A topology receipt, a transformed image and a chordal segmentation all
/// publish results, even when no edge needs visiting.
#[test]
fn empty_region_views_and_transforms_preserve_work_refusal() {
    use crate::{BezierFlatteningOptions, CurveOperation2};
    let region = CurveRegion2::empty();
    let transformed = || region.transform_affine(&s(2), &s(0), &s(0), &s(1), &s(1), &s(2));
    let options = BezierFlatteningOptions::try_new(s(1), 4).unwrap();
    let check = || {
        assert!(region.filled_side_is_left().unwrap().is_empty());
        assert!(transformed().unwrap().is_empty());
        assert!(
            region
                .segment_certified(&options)
                .unwrap()
                .into_region()
                .is_empty()
        );
    };
    check();
    crate::test_support::after_denial(|| {
        let refused = |err, op| {
            matches!(err,Some(ExactCurveError::Blocked(b))
            if b.reason()==UncertaintyReason::BudgetExhausted && b.operation()==op)
        };
        assert_eq!(
            [
                refused(
                    region.filled_side_is_left().err(),
                    CurveOperation2::Classification
                ),
                refused(transformed().err(), CurveOperation2::Transformation),
                refused(
                    region.segment_certified(&options).err(),
                    CurveOperation2::Evaluation
                )
            ],
            [true; 3]
        );
    });
    check();
}

/// Replay must repeat the construction guard even when there are no paths
/// to validate, then recover the certified empty region on retry.
#[cfg(feature = "svg")]
#[test]
fn empty_boundary_replay_respects_work_refusal() {
    for context in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let replay =
            || CurveRegion2::replay_boundary_paths_with_policy(&[], FillRule::EvenOdd, &context);
        assert!(certified(replay().unwrap()).is_empty());
        crate::test_support::after_denial(|| {
            assert!(matches!(
                replay(),Err(ExactCurveError::Blocked(b)) if b.reason()==UncertaintyReason::BudgetExhausted &&
                b.operation()==crate::CurveOperation2::Construction
            ))
        });
        assert!(certified(replay().unwrap()).is_empty());
    }
}

/// A stop at the region boundary has no particular supporting curve.
/// Even a full circle and an empty region must not acquire a line attribution.
#[test]
fn offset_entry_refusal_has_no_invented_family() {
    use crate::{CurveOperation2, OffsetCornerStyle2};
    let circle = Contour2::try_new(vec![
        Segment2::Arc(arc_bulge(-2, 0, 2, 0, 1)),
        Segment2::Arc(arc_bulge(2, 0, -2, 0, 1)),
    ])
    .unwrap();
    for input in [CurveRegion2::empty(), region(vec![circle], vec![])] {
        let offset = || input.offset(Real::one(), &OffsetCornerStyle2::Round);
        crate::test_support::after_denial(|| {
            let error = offset().unwrap_err();
            assert!(
                matches!(&error,ExactCurveError::Blocked(b) if b.reason()==UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(error.operation(), CurveOperation2::Offset);
            assert_eq!(error.family(), None);
        });
        let grown = offset().unwrap();
        let expected = if input.is_empty() {
            RegionPointLocation::Outside
        } else {
            RegionPointLocation::Boundary
        };
        assert_eq!(
            classify(&grown, &p(3, 0)),
            Classification::Decided(expected)
        );
    }
}

/// The affine identity can reuse the original region only if the caller can
/// accept the result. A denied attempt must leave that same input reusable.
#[test]
fn affine_identity_respects_work_refusal() {
    for input in [
        CurveRegion2::empty(),
        region(vec![rectangle(-2, -2, 2, 2)], vec![]),
    ] {
        let map = || input.transform_affine(&s(1), &s(0), &s(0), &s(1), &s(0), &s(0));
        crate::test_support::after_denial(|| {
            assert!(matches!(map(),Err(ExactCurveError::Blocked(b))
                if b.reason()==UncertaintyReason::BudgetExhausted &&
                b.operation()==crate::CurveOperation2::Transformation && b.family().is_none()));
        });
        assert_eq!(map().unwrap(), input);
    }
}

/// Ignore only a second copy of the first vertex at the end. A singleton
/// still contributes once and repeated interior vertices carry full weight.
#[test]
fn finite_vertex_centroid_preserves_singletons_and_multiplicity() {
    let a = [3.0, -6.0];
    let b = [0.0, 3.0];
    for (points, expected) in [
        (vec![], None),
        (vec![a], Some(a)),
        (vec![a, a], Some(a)),
        (vec![a, b, b, a], Some([1.0, 0.0])),
        (vec![a, b, a, a], Some([2.0, -3.0])),
    ] {
        assert_eq!(finite_polyline_vertex_centroid(&points), Ok(expected));
    }
    for point in [[f64::NAN, 0.0], [1.0, f64::INFINITY]] {
        assert_eq!(
            finite_polyline_vertex_centroid(&[point]).unwrap_err(),
            CurveError::NonFiniteProjectionPoint
        );
    }
    // A dropped closing infinity is also present at the first
    // vertex. A finite opposite term cannot undo an earlier overflow.
    let inf = [f64::INFINITY, 0.];
    let max = f64::MAX;
    for points in [
        &[[max, 0.], [max, 1.]][..],
        &[inf, a, inf],
        &[[0., max], [1., max], [2., -max], [3., -max]],
        &[inf, [-f64::INFINITY, 0.]],
    ] {
        assert_eq!(
            finite_polyline_vertex_centroid(points),
            Err(CurveError::NonFiniteProjectionPoint)
        );
    }
}

/// The line from 2^54 to 2^54+1 has positive exact length. Both endpoints
/// round to the same binary64 vertex and the finite statistic must keep it.
#[test]
fn projected_short_line_has_one_centroid_vertex() {
    let start = 1_i64 << 54;
    let point = |x: i64| crate::Point2::new(Real::from(x), Real::from(7));
    let line = crate::LineSeg2::try_new(point(start), point(start + 1)).unwrap();
    let curve = CurveString2::try_new(vec![Segment2::Line(line)]).unwrap();
    let polyline = curve
        .project_to_finite_polyline(&FiniteProjectionOptions::try_new(2.0).unwrap())
        .unwrap();
    let expected = [18_014_398_509_481_984.0, 7.0];
    assert_eq!(polyline.points(), &[expected]);
    assert_eq!(polyline.vertex_centroid(), Ok(Some(expected)));
    assert_eq!(
        finite_polyline_vertex_centroid(polyline.points()),
        Ok(Some(expected))
    );
}

/// Two authored semicircles and four quarter arcs enclose the same disk.
/// Keep their distinct junctions in the native view even when both require
/// four rational charts. Reversing the input must leave material on the left.
#[test]
fn native_arc_junctions_survive_simple_loop_normalization() {
    use crate::test_support::decided;
    let quarters = [p(2, 0), p(0, 2), p(-2, 0), p(0, -2)];
    let halves = [p(2, 0), p(-2, 0)];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for starts in [&halves[..], &quarters[..]] {
            let forward = starts
                .iter()
                .zip(starts.iter().cycle().skip(1))
                .map(|(a, b)| {
                    Segment2::Arc(
                        CircularArc2::try_from_center(a.clone(), b.clone(), p(0, 0), false)
                            .unwrap(),
                    )
                })
                .collect::<Vec<_>>();
            for segments in [
                forward.clone(),
                forward
                    .iter()
                    .rev()
                    .map(|s| s.reversed().unwrap())
                    .collect(),
            ] {
                let contour =
                    Contour2::try_new_with_fill_rule(segments, FillRule::EvenOdd).unwrap();
                if starts.len() == 2 {
                    let raw = CurveRegion2::try_from_native_contours_raw(
                        vec![contour.clone()],
                        vec![],
                        &policy,
                    )
                    .unwrap();
                    let run = || raw.regularized_region_raw(&policy);
                    for result in [
                        crate::storage::refuse_workspace_for::<Segment2, _>(2, run),
                        crate::storage::refuse_workspace_for::<Contour2, _>(1, run),
                    ] {
                        assert!(matches!(result, Err(ExactCurveError::Blocked(b))
                            if b.operation()==crate::CurveOperation2::Arrangement
                                && b.reason()==UncertaintyReason::StorageUnavailable));
                    }
                    let retry = run().unwrap();
                    let view = retry.native_contours_fast_path().unwrap().unwrap();
                    assert_eq!(view.material_contours()[0].segments().len(), 2);
                }
                let disk = certified(
                    CurveRegion2::try_from_native_material_contours_with_policy(
                        vec![contour],
                        &policy,
                    )
                    .unwrap(),
                );
                assert_eq!(disk.boundary_loops()[0].len(), 4);
                let view = decided(certified(
                    disk.native_contours_fast_path_with_policy(&policy).unwrap(),
                ));
                assert!(view.hole_contours().is_empty());
                let [ring] = view.material_contours() else {
                    panic!("one material loop")
                };
                assert_eq!(ring.fill_rule(), FillRule::NonZero);
                assert_eq!(ring.segments().len(), starts.len());
                for segment in ring.segments() {
                    assert!(starts.contains(segment.start()));
                    assert!(matches!(segment, Segment2::Arc(arc) if !arc.is_clockwise()));
                }
                assert_eq!(
                    classify(&disk, &p(0, 0)),
                    Classification::Decided(RegionPointLocation::Inside)
                );
                assert_eq!(
                    classify(&disk, &p(0, 2)),
                    Classification::Decided(RegionPointLocation::Boundary)
                );
                assert_eq!(
                    classify(&disk, &p(0, 3)),
                    Classification::Decided(RegionPointLocation::Outside)
                );
                assert!(
                    certified(
                        disk.boolean_region_with_policy(&disk, crate::BooleanOp::Xor, &policy)
                            .unwrap()
                    )
                    .is_empty()
                );
            }
        }
    }
}

/// Preserve the diameter and semicircle in a simple half-disk. A retraced
/// spur changes the walk, so no native query may recover its discarded tip.
#[test]
fn native_arc_junctions_exclude_canceled_spurs() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for spur in [false, true] {
            let mut segments = vec![Segment2::Arc(arc_bulge(-2, 0, 2, 0, 1))];
            if spur {
                segments.extend([
                    Segment2::Line(line(2, 0, 3, 1)),
                    Segment2::Line(line(3, 1, 2, 0)),
                ]);
            }
            segments.push(Segment2::Line(line(2, 0, -2, 0)));
            let region = certified(
                CurveRegion2::try_from_native_material_contours_with_policy(
                    vec![Contour2::try_new(segments).unwrap()],
                    &policy,
                )
                .unwrap(),
            );
            let view = crate::test_support::decided(certified(
                region
                    .native_contours_fast_path_with_policy(&policy)
                    .unwrap(),
            ));
            let [ring] = view.material_contours() else {
                panic!("one material loop")
            };
            if !spur {
                assert_eq!(ring.segments().len(), 2);
            }
            assert!(
                ring.segments()
                    .iter()
                    .all(|segment| segment.start() != &p(3, 1))
            );
            assert_eq!(
                classify(&region, &p(3, 1)),
                Classification::Decided(RegionPointLocation::Outside)
            );
            assert_eq!(
                classify(&region, &p(0, -1)),
                Classification::Decided(RegionPointLocation::Inside)
            );
        }
    }
}

mod batch_tests;
mod filter_tests;
