//! Exact displacement, orientation, and collapse of native line and circle parallels.

mod support;
use hypercurve::{BooleanOp, Contour2, CurveRegion2, ExactCurveResult, OffsetCornerStyle2};
use hypercurve::{
    CircularArc2, Classification, LineSeg2, Point2, PredicatePolicy, Real, Segment2,
    UncertaintyReason,
};
use support::IntoCertified;

/// Lift an integer coordinate or distance without rounding.
fn s(value: i32) -> Real {
    value.into()
}

/// Construct a rational fixture value with nonzero denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (s(numerator) / s(denominator)).unwrap()
}

/// Build a Cartesian fixture point at an integer lattice position.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(s(x), s(y))
}

/// Require a line with both endpoints in the expected traversal order.
fn assert_line(segment: &Segment2, start: Point2, end: Point2) {
    let Segment2::Line(line) = segment else {
        panic!("expected a line segment");
    };
    assert_eq!(line.start(), &start);
    assert_eq!(line.end(), &end);
}

/// Check the 3–4–5 unit normal and concentric offsets of both semicircle orientations.
#[test]
fn native_line_and_arc_parallel_primitives_are_exact() {
    let policy = PredicatePolicy::STRICT;
    let horizontal = LineSeg2::try_new(p(0, 0), p(4, 0)).unwrap();
    let diagonal = LineSeg2::try_new(p(0, 0), p(3, 4)).unwrap();
    assert_line(
        &Segment2::Line(horizontal.offset_left(s(2)).unwrap()),
        p(0, 2),
        p(4, 2),
    );
    assert_line(
        &Segment2::Line(diagonal.offset_left(s(5)).unwrap()),
        p(-4, 3),
        p(-1, 7),
    );

    let counter_clockwise = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap();
    let Classification::Decided(inward) =
        crate::support::under_classified_result(&policy, || counter_clockwise.offset_left(q(1, 2)))
            .unwrap()
    else {
        panic!("the inward arc remains nondegenerate");
    };
    assert_eq!(inward.start(), &Point2::new(q(1, 2), s(0)));
    assert_eq!(inward.end(), &Point2::new(q(3, 2), s(0)));
    assert_eq!(inward.radius_squared(), q(1, 4));
    assert_eq!(inward.center(), counter_clockwise.center());
    assert!(!inward.is_clockwise());

    let clockwise = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(-1)).unwrap();
    let Classification::Decided(outward) =
        crate::support::under_classified_result(&policy, || clockwise.offset_left(s(1))).unwrap()
    else {
        panic!("the clockwise left offset expands");
    };
    assert_eq!(outward.start(), &p(-1, 0));
    assert_eq!(outward.end(), &p(3, 0));
    assert_eq!(outward.radius_squared(), s(4));
    assert_eq!(outward.center(), clockwise.center());
    assert!(outward.is_clockwise());
}

/// Collapsing and crossing the radius both exceed the admitted primitive arc domain.
#[test]
fn primitive_arc_reports_radius_collapse_boundary() {
    let arc = CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1)).unwrap();
    for distance in [s(1), s(2)] {
        assert_eq!(
            crate::support::under_classified_result(&PredicatePolicy::STRICT, || arc
                .offset_left(distance))
            .unwrap(),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        );
    }
}

/// Restrict a semicircle, offset by zero, and restrict again in its angular chart.
/// The original quarter-turn endpoint and the new 45-degree cut are known independently.
#[test]
fn zero_parallel_preserves_a_restricted_semicircles_next_cut() {
    let root = CircularArc2::try_from_center(p(1, 0), p(-1, 0), p(0, 0), false).unwrap();
    let (quarter, _) = root.split_at_sweep_fraction(&q(1, 2)).unwrap();
    let Segment2::Arc(identity) = Segment2::Arc(quarter).offset_left(s(0)).unwrap() else {
        panic!("expected the quarter circle");
    };
    let (first, second) = identity.split_at_sweep_fraction(&q(1, 2)).unwrap();
    let coordinate = q(1, 2).sqrt().unwrap();
    let midpoint = Point2::new(coordinate.clone(), coordinate);
    assert_eq!(first.start(), &p(1, 0));
    assert_eq!(first.end(), &midpoint);
    assert_eq!(second.start(), &midpoint);
    assert_eq!(second.end(), &p(0, 1));
    assert_eq!(second.center(), root.center());
    assert_eq!(second.radius_squared(), s(1));
    assert!(!second.is_clockwise());
}

/// A radius-five notch in the top of a rectangle. Its clockwise arc
/// follows x² + y² = 25 from (3, −4) to (−3, −4) through (0, −5).
/// At distance five the entire parallel is the origin. On either side
/// the closest source point is the corresponding lip until the top
/// edge takes over, so the two joins must be minor arcs through (0, 0).
fn notch(expanded: bool, reversed: bool) -> Contour2 {
    let line = |a, b| Segment2::Line(LineSeg2::try_new(a, b).unwrap());
    let arc = |a, b, c, clockwise| {
        Segment2::Arc(CircularArc2::try_from_center(a, b, c, clockwise).unwrap())
    };
    let mut segments = if expanded {
        vec![
            line(p(-10, -25), p(10, -25)),
            arc(p(10, -25), p(15, -20), p(10, -20), false),
            line(p(15, -20), p(15, -4)),
            arc(p(15, -4), p(10, 1), p(10, -4), false),
            line(p(10, 1), p(3, 1)),
            arc(p(3, 1), p(0, 0), p(3, -4), false),
            arc(p(0, 0), p(-3, 1), p(-3, -4), false),
            line(p(-3, 1), p(-10, 1)),
            arc(p(-10, 1), p(-15, -4), p(-10, -4), false),
            line(p(-15, -4), p(-15, -20)),
            arc(p(-15, -20), p(-10, -25), p(-10, -20), false),
        ]
    } else {
        vec![
            line(p(-10, -20), p(10, -20)),
            line(p(10, -20), p(10, -4)),
            line(p(10, -4), p(3, -4)),
            arc(p(3, -4), p(-3, -4), p(0, 0), true),
            line(p(-3, -4), p(-10, -4)),
            line(p(-10, -4), p(-10, -20)),
        ]
    };
    if reversed {
        segments = segments
            .iter()
            .rev()
            .map(|segment| segment.reversed().unwrap())
            .collect();
    }
    Contour2::try_new(segments).unwrap()
}

/// Check the entire regularized dilation against the independently
/// constructed boundary, including both joins at the collapsed arc.
#[test]
fn round_dilation_keeps_both_lips_of_a_collapsed_notch() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for reversed in [false, true] {
            support::under(&policy, || -> ExactCurveResult<()> {
                let region =
                    CurveRegion2::try_from_native_material_contours(vec![notch(false, reversed)])?;
                let actual = region.offset(s(5), &OffsetCornerStyle2::Round)?;
                let expected =
                    CurveRegion2::try_from_native_material_contours(vec![notch(true, false)])?;
                assert!(actual.boolean_region(&expected, BooleanOp::Xor)?.is_empty());
                Ok(())
            })
            .unwrap()
            .into_certified();
        }
    }
}

/// A hole expands during erosion. The same notch now exercises the
/// span and corner bands, with the frame shrinking by five per face.
#[test]
fn eroding_a_frame_rounds_the_collapsed_notch_in_its_hole() {
    let frame = |r: i32| {
        Contour2::from_real_ring(&[[-r, -r], [r, -r], [r, r], [-r, r]].map(|row| row.map(s)))
            .unwrap()
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        support::under(&policy, || -> ExactCurveResult<()> {
            let source =
                CurveRegion2::try_from_native_contours(vec![frame(40)], vec![notch(false, true)])?;
            let expected =
                CurveRegion2::try_from_native_contours(vec![frame(35)], vec![notch(true, true)])?;
            let actual = source.offset(s(-5), &OffsetCornerStyle2::Round)?;
            assert!(actual.boolean_region(&expected, BooleanOp::Xor)?.is_empty());
            Ok(())
        })
        .unwrap()
        .into_certified();
    }
}

/// HVP109A front copper zone 1772 in 0.0001 mm units. The reduced
/// ring selects vertices 0, 2, 3 and 5 without moving any point.
const ZONE: [[i32; 2]; 11] = [
    [1477483, 1159498],
    [1477737, 1159244],
    [1484849, 1159244],
    [1484849, 1158990],
    [1486881, 1156958],
    [1492215, 1156958],
    [1492215, 1173976],
    [1490437, 1175754],
    [1474943, 1175754],
    [1474943, 1162800],
    [1474689, 1162546],
];

/// Erosion leaves a clockwise radius-381 arc about the reflex vertex.
/// Its parallel contracts to that vertex. Each new adjacent arc is
/// centered on an erosion endpoint, at the same radius. The opening
/// must lie inside the source and contain the entire eroded region.
fn check_zone(points: &[[i32; 2]], vertex: [i32; 2], joins: usize) {
    let ring = points.iter().map(|row| row.map(s)).collect::<Vec<_>>();
    let center = p(vertex[0], vertex[1]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        support::under(&policy, || -> ExactCurveResult<()> {
            let source = CurveRegion2::try_from_native_material_contours(vec![
                Contour2::from_real_ring(&ring).unwrap(),
            ])?;
            let eroded = source.offset(s(-381), &OffsetCornerStyle2::Round)?;
            let previous = eroded.native_contours_fast_path()?.unwrap();
            let [contour] = previous.material_contours() else {
                panic!("expected one eroded component")
            };
            let collapsed = contour
                .segments()
                .iter()
                .find_map(|seg| match seg {
                    Segment2::Arc(a) if a.center() == &center => Some(a),
                    _ => None,
                })
                .unwrap();
            assert!(collapsed.is_clockwise());
            assert_eq!(collapsed.radius_squared(), s(381 * 381));
            let opened = eroded.offset(s(381), &OffsetCornerStyle2::Round)?;
            let native = opened.native_contours_fast_path()?.unwrap();
            let [contour] = native.material_contours() else {
                panic!("expected one opened component")
            };
            assert!(native.hole_contours().is_empty());
            let mut found = 0;
            for seg in contour.segments() {
                if let Segment2::Arc(a) = seg
                    && (a.start() == &center || a.end() == &center)
                {
                    assert!(!a.is_clockwise());
                    assert_eq!(a.radius_squared(), s(381 * 381));
                    assert_eq!(
                        a.center(),
                        if a.end() == &center {
                            collapsed.start()
                        } else {
                            collapsed.end()
                        }
                    );
                    found += 1;
                }
            }
            assert_eq!(found, joins);
            assert!(
                opened
                    .boolean_region(&source, BooleanOp::Difference)?
                    .is_empty()
            );
            assert!(
                eroded
                    .boolean_region(&opened, BooleanOp::Difference)?
                    .is_empty()
            );
            Ok(())
        })
        .unwrap()
        .into_certified();
    }
}

/// The reduced three-span erosion needs two round joins at the center.
#[test]
fn four_vertex_opening_uses_both_ends_of_a_collapsed_arc() {
    check_zone(&[0, 2, 3, 5].map(|i| ZONE[i]), ZONE[3], 2);
}

/// In the original zone one tangent junction already meets the center.
#[test]
fn full_zone_opening_retains_the_reflex_vertex() {
    check_zone(&ZONE, ZONE[9], 1);
}

/// A positive residual radius of 10⁻¹² still supports a clockwise arc.
/// The scaled (±3, −4) radial vectors give its endpoints exactly.
#[test]
fn near_collapse_keeps_the_distinct_notch_endpoints() {
    let scale = Real::from(1_000_000_000_000_i64);
    let delta = (s(1) / scale).unwrap();
    let endpoint = |x| {
        Point2::new(
            (s(x) * &delta / s(5)).unwrap(),
            (s(-4) * &delta / s(5)).unwrap(),
        )
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        support::under(&policy, || -> ExactCurveResult<()> {
            let source =
                CurveRegion2::try_from_native_material_contours(vec![notch(false, false)])?;
            let result = source.offset(s(5) - &delta, &OffsetCornerStyle2::Round)?;
            let native = result.native_contours_fast_path()?.unwrap();
            let arcs = native
                .material_contours()
                .iter()
                .flat_map(Contour2::segments)
                .filter_map(|seg| match seg {
                    Segment2::Arc(a) if a.is_clockwise() => Some(a),
                    _ => None,
                })
                .collect::<Vec<_>>();
            let [arc] = arcs.as_slice() else {
                panic!("expected exactly one remaining notch arc")
            };
            assert_eq!(arc.center(), &p(0, 0));
            assert_eq!(arc.radius_squared(), &delta * &delta);
            assert_eq!(arc.start(), &endpoint(3));
            assert_eq!(arc.end(), &endpoint(-3));
            Ok(())
        })
        .unwrap()
        .into_certified();
    }
}

/// A cancelled construction must not publish a partial walk. A fresh
/// attempt on the same source must recover the complete rounded set.
#[test]
fn collapsed_round_joins_survive_cancellation_and_retry() {
    use hypercurve::{CancellationToken, WorkBudget, WorkKind, evaluate_with_cancellable_budget};
    let source =
        CurveRegion2::try_from_native_material_contours(vec![notch(false, false)]).unwrap();
    let run = |token: &CancellationToken| {
        evaluate_with_cancellable_budget(
            PredicatePolicy::STRICT,
            WorkBudget::UNLIMITED,
            token,
            || source.offset(s(5), &OffsetCornerStyle2::Round),
        )
    };
    let token = CancellationToken::new();
    token.cancel();
    assert_eq!(
        run(&token).result.unwrap_err().kind(),
        WorkKind::Cancellation
    );
    let retry = run(&CancellationToken::new())
        .result
        .unwrap()
        .certified()
        .unwrap()
        .unwrap();
    let expected =
        CurveRegion2::try_from_native_material_contours(vec![notch(true, false)]).unwrap();
    assert!(
        retry
            .boolean_region(&expected, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
}

/// The four rectangle corners have ordinary tangents. Exactly the two
/// lip arcs require the radial certificate in the boundary walk.
#[cfg(feature = "dispatch-trace")]
#[test]
fn collapsed_notch_uses_two_radial_certificates() {
    use hyperreal::dispatch_trace;
    let source =
        CurveRegion2::try_from_native_material_contours(vec![notch(false, false)]).unwrap();
    dispatch_trace::reset();
    let result =
        dispatch_trace::with_recording(|| source.offset(s(5), &OffsetCornerStyle2::Round)).unwrap();
    let trace = dispatch_trace::take_trace();
    assert_eq!(result.boundary_loops().len(), 1);
    let count = |name| trace.path_count("hypercurve", "curve-region-exact-offset-join", name);
    assert_eq!(count("collapsed-round-outer"), 2);
    assert_eq!(count("round-outer"), 4);
    assert_eq!(count("missing-tangent"), 0);
}
