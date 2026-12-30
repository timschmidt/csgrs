//! Distinguish native contour events from finite ring defects.

use super::coverage_regressions::remote;
use super::tests::square;
use super::*;
use crate::geometry::{polygon_from_points, polygon_to_profile};

/// A six-unit-deep V with horizontal half-width one. Its tip is
/// narrower than 60 degrees. Every other corner is convex.
fn narrow() -> Vec<[f64; 2]> {
    vec![
        [0., 0.],
        [8., 0.],
        [8., 8.],
        [5., 8.],
        [4., 2.],
        [3., 8.],
        [0., 8.],
    ]
}

/// Cross the diagonals of a four-unit square in a zero-area traversal.
fn bow() -> Polygon<f64> {
    polygon_from_points(vec![[0., 0.], [4., 4.], [0., 4.], [4., 0.]])
}

/// Substitute a display ring without changing the authoritative profile.
fn displayed(native: Polygon<f64>, display: Polygon<f64>) -> PcbRegion {
    polygon_to_profile(
        Polygon::from_exact_region(
            native.try_exact_region().unwrap().clone(),
            display.exterior().clone(),
            vec![],
        ),
        None,
    )
}

/// Require a single grouped finding and the original source label.
fn only<'a>(rows: &'a [Violation], check: &str) -> &'a Violation {
    assert_eq!(rows.len(), 1, "{rows:?}");
    assert_eq!(rows[0].check(), check, "{rows:?}");
    assert_eq!(rows[0].layers(), ["edge"]);
    &rows[0]
}

/// Both traversals have the same sharp recess even though the
/// incoming and outgoing directions differ by more than 120 degrees.
#[test]
fn narrow_v_in_both_traversals() {
    for points in [narrow(), narrow().into_iter().rev().collect()] {
        let outline = polygon_to_profile(polygon_from_points(points), None);
        let rows = board_outline_notch_readiness("edge", &outline);
        let hit = only(&rows, "board-outline-notch-readiness");
        assert_eq!(hit.locations(), [[4., 2.]]);
        assert_eq!(hit.severity(), Severity::Warning);
    }
}

/// The vertex at (2,0) touches the interior of a nonadjacent edge.
/// Its two incident edges produce a single report position.
#[test]
fn endpoint_on_distant_edge_is_not_connectivity() {
    let outline = polygon_to_profile(
        polygon_from_points(vec![[0., 0.], [4., 0.], [4., 4.], [2., 0.], [0., 4.]]),
        None,
    );
    let rows = board_outline_self_intersection_readiness("edge", &outline);
    let hit = only(&rows, "board-outline-self-intersection-readiness");
    assert_eq!(hit.severity(), Severity::Error);
    assert_eq!(hit.locations(), [[2., 0.]]);
    let rows = layer_sanity("edge", &outline, None);
    assert_eq!(only(&rows, "layer-sanity").locations(), [[2., 0.]]);
}

/// A two-unit retrace shares more than the ordinary joint. Keep its
/// midpoint as well as the later nonadjacent endpoint contact.
#[test]
fn adjacent_retrace() {
    let outline = polygon_to_profile(
        polygon_from_points(vec![[0., 0.], [4., 0.], [2., 0.], [2., 2.], [0., 2.]]),
        None,
    );
    let rows = board_outline_self_intersection_readiness("edge", &outline);
    let hit = only(&rows, "board-outline-self-intersection-readiness");
    assert!(hit.locations().contains(&[3., 0.]));
    assert!(hit.locations().contains(&[2., 0.]));
}

/// A zero signed area supplies no traversal orientation for a recess.
/// Its geometric crossing is independently provable.
#[test]
fn zero_area_does_not_choose_both_orientations() {
    let outline = polygon_to_profile(bow(), None);
    let rows = board_outline_notch_readiness("edge", &outline);
    only(&rows, "geometry-uncertainty");
    let rows = board_outline_self_intersection_readiness("edge", &outline);
    assert_eq!(
        only(&rows, "board-outline-self-intersection-readiness").locations(),
        [[2., 2.]]
    );
}

/// A large translation collapses both displayed diagonals onto one
/// line. The original traversal must still supply its unique crossing.
#[test]
fn a_collapsed_preview_cannot_erase_a_crossing() {
    let input = polygon_to_profile(
        crate::geometry::transform_polygon(&bow(), [1e20, 0.], 0.),
        None,
    );
    let rows = board_outline_self_intersection_readiness("edge", &input);
    assert_eq!(
        only(&rows, "board-outline-self-intersection-readiness").locations(),
        [[1e20, 2.]]
    );
}

/// The separate sanity rule inspects the artifact that will be displayed.
#[test]
fn a_crossed_preview_is_a_display_defect_only() {
    let input = displayed(square(0., 0., 4., 4.), bow());
    assert!(board_outline_self_intersection_readiness("edge", &input).is_empty());
    let rows = layer_sanity("edge", &input, None);
    assert_eq!(only(&rows, "layer-sanity").locations(), [[2., 2.]]);
}

/// A generated V remains sharp even under an unrelated square preview.
#[test]
fn a_square_preview_cannot_hide_a_narrow_v() {
    let input = displayed(polygon_from_points(narrow()), square(0., 0., 8., 8.));
    let rows = board_outline_notch_readiness("edge", &input);
    assert_eq!(
        only(&rows, "board-outline-notch-readiness").locations(),
        [[4., 2.]]
    );
}

/// Two native semicircles share only their joints. No marker or
/// preview is required to clear either outline check.
#[test]
fn distant_disk_needs_no_report() {
    let disk = remote();
    assert!(disk.try_to_multipolygon().is_err());
    assert!(board_outline_self_intersection_readiness("edge", &disk).is_empty());
    assert!(board_outline_notch_readiness("edge", &disk).is_empty());
}

/// A material handoff of a bow tie consists of two simple triangles.
/// That new model has no evidence of the original crossing traversal.
#[test]
fn generated_faces_have_their_own_traversal() {
    let tied = bow();
    assert_eq!(tied.try_exact_region().unwrap().boundary_loops().len(), 2);
    let generated = displayed(tied, square(0., 0., 4., 4.));
    assert!(board_outline_self_intersection_readiness("edge", &generated).is_empty());
}

/// Reuse the same original rings under two quarter turns. Map each
/// contact or corner by (x,y) ↦ (7-x, 14-y), with both translations.
#[test]
fn composed_placement_uses_the_input_traversal() {
    let place = |poly: Polygon<f64>| {
        let first = crate::geometry::transform_polygon(&poly, [4., 3.], 90.);
        polygon_to_profile(
            crate::geometry::transform_polygon(&first, [10., 10.], 90.),
            None,
        )
    };
    let rows = board_outline_self_intersection_readiness("edge", &place(bow()));
    assert_eq!(
        only(&rows, "board-outline-self-intersection-readiness").locations(),
        [[5., 12.]]
    );
    let rows = board_outline_notch_readiness("edge", &place(polygon_from_points(narrow())));
    assert_eq!(
        only(&rows, "board-outline-notch-readiness").locations(),
        [[3., 12.]]
    );
}

/// A downward quadratic top span has a smooth low point. Its
/// neighboring lines touch only at ordinary endpoints, including the
/// closing connection. A crossed preview must not add a contact.
#[test]
fn native_quadratic_is_not_a_polyline() {
    use hypercurve::{
        Curve2, CurvePath2, CurveRegion2, CurveRegionLoopRole, FillRule, LineSeg2, Point2,
        QuadraticBezier2,
    };
    let p = |x: i32, y: i32| Point2::from_values(x, y);
    let line = |a, b| Curve2::try_from(LineSeg2::try_new(a, b).unwrap()).unwrap();
    let path = CurvePath2::try_new(vec![
        line(p(0, 0), p(8, 0)),
        line(p(8, 0), p(8, 8)),
        QuadraticBezier2::new(p(8, 8), p(4, 2), p(0, 8))
            .try_into()
            .unwrap(),
        line(p(0, 8), p(0, 0)),
    ])
    .unwrap();
    let native = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[path],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .unwrap();
    assert!(native.native_contours_fast_path().unwrap().is_none());
    let input = polygon_to_profile(
        Polygon::from_exact_region(native, bow().exterior().clone(), vec![]),
        None,
    );
    let contacts = board_outline_self_intersection_readiness("edge", &input);
    assert!(contacts.is_empty(), "{contacts:?}");
    let corners = board_outline_notch_readiness("edge", &input);
    assert!(corners.is_empty(), "{corners:?}");
    // The upper joins open by atan(4/6), strictly between 33° and 34°.
    assert!(acid_trap_candidates("edge", &input, &33.into()).is_empty());
    let rows = acid_trap_candidates("edge", &input, &34.into());
    assert_eq!(
        only(&rows, "acid-trap-candidate").locations(),
        [[8., 8.], [0., 8.]]
    );
}

/// The tip of a symmetric V with unit half-width and depth d has
/// opening 2 atan(1/d). Exact dyadics on opposite sides of √3 must
/// produce opposite decisions. A right angle clears both bands.
#[test]
fn sharp_threshold_and_right_angle() {
    let test = |depth: f64| {
        let input = polygon_from_points(vec![
            [0., -4.],
            [8., -4.],
            [8., 0.],
            [5., 0.],
            [4., -depth],
            [3., 0.],
            [0., 0.],
        ]);
        board_outline_notch_readiness("edge", &polygon_to_profile(input, None))
    };
    let below = 3_f64.sqrt();
    let above = below.next_up();
    let square = |x: f64| {
        let d = Scalar::try_from(x).unwrap();
        &d * &d
    };
    assert!(
        crate::scalar::try_compare(&square(below), &3.into())
            .unwrap()
            .is_lt()
    );
    assert!(
        crate::scalar::try_compare(&square(above), &3.into())
            .unwrap()
            .is_gt()
    );
    assert!(test(below).is_empty());
    assert!(test(1.).is_empty());
    let rows = test(above);
    let hit = only(&rows, "board-outline-notch-readiness");
    assert_eq!(hit.locations(), [[4., -above]]);
    assert!(hit.message().unwrap().contains("1 sharp"));
    let rows = test(0.25);
    assert!(
        only(&rows, "board-outline-notch-readiness")
            .message()
            .unwrap()
            .contains("1 shallow")
    );
}

/// The ring closure can retrace the first edge. A neighboring
/// collinear subdivision in forward order is harmless.
#[test]
fn check_the_closing_join() {
    let review = |last| {
        let poly = polygon_from_points(vec![[0., 0.], [4., 0.], [4., 4.], [-2., 4.], last]);
        board_outline_self_intersection_readiness("edge", &polygon_to_profile(poly, None))
    };
    let rows = review([2., 0.]);
    assert!(
        only(&rows, "board-outline-self-intersection-readiness")
            .locations()
            .contains(&[1., 0.])
    );
    assert!(review([-2., 0.]).is_empty());
}

/// Source failure must survive an empty placeholder. Warm results
/// must respect exhaustion and recover without rebuilding the profile.
#[test]
fn shared_denial_and_source_failure() {
    let outline = polygon_to_profile(polygon_from_points(narrow()), None);
    let run = |p: &PcbRegion| {
        [
            board_outline_self_intersection_readiness("edge", p),
            board_outline_notch_readiness("edge", p),
        ]
    };
    let warm = run(&outline);
    assert!(warm[0].is_empty());
    only(&warm[1], "board-outline-notch-readiness");
    let failed =
        crate::geometry::empty_profile(None).with_exact_construction_error("missing outline");
    for rows in run(&failed) {
        only(&rows, "geometry-uncertainty");
    }
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            for rows in run(&outline) {
                only(&rows, "geometry-uncertainty");
            }
        },
    );
    assert!(denied.result.is_err());
    let retry = hypercurve::evaluate_under(hyperlimit::PredicatePolicy::APPROXIMATE_512, || {
        run(&outline)
    })
    .certified()
    .unwrap();
    assert_eq!(
        serde_json::to_vec(&warm).unwrap(),
        serde_json::to_vec(&retry).unwrap()
    );
}

/// One zero-area traversal cannot prevent a separate narrow recess
/// from being reported. Its uncertainty identifies the original ring.
#[test]
fn independent_profiles_survive_a_failed_orientation() {
    let input = polygons_to_profile(
        vec![
            bow(),
            crate::geometry::transform_polygon(&polygon_from_points(narrow()), [12., 0.], 0.),
        ],
        None,
    );
    let rows = board_outline_notch_readiness("edge", &input);
    assert_eq!(rows.len(), 2, "{rows:?}");
    let refusal = only(&rows[..1], "geometry-uncertainty");
    assert_eq!(refusal.subjects()[0].id, "0");
    assert_eq!(refusal.subjects()[1].id, "0");
    let warning = only(&rows[1..], "board-outline-notch-readiness");
    assert_eq!(warning.locations(), [[16., 2.]]);
}

/// A collapsed preview has no valid display ring. It does not block
/// a separate valid crossed ring or affect a native square.
#[test]
fn display_failure_is_local() {
    let near = square(0., 0., 4., 4.);
    let far = crate::geometry::rect_polygon([1e20, 0.], [2., 2.], 0.);
    let crossed = Polygon::from_exact_region(
        near.try_exact_region().unwrap().clone(),
        bow().exterior().clone(),
        vec![],
    );
    let input = polygons_to_profile(vec![far, crossed], None);
    assert!(board_outline_self_intersection_readiness("edge", &input).is_empty());
    let rows = layer_sanity("edge", &input, None);
    assert_eq!(rows.len(), 2, "{rows:?}");
    assert_eq!(
        only(&rows[..1], "geometry-uncertainty").subjects()[0].kind,
        "display-ring"
    );
    assert_eq!(only(&rows[1..], "layer-sanity").locations(), [[2., 2.]]);
}

/// The two angular boundaries are inclusive. In these exact native
/// profiles the tip vectors are (−1,−d) and (−1,d). The turn is
/// 120° at d = √3 and 60° at d = 1/√3.
#[test]
fn exact_surd_boundaries() {
    use hypercurve::{Contour2, CurveRegion2, LineSeg2, Point2, Segment2};
    let root = Scalar::from(3).sqrt().unwrap();
    for (depth, label) in [
        (root.clone(), "1 sharp"),
        (
            crate::scalar::try_divide(&Scalar::one(), &root).unwrap(),
            "1 shallow",
        ),
    ] {
        let p = |x: i32, y: i32| Point2::from_values(x, y);
        let points = [
            p(0, -4),
            p(8, -4),
            p(8, 0),
            p(5, 0),
            Point2::new(4.into(), -depth),
            p(3, 0),
            p(0, 0),
        ];
        let edges = points
            .iter()
            .zip(points.iter().cycle().skip(1))
            .map(|(a, b)| Segment2::Line(LineSeg2::try_new(a.clone(), b.clone()).unwrap()))
            .collect();
        let contour = Contour2::try_new(edges).unwrap();
        let native = CurveRegion2::try_from_native_material_contours(vec![contour]).unwrap();
        let outline = PcbRegion::new(native, None);
        let rows = board_outline_notch_readiness("edge", &outline);
        let hit = only(&rows, "board-outline-notch-readiness");
        assert!(hit.message().unwrap().contains(label), "{hit:?}");
    }
}

/// An undecided comparison at exactly a right angle cannot certify a
/// clear square, even under an approximate ambient policy. Keep the
/// independent sharp tip on the same layer.
#[test]
fn acid_trap_undecided_limit() {
    let square = square(10., 0., 11., 1.);
    let input = polygons_to_profile(vec![square, polygon_from_points(narrow())], None);
    let limit = Scalar::from(90) + crate::test_support::terminal_zero(Scalar::zero());
    let review = || {
        let rows = acid_trap_candidates("edge", &input, &limit);
        assert!(
            rows.iter().any(|row| row.check() == "geometry-uncertainty"),
            "{rows:?}"
        );
        assert_eq!(rows.len(), 3, "{rows:?}");
        for (i, row) in rows[..2].iter().enumerate() {
            assert_eq!(row.check(), "geometry-uncertainty");
            assert_eq!(row.layers(), ["edge"]);
            assert_eq!(row.subjects()[0].id, i.to_string());
            assert_eq!(row.subjects()[1].id, "0");
        }
        assert_eq!(
            only(&rows[2..], "acid-trap-candidate").locations(),
            [[4., 2.]]
        );
    };
    review();
    hypercurve::CurvePreviewOptions::try_approximate_512(1., 1.)
        .unwrap()
        .evaluate(review);
}

/// Substitute opposite report drawings. Only the generated native
/// profile can decide whether the V is present.
#[test]
fn acid_trap_uses_native_joins() {
    let a = polygon_from_points(narrow());
    let b = square(0., 0., 8., 8.);
    let review = |input: &PcbRegion| acid_trap_candidates("edge", input, &30.into());
    assert!(review(&displayed(b.clone(), a.clone())).is_empty());
    let rows = review(&displayed(a, b));
    assert_eq!(only(&rows, "acid-trap-candidate").locations(), [[4., 2.]]);
}

/// A circle has no join below 180 degrees. A sixteen-sided drawing
/// would invent sixteen angles of 157.5 degrees.
#[test]
fn acid_trap_round_geometry_ignores_sampling() {
    for n in [16, 256] {
        let input = polygon_to_profile(crate::geometry::circle_polygon([0., 0.], 1., n), None);
        assert!(acid_trap_candidates("edge", &input, &160.into()).is_empty());
    }
}

/// A smooth disk centered beyond finite drawing range needs no marker.
#[test]
fn acid_trap_no_projection_for_clear_disk() {
    let input = remote();
    assert!(input.try_to_multipolygon().is_err());
    assert!(acid_trap_candidates("edge", &input, &30.into()).is_empty());
}

/// A proved remote tip needs a marker. Its projection failure must
/// identify the source ring without hiding the local tip or moving
/// the remote warning to the origin.
#[test]
fn acid_trap_unrepresentable_tip_keeps_the_local_marker() {
    let local = polygon_from_points(narrow());
    let far = crate::geometry::place_polygon(
        &local,
        &[crate::scalar::scalar("1e400"), 0.into()],
        &0.into(),
    );
    let input = polygons_to_profile(vec![far, local], None);
    assert!(input.try_to_multipolygon().is_err());
    assert!(acid_trap_candidates("edge", &input, &10.into()).is_empty());
    let rows = acid_trap_candidates("edge", &input, &30.into());
    assert_eq!(rows.len(), 2, "{rows:?}");
    let failure = only(&rows[..1], "geometry-uncertainty");
    assert_eq!(failure.severity(), Severity::Error);
    assert_eq!(failure.subjects()[0].id, "0");
    assert_eq!(failure.subjects()[1].id, "0");
    assert!(failure.locations().is_empty());
    assert!(
        failure
            .message()
            .unwrap()
            .contains("point-report-projection")
    );
    assert_eq!(
        only(&rows[1..], "acid-trap-candidate").locations(),
        [[4., 2.]]
    );
}

/// Rigid placement preserves the angle even if both arms collapse
/// onto the same vertical line in the finite drawing.
#[test]
fn acid_trap_translated_tip() {
    let input = polygon_to_profile(
        crate::geometry::transform_polygon(&polygon_from_points(narrow()), [1e20, 0.], 0.),
        None,
    );
    let rows = acid_trap_candidates("edge", &input, &30.into());
    assert_eq!(only(&rows, "acid-trap-candidate").locations(), [[1e20, 2.]]);
}

/// Keep the first and closing joins of a triangular hole. Each
/// 45-degree corner occurs twice because the profiles repeat.
#[test]
fn acid_trap_hole_and_strict_cutoff() {
    let hole = polygon_from_points(vec![[1., 1.], [1., 3.], [3., 3.]]);
    let shape = Polygon::new(
        square(0., 0., 4., 4.).exterior().clone(),
        vec![hole.exterior().clone()],
    );
    let input = polygons_to_profile(vec![shape; 2], None);
    let review = |limit: i32| acid_trap_candidates("edge", &input, &limit.into());
    assert!(review(45).is_empty());
    let rows = review(46);
    assert_eq!(
        only(&rows, "acid-trap-candidate").locations(),
        [[1., 1.], [3., 3.], [1., 1.], [3., 3.]]
    );
}

/// A collinear quadratic admits a regular line traversal. A cubic
/// departing below the chord keeps its stationary first derivative.
/// Both paths have two ordinary joins below 70 degrees.
#[test]
fn acid_trap_stationary_derivative() {
    use hypercurve::{
        CubicBezier2, Curve2, CurvePath2, CurveRegion2, CurveRegionLoopRole, FillRule, LineSeg2,
        Point2, QuadraticBezier2,
    };
    let p = |x: i32, y: i32| Point2::from_values(x, y);
    let line = |a, b| Curve2::try_from(LineSeg2::try_new(a, b).unwrap()).unwrap();
    let review = |first: Curve2| {
        let path = CurvePath2::try_new(vec![first, line(p(4, 0), p(0, 4)), line(p(0, 4), p(0, 0))])
            .unwrap();
        let native = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[path],
            &[CurveRegionLoopRole::Material],
            &[FillRule::NonZero],
        )
        .unwrap();
        let input = PcbRegion::new(native, None);
        acid_trap_candidates("edge", &input, &70.into())
    };
    let straight = review(
        QuadraticBezier2::new(p(0, 0), p(0, 0), p(4, 0))
            .try_into()
            .unwrap(),
    );
    assert_eq!(
        only(&straight, "acid-trap-candidate").locations(),
        [[4., 0.], [0., 4.]]
    );
    let rows = review(
        CubicBezier2::new(p(0, 0), p(0, 0), p(1, -1), p(4, 0))
            .try_into()
            .unwrap(),
    );
    assert_eq!(rows.len(), 2, "{rows:?}");
    let failure = only(&rows[..1], "geometry-uncertainty");
    assert!(
        failure.message().unwrap().contains("stationary"),
        "{failure:?}"
    );
    assert_eq!(
        only(&rows[1..], "acid-trap-candidate").locations(),
        [[4., 0.], [0., 4.]]
    );
}

/// Do not reuse a warm warning under denial or accept a failed empty
/// placeholder. A new review must recover every ordered marker.
#[test]
fn acid_trap_shared_denial_and_retry() {
    let input = polygon_to_profile(polygon_from_points(narrow()), None);
    let review = |layer: &PcbRegion| acid_trap_candidates("edge", layer, &30.into());
    let warm = review(&input);
    assert_eq!(only(&warm, "acid-trap-candidate").locations(), [[4., 2.]]);
    let empty = crate::geometry::empty_profile(None);
    assert!(review(&empty).is_empty());
    only(
        &review(&empty.with_exact_construction_error("bad copper")),
        "geometry-uncertainty",
    );
    let denied = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            let rows = review(&input);
            let row = only(&rows, "geometry-uncertainty");
            assert!(row.message().unwrap().contains("budget"));
        },
    );
    assert!(denied.result.is_err());
    assert_eq!(
        serde_json::to_vec(&warm).unwrap(),
        serde_json::to_vec(&review(&input)).unwrap()
    );
}
