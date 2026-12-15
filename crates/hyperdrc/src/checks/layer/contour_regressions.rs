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
    assert_eq!(rows[0].check, check, "{rows:?}");
    assert_eq!(rows[0].layers, ["edge"]);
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
        assert_eq!(hit.locations, [[4., 2.]]);
        assert_eq!(hit.severity, Severity::Warning);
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
    assert_eq!(hit.severity, Severity::Error);
    assert_eq!(hit.locations, [[2., 0.]]);
    let rows = layer_sanity("edge", &outline, None);
    assert_eq!(only(&rows, "layer-sanity").locations, [[2., 0.]]);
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
    assert!(hit.locations.contains(&[3., 0.]));
    assert!(hit.locations.contains(&[2., 0.]));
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
        only(&rows, "board-outline-self-intersection-readiness").locations,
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
        only(&rows, "board-outline-self-intersection-readiness").locations,
        [[1e20, 2.]]
    );
}

/// The separate sanity rule inspects the artifact that will be displayed.
#[test]
fn a_crossed_preview_is_a_display_defect_only() {
    let input = displayed(square(0., 0., 4., 4.), bow());
    assert!(board_outline_self_intersection_readiness("edge", &input).is_empty());
    let rows = layer_sanity("edge", &input, None);
    assert_eq!(only(&rows, "layer-sanity").locations, [[2., 2.]]);
}

/// A generated V remains sharp even under an unrelated square preview.
#[test]
fn a_square_preview_cannot_hide_a_narrow_v() {
    let input = displayed(polygon_from_points(narrow()), square(0., 0., 8., 8.));
    let rows = board_outline_notch_readiness("edge", &input);
    assert_eq!(
        only(&rows, "board-outline-notch-readiness").locations,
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
        only(&rows, "board-outline-self-intersection-readiness").locations,
        [[5., 12.]]
    );
    let rows = board_outline_notch_readiness("edge", &place(polygon_from_points(narrow())));
    assert_eq!(
        only(&rows, "board-outline-notch-readiness").locations,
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
    let line = |a, b| Curve2::from(LineSeg2::try_new(a, b).unwrap());
    let path = CurvePath2::try_new(vec![
        line(p(0, 0), p(8, 0)),
        line(p(8, 0), p(8, 8)),
        QuadraticBezier2::new(p(8, 8), p(4, 2), p(0, 8)).into(),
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
    assert_eq!(hit.locations, [[4., -above]]);
    assert!(hit.message.as_ref().unwrap().contains("1 sharp"));
    let rows = test(0.25);
    assert!(
        only(&rows, "board-outline-notch-readiness")
            .message
            .as_ref()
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
            .locations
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
    assert_eq!(refusal.subjects[0].id, "0");
    assert_eq!(refusal.subjects[1].id, "0");
    let warning = only(&rows[1..], "board-outline-notch-readiness");
    assert_eq!(warning.locations, [[16., 2.]]);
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
        only(&rows[..1], "geometry-uncertainty").subjects[0].kind,
        "display-ring"
    );
    assert_eq!(only(&rows[1..], "layer-sanity").locations, [[2., 2.]]);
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
        assert!(hit.message.as_ref().unwrap().contains(label), "{hit:?}");
    }
}
