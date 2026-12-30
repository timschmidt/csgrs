//! Exercise native PCB unions, authored report occurrences and policy barriers.

use hypercurve::RegionPointLocation::{Boundary, Inside, Outside};
use hypercurve::{CurveRegion2, RegionPointLocation};
use hyperdrc::geometry::{
    LineString, Polygon, empty_profile, polygon_from_points, polygon_to_profile,
};
use hyperdrc::kicad::{BoardModel, CopperFeature, CopperKind};
use hyperdrc::{LayerMetadata, PcbRegion, PcbRegionExt, Scalar};
use hyperlimit::PredicatePolicy;

/// Parse a known exact decimal fixture, retaining exponents outside binary64.
fn s(token: &str) -> Scalar {
    token.parse().unwrap()
}
/// Require a decided equality of represented values under STRICT.
fn same(actual: &Scalar, expected: &Scalar) {
    assert_eq!(
        hyperlimit::compare_reals(actual, expected, PredicatePolicy::STRICT).value(),
        Some(std::cmp::Ordering::Equal)
    );
}
/// Check exact membership at one decimal point, distinguishing boundary from interior.
fn at(region: &PcbRegion, x: &str, y: &str, expected: RegionPointLocation) {
    assert_eq!(region.classify_xy(s(x), s(y)), Ok(expected));
}
/// Author one axis-aligned square from a lower-left corner and side length.
fn square(x: f64, y: f64, width: f64) -> PcbRegion {
    polygon_to_profile(
        polygon_from_points(vec![
            [x, y],
            [x + width, y],
            [x + width, y + width],
            [x, y + width],
        ]),
        None,
    )
}
/// Attach a signal layer and placeholder anchor to the supplied native region.
fn feature(layer: &str, region: PcbRegion) -> CopperFeature {
    CopperFeature {
        layer: layer.into(),
        net: Some("signal".into()),
        kind: CopperKind::Segment,
        region,
        location: [Scalar::zero(), Scalar::zero()],
    }
}
/// Build a copper-only board in source order without an outline or drill data.
fn model(copper: Vec<CopperFeature>) -> BoardModel {
    BoardModel {
        source: "aggregation-contract".into(),
        copper,
        drills: vec![],
        board_outline: None,
        panel_features: None,
    }
}
/// Require the expected layer labels and return both board and layer unions.
fn profiles(board: &BoardModel) -> [PcbRegion; 2] {
    let mut layers = board.copper_layers(&[]).unwrap();
    assert_eq!(layers.len(), 1);
    assert_eq!(layers[0].0, "F.Cu");
    let layer = layers.pop().unwrap().1;
    assert_eq!(layer.metadata().as_ref().unwrap().name, "KiCad F.Cu");
    let all = board.all_copper().unwrap();
    assert_eq!(all.metadata().as_ref().unwrap().name, "KiCad copper");
    [all, layer]
}
/// Stroke an exact line with round caps directly, avoiding parser or report coordinates.
fn capsule(start: [&str; 2], end: [&str; 2], radius: &str) -> BoardModel {
    use hypercurve::{CurvePath2, LineSeg2, OffsetCap, OffsetCornerStyle2, Point2};
    let native = hypercurve::evaluate_under(PredicatePolicy::STRICT, || {
        let path = CurvePath2::try_new(vec![
            LineSeg2::try_new(
                Point2::new(s(start[0]), s(start[1])),
                Point2::new(s(end[0]), s(end[1])),
            )
            .unwrap()
            .try_into()
            .unwrap(),
        ])
        .unwrap();
        CurveRegion2::stroke_path(
            &path,
            s(radius),
            &OffsetCornerStyle2::Round,
            OffsetCap::Round,
        )
    })
    .certified()
    .unwrap()
    .unwrap();
    model(vec![feature("F.Cu", PcbRegion::new(native, None))])
}

/// Test a subnormal-scale capsule by its rectangle and cap areas, point locations
/// and Boolean reuse after report projection fails.
#[test]
fn subrange_stroke_composes_without_a_finite_report_ring() {
    let board = capsule(["0", "0"], ["2", "0"], "5e-401");
    assert!(board.copper[0].region.try_to_multipolygon().is_err());
    let radius = s("5e-401");
    for region in profiles(&board) {
        same(
            &region.try_area().unwrap(),
            &(s("2e-400") + Scalar::pi() * &radius * &radius),
        );
        at(&region, "1", "0", Inside);
        at(&region, "0", "5e-401", Boundary);
        at(&region, "1", "1e-400", Outside);
        let empty = region.try_difference(&region).unwrap();
        assert_eq!(empty.try_is_empty(), Ok(true));
        same(
            &empty.try_union(&region).unwrap().try_area().unwrap(),
            &(s("2e-400") + Scalar::pi() * &radius * &radius),
        );
        assert!(region.try_to_multipolygon().is_err());
    }
}

/// Translate beyond finite coordinates and check material after empty union and export.
#[test]
fn superrange_stroke_survives_empty_accumulation_and_native_handoff() {
    let mut board = capsule(["1e400", "0"], ["1e400", "2"], "1");
    assert!(board.copper[0].region.try_to_multipolygon().is_err());
    board.copper.insert(0, feature("F.Cu", empty_profile(None)));
    for region in profiles(&board) {
        same(
            &region.try_area().unwrap(),
            &(Scalar::from(4) + Scalar::pi()),
        );
        at(&region, "1e400", "1", Inside);
        assert_eq!(
            region.classify_xy(s("1e400") - Scalar::one(), Scalar::one()),
            Ok(Boundary)
        );
        let native = region.try_into_native().unwrap();
        same(
            &native.filled_area().unwrap().unwrap(),
            &(Scalar::from(4) + Scalar::pi()),
        );
    }
}

/// Carry empty inputs and exact erasure through layer aggregation and further Booleans.
#[test]
fn canonical_empty_and_complete_subtraction_remain_composable() {
    let mut board = model(vec![]);
    assert!(board.copper_layers(&[]).unwrap().is_empty());
    let empty = board.all_copper().unwrap();
    assert_eq!(empty.try_is_empty(), Ok(true));
    board.copper.push(feature("F.Cu", empty));
    board.copper.push(feature("F.Cu", square(0.0, 0.0, 2.0)));
    for region in profiles(&board) {
        same(&region.try_area().unwrap(), &Scalar::from(4));
        let erased = region.try_difference(&square(0.0, 0.0, 2.0)).unwrap();
        let next = model(vec![feature("F.Cu", erased)]);
        for output in profiles(&next) {
            assert_eq!(output.try_is_empty(), Ok(true));
            assert_eq!(
                output.try_intersection(&region).unwrap().try_is_empty(),
                Ok(true)
            );
            same(
                &output.try_union(&region).unwrap().try_area().unwrap(),
                &Scalar::from(4),
            );
        }
    }
}

/// The cap height is 2^-1024 by sine addition. Reuse the adversarial
/// construction from Hypercurve's qualified region query corpus. The
/// approximate admission loses a positive area of 2h/3. Prove the sign
/// afterwards so the proof cannot warm the admission path.
fn collapsed_cap() -> CurveRegion2 {
    use hypercurve::{Curve2, CurvePath2, CurveRegionLoopRole, FillRule, Point2, QuadraticBezier2};
    let height = (Scalar::e() + Scalar::one()).sin()
        - Scalar::e().sin() * Scalar::one().cos()
        - Scalar::e().cos() * Scalar::one().sin()
        + Scalar::from(2).powi_i64(-1024).unwrap();
    let start = Point2::from_values(0, 0);
    let end = Point2::from_values(2, 0);
    let path = CurvePath2::try_new(vec![
        QuadraticBezier2::new(
            start.clone(),
            Point2::new(Scalar::one(), height.clone()),
            end.clone(),
        )
        .try_into()
        .unwrap(),
        Curve2::try_line(end.into(), start.into()).unwrap(),
    ])
    .unwrap();
    let result = hypercurve::evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[path],
            &[CurveRegionLoopRole::Material],
            &[FillRule::EvenOdd],
        )
        .unwrap()
    });
    assert_eq!(
        result.certainty(),
        hypercurve::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(
        height.certified_sign_until(-2048).sign(),
        Some(hypercurve::RealSign::Positive)
    );
    let region = result.into_unverified();
    assert!(region.is_empty());
    region
}

/// Structural emptiness cannot certify a PCB query after a qualified
/// normalization, even when the caller permits approximate predicates.
#[test]
fn inherited_empty_requires_a_strict_emptiness_receipt() {
    let region = PcbRegion::new(
        collapsed_cap(),
        Some(LayerMetadata {
            name: "lost cap".into(),
        }),
    );
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let error = hypercurve::evaluate_under(policy, || region.try_is_empty())
            .certified()
            .unwrap()
            .unwrap_err();
        assert_eq!(error.operation, "region-emptiness");
        assert_eq!(error.source.as_deref(), Some("lost cap"));
        assert!(region.try_area().is_err());
        assert!(region.try_to_multipolygon().is_err());
    }
}

/// A selected qualified feature invalidates aggregation before empty,
/// singleton and duplicate shortcuts. Unselected features remain irrelevant.
#[test]
fn inherited_empty_cannot_be_promoted_by_aggregation() {
    let cap = PcbRegion::new(
        collapsed_cap(),
        Some(LayerMetadata {
            name: "lost cap".into(),
        }),
    );
    let good = square(3., 0., 2.);
    for inputs in [
        vec![cap.clone()],
        vec![good.clone(), cap.clone()],
        vec![cap.clone(), good.clone()],
        vec![cap.clone(), cap.clone()],
        vec![empty_profile(None), cap.clone()],
    ] {
        let board = model(inputs.into_iter().map(|r| feature("F.Cu", r)).collect());
        for error in [
            board.copper_layers(&[]).unwrap_err(),
            board.all_copper().unwrap_err(),
        ] {
            assert_eq!(error.operation, "profile-aggregation");
            assert_eq!(error.source.as_deref(), Some("lost cap"));
        }
    }
    let board = model(vec![feature("F.Cu", good), feature("B.Cu", cap)]);
    let layers = board.copper_layers(&["F.Cu".into()]).unwrap();
    same(&layers[0].1.try_area().unwrap(), &Scalar::from(4));
}

/// The approximate union retains a square but omits the cap. A strict
/// decision must reject it, even when a larger rectangle covers both.
/// Raw export preserves the original policy dependency for its caller.
#[test]
fn inherited_nonempty_cannot_hide_behind_a_cover_or_handoff() {
    let cap = collapsed_cap();
    let land = square(3., 0., 1.).try_into_native().unwrap();
    let union = hypercurve::evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        cap.boolean_region(&land, hypercurve::BooleanOp::Union)
            .unwrap()
    });
    assert_eq!(
        union.certainty(),
        hypercurve::CurveCertainty::Approximate512Consumed
    );
    let native = union.into_unverified();
    assert!(!native.is_empty());
    let source = PcbRegion::new(
        native,
        Some(LayerMetadata {
            name: "partial".into(),
        }),
    );
    assert!(source.try_is_empty().is_err());
    let exported = source.clone().try_into_native().unwrap();
    assert!(
        hypercurve::evaluate_under(PredicatePolicy::STRICT, || exported.filled_area())
            .certified()
            .unwrap()
            .is_err()
    );
    let qualified =
        hypercurve::evaluate_under(PredicatePolicy::APPROXIMATE_512, || exported.filled_area());
    assert_eq!(
        qualified.certainty(),
        hypercurve::CurveCertainty::Approximate512Consumed
    );
    same(
        &qualified.into_unverified().unwrap().unwrap(),
        &Scalar::one(),
    );
    let board = model(vec![
        feature("F.Cu", square(-1., -1., 6.)),
        feature("F.Cu", source),
    ]);
    assert_eq!(
        board.all_copper().unwrap_err().source.as_deref(),
        Some("partial")
    );
}

/// Overlapping rows span `[0,19]` × `[0,7]`. Keep the detached square
/// separate, retain every report and remove interior subdivisions.
#[test]
fn aligned_rectangle_runs_keep_only_the_two_outer_boundaries() {
    let mut sources = (0..4)
        .flat_map(|y| (0..16).map(move |x| square(x as f64, y as f64, 4.)))
        .collect::<Vec<_>>();
    sources.push(square(20., 0., 1.));
    let expected = sources
        .iter()
        .flat_map(|r| r.try_to_multipolygon().unwrap().0)
        .collect::<Vec<_>>();
    let board = model(sources.into_iter().map(|r| feature("F.Cu", r)).collect());
    for region in profiles(&board) {
        same(&region.try_area().unwrap(), &Scalar::from(134));
        at(&region, "4", "4", Inside);
        at(&region, "19", "6", Boundary);
        at(&region, "19.5", "0.5", Outside);
        at(&region, "20.5", "0.5", Inside);
        assert_eq!(region.try_to_multipolygon().unwrap().0, expected);
        let native = region.try_into_native().unwrap();
        let loops = native.boundary_loops();
        assert_eq!(loops.len(), 2);
        assert!(loops.iter().all(|boundary| boundary.len() == 4));
    }
}

/// A missing corner and a positive gap below report precision must
/// survive. The two unit-height inputs each fall 2^-53 short of width 1.
#[test]
fn aligned_rectangle_runs_require_contact_and_equal_transverse_spans() {
    let left = square(0., 0., 1.);
    let upper = square(0.5, 1., 1.);
    let corner = model(vec![feature("F.Cu", left), feature("F.Cu", upper)]);
    for region in profiles(&corner) {
        same(&region.try_area().unwrap(), &Scalar::from(2));
        at(&region, "0.25", "1.5", Outside);
        at(&region, "0.75", "1", Inside);
    }
    let width = 1. - 2_f64.powi(-53);
    let board = model(
        [0.5, 1.5]
            .into_iter()
            .map(|x| {
                feature(
                    "F.Cu",
                    polygon_to_profile(
                        hyperdrc::geometry::rect_polygon([x, 0.5], [width, 1.], 0.),
                        None,
                    ),
                )
            })
            .collect(),
    );
    for region in profiles(&board) {
        same(
            &region.try_area().unwrap(),
            &(Scalar::from(2) - Scalar::from(2).powi_i64(-52).unwrap()),
        );
        at(&region, "1", "0.5", Outside);
        assert_eq!(
            region
                .try_into_native()
                .unwrap()
                .material_components()
                .unwrap()
                .len(),
            2
        );
    }
}

/// A one-unit-wide square cannot absorb a strip extending 2^-56 past
/// its edge, even when both X coordinates round to 1 in the report.
#[test]
fn rectangular_cover_requires_exact_extrema_for_every_input() {
    let strip = hyperdrc::geometry::rect_polygon([1., 0.5], [2_f64.powi(-55), 1.], 0.);
    assert!(strip.exterior().0.iter().all(|p| p.x == 1.));
    let board = model(vec![
        feature("F.Cu", square(0., 0., 1.)),
        feature("F.Cu", polygon_to_profile(strip, None)),
    ]);
    let delta = Scalar::from(2).powi_i64(-56).unwrap();
    for region in profiles(&board) {
        same(&region.try_area().unwrap(), &(Scalar::one() + &delta));
        assert_eq!(
            region.classify_xy(Scalar::one() + &delta, s("0.5")),
            Ok(Boundary)
        );
        at(&region, "1", "0.5", Inside);
    }
}

/// The outer rectangle owns the entire union even with a contained
/// capsule and an edge contact. Keep all authored profiles in order.
#[test]
fn rectangular_cover_retains_the_outer_source_and_authored_reports() {
    let outer = square(0., 0., 6.);
    let source = outer.clone().try_into_native().unwrap();
    let inner = capsule(["1", "2"], ["4", "2"], "1").copper.remove(0).region;
    let touch = square(4., 4., 2.);
    for order in [
        [inner.clone(), outer.clone(), touch.clone()],
        [outer.clone(), touch.clone(), inner.clone()],
        [touch.clone(), inner.clone(), outer.clone()],
    ] {
        let expected = order
            .iter()
            .flat_map(|r| r.try_to_multipolygon().unwrap().0)
            .collect::<Vec<_>>();
        let board = model(order.into_iter().map(|r| feature("F.Cu", r)).collect());
        for region in profiles(&board) {
            same(&region.try_area().unwrap(), &Scalar::from(36));
            at(&region, "0", "3", Boundary);
            at(&region, "5", "5", Inside);
            at(&region, "6.001", "5", Outside);
            assert_eq!(region.try_to_multipolygon().unwrap().0, expected);
            let native = region.try_into_native().unwrap();
            assert!(
                std::ptr::eq(native.boundary_loops(), source.boundary_loops()),
                "rebuilt an already certified covering rectangle"
            );
        }
    }
}

/// A disk centered on the edge protrudes beyond the square at a
/// cardinal extremum. Its entire envelope must participate in the proof.
#[test]
fn rectangular_cover_rejects_a_protruding_arc() {
    let disk = polygon_to_profile(hyperdrc::geometry::circle_polygon([6., 3.], 1., 16), None);
    let board = model(vec![
        feature("F.Cu", square(0., 0., 6.)),
        feature("F.Cu", disk),
    ]);
    for region in profiles(&board) {
        same(
            &region.try_area().unwrap(),
            &(Scalar::from(36) + (Scalar::pi() / Scalar::from(2)).unwrap()),
        );
        at(&region, "6.5", "3", Inside);
        at(&region, "7", "3", Boundary);
        at(&region, "7.001", "3", Outside);
    }
}

/// Adding empty material or another occurrence of the same owner preserves
/// the exact definition of a split boundary. The report keeps each occurrence.
#[test]
fn identity_aggregation_preserves_a_trimmed_native_boundary() {
    let clipped = square(0., 0., 3.)
        .try_difference(&square(1., 1., 3.))
        .unwrap();
    let original = clipped.clone().try_into_native().unwrap();
    for inputs in [
        vec![empty_profile(None), clipped.clone()],
        vec![clipped.clone(), empty_profile(None)],
        vec![clipped.clone(), clipped.clone()],
    ] {
        let copies = inputs.iter().filter(|r| !r.try_is_empty().unwrap()).count();
        let board = model(inputs.into_iter().map(|r| feature("F.Cu", r)).collect());
        for region in profiles(&board) {
            same(&region.try_area().unwrap(), &Scalar::from(5));
            at(&region, "0.5", "2", Inside);
            at(&region, "1", "2", Boundary);
            at(&region, "2", "2", Outside);
            assert_eq!(region.try_to_multipolygon().unwrap().0.len(), copies);
            let native = region.try_into_native().unwrap();
            assert!(native == original, "identity changed the retained boundary");
            assert!(
                std::ptr::eq(native.boundary_loops(), original.boundary_loops()),
                "identity rebuilt the sole source instead of reusing its certificates"
            );
        }
    }
}

/// Two owners can have different holes. Where just one hole covers a
/// point, the other owner's copper must survive, even under duplication.
#[test]
fn overlapping_holes_cancel_only_their_own_material() {
    let outer = square(0., 0., 6.);
    let first = outer.try_difference(&square(1., 1., 3.)).unwrap();
    let second = outer.try_difference(&square(2., 2., 3.)).unwrap();
    let board = model(vec![
        feature("F.Cu", first.clone()),
        feature("F.Cu", second),
        feature("F.Cu", first),
    ]);
    for region in profiles(&board) {
        same(&region.try_area().unwrap(), &Scalar::from(32));
        at(&region, "3", "3", Outside);
        at(&region, "1.5", "1.5", Inside);
        at(&region, "4.5", "4.5", Inside);
        at(&region, "2", "3", Boundary);
        assert_eq!(region.try_to_multipolygon().unwrap().0.len(), 3);
        let filled = region.try_union(&square(2., 2., 2.)).unwrap();
        same(&filled.try_area().unwrap(), &Scalar::from(36));
        assert!(
            filled
                .try_difference(&outer)
                .unwrap()
                .try_is_empty()
                .unwrap()
        );
        assert!(
            outer
                .try_difference(&filled)
                .unwrap()
                .try_is_empty()
                .unwrap()
        );
    }
}

/// Keep a second component separate while filling a hole and cancelling its seam.
#[test]
fn holes_overlaps_and_disconnected_material_keep_set_semantics() {
    let frame = square(0.0, 0.0, 4.0)
        .try_difference(&square(1.0, 1.0, 2.0))
        .unwrap();
    let mut board = model(vec![
        feature("F.Cu", frame),
        feature("F.Cu", square(6.0, 0.0, 1.0)),
    ]);
    for region in profiles(&board) {
        same(&region.try_area().unwrap(), &Scalar::from(13));
        at(&region, "2", "2", Outside);
        at(&region, "0.5", "0.5", Inside);
        at(&region, "6.5", "0.5", Inside);
    }
    board.copper.push(feature("F.Cu", square(1.0, 1.0, 2.0)));
    board.copper.push(feature("F.Cu", square(0.0, 0.0, 4.0)));
    for region in profiles(&board) {
        same(&region.try_area().unwrap(), &Scalar::from(17));
        at(&region, "2", "2", Inside);
        at(&region, "1", "2", Inside);
        at(&region, "4", "2", Boundary);
        at(&region, "5", "2", Outside);
        assert_eq!(
            region.try_difference(&region).unwrap().try_is_empty(),
            Ok(true)
        );
    }
}

/// In either input order, retain the invalid source label unless its layer is excluded.
#[test]
fn malformed_input_cannot_hide_behind_empty_or_layer_aggregation() {
    for reversed in [false, true] {
        let invalid = polygon_to_profile(
            Polygon::new(LineString(vec![]), vec![]),
            Some(LayerMetadata {
                name: "invalid authored feature".into(),
            }),
        );
        let mut inputs = vec![
            feature("F.Cu", empty_profile(None)),
            feature("F.Cu", invalid),
        ];
        if reversed {
            inputs.reverse();
        }
        let board = model(inputs);
        for error in [
            board.all_copper().unwrap_err(),
            board.copper_layers(&[]).unwrap_err(),
        ] {
            assert_eq!(error.source.as_deref(), Some("invalid authored feature"));
            assert!(error.detail.contains("fewer than three"));
        }
        assert!(board.copper_layers(&["B.Cu".into()]).unwrap().is_empty());
    }
}

/// Check layer order and snapshot isolation across caller policy changes and replacement.
#[test]
fn layer_selection_metadata_and_mutation_do_not_reuse_stale_geometry() {
    let mut board = model(vec![
        feature("F.Cu", square(0.0, 0.0, 2.0)),
        feature("B.Cu", square(4.0, 0.0, 1.0)),
    ]);
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        assert!(
            hypercurve::evaluate_under(policy, || {
                let layers = board
                    .copper_layers(&["F.Cu".into(), "B.Cu".into()])
                    .unwrap();
                assert_eq!(
                    layers
                        .iter()
                        .map(|(name, _)| name.as_str())
                        .collect::<Vec<_>>(),
                    ["B.Cu", "F.Cu"]
                );
                same(&layers[0].1.try_area().unwrap(), &Scalar::one());
                same(&layers[1].1.try_area().unwrap(), &Scalar::from(4));
                same(
                    &board.all_copper().unwrap().try_area().unwrap(),
                    &Scalar::from(5),
                );
                let selected = board.copper_layers(&["F.Cu".into()]).unwrap();
                same(&selected[0].1.try_area().unwrap(), &Scalar::from(4));
                selected[0].1.try_to_multipolygon().unwrap();
            })
            .certified()
            .is_some()
        );
    }
    let previous = board.all_copper().unwrap();
    previous.try_to_multipolygon().unwrap();
    board.copper[0].region.replace_native(CurveRegion2::empty());
    same(
        &board.all_copper().unwrap().try_area().unwrap(),
        &Scalar::one(),
    );
    same(&previous.try_area().unwrap(), &Scalar::from(5));
}

/// Combine a parabolic cap and a disjoint unit square and check area and membership.
#[test]
fn native_quadratic_and_linear_components_share_aggregation() {
    use hypercurve::{
        Curve2, CurvePath2, CurveRegionLoopRole, FillRule, LineSeg2, Point2, QuadraticBezier2,
    };
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            Point2::from_values(0, 0),
            Point2::from_values(1, 2),
            Point2::from_values(2, 0),
        ))
        .unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(Point2::from_values(2, 0), Point2::from_values(0, 0)).unwrap(),
        )
        .unwrap(),
    ])
    .unwrap();
    let native = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[path],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .unwrap();
    assert!(native.native_contours_fast_path().unwrap().is_none());
    let board = model(vec![
        feature("F.Cu", PcbRegion::new(native, None)),
        feature("F.Cu", square(5.0, 0.0, 1.0)),
    ]);
    for region in profiles(&board) {
        // y = 2x - x² on [0, 2] has area 4/3; the disjoint square adds 1.
        same(
            &region.try_area().unwrap(),
            &(Scalar::from(7) / Scalar::from(3)).unwrap(),
        );
        at(&region, "1", "0.5", Inside);
        at(&region, "1", "1.5", Outside);
        at(&region, "5.5", "0.5", Inside);
        assert_eq!(
            region.try_difference(&region).unwrap().try_is_empty(),
            Ok(true)
        );
    }
}

/// Deny work after warming views and require both board queries to recover in a fresh scope.
#[test]
fn warmed_aggregation_cannot_escape_exhaustion_and_retry_recovers() {
    let board = model(vec![feature("F.Cu", square(0.0, 0.0, 2.0))]);
    profiles(&board).into_iter().for_each(|r| {
        r.try_to_multipolygon().unwrap();
    });
    let mut escaped = None;
    let denied = hypercurve::evaluate_with_budget(
        PredicatePolicy::STRICT,
        hypercurve::WorkBudget::ZERO,
        || {
            let polynomial = hypercurve::BezierParameterPolynomial::try_new_power_basis(
                [-36, 1368, -11034, 31728, -38280, 16620]
                    .into_iter()
                    .map(Scalar::from)
                    .collect(),
            )
            .unwrap();
            assert!(matches!(polynomial.isolate_unit_interval_roots(),
            Err(hypercurve::ExactCurveError::Blocked(blocker)) if blocker.reason() == hypercurve::UncertaintyReason::BudgetExhausted));
            escaped = Some((board.all_copper(), board.copper_layers(&[])));
        },
    );
    assert!(denied.result.is_err());
    let (all, layers) = escaped.unwrap();
    assert!(all.unwrap_err().detail.contains("budget"));
    assert!(layers.unwrap_err().detail.contains("budget"));
    for region in profiles(&board) {
        same(&region.try_area().unwrap(), &Scalar::from(4));
    }
}

/// Clip a disk with overflowing report coordinates and keep its original layer diagnostic.
#[test]
fn aggregation_preserves_source_nonfinite_history_after_exact_intersection() {
    let circle = polygon_to_profile(
        hyperdrc::geometry::circle_polygon([1e308, 0.0], 1e308, 16),
        None,
    );
    let clipped = circle.try_intersection(&square(1.0, 0.0, 1.0)).unwrap();
    same(&clipped.try_area().unwrap(), &Scalar::one());
    let diagnosed = |region: &PcbRegion| {
        hyperdrc::checks::layer::layer_sanity("F.Cu", region, None)
            .iter()
            .any(|v| {
                v.message()
                    .is_some_and(|s| s.contains("non-finite coordinates"))
            })
    };
    assert!(
        diagnosed(&clipped),
        "the source-history diagnostic is a precondition"
    );
    let board = model(vec![feature("F.Cu", clipped)]);
    for region in profiles(&board) {
        same(&region.try_area().unwrap(), &Scalar::one());
        assert!(diagnosed(&region), "aggregation must retain source history");
    }
}

/// Require two ordered overlapping source views and one regularized material component.
#[test]
fn authored_report_decomposition_is_separate_from_exact_union_topology() {
    let a = square(0.0, 0.0, 2.0);
    let b = square(1.0, 0.0, 2.0);
    let mut expected = a.try_to_multipolygon().unwrap().0;
    expected.extend(b.try_to_multipolygon().unwrap().0);
    let board = model(vec![feature("F.Cu", a), feature("F.Cu", b)]);
    for region in profiles(&board) {
        // Input rectangles overlap in a 1 by 2 strip: exact union area is 6.
        same(&region.try_area().unwrap(), &Scalar::from(6));
        at(&region, "1.5", "1", Inside);
        let report = region.try_to_multipolygon().unwrap();
        assert_eq!(
            report.0.len(),
            2,
            "authored reports are not canonical components"
        );
        assert_eq!(report.0, expected);
        let native = region.try_into_native().unwrap();
        assert_eq!(native.material_components().unwrap().len(), 1);
    }
}

/// Require all-or-error projection on retry, then replace the failing source and reaggregate.
#[test]
fn failed_report_prefix_is_not_cached_and_native_composition_recovers() {
    let mut board = capsule(["0", "0"], ["2", "0"], "5e-401");
    board
        .copper
        .insert(0, feature("F.Cu", square(4.0, 0.0, 1.0)));
    for region in profiles(&board) {
        let radius = s("5e-401");
        let area = Scalar::one() + s("2e-400") + Scalar::pi() * &radius * &radius;
        for _ in 0..2 {
            assert!(
                region.try_to_multipolygon().is_err(),
                "no successful finite prefix may escape"
            );
            same(&region.try_area().unwrap(), &area);
            at(&region, "1", "0", Inside);
            at(&region, "4.5", "0.5", Inside);
        }
    }
    board.copper[1]
        .region
        .replace_native(square(0.0, 0.0, 1.0).try_into_native().unwrap());
    for region in profiles(&board) {
        same(&region.try_area().unwrap(), &Scalar::from(2));
        assert_eq!(region.try_to_multipolygon().unwrap().0.len(), 2);
    }
}

/// Query two owned views, then check policy changes, denial and native
/// replacement. The readers run on separate threads where supported and
/// consecutively on single-threaded Wasm.
#[test]
fn report_sources_are_owned_scope_checked_and_isolated_from_mutation() {
    let mut board = model(vec![
        feature("F.Cu", square(0.0, 0.0, 1.0)),
        feature("F.Cu", square(3.0, 0.0, 1.0)),
    ]);
    let mut region = board.all_copper().unwrap();
    board.copper.clear();
    let original = region.clone();
    let readers = [region.clone(), region.clone()].map(|owned| {
        move || {
            let mut view = owned.try_to_multipolygon().unwrap();
            assert_eq!(view.0.len(), 2);
            view.0.clear();
            assert_eq!(owned.try_to_multipolygon().unwrap().0.len(), 2);
            same(&owned.try_area().unwrap(), &Scalar::from(2));
        }
    });
    #[cfg(not(all(target_arch = "wasm32", not(target_feature = "atomics"))))]
    for thread in readers.map(std::thread::spawn) {
        thread.join().unwrap();
    }
    #[cfg(all(target_arch = "wasm32", not(target_feature = "atomics")))]
    for read in readers {
        read();
    }
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        assert!(
            hypercurve::evaluate_under(policy, || {
                assert_eq!(region.try_to_multipolygon().unwrap().0.len(), 2);
                same(&region.try_area().unwrap(), &Scalar::from(2));
            })
            .certified()
            .is_some()
        );
    }
    let mut escaped = None;
    let denied = hypercurve::evaluate_with_budget(
        PredicatePolicy::STRICT,
        hypercurve::WorkBudget::ZERO,
        || {
            let polynomial = hypercurve::BezierParameterPolynomial::try_new_power_basis(
                [-36, 1368, -11034, 31728, -38280, 16620]
                    .into_iter()
                    .map(Scalar::from)
                    .collect(),
            )
            .unwrap();
            assert!(polynomial.isolate_unit_interval_roots().is_err());
            escaped = Some(region.try_to_multipolygon());
        },
    );
    assert!(denied.result.is_err());
    assert!(escaped.unwrap().unwrap_err().detail.contains("budget"));
    assert_eq!(region.try_to_multipolygon().unwrap().0.len(), 2);
    region.replace_native(CurveRegion2::empty());
    assert!(region.try_to_multipolygon().unwrap().0.is_empty());
    same(&region.try_area().unwrap(), &Scalar::zero());
    assert_eq!(original.try_to_multipolygon().unwrap().0.len(), 2);
    same(&original.try_area().unwrap(), &Scalar::from(2));
}

/// Accumulate sixteen copies of a tiny capsule, checking set identities at each step.
#[test]
fn repeated_native_aggregation_keeps_exact_area_and_reusable_empty_results() {
    let board = capsule(["0", "0"], ["2", "0"], "5e-401");
    let original = board.copper[0].region.clone();
    let radius = s("5e-401");
    let expected = s("2e-400") + Scalar::pi() * &radius * &radius;
    let mut result = empty_profile(None);
    for _ in 0..16 {
        let next = model(vec![
            feature("F.Cu", result),
            feature("F.Cu", original.clone()),
        ]);
        result = next.all_copper().unwrap();
        same(&result.try_area().unwrap(), &expected);
        assert_eq!(result.classify_xy(s("1"), Scalar::zero()), Ok(Inside));
        let empty = result.try_difference(&original).unwrap();
        assert_eq!(empty.try_is_empty(), Ok(true));
        same(
            &empty.try_union(&result).unwrap().try_area().unwrap(),
            &expected,
        );
    }
    assert!(result.try_to_multipolygon().is_err());
}
