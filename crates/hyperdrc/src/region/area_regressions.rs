use crate::geometry::{
    Coord, LineString, MultiPolygon, Polygon, polygons_to_profile, rect_polygon,
};
use crate::{PREDICATE_POLICY, PcbRegion, Scalar};

/// Close a weighted quintic Bézier with a chord. Verify that its native integral is
/// unavailable before attaching the triangular report outline.
fn unavailable_area() -> Polygon<f64> {
    use hypercurve::{
        Curve2, CurvePath2, CurveRegion2, CurveRegionLoopRole, FillRule, LineSeg2, Point2,
        RationalBezier2,
    };
    let curve = RationalBezier2::try_new(
        [(0, 0), (1, 1), (2, 2), (3, 2), (4, 1), (5, 0)]
            .into_iter()
            .map(|(x, y)| Point2::from_values(x, y))
            .collect(),
        [1, 2, 3, 4, 5, 7].into_iter().map(Scalar::from).collect(),
    )
    .unwrap();
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(curve).unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(Point2::from_values(5, 0), Point2::from_values(0, 0)).unwrap(),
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
    assert_eq!(native.filled_area().unwrap(), None);
    Polygon::from_exact_region(
        native,
        LineString(vec![
            Coord { x: 0.0, y: 0.0 },
            Coord { x: 5.0, y: 0.0 },
            Coord {
                x: 325.0 / 113.0,
                y: 175.0 / 113.0,
            },
            Coord { x: 0.0, y: 0.0 },
        ]),
        vec![],
    )
}

/// Wrap the unavailable integral as a single layer with no metadata.
fn unavailable_profile() -> PcbRegion {
    polygons_to_profile(vec![unavailable_area()], None)
}

/// Require an explicit geometry warning, allowing independent findings in the same batch.
fn uncertainty(findings: &[crate::Violation]) {
    assert!(
        findings.iter().any(|f| f.check() == "geometry-uncertainty"),
        "{findings:?}"
    );
}

/// Keep a feature with an unavailable integral visible to the minimum-area review.
#[test]
fn tiny_feature_cannot_skip_unavailable_area() {
    uncertainty(&crate::checks::tiny_layer_feature_readiness(
        "F.Cu",
        &unavailable_profile(),
        &Scalar::one(),
    ));
}

/// An unavailable integral requires a warning without claiming that the layer parsed to an
/// empty set.
#[test]
fn layer_sanity_cannot_describe_unavailable_area_as_empty() {
    let findings = crate::checks::layer_sanity("F.Cu", &unavailable_profile(), None);
    uncertainty(&findings);
    assert!(
        !findings
            .iter()
            .any(|f| { f.message().is_some_and(|m| m.contains("parsed to empty")) })
    );
}

/// Retain both layer labels in input order when the first layer cannot supply the numerator or
/// denominator for balance.
#[test]
fn copper_balance_cannot_drop_a_layer_with_unavailable_area() {
    let findings = crate::checks::copper_balance(
        &[
            ("F.Cu".into(), unavailable_profile()),
            (
                "B.Cu".into(),
                polygons_to_profile(vec![rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0)], None),
            ),
        ],
        &Scalar::from(2),
        &Scalar::zero(),
    );
    uncertainty(&findings);
    assert_eq!(findings[0].layers(), ["F.Cu", "B.Cu"]);
}

/// Even two copies of the same profile need an area decision. Preserve the sorted pair of
/// layer labels on failure.
#[test]
fn duplicate_layer_check_cannot_drop_unavailable_area() {
    let profile = unavailable_profile();
    let findings = crate::checks::duplicate_layer_geometry_readiness(
        &[("F.Cu".into(), profile.clone()), ("B.Cu".into(), profile)],
        &Scalar::zero(),
    );
    uncertainty(&findings);
    assert_eq!(findings[0].layers(), ["B.Cu", "F.Cu"]);
}

/// An empty paste layer cannot bypass the required measurement of the underlying copper.
#[test]
fn paste_ratio_cannot_skip_a_required_copper_area() {
    uncertainty(&crate::checks::paste_aperture_ratio(
        "F.Paste",
        &crate::geometry::empty_profile(None),
        "F.Cu",
        &unavailable_profile(),
        &Scalar::one(),
        &Scalar::from(2),
        &Scalar::zero(),
    ));
}

/// Fail shape conversion when the native integral is unavailable even at a zero reporting
/// threshold.
#[test]
fn report_filter_cannot_erase_an_unavailable_area() {
    let shapes = crate::geometry::multipolygon_to_shapes_scalar(
        &MultiPolygon(vec![unavailable_area()]),
        &Scalar::zero(),
    );
    assert!(
        shapes.is_err(),
        "unavailable area must be a typed failure, not empty success"
    );
}

/// Force a strict comparison against an unresolved representation of one. A unit square must
/// not silently disappear at the gate.
#[test]
fn report_filter_cannot_treat_an_unknown_threshold_as_below_gate() {
    let sine = Scalar::e().sin();
    let cosine = Scalar::e().cos();
    let unknown_zero =
        crate::test_support::terminal_zero(&sine * &sine + &cosine * &cosine - Scalar::one());
    let shapes = crate::geometry::multipolygon_to_shapes_scalar(
        &MultiPolygon(vec![rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0)]),
        &(Scalar::one() + unknown_zero),
    );
    assert!(
        shapes.is_err(),
        "unknown comparison must be a typed failure, not empty success"
    );
}

/// Once the shared budget has been denied, even the empty collection must fail its area query.
#[test]
fn exhausted_empty_area_collection_cannot_publish_zero() {
    let result =
        hypercurve::evaluate_with_budget(PREDICATE_POLICY, hypercurve::WorkBudget::ZERO, || {
            crate::test_support::deny_refinement();
            assert!(crate::geometry::multipolygon_area_scalar(&MultiPolygon(vec![])).is_err());
        });
    assert!(result.result.is_err());
}

/// Two coincident unit squares cover the same area as one on the opposing layer at a balance
/// limit of one.
#[test]
fn copper_balance_uses_filled_sets_not_authored_duplicate_counts() {
    let polygon = rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0);
    let layers = [
        (
            "F.Cu".into(),
            polygons_to_profile(vec![polygon.clone(), polygon.clone()], None),
        ),
        ("B.Cu".into(), polygons_to_profile(vec![polygon], None)),
    ];
    let findings = crate::checks::copper_balance(&layers, &Scalar::one(), &Scalar::zero());
    assert!(findings.is_empty(), "{findings:?}");
}

/// A retained construction error on a rectangle must survive the direct polygon area query.
#[test]
fn retained_polygon_failure_already_blocks_measurement() {
    let polygon =
        rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0).with_exact_construction_error("retained failure");
    assert!(polygon.try_area().is_err());
}

/// Repeated identical paste openings still cover the copper pad once, within the ten percent
/// tolerance.
#[test]
fn duplicate_paste_profiles_cannot_double_the_coverage_ratio() {
    let pad = rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0);
    let paste = polygons_to_profile(vec![pad.clone(), pad.clone()], None);
    let copper = polygons_to_profile(vec![pad], None);
    let findings = crate::checks::paste_aperture_ratio(
        "F.Paste",
        &paste,
        "F.Cu",
        &copper,
        &crate::scalar::scalar("0.9"),
        &crate::scalar::scalar("1.1"),
        &Scalar::zero(),
    );
    assert!(findings.is_empty(), "{findings:?}");
}

/// Coincident mask openings over one pad have a filled area ratio of one within the configured
/// band.
#[test]
fn duplicate_mask_profiles_cannot_double_the_opening_ratio() {
    let pad = rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0);
    let mask = polygons_to_profile(vec![pad.clone(), pad.clone()], None);
    let copper = polygons_to_profile(vec![pad], None);
    let findings = crate::checks::solder_mask_opening_ratio_readiness(
        "F.Cu",
        &copper,
        "F.Mask",
        &mask,
        &crate::scalar::scalar("0.9"),
        &crate::scalar::scalar("1.1"),
        &Scalar::zero(),
    );
    assert!(findings.is_empty(), "{findings:?}");
}

/// Two records for one full-pad aperture must still trigger the single-opening warning above
/// eighty percent coverage.
#[test]
fn duplicate_apertures_cannot_claim_to_be_a_windowpane() {
    let pad = rect_polygon([0.0, 0.0], [2.0, 2.0], 0.0);
    let paste = polygons_to_profile(vec![pad.clone(), pad.clone()], None);
    let copper = polygons_to_profile(vec![pad], None);
    let findings = crate::checks::thermal_pad_paste_windowpane_readiness(
        "F.Paste",
        &paste,
        "F.Cu",
        &copper,
        &Scalar::one(),
        &crate::scalar::scalar("0.8"),
        &Scalar::zero(),
    );
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!(
        findings[0].check(),
        "thermal-pad-paste-windowpane-readiness"
    );
}

/// Duplicating only the left paste record must leave the two neighboring pads equally covered.
#[test]
fn duplicate_paste_cannot_create_a_tombstone_imbalance() {
    let left = rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0);
    let right = rect_polygon([1.25, 0.0], [1.0, 1.0], 0.0);
    let paste = polygons_to_profile(vec![left.clone(), left.clone(), right.clone()], None);
    let copper = polygons_to_profile(vec![left, right], None);
    let findings = crate::checks::tombstone_paste_imbalance_readiness(
        "F.Paste",
        &paste,
        "F.Cu",
        &copper,
        &Scalar::from(2),
        &crate::scalar::scalar("0.1"),
        &Scalar::zero(),
    );
    assert!(findings.is_empty(), "{findings:?}");
}

/// Gate a unit disk at 3.13 using its native area and retain the requested sample count plus
/// the closing point in the report.
#[test]
fn report_area_gate_uses_native_circle_independently_of_sampling() {
    for samples in [17, 48, 128] {
        let polygon = crate::geometry::circle_polygon([0.0, 0.0], 1.0, samples);
        let chords = polygon
            .exterior()
            .signed_area()
            .unwrap()
            .abs()
            .to_f64_rounded(0)
            .unwrap();
        assert_eq!(polygon.report_area(), Ok(chords));
        let shapes = crate::geometry::multipolygon_to_shapes_scalar(
            &MultiPolygon(vec![polygon]),
            &crate::scalar::scalar("3.13"),
        )
        .unwrap();
        assert_eq!(shapes.len(), 1);
        assert_eq!(shapes[0].exterior.len(), samples + 1);
        assert_eq!(shapes[0].area, chords);
    }
}

/// Exercise the tiny-feature branch of layer sanity. An unavailable area must make that
/// executed check uncertain and block completion.
#[test]
fn area_failures_become_blocking_readiness_receipts() {
    let mut findings = Vec::new();
    let coverage = crate::ReadinessRunner::new([crate::Check::LayerSanity])
        .run(&mut findings, |_, sink| {
            sink.extend(crate::checks::tiny_layer_feature_readiness(
                "F.Cu",
                &unavailable_profile(),
                &Scalar::one(),
            ));
            Ok::<_, std::convert::Infallible>(crate::CheckRunDisposition::Executed)
        })
        .unwrap();
    assert_eq!(
        coverage.checks[0].status,
        crate::CheckExecutionStatus::Uncertain
    );
    assert_eq!(coverage.blocking_count(), 1);
    uncertainty(&findings);
}

/// Require uncertainty from both minimum opening checks and from stencil and aperture ratio
/// checks on the same weighted boundary.
#[test]
fn required_aperture_measurements_do_not_skip_unavailable_integrals() {
    let region = unavailable_profile();
    let checks = [
        crate::checks::minimum_paste_aperture(
            "F.Paste",
            &region,
            &Scalar::from(10),
            &Scalar::zero(),
        ),
        crate::checks::minimum_mask_opening("F.Mask", &region, &Scalar::from(10), &Scalar::zero()),
        crate::checks::stencil_area_ratio_readiness(
            "F.Paste",
            &region,
            &Scalar::one(),
            &Scalar::one(),
            &Scalar::zero(),
        ),
        crate::checks::paste_aperture_aspect_ratio_readiness(
            "F.Paste",
            &region,
            &Scalar::one(),
            &Scalar::zero(),
        ),
    ];
    for findings in checks {
        uncertainty(&findings);
    }
}

/// Keep undecidable unit thresholds visible to sanity, feature and balance checks both
/// directly and under an enclosing preview.
#[test]
fn unknown_area_limits_stay_uncertain_inside_preview() {
    let sine = Scalar::e().sin();
    let cosine = Scalar::e().cos();
    let zero =
        crate::test_support::terminal_zero(&sine * &sine + &cosine * &cosine - Scalar::one());
    let region = polygons_to_profile(vec![rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0)], None);
    let query = || {
        uncertainty(&crate::checks::layer_sanity(
            "F.Cu",
            &region,
            Some(&(Scalar::one() + &zero)),
        ));
        uncertainty(&crate::checks::tiny_layer_feature_readiness(
            "F.Cu",
            &region,
            &(Scalar::one() + &zero),
        ));
        uncertainty(&crate::checks::copper_balance(
            &[
                ("F.Cu".into(), region.clone()),
                ("B.Cu".into(), region.clone()),
            ],
            &(Scalar::one() + &zero),
            &Scalar::zero(),
        ));
    };
    query();
    hypercurve::CurvePreviewOptions::try_approximate_512(1.0, 1.0)
        .unwrap()
        .evaluate(query);
}

/// Reject a batch with a later unavailable integral and identify the report filter when an
/// exact rectangle area exceeds finite binary64 range.
#[test]
fn report_filter_cannot_publish_partial_shapes_or_nonfinite_output() {
    let valid = rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0);
    assert!(
        crate::geometry::multipolygon_to_shapes_scalar(
            &MultiPolygon(vec![valid, unavailable_area()]),
            &Scalar::zero()
        )
        .is_err()
    );
    let huge = rect_polygon([0.0, 0.0], [1.0e200, 1.0e200], 0.0);
    assert!(huge.try_area().is_ok());
    let named = crate::geometry::finite_shape(&huge, Some("B.Cu")).unwrap_err();
    assert_eq!(named.source.as_deref(), Some("B.Cu"));
    assert_eq!(
        named.cause,
        Some(crate::PcbGeometryCause::ReportArea(
            hyperreal::Problem::OutOfRange
        ))
    );
    assert_eq!(
        std::error::Error::source(&named)
            .unwrap()
            .downcast_ref::<hyperreal::Problem>(),
        Some(&hyperreal::Problem::OutOfRange)
    );
    let error =
        crate::geometry::multipolygon_to_shapes_scalar(&MultiPolygon(vec![huge]), &Scalar::zero())
            .unwrap_err();
    assert_eq!(error.operation, "report-area-filter");
    assert!(error.detail.contains("not finite"));
}

/// Deny cold and primed area queries, including empty fast paths. After leaving the scope,
/// recover the unit area and its single report shape.
#[test]
fn area_cache_and_report_queries_reject_exhaustion_then_retry() {
    for warm in [false, true] {
        let polygon = rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0);
        let view = MultiPolygon(vec![polygon.clone()]);
        if warm {
            assert_eq!(polygon.report_area(), Ok(1.));
            polygon.try_area().unwrap();
            crate::geometry::multipolygon_to_shapes_scalar(&view, &Scalar::zero()).unwrap();
        }
        let result = hypercurve::evaluate_with_budget(
            PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                assert!(polygon.try_area().is_err());
                assert!(polygon.report_area().is_err());
                assert!(view.report_area().is_err());
                assert!(MultiPolygon::default().report_area().is_err());
                assert!(crate::geometry::multipolygon_area_scalar(&view).is_err());
                assert!(
                    crate::geometry::multipolygon_to_shapes_scalar(&view, &Scalar::zero()).is_err()
                );
                assert!(
                    crate::geometry::multipolygon_to_shapes_scalar(
                        &MultiPolygon(vec![]),
                        &Scalar::zero()
                    )
                    .is_err()
                );
                assert!(crate::checks::combine_regions(vec![]).is_err());
            },
        );
        assert!(result.result.is_err());
        assert_eq!(polygon.try_area().unwrap(), Scalar::one());
        assert_eq!(polygon.report_area(), Ok(1.));
        assert_eq!(view.report_area(), Ok(1.));
        assert_eq!(MultiPolygon::default().report_area(), Ok(0.));
        assert_eq!(
            crate::geometry::multipolygon_to_shapes_scalar(&view, &Scalar::zero())
                .unwrap()
                .len(),
            1
        );
    }
}

/// Count a duplicated square ring once and add the unit island inside its hole. Distinguish a
/// valid empty collection from a failed empty source.
#[test]
fn area_collection_regularizes_overlap_and_preserves_holes() {
    let exterior = rect_polygon([0.0, 0.0], [4.0, 4.0], 0.0);
    let hole = rect_polygon([0.0, 0.0], [2.0, 2.0], 0.0);
    let annulus = Polygon::new(exterior.exterior().clone(), vec![hole.exterior().clone()]);
    let island = rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0);
    let view = MultiPolygon(vec![annulus.clone(), annulus, island]);
    assert_eq!(
        crate::geometry::multipolygon_area_scalar(&view).unwrap(),
        Scalar::from(13)
    );
    assert_eq!(
        crate::geometry::multipolygon_area_scalar(&MultiPolygon(vec![])).unwrap(),
        Scalar::zero()
    );
    let failed = crate::geometry::empty_profile(None)
        .with_exact_construction_error("coverage source failure");
    assert!(crate::checks::combine_regions(vec![failed]).is_err());
}

/// Share a disk across four workers. Denied scopes reject both queries while neighboring
/// preview scopes still obtain pi and one report shape.
#[test]
fn concurrent_preview_and_denied_area_queries_remain_independent() {
    let polygon = crate::geometry::circle_polygon([0.0, 0.0], 1.0, 17);
    let start = std::sync::Barrier::new(4);
    std::thread::scope(|scope| {
        for worker in 0..4 {
            let (polygon, start) = (&polygon, &start);
            scope.spawn(move || {
                start.wait();
                for _ in 0..8 {
                    if worker % 2 == 0 {
                        let denied = hypercurve::evaluate_with_budget(
                            PREDICATE_POLICY,
                            hypercurve::WorkBudget::ZERO,
                            || {
                                crate::test_support::deny_refinement();
                                assert!(polygon.try_area().is_err());
                                assert!(
                                    crate::geometry::multipolygon_to_shapes_scalar(
                                        &MultiPolygon(vec![polygon.clone()]),
                                        &Scalar::zero()
                                    )
                                    .is_err()
                                );
                            },
                        );
                        assert!(denied.result.is_err());
                    } else {
                        hypercurve::CurvePreviewOptions::try_approximate_512(1.0, 1.0)
                            .unwrap()
                            .evaluate(|| {
                                assert_eq!(
                                    crate::scalar::try_compare(
                                        &polygon.try_area().unwrap(),
                                        &Scalar::pi()
                                    )
                                    .unwrap(),
                                    std::cmp::Ordering::Equal
                                );
                                assert_eq!(
                                    crate::geometry::multipolygon_to_shapes_scalar(
                                        &MultiPolygon(vec![polygon.clone()]),
                                        &Scalar::zero()
                                    )
                                    .unwrap()
                                    .len(),
                                    1
                                );
                            });
                    }
                }
            });
        }
    });
}

/// A copper hole splits the covered area of a single paste strip. Keep the warning for one
/// physical aperture.
#[test]
fn one_aperture_split_by_a_copper_hole_remains_one_physical_opening() {
    let outer = rect_polygon([0.0, 0.0], [4.0, 4.0], 0.0);
    let hole = rect_polygon([0.0, 0.0], [2.0, 2.0], 0.0);
    let copper = polygons_to_profile(
        vec![Polygon::new(
            outer.exterior().clone(),
            vec![hole.exterior().clone()],
        )],
        None,
    );
    let paste = polygons_to_profile(vec![rect_polygon([0.0, 0.0], [4.0, 1.0], 0.0)], None);
    let findings = crate::checks::thermal_pad_paste_windowpane_readiness(
        "F.Paste",
        &paste,
        "F.Cu",
        &copper,
        &Scalar::one(),
        &crate::scalar::scalar("0.1"),
        &Scalar::zero(),
    );
    assert_eq!(findings.len(), 1, "{findings:?}");
    assert_eq!(
        findings[0].check(),
        "thermal-pad-paste-windowpane-readiness"
    );
}

/// At 2^40 the low product bits in the untranslated shoelace sum
/// disappear. The native gate and the reported dyadic square with a
/// hole must both measure 16 − 4 for either traversal.
#[test]
fn report_area_survives_translation() {
    let origin = 2.0_f64.powi(40);
    let ring = |lo, hi| {
        let a = origin + lo;
        let b = origin + hi;
        LineString(vec![
            Coord { x: a, y: a },
            Coord { x: b, y: a },
            Coord { x: b, y: b },
            Coord { x: a, y: b },
        ])
    };
    for reverse in [false, true] {
        let mut shell = ring(0., 4.);
        let mut hole = ring(1., 3.);
        if reverse {
            shell.0.reverse();
            hole.0.reverse();
        }
        hole.0.push(hole.0[0]);
        let polygon = Polygon::new(shell.clone(), vec![hole.clone()]);
        assert_eq!(polygon.try_area(), Ok(Scalar::from(12)));
        let batch = MultiPolygon(vec![polygon]);
        let shapes = |threshold: i32| {
            crate::geometry::multipolygon_to_shapes_scalar(&batch, &Scalar::from(threshold))
                .unwrap()
        };
        assert!(shapes(12).is_empty());
        let result = shapes(11);
        assert_eq!(result.len(), 1);
        assert_eq!(result[0].area, 12.);
        let vertices = |ring: &LineString| ring.coords().map(|p| [p.x, p.y]).collect::<Vec<_>>();
        assert_eq!(result[0].exterior, vertices(&shell));
        assert_eq!(result[0].holes, [vertices(&hole)]);
    }
}

/// Every coordinate product overflows binary64 even though the
/// width 2^490 times the height 2^460 has a finite exact projection.
#[test]
fn report_area_survives_product_overflow() {
    let x = 2.0_f64.powi(540);
    let y = 2.0_f64.powi(510);
    let u = x + 2.0_f64.powi(490);
    let v = y + 2.0_f64.powi(460);
    let polygon = crate::geometry::polygon_from_points(vec![[x, y], [u, y], [u, v], [x, v]]);
    let expected = 2.0_f64.powi(950);
    assert_eq!(polygon.try_area(), Ok(Scalar::try_from(expected).unwrap()));
    let shapes = crate::geometry::multipolygon_to_shapes_scalar(
        &MultiPolygon(vec![polygon]),
        &Scalar::zero(),
    )
    .unwrap();
    assert_eq!(shapes.len(), 1);
    assert_eq!(shapes[0].area, expected);
}

/// A missing interior drawing cannot enter a shape as an empty hole
/// with a zero contribution while the exterior appears complete.
#[test]
fn report_area_rejects_missing_hole() {
    let shell = rect_polygon([0., 0.], [6., 6.], 0.);
    let hole = rect_polygon([0., 0.], [2., 2.], 0.);
    let annulus = Polygon::new(shell.exterior().clone(), vec![hole.exterior().clone()]);
    assert_eq!(annulus.try_area(), Ok(Scalar::from(32)));
    let broken = Polygon::from_exact_region(
        annulus.try_exact_region().unwrap().clone(),
        shell.exterior().clone(),
        vec![LineString::default()],
    );
    assert!(broken.report_area().is_err());
    assert!(
        MultiPolygon(vec![shell, broken.clone()])
            .report_area()
            .is_err()
    );
    let err = crate::geometry::finite_shape(&broken, Some("F.Cu")).unwrap_err();
    assert_eq!(err.source.as_deref(), Some("F.Cu"));
    assert_eq!(err.operation, "report-projection");
    assert!(err.detail.contains("hole 0"));
}

/// The four-unit side is exactly representable even at the largest
/// translation. Rounded products previously erased the entire drawing.
#[test]
fn report_area_tracks_native_square_across_exponents() {
    for exponent in [0, 10, 26, 28, 30, 32, 36, 40, 44, 48, 50, 52] {
        let origin = 2_f64.powi(exponent);
        let square = rect_polygon([origin; 2], [4.; 2], 0.);
        assert_eq!(square.try_area(), Ok(Scalar::from(16)));
        let profiles = MultiPolygon(vec![square]);
        let shapes =
            crate::geometry::multipolygon_to_shapes_scalar(&profiles, &Scalar::zero()).unwrap();
        assert_eq!(shapes.len(), 1);
        assert_eq!(shapes[0].area, 16.);
        assert_eq!(profiles.report_area(), Ok(16.));
    }
}

/// Two coincident triangles count twice. Each rounds to zero at the
/// even tie, but their exact sum is the least positive subnormal.
#[test]
fn report_area_rounds_only_the_complete_sum() {
    let tiny = f64::from_bits(1);
    let triangle = crate::geometry::polygon_from_points(vec![[0., 0.], [tiny, 0.], [0., 1.]]);
    assert_eq!(triangle.report_area(), Ok(0.));
    let pair = MultiPolygon(vec![triangle.clone(), triangle]);
    assert_eq!(pair.report_area(), Ok(tiny));
    assert_eq!(pair.0[0].report_area(), Ok(0.));
}

/// Each square alone overflows binary64. The thin border between them
/// fits and must be measured before converting either ring.
#[test]
fn report_area_subtracts_holes_before_rounding() {
    let side = 2_f64.powi(515);
    let step = 2_f64.powi(505);
    let outer = rect_polygon([0.; 2], [side; 2], 0.);
    let inner = rect_polygon([0.; 2], [side - step; 2], 0.);
    assert!(outer.report_area().is_err());
    assert!(inner.report_area().is_err());
    let frame = Polygon::new(outer.exterior().clone(), vec![inner.exterior().clone()]);
    // side² − (side − step)² = 2 side step − step².
    let expected = 2_f64.powi(1021) - 2_f64.powi(1010);
    assert_eq!(frame.try_area(), Ok(Scalar::try_from(expected).unwrap()));
    assert_eq!(frame.report_area(), Ok(expected));
}
