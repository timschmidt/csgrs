//! Independent geometry, resource and readiness oracles for native boundary distances.

use super::native::{
    PreparedRegionBoundary, point_region_boundary_within, region_boundaries_within,
    region_boundary_distance,
};
use super::square;
use crate::geometry::polygons_to_profile;
use crate::geometry::{Coord, LineString, MultiPolygon};
use crate::geometry::{Polygon, circle_polygon, rect_polygon};
use crate::scalar::scalar;
use crate::{PREDICATE_POLICY, Scalar};
use crate::{PcbRegion, PcbRegionExt};

/// Compare the circle gap with the center distance minus two radii at four report resolutions.
#[test]
fn native_circle_distance_is_independent_of_report_resolution() {
    let expected = scalar("4.015625").sqrt().unwrap() - Scalar::from(2);
    for samples in [16, 17, 48, 128] {
        let left = MultiPolygon(vec![circle_polygon([0.0, 0.0], 1.0, samples)]);
        let right = MultiPolygon(vec![circle_polygon([2.0, 0.125], 1.0, samples)]);
        let actual = region_boundary_distance(
            &polygons_to_profile(left.0, None),
            &polygons_to_profile(right.0, None),
        )
        .unwrap()
        .unwrap();
        assert_eq!(
            crate::scalar::compare(&actual, &expected),
            Some(std::cmp::Ordering::Equal),
            "native circle gap with {samples} report samples"
        );
    }
}

/// Bound the query radius between the unit circle and its inward threshold circle.
#[test]
fn point_clearance_uses_the_authored_circle() {
    let polygons = MultiPolygon(vec![circle_polygon([0.0, 0.0], 1.0, 48)]);
    let point = [scalar("0.999"), scalar("0.03")];
    let threshold = scalar("0.00075");
    let norm_squared = &point[0] * &point[0] + &point[1] * &point[1];
    let inner_radius = Scalar::one() - &threshold;
    assert!(crate::scalar::lt(&norm_squared, &Scalar::one()));
    assert!(crate::scalar::gt(
        &norm_squared,
        &(&inner_radius * &inner_radius)
    ));
    assert!(
        point_region_boundary_within(&point, &polygons_to_profile(polygons.0, None), &threshold)
            .unwrap()
    );
}

/// The regularized union removes the shared interior edge from point-clearance candidates.
#[test]
fn overlapping_profiles_do_not_publish_internal_seams_as_boundaries() {
    let polygons = MultiPolygon(vec![
        rect_polygon([1.0, 1.0], [2.0, 2.0], 0.0),
        rect_polygon([2.0, 1.0], [2.0, 2.0], 0.0),
    ]);
    // The union is [0,3] x [0,2]. Its closest boundary is one unit away,
    // although the second authored rectangle has an edge through this point.
    assert!(
        !point_region_boundary_within(
            &[Scalar::one(), Scalar::one()],
            &polygons_to_profile(polygons.0, None),
            &scalar("0.1")
        )
        .unwrap()
    );
}

/// Reimport a projected annulus and test a threshold just below its hole radius.
#[test]
fn native_hole_boundary_retains_its_radius() {
    let origin = [Scalar::zero(), Scalar::zero()];
    let outer = crate::geometry::circle_region(&origin, &Scalar::from(3)).unwrap();
    let inner = crate::geometry::circle_region(&origin, &Scalar::one()).unwrap();
    let native_outer = outer.native_contours_fast_path().unwrap().unwrap();
    let native_inner = inner.native_contours_fast_path().unwrap().unwrap();
    let region = hypercurve::CurveRegion2::try_from_native_contours(
        native_outer.material_contours().to_vec(),
        native_inner.material_contours().to_vec(),
    )
    .unwrap();
    let polygons = PcbRegion::new(region, None).try_to_multipolygon().unwrap();
    assert!(
        !point_region_boundary_within(
            &origin,
            &polygons_to_profile(polygons.0, None),
            &scalar("0.999999")
        )
        .unwrap()
    );
}

/// Close a positive-weight quintic cap with a chord and retain its exact source beside the report ring.
fn unsupported_native_region() -> PcbRegion {
    use hypercurve::{
        Curve2, CurvePath2, CurveRegionLoopRole, FillRule, LineSeg2, RationalBezier2,
    };
    let curve = RationalBezier2::try_new(
        [(0, 0), (1, 1), (2, 2), (3, 2), (4, 1), (5, 0)]
            .into_iter()
            .map(|(x, y)| hypercurve::Point2::from_values(x, y))
            .collect(),
        [1, 2, 3, 4, 5, 7].into_iter().map(Scalar::from).collect(),
    )
    .unwrap();
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(curve).unwrap(),
        Curve2::try_from(
            LineSeg2::try_new(
                hypercurve::Point2::from_values(5, 0),
                hypercurve::Point2::from_values(0, 0),
            )
            .unwrap(),
        )
        .unwrap(),
    ])
    .unwrap();
    let region = hypercurve::CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[path],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .unwrap();
    let polygon = Polygon::from_exact_region(
        region,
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
    );
    PcbRegion::new_shared(polygon.shared_exact_region(), None)
}

/// Require an explicit measurement error for the quintic cap despite its available report polygon.
#[test]
fn unsupported_native_boundary_cannot_borrow_report_segments() {
    let query = MultiPolygon(vec![rect_polygon([8.0, 0.0], [1.0, 1.0], 0.0)]);
    assert!(
        region_boundary_distance(
            &unsupported_native_region(),
            &polygons_to_profile(query.0, None)
        )
        .is_err()
    );
}

/// Deny root-isolation work, check all prepared queries respect the denial, then retry the same inputs.
#[test]
fn exhausted_prepared_metric_does_not_publish_a_cached_distance() {
    let left = MultiPolygon(vec![rect_polygon([0.0, 0.0], [1.0, 1.0], 0.0)]);
    let right = MultiPolygon(vec![rect_polygon([2.0, 0.0], [1.0, 1.0], 0.0)]);
    let left = PreparedRegionBoundary::new(&polygons_to_profile(left.0, None)).unwrap();
    let right = PreparedRegionBoundary::new(&polygons_to_profile(right.0, None)).unwrap();
    assert_eq!(left.distance_to(&right).unwrap(), Some(Scalar::one()));
    let mut observation = None;
    let denied =
        hypercurve::evaluate_with_budget(PREDICATE_POLICY, hypercurve::WorkBudget::ZERO, || {
            crate::test_support::deny_refinement();
            observation = Some(left.distance_to(&right));
            assert!(left.within(&right, &Scalar::one()).is_err());
            assert!(
                left.point_within(&[Scalar::zero(), Scalar::zero()], &Scalar::one())
                    .is_err()
            );
            assert!(super::compare_metrics(&Scalar::one(), &Scalar::one()).is_err());
        });
    assert!(denied.result.is_err());
    assert!(
        observation
            .unwrap()
            .unwrap_err()
            .detail
            .contains("budget exhausted")
    );
    assert_eq!(left.distance_to(&right).unwrap(), Some(Scalar::one()));
}

/// Two unit squares three units apart at their origins have a boundary gap of two.
#[test]
fn native_boundary_distance_retains_exact_line_coordinates() {
    let left = MultiPolygon(vec![square(0.0, 0.0, 1.0)]);
    let right = MultiPolygon(vec![square(3.0, 0.0, 1.0)]);

    assert_eq!(
        region_boundary_distance(
            &polygons_to_profile(left.0, None),
            &polygons_to_profile(right.0, None)
        )
        .unwrap(),
        Some(crate::scalar::scalar("2"))
    );
}

/// Reuse one index of 2,000 squares for 64 unit-gap probes and enforce the existing query-time limit.
#[test]
fn prepared_boundary_reuses_large_exact_segment_field() {
    let field = MultiPolygon(
        (0..2_000)
            .map(|index| square(f64::from(index) * 4.0, 0.0, 1.0))
            .collect(),
    );
    let preparation_started = std::time::Instant::now();
    let prepared_field = PreparedRegionBoundary::new(&polygons_to_profile(field.0, None))
        .expect("finite field has exact boundaries");
    let preparation_elapsed = preparation_started.elapsed();
    let started = std::time::Instant::now();
    let mut rows = Vec::new();

    for index in 0..64 {
        let probe = MultiPolygon(vec![square(f64::from(index) * 4.0, 2.0, 1.0)]);
        let prepared_probe = PreparedRegionBoundary::new(&polygons_to_profile(probe.0, None))
            .expect("finite probe has exact boundaries");
        let distance = prepared_field
            .distance_to(&prepared_probe)
            .unwrap()
            .unwrap();
        assert_eq!(distance, crate::scalar::scalar("1"));
        rows.push(distance.to_string());
    }

    let query_elapsed = started.elapsed();
    use sha2::Digest;
    let serialized = serde_json::to_vec(&rows).unwrap();
    println!(
        "native_boundary_field squares=2000 probes={} prepare_us={} query_us={} bytes={} sha256={:x}",
        rows.len(),
        preparation_elapsed.as_micros(),
        query_elapsed.as_micros(),
        serialized.len(),
        sha2::Sha256::digest(&serialized)
    );
    assert!(
        query_elapsed.as_secs_f64() < 2.0,
        "prepared exact boundary field should be indexed and reused"
    );
}

/// Check inclusive contact and nested boundary gaps alongside negative thresholds and empty boundaries.
#[test]
fn native_thresholds_preserve_empty_contact_and_nested_boundary_semantics() {
    let empty = crate::geometry::empty_profile(None);
    let left = polygons_to_profile(vec![square(0.0, 0.0, 1.0)], None);
    let contact = polygons_to_profile(vec![square(1.0, 0.0, 1.0)], None);
    let outer = polygons_to_profile(vec![square(-1.0, -1.0, 3.0)], None);
    assert_eq!(region_boundary_distance(&left, &empty).unwrap(), None);
    assert!(!region_boundaries_within(&left, &empty, &Scalar::from(100)).unwrap());
    assert!(region_boundaries_within(&left, &contact, &Scalar::zero()).unwrap());
    assert!(!region_boundaries_within(&left, &contact, &(-Scalar::one())).unwrap());
    assert!(region_boundaries_within(&left, &outer, &Scalar::one()).unwrap());
    assert!(!region_boundaries_within(&left, &outer, &scalar("0.999999999999")).unwrap());
}

/// Retain an authored construction failure even when another operand is empty.
#[test]
fn invalid_construction_is_distinct_from_empty_geometry() {
    let invalid = polygons_to_profile(
        vec![square(0.0, 0.0, 1.0).with_exact_construction_error("retained source failure")],
        None,
    );
    assert!(
        PreparedRegionBoundary::new(&invalid)
            .err()
            .unwrap()
            .detail
            .contains("retained source failure")
    );
    let empty = crate::geometry::empty_profile(None);
    for (left, right) in [(&invalid, &empty), (&empty, &invalid)] {
        for error in [
            region_boundary_distance(left, right).unwrap_err(),
            region_boundaries_within(left, right, &(-Scalar::one())).unwrap_err(),
        ] {
            assert!(error.detail.contains("retained source failure"));
        }
    }
}

/// Check the exact threshold at a small radial gap inside each enclosing display preview.
#[test]
fn native_metrics_suspend_enclosing_display_preview() {
    let circle = PcbRegion::new(
        crate::geometry::circle_region(&[Scalar::zero(), Scalar::zero()], &Scalar::one()).unwrap(),
        None,
    );
    let gap = scalar("0.000000000001");
    let point = [Scalar::zero(), Scalar::one() + &gap];
    for preview in [
        hypercurve::CurvePreviewOptions::try_strict(0.1, 0.1).unwrap(),
        hypercurve::CurvePreviewOptions::try_approximate_512(0.1, 0.1).unwrap(),
    ] {
        preview.evaluate(|| {
            assert!(!point_region_boundary_within(&point, &circle, &Scalar::zero()).unwrap());
            assert!(point_region_boundary_within(&point, &circle, &gap).unwrap());
            assert!(
                !point_region_boundary_within(&point, &circle, &crate::scalar::half(&gap)).unwrap()
            );
        });
    }
}

/// Compare native distances near 10⁴⁰⁰ where binary64 candidate bounds are unavailable.
#[test]
fn missing_finite_enclosures_keep_native_candidates() {
    let huge = scalar("1e400");
    let circle = |x: Scalar| {
        PcbRegion::new(
            crate::geometry::circle_region(&[x, Scalar::zero()], &Scalar::one()).unwrap(),
            None,
        )
    };
    let left = circle(huge.clone());
    let right = circle(&huge + Scalar::from(3));
    assert!(super::finite_enclosure(&huge).is_none());
    assert_eq!(
        region_boundary_distance(&left, &right).unwrap(),
        Some(Scalar::one())
    );
    assert!(region_boundaries_within(&left, &right, &Scalar::one()).unwrap());
    assert!(!region_boundaries_within(&left, &right, &scalar("0.999999")).unwrap());
    assert!(
        point_region_boundary_within(
            &[huge + Scalar::from(2), Scalar::zero()],
            &left,
            &Scalar::one()
        )
        .unwrap()
    );
}

/// Propagate the unsupported cap through the edge check, its finding and the serialized readiness status.
#[test]
fn unsupported_native_metric_reaches_readiness_receipt() {
    use crate::kicad::{BoardModel, CopperFeature, CopperKind};
    use crate::readiness::{CheckExecutionStatus, CheckRunDisposition, ReadinessRunner};
    let board = BoardModel {
        source: "unsupported native cap".to_owned(),
        copper: vec![CopperFeature {
            layer: "F.Cu".to_owned(),
            net: Some("CARD_EDGE".to_owned()),
            kind: CopperKind::Pad,
            region: unsupported_native_region(),
            location: [Scalar::zero(), Scalar::zero()],
        }],
        drills: Vec::new(),
        board_outline: Some(polygons_to_profile(vec![square(-10.0, -10.0, 20.0)], None)),
        panel_features: None,
    };
    let mut findings = Vec::new();
    let coverage = ReadinessRunner::new([crate::Check::GoldFingerEdgeReadiness])
        .run(&mut findings, |_, findings| {
            findings.extend(crate::checks::gold_finger_edge_readiness(
                &board,
                &[],
                &Scalar::one(),
            ));
            Ok::<_, ()>(CheckRunDisposition::Executed)
        })
        .unwrap();
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check(), "geometry-uncertainty");
    assert_eq!(findings[0].layers(), ["F.Cu"]);
    assert!(
        findings[0]
            .message()
            .unwrap()
            .contains("gold-finger-edge-readiness")
    );
    assert_eq!(coverage.checks[0].status, CheckExecutionStatus::Uncertain);
    assert!(!coverage.is_complete());
    let serialized = serde_json::to_value(&coverage).unwrap();
    assert_eq!(serialized["checks"][0]["status"], "uncertain");
}

/// The left component is one unit from the origin. The optional
/// right component has a strictly shorter gap of one half.
fn separated_edges(include_close: bool) -> PcbRegion {
    let mut pieces = vec![square(-3., -1., 2.)];
    if include_close {
        pieces.push(square(0.5, -1., 2.));
    }
    polygons_to_profile(pieces, None)
}

/// Keep the inclusive comparison at one undecided under STRICT.
fn uncertain_unit() -> Scalar {
    Scalar::one() + crate::test_support::terminal_zero(Scalar::zero())
}

/// An unresolved equality at the left component cannot hide the closer right one.
#[test]
fn point_clearance_allows_later_proof() {
    let point = [Scalar::zero(), Scalar::zero()];
    let r = uncertain_unit();
    let query = |both| point_region_boundary_within(&point, &separated_edges(both), &r);
    assert!(query(false).is_err());
    assert!(query(true).unwrap());
}

/// A quarter-unit square has left gap one and right gap one quarter.
/// Swapping the operands preserves the proved existence of a close pair.
#[test]
fn boundary_clearance_allows_later_proof() {
    let inner = polygons_to_profile(vec![square(0., 0., 0.25)], None);
    let r = uncertain_unit();
    for both in [false, true] {
        let edges = separated_edges(both);
        for (left, right) in [(&inner, &edges), (&edges, &inner)] {
            let answer = region_boundaries_within(left, right, &r);
            if both {
                assert!(answer.unwrap());
            } else {
                assert!(answer.is_err());
            }
        }
    }
}

/// A valid empty boundary cannot supply a witness at any limit.
/// Both sources must still pass construction checks.
#[test]
fn empty_search_does_not_require_radius_sign() {
    let empty = crate::geometry::empty_profile(None);
    let r = crate::test_support::terminal_zero(Scalar::zero());
    let edges = separated_edges(true);
    let point = [Scalar::zero(), Scalar::zero()];
    assert!(!point_region_boundary_within(&point, &empty, &r).unwrap());
    for (a, b) in [(&empty, &edges), (&edges, &empty)] {
        assert!(!region_boundaries_within(a, b, &r).unwrap());
    }
    let invalid = empty
        .clone()
        .with_exact_construction_error("missing profile");
    for (a, b) in [(&empty, &invalid), (&invalid, &empty)] {
        assert!(
            region_boundaries_within(a, b, &r)
                .unwrap_err()
                .detail
                .contains("missing profile")
        );
    }
}

/// A symbolic x coordinate makes endpoint projection ambiguous on the
/// bottom edge. A separate vertical edge proves the point is close.
#[test]
fn point_clearance_allows_blocked_foot() {
    let box_region = polygons_to_profile(vec![square(0., 0., 4.)], None);
    let point = [
        crate::test_support::terminal_zero(Scalar::zero()),
        Scalar::from(2),
    ];
    assert!(point_region_boundary_within(&point, &box_region, &Scalar::from(3)).unwrap());
}

/// A later witness clears a return search and proves a drill warning.
/// Without it both rules retain their blocking geometry finding.
#[test]
fn second_component_reaches_board_checks() {
    use crate::checks::{gold_finger_drill_keepout_readiness, return_path_proximity_readiness};
    use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
    let r = uncertain_unit();
    for both in [false, true] {
        let mut board = BoardModel {
            source: "two gaps".into(),
            board_outline: None,
            panel_features: None,
            copper: vec![
                CopperFeature {
                    layer: "F.Cu".into(),
                    kind: CopperKind::Pad,
                    net: Some("USB".into()),
                    location: [scalar("0.125"), scalar("0.125")],
                    region: polygons_to_profile(vec![square(0., 0., 0.25)], None),
                },
                CopperFeature {
                    layer: "F.Cu".into(),
                    kind: CopperKind::Zone,
                    net: Some("GND".into()),
                    location: [(-2).into(), 0.into()],
                    region: separated_edges(both),
                },
            ],
            drills: vec![DrillFeature {
                location: [0.into(), 0.into()],
                diameter: 1.into(),
                net: None,
                plated: true,
            }],
        };
        let returns = return_path_proximity_readiness(&board, &[], &r);
        board.copper[1].net = Some("GOLD".into());
        let holes = gold_finger_drill_keepout_readiness(&board, &[], &[], &(&r - scalar("0.5")));
        assert_eq!(holes.len(), 1, "{holes:?}");
        if both {
            assert!(returns.is_empty(), "{returns:?}");
            assert_eq!(holes[0].check(), "gold-finger-drill-keepout-readiness");
            assert_eq!(holes[0].locations(), [[0., 0.], [-2., 0.]]);
        } else {
            assert_eq!(returns.len(), 1);
            assert_eq!(returns[0].check(), "geometry-uncertainty");
            assert_eq!(holes[0].check(), "geometry-uncertainty");
        }
    }
}

/// A strict crossing of the upper and left edges fixes the minimum
/// at zero even when the two lower edges cannot be ordered.
#[test]
fn crossing_settles_ambiguous_pair_minimum() {
    let left = polygons_to_profile(vec![square(0., 0., 4.)], None);
    let right = PcbRegion::new(
        crate::geometry::rectangle_region(
            &[scalar("0.5"), uncertain_unit()],
            &[3.into(), 2.into()],
            &0.into(),
        )
        .unwrap(),
        None,
    );
    for (a, b) in [(&left, &right), (&right, &left)] {
        assert_eq!(
            region_boundary_distance(a, b).unwrap(),
            Some(Scalar::zero())
        );
        assert!(region_boundaries_within(a, b, &Scalar::zero()).unwrap());
    }
}

/// Positive distances from other pairs cannot certify the minimum if
/// the only possible contact is an unresolved horizontal edge tie.
#[test]
fn positive_upper_bound_cannot_clear_ambiguous_contact() {
    let left = polygons_to_profile(vec![square(0., 0., 4.)], None);
    let right = PcbRegion::new(
        crate::geometry::rectangle_region(
            &[scalar("0.5"), Scalar::from(4) + uncertain_unit()],
            &[3.into(), 2.into()],
            &0.into(),
        )
        .unwrap(),
        None,
    );
    for (a, b) in [(&left, &right), (&right, &left)] {
        let error = region_boundary_distance(a, b).unwrap_err();
        assert_eq!(error.operation, "boundary-distance");
        assert_eq!(
            region_boundaries_within(a, b, &Scalar::zero())
                .unwrap_err()
                .operation,
            "boundary-clearance"
        );
    }
}

/// A refused first comparison stays unresolved under both display
/// policies. A second component supplies an independent witness.
#[test]
fn deferred_evidence_remains_strict_under_preview() {
    let threshold = uncertain_unit();
    let point = [Scalar::zero(), Scalar::zero()];
    let inner = polygons_to_profile(vec![square(0., 0., 0.25)], None);
    let undecided = separated_edges(false);
    let proved = separated_edges(true);
    for preview in [
        hypercurve::CurvePreviewOptions::try_strict(0.1, 0.1).unwrap(),
        hypercurve::CurvePreviewOptions::try_approximate_512(0.1, 0.1).unwrap(),
    ] {
        preview.evaluate(|| {
            assert_eq!(
                point_region_boundary_within(&point, &undecided, &threshold)
                    .unwrap_err()
                    .operation,
                "point-boundary-clearance"
            );
            assert_eq!(
                region_boundaries_within(&inner, &undecided, &threshold)
                    .unwrap_err()
                    .operation,
                "boundary-clearance"
            );
            assert!(point_region_boundary_within(&point, &proved, &threshold).unwrap());
            assert!(region_boundaries_within(&inner, &proved, &threshold).unwrap());
        });
    }
}

/// A valid empty query and a later certified hit both reject a denied
/// work scope. The same prepared boundaries still answer after retry.
#[test]
fn denied_scope_blocks_empty_and_decided_alternatives() {
    let empty = PreparedRegionBoundary::new(&crate::geometry::empty_profile(None)).unwrap();
    let edges = PreparedRegionBoundary::new(&separated_edges(true)).unwrap();
    let inner = PreparedRegionBoundary::new(&polygons_to_profile(vec![square(0., 0., 0.25)], None))
        .unwrap();
    let r = uncertain_unit();
    let point = [0.into(), 0.into()];
    let run = || {
        [
            empty.within(&inner, &r),
            inner.within(&empty, &r),
            empty.point_within(&point, &r),
            inner.within(&edges, &r),
            edges.point_within(&point, &r),
        ]
    };
    let expected = [false, false, false, true, true];
    assert_eq!(run().map(Result::unwrap), expected);
    let denied =
        hypercurve::evaluate_with_budget(PREDICATE_POLICY, hypercurve::WorkBudget::ZERO, || {
            crate::test_support::deny_refinement();
            for answer in run() {
                assert!(answer.unwrap_err().detail.contains("budget exhausted"));
            }
        });
    assert!(denied.result.is_err());
    assert_eq!(run().map(Result::unwrap), expected);
}

/// Compare the native decisions to exact powers of two, including
/// lengths whose squares cannot be represented by a finite nonzero f64.
#[test]
fn native_extreme_gaps_retain_closed_threshold() {
    for scale in [2.0_f64.powi(-700), 2.0_f64.powi(700)] {
        let r = Scalar::try_from(scale).unwrap();
        let below = Scalar::try_from(scale.next_down()).unwrap();
        let left = polygons_to_profile(vec![square(0., 0., scale)], None);
        let right = polygons_to_profile(vec![square(0., 2. * scale, scale)], None);
        let probe = [Scalar::zero(), -&r];
        assert_eq!(
            region_boundary_distance(&left, &right).unwrap(),
            Some(r.clone())
        );
        for (limit, expected) in [(&r, true), (&below, false)] {
            assert_eq!(
                region_boundaries_within(&left, &right, limit).unwrap(),
                expected
            );
            assert_eq!(
                point_region_boundary_within(&probe, &left, limit).unwrap(),
                expected
            );
        }
    }
}
