//! Sample-based reconstruction, typed import failures and topology of recovered finite profiles.

mod support;
use hypercurve::{
    BulgeVertex2, Contour2, CurveError, CurveString2, FillRule, Point2,
    PolylineReconstructionOptions, Real, Segment2,
};

/// Embed a finite binary64 sample at its exact binary value.
fn r(value: f64) -> Real {
    Real::try_from(value).unwrap()
}

/// Construct a sample point from two finite binary64 coordinates.
fn p(x: f64, y: f64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Check that a straight four-point run retains its first and last samples.
#[test]
fn reconstruction_merges_collinear_polyline_to_one_line() {
    let points = [p(0.0, 0.0), p(1.0, 0.0), p(2.0, 0.0), p(3.0, 0.0)];

    let curve =
        CurveString2::reconstruct_from_polyline(&points, PolylineReconstructionOptions::default())
            .unwrap();

    assert_eq!(curve.len(), 1);
    let Segment2::Line(line) = &curve.segments()[0] else {
        panic!("collinear samples should reconstruct as one line");
    };
    assert_eq!(line.start(), &points[0]);
    assert_eq!(line.end(), &points[3]);
}
/// A collinear sample beyond the next endpoint, or a return inside the
/// endpoint interval, contributes a change of traversal at zero tolerance.
#[test]
fn reconstruction_retains_collinear_backtracking() {
    let options = PolylineReconstructionOptions {
        distance_tolerance: 0.0,
        relative_tolerance: 0.0,
        duplicate_point_tolerance: 0.0,
        ..PolylineReconstructionOptions::DEFAULT
    };
    for xs in [&[0, 4, 1][..], &[0, 3, 2, 4], &[4, 1, 2, 0]] {
        for (dx, dy) in [(1, 0), (0, 1), (3, -4)] {
            let points: Vec<_> = xs
                .iter()
                .map(|x| Point2::from_values(x * dx, x * dy))
                .collect();
            let curve = CurveString2::reconstruct_from_polyline(&points, options).unwrap();
            assert_eq!(curve.len(), points.len() - 1);
            for (edge, pair) in curve.segments().iter().zip(points.windows(2)) {
                assert_eq!(edge.start(), &pair[0]);
                assert_eq!(edge.end(), &pair[1]);
            }
        }
    }
}

/// The fourth sample is behind the third but ahead of the second. Its
/// reversed local turn is small enough to pass the separate curvature filter.
#[test]
fn reconstruction_compares_each_arc_extension_to_the_last_sample() {
    let points = [0.0_f64, 0.7, 0.95, 0.86].map(|angle| p(angle.cos(), angle.sin()));
    let options = PolylineReconstructionOptions {
        collinear_tolerance: 0.1,
        min_arc_points: 3,
        ..PolylineReconstructionOptions::DEFAULT
    };
    let curve = CurveString2::reconstruct_from_polyline(&points, options).unwrap();
    assert_eq!(curve.len(), 2);
    assert!(matches!(&curve.segments()[0], Segment2::Arc(arc) if arc.end() == &points[2]));
    assert!(matches!(&curve.segments()[1], Segment2::Line(line) if line.end() == &points[3]));
}

/// Keep both legs of a three-point right angle with default fitting options.
#[test]
fn reconstruction_keeps_single_corner_as_two_lines_by_default() {
    let points = [p(0.0, 0.0), p(1.0, 0.0), p(1.0, 1.0)];

    let curve =
        CurveString2::reconstruct_from_polyline(&points, PolylineReconstructionOptions::default())
            .unwrap();

    assert_eq!(curve.len(), 2);
    assert!(
        curve
            .segments()
            .iter()
            .all(|segment| matches!(segment, Segment2::Line(_)))
    );
}
/// Recover two clockwise circular pieces with the authored seam and off-seam radial directions.
#[test]
fn reconstruction_splits_arcs_at_semicircle_boundary() {
    let points = [
        p(1.0, 0.0),
        p(0.0, -1.0),
        p(-1.0, 0.0),
        p(0.0, 1.0),
        p(1.0, 0.0),
    ];
    let options = PolylineReconstructionOptions {
        min_arc_points: 3,
        ..PolylineReconstructionOptions::default()
    };

    let curve = CurveString2::reconstruct_from_polyline(&points, options).unwrap();

    assert_eq!(curve.len(), 2);
    for (span, samples) in curve.segments().iter().zip([&points[0..3], &points[2..5]]) {
        let Segment2::Arc(arc) = span else {
            panic!("three circular samples should form an arc")
        };
        assert!(arc.is_clockwise());
        assert_eq!(arc.start(), &samples[0]);
        assert_eq!(arc.end(), &samples[2]);
        assert!(arc.contains_sweep_point(&samples[1]).unwrap());
    }
}

/// Changing length units scales the duplicate distance and absolute fit error
/// together. The same three separated samples must still form a semicircle.
#[test]
fn reconstruction_scales_duplicate_distance_as_a_length() {
    for radius in [1.0, 2.0_f64.powi(-32), 2.0_f64.powi(32)] {
        let points = [p(radius, 0.0), p(0.0, radius), p(-radius, 0.0)];
        let options = PolylineReconstructionOptions {
            distance_tolerance: radius * 1e-8,
            duplicate_point_tolerance: radius * 0.01,
            min_arc_points: 3,
            ..PolylineReconstructionOptions::DEFAULT
        };
        let curve = CurveString2::reconstruct_from_polyline(&points, options).unwrap();
        assert!(
            matches!(curve.segments(), [Segment2::Arc(arc)] if !arc.is_clockwise()
            && arc.start() == &points[0] && arc.end() == &points[2]),
            "radius {radius}"
        );
    }
}

/// Close a four-sample rectangle using the default nonzero fill rule.
#[test]
fn reconstruction_accepts_closed_polyline_without_repeated_first_point() {
    let points = [p(0.0, 0.0), p(4.0, 0.0), p(4.0, 3.0), p(0.0, 3.0)];

    let contour = Contour2::reconstruct_from_closed_polyline(
        &points,
        PolylineReconstructionOptions::default(),
    )
    .unwrap();

    assert_eq!(contour.len(), 4);
    assert_eq!(contour.fill_rule(), FillRule::NonZero);
    assert!(
        contour
            .segments()
            .iter()
            .all(|segment| matches!(segment, Segment2::Line(_)))
    );
}

/// Retain even-odd fill and four edges when the input explicitly closes.
#[test]
fn reconstruction_accepts_closed_polyline_with_repeated_first_point() {
    let points = [
        p(0.0, 0.0),
        p(4.0, 0.0),
        p(4.0, 3.0),
        p(0.0, 3.0),
        p(0.0, 0.0),
    ];

    let contour = Contour2::reconstruct_from_closed_polyline_with_fill_rule(
        &points,
        PolylineReconstructionOptions::default(),
        FillRule::EvenOdd,
    )
    .unwrap();

    assert_eq!(contour.len(), 4);
    assert_eq!(contour.fill_rule(), FillRule::EvenOdd);
}

/// Exact line-string construction reports a coincident pair as a zero-length edge.
#[test]
fn real_line_string_rejects_zero_length_source_edges_without_import_record() {
    let points = [[r(0.0), r(0.0)], [r(0.0), r(0.0)], [r(1.0), r(0.0)]];

    assert_eq!(
        CurveString2::from_real_line_string(&points).unwrap_err(),
        CurveError::ZeroLengthLine
    );
}

/// Elide a duplicate and merge its straight run while retaining both end samples.
#[test]
fn reconstruction_removes_adjacent_duplicate_samples() {
    let points = [p(0.0, 0.0), p(0.0, 0.0), p(1.0, 0.0), p(2.0, 0.0)];

    let vertices =
        BulgeVertex2::reconstruct_polyline(&points, PolylineReconstructionOptions::default())
            .unwrap();

    assert_eq!(vertices.len(), 2);
    assert_eq!(vertices[0].point(), &points[0]);
    assert_eq!(vertices[1].point(), &points[3]);
}

/// Reject a minimum arc sample count below three before attempting a fit.
#[test]
fn reconstruction_rejects_invalid_options() {
    let points = [p(0.0, 0.0), p(1.0, 0.0)];
    let options = PolylineReconstructionOptions {
        min_arc_points: 2,
        ..PolylineReconstructionOptions::default()
    };

    let err = CurveString2::reconstruct_from_polyline(&points, options)
        .expect_err("min_arc_points below three is invalid");
    assert_eq!(err, CurveError::InvalidReconstructionOptions);
}
/// Import a triangle with a repeated initial sample as three edges.
#[test]
fn finite_ring_import_discards_adjacent_duplicate_source_edges() {
    let contour =
        Contour2::from_finite_ring(&[[0.0, 0.0], [0.0, 0.0], [4.0, 0.0], [4.0, 3.0], [0.0, 0.0]])
            .unwrap();

    assert_eq!(contour.len(), 3);
}

/// Match the exact reference triangle when adjacent samples differ only in zero sign.
#[test]
fn finite_ring_import_counts_signed_zero_duplicates_at_the_input_boundary() {
    let contour = Contour2::from_finite_ring(&[
        [-0.0, 0.0],
        [0.0, -0.0],
        [4.0, 0.0],
        [4.0, 3.0],
        [-0.0, 0.0],
    ])
    .unwrap();

    assert_eq!(contour.len(), 3);
    let expected =
        Contour2::from_real_ring(&[[r(0.0), r(0.0)], [r(4.0), r(0.0)], [r(4.0), r(3.0)]]).unwrap();
    assert_eq!(contour, expected);
}

/// Retain a nonfinite-coordinate failure even when both offending samples coincide.
#[test]
fn finite_ring_import_rejects_nonfinite_points_even_when_adjacent() {
    assert_eq!(
        Contour2::from_finite_ring(&[
            [0.0, 0.0],
            [f64::INFINITY, 0.0],
            [f64::INFINITY, 0.0],
            [0.0, 1.0],
        ])
        .unwrap_err(),
        CurveError::NonFiniteReconstructionPoint
    );
}

/// Reject a finite ring whose repeated samples leave too few vertices.
#[test]
fn finite_ring_import_rejects_all_duplicate_source_edges() {
    assert_eq!(
        Contour2::from_finite_ring(&[[0.0, 0.0], [0.0, 0.0], [0.0, 0.0]]).unwrap_err(),
        CurveError::InsufficientVertices
    );
}

/// Build a counterclockwise rectangle from exact integer zero-bulge vertices.
fn rectangle_for_recovery(xmin: i32, ymin: i32, xmax: i32, ymax: i32) -> Contour2 {
    Contour2::from_bulge_vertices(
        &[(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]
            .map(|(x, y)| BulgeVertex2::new(Point2::from_values(x, y), Real::zero())),
    )
    .unwrap()
}

/// Project admitted native contours to finite profiles with a chord deviation setting of 0.01.
fn profiles_for_recovery(
    material: Vec<Contour2>,
    holes: Vec<Contour2>,
    policy: &hypercurve::PredicatePolicy,
) -> Vec<hypercurve::FiniteRegionProfile2> {
    let region = crate::support::under(policy, || {
        hypercurve::CurveRegion2::try_from_native_contours(material, holes)
    })
    .unwrap()
    .into_value();
    let projection = crate::support::under(policy, || {
        region.project_to_finite_profiles(
            &hypercurve::FiniteProjectionOptions::try_new(0.01).unwrap(),
        )
    })
    .unwrap();

    projection.into_value()
}

/// Recover the finite input as a new region and require certified operation-local predicate decisions.
fn recover_profiles(
    profiles: &[hypercurve::FiniteRegionProfile2],
    policy: &hypercurve::PredicatePolicy,
) -> hypercurve::CurveRegion2 {
    let outcome = crate::support::under(policy, || {
        hypercurve::CurveRegion2::recover_from_finite_profiles(
            profiles,
            PolylineReconstructionOptions {
                min_arc_points: 8,
                ..PolylineReconstructionOptions::DEFAULT
            },
        )
    })
    .unwrap();
    assert_eq!(outcome.certainty, hypercurve::CurveCertainty::Certified);
    outcome.into_value()
}

/// Recover the union in either profile order, classify the overlap and offset the result under both policies.
#[test]
fn finite_profile_recovery_regularizes_overlaps_before_publication() {
    use hypercurve::{OffsetCornerStyle2, PredicatePolicy, RegionPointLocation};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut profiles = profiles_for_recovery(
            vec![rectangle_for_recovery(0, 0, 4, 4)],
            Vec::new(),
            &policy,
        );
        profiles.extend(profiles_for_recovery(
            vec![rectangle_for_recovery(2, 0, 6, 4)],
            Vec::new(),
            &policy,
        ));
        for reverse in [false, true] {
            if reverse {
                profiles.reverse();
            }
            let recovered = recover_profiles(&profiles, &policy);
            assert_eq!(recovered.len(), 1);
            let Some(area) = crate::support::under(&policy, || recovered.filled_area())
                .unwrap()
                .into_value()
            else {
                panic!("the rectangle has an exact area");
            };
            assert_eq!(
                area.certified_cmp_until(&Real::from(24), Real::DEFAULT_COMPARISON_FLOOR)
                    .ordering(),
                Some(std::cmp::Ordering::Equal)
            );
            for (x, expected) in [
                (-1, RegionPointLocation::Outside),
                (0, RegionPointLocation::Boundary),
                (2, RegionPointLocation::Inside),
                (4, RegionPointLocation::Inside),
                (6, RegionPointLocation::Boundary),
                (7, RegionPointLocation::Outside),
            ] {
                assert_eq!(
                    crate::support::under(&policy, || recovered
                        .classify_point(&Point2::from_values(x, 2).into()))
                    .unwrap()
                    .into_value(),
                    expected
                );
            }
            let expanded = crate::support::under(&policy, || {
                recovered.offset(Real::one(), &OffsetCornerStyle2::Round)
            })
            .unwrap()
            .into_value();
            for (x, expected) in [
                (-2, RegionPointLocation::Outside),
                (-1, RegionPointLocation::Boundary),
                (3, RegionPointLocation::Inside),
                (7, RegionPointLocation::Boundary),
                (8, RegionPointLocation::Outside),
            ] {
                assert_eq!(
                    crate::support::under(&policy, || expanded
                        .classify_point(&Point2::from_values(x, 2).into()))
                    .unwrap()
                    .into_value(),
                    expected
                );
            }
        }
    }
}

/// Measure and classify a frame and island before and after a new profile fills the hole.
#[test]
fn finite_profile_recovery_preserves_nested_islands_and_cancels_filled_holes() {
    use hypercurve::{PredicatePolicy, RegionPointLocation};
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let profiles = profiles_for_recovery(
            vec![
                rectangle_for_recovery(0, 0, 10, 10),
                rectangle_for_recovery(4, 4, 6, 6),
            ],
            vec![rectangle_for_recovery(2, 2, 8, 8)],
            &policy,
        );
        let recovered = recover_profiles(&profiles, &policy);
        assert_eq!(recovered.len(), 3);
        assert_eq!(
            crate::support::under(&policy, || recovered.loop_role_counts())
                .unwrap()
                .into_value(),
            (2, 1)
        );
        let Some(area) = crate::support::under(&policy, || recovered.filled_area())
            .unwrap()
            .into_value()
        else {
            panic!("nested rectangles have an exact area");
        };
        assert_eq!(
            area.certified_cmp_until(&Real::from(68), Real::DEFAULT_COMPARISON_FLOOR)
                .ordering(),
            Some(std::cmp::Ordering::Equal)
        );
        for (x, expected) in [
            (1, RegionPointLocation::Inside),
            (2, RegionPointLocation::Boundary),
            (3, RegionPointLocation::Outside),
            (4, RegionPointLocation::Boundary),
            (5, RegionPointLocation::Inside),
            (8, RegionPointLocation::Boundary),
            (9, RegionPointLocation::Inside),
        ] {
            assert_eq!(
                crate::support::under(&policy, || recovered
                    .classify_point(&Point2::from_values(x, 5).into()))
                .unwrap()
                .into_value(),
                expected
            );
        }
        let mut filled_profiles = profiles;
        filled_profiles.extend(profiles_for_recovery(
            vec![rectangle_for_recovery(2, 2, 8, 8)],
            Vec::new(),
            &policy,
        ));
        let filled = recover_profiles(&filled_profiles, &policy);
        assert_eq!(filled.len(), 1);
        let Some(area) = crate::support::under(&policy, || filled.filled_area())
            .unwrap()
            .into_value()
        else {
            panic!("the filled rectangle has an exact area");
        };
        assert_eq!(
            area.certified_cmp_until(&Real::from(100), Real::DEFAULT_COMPARISON_FLOOR)
                .ordering(),
            Some(std::cmp::Ordering::Equal)
        );
        for x in [2, 4, 5, 6, 8] {
            assert_eq!(
                crate::support::under(&policy, || filled
                    .classify_point(&Point2::from_values(x, 5).into()))
                .unwrap()
                .into_value(),
                RegionPointLocation::Inside
            );
        }
    }
}

/// Pass an empty recovered region through bevel erosion under both policies.
#[test]
fn finite_profile_recovery_accepts_empty_input_with_certified_topology() {
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let recovered = recover_profiles(&[], &policy);
        assert!(recovered.is_empty());
        let offset = crate::support::under(&policy, || {
            recovered.offset(Real::from(-1), &hypercurve::OffsetCornerStyle2::Bevel)
        })
        .unwrap();
        assert_eq!(offset.certainty, hypercurve::CurveCertainty::Certified);
        assert!(offset.value.is_empty());
    }
}

/// Validate fitting options before an empty profile list can publish a successful empty region.
#[test]
fn empty_profile_recovery_rejects_invalid_options() {
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        for options in [
            PolylineReconstructionOptions::new(f64::NAN),
            PolylineReconstructionOptions {
                min_arc_points: 2,
                ..PolylineReconstructionOptions::DEFAULT
            },
        ] {
            let result = crate::support::under_value(&policy, || {
                hypercurve::CurveRegion2::recover_from_finite_profiles(&[], options)
            });
            assert!(matches!(
                result,
                Err(hypercurve::ExactCurveError::Invalid {
                    operation: hypercurve::CurveOperation2::Construction,
                    cause: CurveError::InvalidReconstructionOptions,
                    ..
                })
            ));
        }
    }
}
