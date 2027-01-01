//! Exact retained circular areas, directed native contour replay and qualified junctions.

use super::*;

/// Convert a finite board fixture coordinate to its exact binary64 value.
fn source(value: f64) -> Real {
    Real::try_from(value).unwrap()
}

/// Construct a rotated and translated CPArti J1 pad from its four lines and
/// four quarter circles at the original finite-input scale.
fn cparti_pad(center: [f64; 2]) -> CurveRegion2 {
    let x = (source(0.3) / Real::from(2)).unwrap();
    let y = (source(1.15) / Real::from(2)).unwrap();
    let radius = source(0.075);
    let corners = [
        (
            Point2::new(&x - &radius, -&y + &radius),
            Point2::new(&x - &radius, -y.clone()),
            Point2::new(x.clone(), -&y + &radius),
        ),
        (
            Point2::new(&x - &radius, &y - &radius),
            Point2::new(x.clone(), &y - &radius),
            Point2::new(&x - &radius, y.clone()),
        ),
        (
            Point2::new(-&x + &radius, &y - &radius),
            Point2::new(-&x + &radius, y.clone()),
            Point2::new(-x.clone(), &y - &radius),
        ),
        (
            Point2::new(-&x + &radius, -&y + &radius),
            Point2::new(-x.clone(), -&y + &radius),
            Point2::new(-x + &radius, -y),
        ),
    ];
    let mut segments = Vec::new();
    for (i, (center, start, end)) in corners.iter().enumerate() {
        segments.push(Segment2::Arc(
            CircularArc2::try_from_center(start.clone(), end.clone(), center.clone(), false)
                .unwrap(),
        ));
        segments.push(Segment2::Line(
            LineSeg2::try_new(end.clone(), corners[(i + 1) % 4].1.clone()).unwrap(),
        ));
    }
    CurveRegion2::try_from_native_material_contours(vec![Contour2::try_new(segments).unwrap()])
        .unwrap()
        .transform_affine(
            &(-Real::one()),
            &Real::zero(),
            &Real::zero(),
            &(-Real::one()),
            &source(center[0]),
            &source(center[1]),
        )
        .unwrap()
}

/// Check positive bounded area for the original pad overlap, reconstruct both
/// boundary views, and require their symmetric differences with the overlap to be
/// empty.
#[test]
fn original_cparti_pad_overlap_has_an_exact_area() {
    let left = cparti_pad([141.995001, 98.5]);
    let right = cparti_pad([141.995, 97.5]);
    let overlap = left
        .boolean_region(&right, BooleanOp::Intersection)
        .unwrap();
    assert_eq!(overlap.boundary_loops().len(), 1);
    // Retained circle evidence can make the public result native. Exercise
    // the same complete boundary in retained charts as well, so that this
    // original-scale case continues to cover retained integration and replay.
    let retained = CurveRegionBoundaryLoop2::new(
        overlap.boundary_loops()[0]
            .fragments()
            .iter()
            .map(|fragment| match fragment {
                BezierSplitFragment2::Materialized { curve, .. } => {
                    BezierSplitFragment2::RetainedBezier {
                        reversed: false,
                        start: BezierParameter2::Exact(Real::zero()),
                        end: BezierParameter2::Exact(Real::one()),
                        source_curve: curve.clone(),
                        start_image: None,
                        end_image: None,
                    }
                }
                _ => fragment.clone(),
            })
            .collect(),
        &CurveContext::STRICT,
    )
    .unwrap();
    assert!(retained.has_algebraic_fragments());
    let area = overlap
        .filled_area()
        .unwrap()
        .expect("retained circular area");
    assert_eq!(
        real_sign(&area, &CurveContext::STRICT),
        Some(RealSign::Positive)
    );
    assert_eq!(
        compare_reals(&area, &(source(0.3) * source(0.15)), &CurveContext::STRICT),
        Some(std::cmp::Ordering::Less)
    );
    for boundary in [&overlap.boundary_loops()[0], &retained] {
        let Classification::Decided(Some(boundary_area)) =
            boundary.signed_area_raw(&CurveContext::STRICT).unwrap()
        else {
            panic!("both native and retained boundaries have an exact area");
        };
        assert_eq!(
            real_sign(&boundary_area.abs(), &CurveContext::STRICT),
            Some(RealSign::Positive)
        );
        assert_eq!(
            compare_reals(
                &boundary_area.abs(),
                &(source(0.3) * source(0.15)),
                &CurveContext::STRICT,
            ),
            Some(std::cmp::Ordering::Less)
        );
        let Classification::Decided(contour) =
            retained_native_loop_to_contour(boundary, FillRule::NonZero, &CurveContext::STRICT)
                .unwrap()
        else {
            panic!("the same retained arcs must admit a native contour");
        };
        assert!(contour.signed_area().unwrap().is_some());
        let replay = CurveRegion2::try_from_native_material_contours(vec![contour]).unwrap();
        assert!(
            replay
                .boolean_region(&overlap, BooleanOp::Xor)
                .unwrap()
                .is_empty()
        );
    }
    assert_eq!(overlap.clone().filled_area().unwrap(), Some(area));
}

/// Construct a signed exact ratio for the analytic circle expectations.
fn rational(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Isolate the unique unit-chart root of the supplied integer quadratic.
fn selected(coefficients: [i32; 3]) -> BezierParameter2 {
    BezierParameter2::Algebraic(
        crate::BezierAlgebraicParameter2::try_isolate(
            crate::BezierParameterPolynomial::try_new_power_basis(
                coefficients.into_iter().map(Real::from).collect(),
            )
            .unwrap(),
            crate::BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
        )
        .unwrap(),
    )
}

/// Elevate the homogeneous upper unit semicircle with a weight-zero middle control
/// to the requested degree.
fn semicircle_source(degree: usize) -> BezierSubcurve2 {
    // x=(1-2t)/(1-2t+2t²), y=2t(1-t)/(1-2t+2t²).
    // The middle homogeneous control is at infinity, while the curve is finite.
    BezierSubcurve2::Rational(
        RationalBezier2::from_homogeneous_controls(
            [(1, 0, 1), (0, 1, 0), (-1, 0, 1)]
                .into_iter()
                .map(|(x, y, w)| {
                    crate::HomogeneousControl2::new(Real::from(x), Real::from(y), Real::from(w))
                })
                .collect(),
        )
        .unwrap()
        .elevated_to_degree(degree)
        .unwrap(),
    )
}

/// Join the directed retained arc back to its start by a linear quadratic and
/// validate the loop under strict policy.
fn close_with_chord(
    fragment: BezierSplitFragment2,
    start: Point2,
    end: Point2,
) -> CurveRegionBoundaryLoop2 {
    let chord = BezierSplitFragment2::Materialized {
        start: BezierParameter2::Exact(Real::zero()),
        end: BezierParameter2::Exact(Real::one()),
        curve: BezierSubcurve2::Quadratic(QuadraticBezier2::new(
            end.clone(),
            Point2::new(
                ((start.x() + end.x()) / Real::from(2)).unwrap(),
                ((start.y() + end.y()) / Real::from(2)).unwrap(),
            ),
            start,
        )),
    };
    CurveRegionBoundaryLoop2::new(vec![fragment, chord], &CurveContext::STRICT).unwrap()
}

/// Compare the signed cap area with π/6 − √3/4 across elevation, reversal, policy
/// changes and native contour conversion.
#[test]
fn selected_circular_cap_has_closed_form_area_after_elevation_and_reversal() {
    let height = (Real::from(3).sqrt().unwrap() / Real::from(2)).unwrap();
    let expected = (Real::pi() / Real::from(6)).unwrap() - (&height / Real::from(2)).unwrap();
    for degree in [2, 5] {
        let source = semicircle_source(degree);
        let Classification::Decided(split) = source
            .split_at_parameters_refined(
                &BezierParameterRange2::from_exact(Real::zero(), Real::one()),
                &[selected([-1, 2, 2]), selected([3, -6, 2])],
                &CurveContext::STRICT,
            )
            .unwrap()
        else {
            panic!("exact selected circle cuts");
        };
        let fragment = split.fragments()[1].clone();
        assert!(matches!(
            fragment,
            BezierSplitFragment2::RetainedBezier { .. }
        ));
        let start = Point2::new(rational(1, 2), height.clone());
        let end = Point2::new(rational(-1, 2), height.clone());
        for reversed in [false, true] {
            let boundary = if reversed {
                close_with_chord(fragment.reversed().unwrap(), end.clone(), start.clone())
            } else {
                close_with_chord(fragment.clone(), start.clone(), end.clone())
            };
            for policy in [
                CurveContext::STRICT,
                CurveContext::APPROXIMATE_512,
                CurveContext::STRICT,
            ] {
                let Classification::Decided(Some(area)) =
                    boundary.signed_area_raw(&policy).unwrap()
                else {
                    panic!("selected circular cap integral");
                };
                let expected = if reversed {
                    -&expected
                } else {
                    expected.clone()
                };
                assert_eq!(
                    real_sign(&(area - &expected), &CurveContext::STRICT),
                    Some(RealSign::Zero)
                );
                let Classification::Decided(contour) =
                    retained_native_loop_to_contour(&boundary, FillRule::NonZero, &policy).unwrap()
                else {
                    panic!("native cap view");
                };
                assert_eq!(
                    real_sign(
                        &(contour.signed_area().unwrap().unwrap() - &expected),
                        &CurveContext::STRICT
                    ),
                    Some(RealSign::Zero)
                );
            }
        }
    }
}

/// Check directed areas for the half circle and a three-quarter circle closed by
/// their chords.
#[test]
fn retained_semicircle_and_major_arc_keep_their_sweep() {
    let half = rational(1, 2);
    let major = BezierSubcurve2::RationalQuadratic(
        RationalQuadraticBezier2::try_new(
            pt!(1, 0),
            pt!(1, -1),
            pt!(0, -1),
            Real::one(),
            -half.clone().sqrt().unwrap(),
            Real::one(),
        )
        .unwrap(),
    );
    for (source, start, end, expected) in [
        (
            semicircle_source(2),
            pt!(1, 0),
            pt!(-1, 0),
            &half * Real::pi(),
        ),
        (
            major,
            pt!(1, 0),
            pt!(0, -1),
            rational(3, 4) * Real::pi() + half,
        ),
    ] {
        let fragment = BezierSplitFragment2::RetainedBezier {
            reversed: false,
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
            source_curve: source,
            start_image: None,
            end_image: None,
        };
        for reversed in [false, true] {
            let boundary = if reversed {
                close_with_chord(fragment.reversed().unwrap(), end.clone(), start.clone())
            } else {
                close_with_chord(fragment.clone(), start.clone(), end.clone())
            };
            let area = boundary.signed_area().unwrap().unwrap();
            let expected = if reversed {
                -&expected
            } else {
                expected.clone()
            };
            assert_eq!(
                real_sign(&(area - expected), &CurveContext::STRICT),
                Some(RealSign::Zero)
            );
        }
    }
}

/// Reject a circular continuation outside its certified unit chart and a quadratic
/// with neither a line nor a circle certificate.
#[test]
fn native_fragment_view_rejects_unproved_exterior_traversal_and_general_curves() {
    let fragment = |source_curve, start, end| BezierSplitFragment2::RetainedBezier {
        reversed: false,
        start,
        end,
        source_curve,
        start_image: None,
        end_image: None,
    };
    let exterior = fragment(
        semicircle_source(2),
        BezierParameter2::Exact(Real::from(-1)),
        BezierParameter2::Exact(Real::zero()),
    );
    let general = fragment(
        BezierSubcurve2::Quadratic(QuadraticBezier2::new(pt!(0, 0), pt!(1, 2), pt!(2, 0))),
        BezierParameter2::Exact(Real::zero()),
        BezierParameter2::Exact(Real::one()),
    );
    for fragment in [exterior, general] {
        assert!(matches!(
            retained_native_fragment_segment(&fragment, &CurveContext::STRICT).unwrap(),
            Classification::Uncertain(UncertaintyReason::Unsupported)
        ));
    }
}

/// A provisional endpoint decision may close a retained loop. A native copy
/// must still prove that junction when a strict consumer asks for signed area.
#[test]
fn native_contour_rechecks_a_qualified_loop_junction() {
    let points = [
        Point2::from_values(0, 0),
        Point2::from_values(2, 0),
        Point2::from_values(0, 2),
        Point2::new(
            crate::test_support::terminally_unresolved_zero(),
            Real::zero(),
        ),
    ];
    let fragments = points
        .windows(2)
        .map(|pair| {
            let line = LineSeg2::try_new(pair[0].clone(), pair[1].clone()).unwrap();
            BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve: BezierSubcurve2::Quadratic(
                    QuadraticBezier2::from_line_segment(line).unwrap(),
                ),
            }
        })
        .collect();
    let outcome = crate::provisional(|| {
        CurveRegionBoundaryLoop2::new(fragments, &CurveContext::APPROXIMATE_512).unwrap()
    });
    assert!(!outcome.is_certified());
    let boundary = outcome.into_unverified();
    let contour = crate::test_support::decided_ok(retained_native_loop_to_contour(
        &boundary,
        FillRule::NonZero,
        &CurveContext::APPROXIMATE_512,
    ));
    let qualified = crate::provisional(|| contour.signed_area().unwrap().unwrap());
    assert!(!qualified.is_certified());
    assert!(matches!(
        contour.signed_area(),
        Err(CurveError::AmbiguousCurveStringConnection)
    ));
    let replay = crate::provisional(|| contour.clone().signed_area().unwrap().unwrap());
    assert!(!replay.is_certified());
    let strict_path = curve_path_from_native_contour(&contour, &CurveContext::STRICT);
    assert!(
        matches!(strict_path, Err(ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::RealSign)
    );
    let recovered = crate::provisional(|| {
        curve_path_from_native_contour(&contour, &CurveContext::APPROXIMATE_512).unwrap()
    });
    assert!(!recovered.is_certified());
    assert_eq!(recovered.as_unverified().curves().len(), 3);
}

/// Offset the quarter chart ((1−t²),2t)/(1+t²) by half its
/// radius. Reverse traversal and distance together. A failed
/// recognition must stop the general solver, and neither refused
/// output row can publish a partial set of spans.
#[test]
fn circular_offset_span_storage() {
    use crate::storage::{interrupt_workspace_for, with_refused_workspace};
    use crate::test_support::{assert_same_point, decided_ok};
    let source = BezierSubcurve2::RationalQuadratic(
        RationalQuadraticBezier2::try_new(
            pt!(1, 0),
            pt!(1, 1),
            pt!(0, 1),
            Real::one(),
            Real::one(),
            Real::from(2),
        )
        .unwrap(),
    );
    let start = BezierParameter2::Exact(Real::zero());
    let end = selected([-1, 0, 3]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            for magnitude in [rational(1, 2), Real::one()] {
                let distance = if reversed {
                    -&magnitude
                } else {
                    magnitude.clone()
                };
                let run = || {
                    exact_offset_spans_from_algebraic_endpoint_images(
                        reversed, &start, &end, &source, &distance, &policy,
                    )
                };
                let blocked = |result| {
                    assert!(matches!(
                        result,
                        Ok(Classification::Uncertain(
                            UncertaintyReason::StorageUnavailable
                        ))
                    ))
                };
                blocked(with_refused_workspace(3, 0, run));
                if magnitude != Real::one() {
                    blocked(interrupt_workspace_for::<BezierSplitFragment2, _>(
                        1, 0, None, run,
                    ));
                }
                blocked(interrupt_workspace_for::<ExactOffsetSpan2, _>(
                    1, 0, None, run,
                ));
                let spans = decided_ok(run());
                let [span] = spans.as_slice() else {
                    panic!("one selected span")
                };
                if magnitude == Real::one() {
                    assert!(span.fragments.is_empty());
                    assert!(span.start_tangent.is_none() && span.end_tangent.is_none());
                    for point in [&span.offset_start, &span.offset_end] {
                        assert_same_point(point, &pt!(0, 0).into(), &policy);
                    }
                } else {
                    assert_eq!(span.fragments.len(), 1);
                    let a = Point2::new(rational(1, 2), Real::zero()).into();
                    let b = Point2::new(rational(1, 4), rational(3, 16).sqrt().unwrap()).into();
                    let (first, last) = if reversed { (&b, &a) } else { (&a, &b) };
                    assert_same_point(&span.offset_start, first, &policy);
                    assert_same_point(&span.offset_end, last, &policy);
                    assert!(span.start_tangent.is_some() && span.end_tangent.is_some());
                }
            }
        }
    }
}
