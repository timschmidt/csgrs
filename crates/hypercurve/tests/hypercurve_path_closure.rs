//! Exact corner edits on open paths, closed paths and regularized regions.
//! Retain the original finite charts across subdivision, reversal and reuse.

/// Run public operations under each policy and inspect their receipts.
#[macro_use]
mod support;
use hypercurve::{
    CircularArc2, Classification, ContourPointLocation, Curve2, CurveCertainty, CurveCornerMode2,
    CurveCornerSolutions2, CurveFamily2, CurvePath2, CurvePoint2, CurveRegion2, LineSeg2, Point2,
    PredicatePolicy, QuadraticBezier2, Real, RegionPointLocation,
};
use support::IntoCertified;

/// Require a decided and certified coincidence of two retained points under
/// the active policy.
fn assert_same_point(actual: &CurvePoint2, expected: &CurvePoint2, policy: &PredicatePolicy) {
    let equal =
        crate::support::under_outcome_classification(policy, || actual.coincides_with(expected));
    assert_eq!(equal.certainty, CurveCertainty::Certified);
    assert_eq!(equal.value, Classification::Decided(true));
}

/// Check both terminal points and every join. This checks connectivity without
/// requiring the path to be simple.
fn assert_open_path(path: &CurvePath2, start: &Point2, end: &Point2, policy: &PredicatePolicy) {
    assert_same_point(&path.curves()[0].start(), &start.clone().into(), policy);
    assert_same_point(
        &path.curves().last().unwrap().end(),
        &end.clone().into(),
        policy,
    );
    for pair in path.curves().windows(2) {
        assert_same_point(&pair[0].end(), &pair[1].start(), policy);
    }
}

/// A fully repeated knot can separate the one-sided limits of a spline.
/// Require boundary and region admission to reject the jump even when the
/// outer endpoints coincide.
#[test]
fn boundary_admission_rejects_disconnected_spline_spans() {
    use hypercurve::{CurveError, ExactCurveError, NurbsCurve2, PolynomialSplineCurve2};

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        // The outer endpoints coincide, but the two linear spans jump from
        // (1,0) to (2,0) at the fully repeated interior knot.
        let controls = vec![pt!(0, 0), pt!(1, 0), pt!(2, 0), pt!(0, 0)];
        let knots = vec![0, 0, 1, 1, 2, 2]
            .into_iter()
            .map(Real::from)
            .collect::<Vec<_>>();
        let spline = crate::support::under(&policy, || {
            PolynomialSplineCurve2::try_new(1, controls.clone(), knots.clone())
        })
        .unwrap()
        .into_certified();
        let nurbs = crate::support::under(&policy, || {
            NurbsCurve2::try_new(1, controls, vec![Real::one(); 4], knots)
        })
        .unwrap()
        .into_certified();
        for curve in [
            Curve2::try_from(spline).unwrap(),
            Curve2::try_from(nurbs).unwrap(),
        ] {
            let path = CurvePath2::try_new(vec![curve]).unwrap();
            assert_same_point(&path.start(), &path.end(), &policy);
            for error in [
                crate::support::under(&policy, || path.boundary_loop()).unwrap_err(),
                crate::support::under(&policy, || {
                    CurveRegion2::try_from_boundary_paths(
                        std::slice::from_ref(&path),
                        hypercurve::FillRule::EvenOdd,
                    )
                })
                .unwrap_err(),
            ] {
                assert!(matches!(
                    error,
                    ExactCurveError::Invalid {
                        cause: CurveError::DisconnectedCurvePath,
                        ..
                    }
                ));
            }
        }
    }
}

/// Trim a line and a parabola, then cut the generated path three more times.
/// Each smaller setback must keep the original open ends and every join.
#[test]
fn selected_open_chamfers_reenter_the_public_path_api() {
    let start = pt!(-4, 0);
    let end = pt!(1, 2);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(LineSeg2::try_new(start.clone(), pt!(0, 0)).unwrap()).unwrap(),
            Curve2::try_from(QuadraticBezier2::new(pt!(0, 0), pt!(0, 1), end.clone())).unwrap(),
        ])
        .unwrap();
        let first = crate::support::under(&policy, || {
            path.chamfer_vertex_by_setbacks(1, Real::one(), Real::one(), CurveCornerMode2::TrimOnly)
        })
        .unwrap();
        assert_eq!(first.certainty, CurveCertainty::Certified);
        let CurveCornerSolutions2::Unique(mut edited) = first.value else {
            panic!("the exact setback has one solution")
        };
        assert!(
            edited
                .curves()
                .iter()
                .any(|curve| curve.geometry().is_none())
        );
        assert_open_path(&edited, &start, &end, &policy);
        for setback in [r!(1 / 4), r!(1 / 16), r!(1 / 64)] {
            let next = crate::support::under(&policy, || {
                edited.chamfer_vertex_by_setbacks(
                    1,
                    setback.clone(),
                    setback,
                    CurveCornerMode2::TrimOnly,
                )
            })
            .unwrap();
            assert_eq!(next.certainty, CurveCertainty::Certified);
            let CurveCornerSolutions2::Unique(next) = next.value else {
                panic!("a selected open path accepts another exact setback")
            };
            assert_open_path(&next, &start, &end, &policy);
            edited = next;
        }
    }
}

/// Build the same two quadratic spans as a polynomial spline and a
/// unit-weight NURBS. The internal knot is 5 on the domain [3, 7].
fn shifted_splines(policy: &PredicatePolicy) -> [Curve2; 2] {
    let controls = vec![pt!(0, 0), pt!(0, 1), pt!(1, 2), pt!(3, 3)];
    let knots = vec![3, 3, 3, 5, 7, 7, 7]
        .into_iter()
        .map(Real::from)
        .collect::<Vec<_>>();
    [
        crate::support::under(policy, || {
            Curve2::try_polynomial_bspline(2, controls.clone(), knots.clone())
        })
        .unwrap()
        .into_certified(),
        crate::support::under(policy, || {
            Curve2::try_nurbs(2, controls, vec![Real::one(); 4], knots)
        })
        .unwrap()
        .into_certified(),
    ]
}

/// The second Bézier span has controls (1/2, 3/2), (1, 2), (3, 3).
/// Verify independent quarter and midpoint values and their original knot
/// parameters. The quarter sample distinguishes reversed traversal.
fn assert_untrimmed_span(
    edited: &CurvePath2,
    source: &Curve2,
    reversed: bool,
    policy: &PredicatePolicy,
) {
    let span = if reversed {
        &edited.curves()[0]
    } else {
        edited.curves().last().unwrap()
    };
    for (local, knot, expected) in [
        (r!(1 / 2), r!(6), Point2::new(r!(11 / 8), r!(17 / 8))),
        (
            if reversed { r!(3 / 4) } else { r!(1 / 4) },
            r!(11 / 2),
            Point2::new(r!(27 / 32), r!(57 / 32)),
        ),
    ] {
        let point = support::under(policy, || span.point_at(&local.into()))
            .unwrap()
            .into_certified();
        let authored = support::under(policy, || source.point_at(&knot.into()))
            .unwrap()
            .into_certified();
        assert_same_point(&point, &authored, policy);
        assert_same_point(&point, &expected.into(), policy);
    }
}

/// Trim the incident span at unit chord distance in both traversal orders.
/// Check the untouched span against its authored knot coordinates.
#[test]
fn selected_spline_chamfers_keep_every_untrimmed_span() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for source in shifted_splines(&policy) {
            let path = CurvePath2::try_new(vec![
                Curve2::try_from(LineSeg2::try_new(pt!(-4, 0), pt!(0, 0)).unwrap()).unwrap(),
                source.clone(),
            ])
            .unwrap();
            for reversed in [false, true] {
                let path = if reversed {
                    crate::support::under(&policy, || path.reversed())
                        .unwrap()
                        .into_certified()
                } else {
                    path.clone()
                };
                let outcome = crate::support::under(&policy, || {
                    path.chamfer_vertex_by_setbacks(
                        1,
                        Real::one(),
                        Real::one(),
                        CurveCornerMode2::TrimOnly,
                    )
                })
                .unwrap();
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                let CurveCornerSolutions2::Unique(edited) = outcome.value else {
                    panic!("the incident spline span has one selected setback")
                };
                let (start, end) = if reversed {
                    (pt!(3, 3), pt!(-4, 0))
                } else {
                    (pt!(-4, 0), pt!(3, 3))
                };
                assert_open_path(&edited, &start, &end, &policy);
                assert_untrimmed_span(&edited, &source, reversed, &policy);
            }
        }
    }
}

/// On the unit circle, unit distance from (1, 0) forces x = 1/2. Both signs of
/// √3/2 lie on the clockwise major arc. A diameter leaves only (−1, 0).
#[test]
fn selected_chamfers_preserve_all_major_arc_contacts() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let end = Point2::new(r!(3 / 5), r!(4 / 5));
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(QuadraticBezier2::new(pt!(0, -2), pt!(1, -1), pt!(1, 0))).unwrap(),
            Curve2::try_from(
                CircularArc2::try_from_center(pt!(1, 0), end.clone(), pt!(0, 0), true).unwrap(),
            )
            .unwrap(),
        ])
        .unwrap();
        for setback in [1, 2] {
            let outcome = crate::support::under(&policy, || {
                path.chamfer_vertex_by_setbacks(
                    1,
                    Real::one(),
                    Real::from(setback),
                    CurveCornerMode2::TrimOnly,
                )
            })
            .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            let candidates = match outcome.value {
                CurveCornerSolutions2::Unique(candidate) => vec![candidate],
                CurveCornerSolutions2::Multiple(candidates) => candidates,
                CurveCornerSolutions2::NoSolution(reason) => {
                    panic!("lost major-arc contacts: {reason:?}")
                }
            };
            assert_eq!(candidates.len(), if setback == 1 { 2 } else { 1 });
            let mut expected = if setback == 2 {
                vec![pt!(-1, 0)]
            } else {
                let y = (Real::from(3).sqrt().unwrap() / Real::from(2)).unwrap();
                vec![
                    Point2::new(r!(1 / 2), y.clone()),
                    Point2::new(r!(1 / 2), -y),
                ]
            };
            for candidate in &candidates {
                assert_open_path(candidate, &pt!(0, -2), &end, &policy);
                let contact = candidate.curves()[1].end();
                let index = expected
                    .iter()
                    .position(|point| {
                        support::under(&policy, || contact.coincides_with(&point.clone().into()))
                            .unwrap()
                            .into_certified()
                    })
                    .expect("each solution must retain a distinct major-arc contact");
                expected.swap_remove(index);
            }
            assert!(expected.is_empty());
        }
    }
}

/// Edit an interior or closing vertex, admit the connected loop and clip it
/// with a rectangle. Check all four operand membership combinations in every
/// Boolean result.
#[test]
fn selected_path_chamfers_close_through_all_region_booleans() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(LineSeg2::try_new(pt!(-4, 0), pt!(0, 0)).unwrap()).unwrap(),
            Curve2::try_from(QuadraticBezier2::new(pt!(0, 0), pt!(0, 1), pt!(1, 2))).unwrap(),
            Curve2::try_from(LineSeg2::try_new(pt!(1, 2), pt!(-4, 2)).unwrap()).unwrap(),
            Curve2::try_from(LineSeg2::try_new(pt!(-4, 2), pt!(-4, 0)).unwrap()).unwrap(),
        ])
        .unwrap();
        // Rotating to the edited closing vertex also exercises publication of
        // the untouched middle of a closed path.
        for vertex in [1, 0] {
            let path = if vertex == 0 {
                let mut curves = path.curves().to_vec();
                curves.rotate_left(1);
                CurvePath2::try_new(curves).unwrap()
            } else {
                path.clone()
            };
            let edited = crate::support::under(&policy, || {
                path.chamfer_vertex_by_setbacks(
                    vertex,
                    Real::one(),
                    Real::one(),
                    CurveCornerMode2::TrimOnly,
                )
            })
            .unwrap();
            assert_eq!(edited.certainty, CurveCertainty::Certified);
            let CurveCornerSolutions2::Unique(edited) = edited.value else {
                panic!("the closed path has one selected chamfer")
            };
            assert_same_point(
                &edited.curves()[0].start(),
                &edited.curves().last().unwrap().end(),
                &policy,
            );
            let source = crate::support::under(&policy, || {
                CurveRegion2::try_from_boundary_paths(&[edited], hypercurve::FillRule::EvenOdd)
            })
            .unwrap();
            assert_eq!(source.certainty, CurveCertainty::Certified);
            let corners = [
                Point2::new(r!(-1 / 2), Real::from(-1)),
                pt!(2, -1),
                pt!(2, 3),
                Point2::new(r!(-1 / 2), Real::from(3)),
            ];
            let cutter = CurvePath2::try_new(
                (0..4)
                    .map(|i| {
                        Curve2::try_from(
                            LineSeg2::try_new(corners[i].clone(), corners[(i + 1) % 4].clone())
                                .unwrap(),
                        )
                        .unwrap()
                    })
                    .collect(),
            )
            .unwrap();
            let cutter = crate::support::under(&policy, || {
                CurveRegion2::try_from_boundary_paths(&[cutter], hypercurve::FillRule::EvenOdd)
            })
            .unwrap();
            assert_eq!(cutter.certainty, CurveCertainty::Certified);
            let booleans =
                crate::support::under(&policy, || source.value.boolean_regions(&cutter.value))
                    .unwrap();
            assert_eq!(booleans.certainty, CurveCertainty::Certified);
            let booleans = booleans.value;
            for (region, expected) in [
                (booleans.union(), [true, true, true, false]),
                (booleans.intersection(), [false, false, true, false]),
                (booleans.difference(), [true, false, false, false]),
                (booleans.xor(), [true, true, false, false]),
            ] {
                for (query, inside) in [pt!(-2, 1), pt!(1, 0), pt!(0, 1), pt!(3, 1)]
                    .into_iter()
                    .zip(expected)
                {
                    let location = crate::support::under(&policy, || {
                        region.classify_point(&query.clone().into())
                    })
                    .unwrap();
                    assert_eq!(location.certainty, CurveCertainty::Certified);
                    assert_eq!(
                        location.value,
                        if inside {
                            RegionPointLocation::Inside
                        } else {
                            RegionPointLocation::Outside
                        }
                    );
                }
            }
        }
    }
}

/// Require the isolated radius-one solution to keep a selected circular arc.
/// Reuse that join in a chord-setback edit and verify open-path connectivity.
#[test]
fn selected_open_fillets_accept_a_subsequent_chamfer() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let start = pt!(-4, 0);
        let end = pt!(1, 2);
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(LineSeg2::try_new(start.clone(), pt!(0, 0)).unwrap()).unwrap(),
            Curve2::try_from(QuadraticBezier2::new(pt!(0, 0), pt!(0, 1), end.clone())).unwrap(),
        ])
        .unwrap();
        let filleted = crate::support::under(&policy, || {
            path.fillet_vertex(
                1,
                &hypercurve::CurveFillet2::new(Real::one()),
                CurveCornerMode2::TrimOnly,
            )
        })
        .unwrap();
        assert_eq!(filleted.certainty, CurveCertainty::Certified);
        let filleted = {
            let solutions = filleted.value;
            let mut candidates = solutions.into_solutions();
            assert_eq!(candidates.len(), 1, "expected one isolated fillet");
            candidates.pop().unwrap()
        };
        assert_open_path(&filleted, &start, &end, &policy);
        assert!(filleted.curves().iter().any(|curve| {
            curve.family() == CurveFamily2::CircularArc && curve.geometry().is_none()
        }));
        let chamfered = crate::support::under(&policy, || {
            filleted.chamfer_vertex_by_setbacks(
                1,
                r!(1 / 16),
                r!(1 / 16),
                CurveCornerMode2::TrimOnly,
            )
        })
        .unwrap();
        assert_eq!(chamfered.certainty, CurveCertainty::Certified);
        let CurveCornerSolutions2::Unique(chamfered) = chamfered.value else {
            panic!("the selected fillet accepts an exact setback")
        };
        assert_open_path(&chamfered, &start, &end, &policy);
    }
}

/// Fillet a line against each spline representation in both directions. Verify
/// the unchanged span after reconstructing the selected contact.
#[test]
fn selected_spline_fillets_preserve_knot_charts_and_other_spans() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for source in shifted_splines(&policy) {
            let path = CurvePath2::try_new(vec![
                Curve2::try_from(LineSeg2::try_new(pt!(-4, 0), pt!(0, 0)).unwrap()).unwrap(),
                source.clone(),
            ])
            .unwrap();
            for reversed in [false, true] {
                let path = if reversed {
                    crate::support::under(&policy, || path.reversed())
                        .unwrap()
                        .into_certified()
                } else {
                    path.clone()
                };
                let outcome = crate::support::under(&policy, || {
                    path.fillet_vertex(
                        1,
                        &hypercurve::CurveFillet2::new(Real::one()),
                        CurveCornerMode2::TrimOnly,
                    )
                })
                .unwrap();
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
                let edited = {
                    let solutions = outcome.value;
                    let mut candidates = solutions.into_solutions();
                    assert_eq!(candidates.len(), 1, "expected one isolated fillet");
                    candidates.pop().unwrap()
                };
                let (start, end) = if reversed {
                    (pt!(3, 3), pt!(-4, 0))
                } else {
                    (pt!(-4, 0), pt!(3, 3))
                };
                assert_open_path(&edited, &start, &end, &policy);
                assert_untrimmed_span(&edited, &source, reversed, &policy);
            }
        }
    }
}

/// Exercise both directed major sweeps through the rational chart partition,
/// including the parabola extension case.
#[test]
fn selected_major_arc_fillets_keep_the_complete_authored_sweep() {
    for clockwise in [false, true] {
        check_major_arc_fillet(clockwise);
    }
}

/// Search both path traversals for a radius-1/2 candidate retaining the
/// expected chart midpoints after closing. For the counterclockwise arc also
/// check both fillet ends, including the parabola at 6/5. Midpoint incidence alone
/// cannot establish equality of the full sweep.
fn check_major_arc_fillet(clockwise: bool) {
    let corner = pt!(1, 1);
    let center = Point2::new(Real::one(), r!(3923 / 2150));
    let arc_end = Point2::new(
        if clockwise {
            r!(3923 / 2150)
        } else {
            r!(377 / 2150)
        },
        r!(3923 / 2150),
    );
    let arc = Curve2::try_from(
        CircularArc2::try_from_center(corner.clone(), arc_end.clone(), center, clockwise).unwrap(),
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let path = CurvePath2::try_new(vec![
            Curve2::try_from(QuadraticBezier2::new(
                pt!(0, 0),
                Point2::new(r!(1 / 2), Real::zero()),
                corner.clone(),
            ))
            .unwrap(),
            arc.clone(),
        ])
        .unwrap();
        for reversed in [false, true] {
            let path = if reversed {
                crate::support::under(&policy, || path.reversed())
                    .unwrap()
                    .into_certified()
            } else {
                path.clone()
            };
            let source = &path.curves()[usize::from(!reversed)];
            let spans = crate::support::under(&policy, || source.native_bezier_fragments())
                .unwrap()
                .into_certified();
            assert!(spans.len() > 1, "the fixture crosses projective charts");
            let preserved = if !clockwise {
                0..spans.len()
            } else if reversed {
                0..spans.len() - 1
            } else {
                1..spans.len()
            };
            let untouched = spans[preserved]
                .iter()
                .map(|span| {
                    crate::support::under(&policy, || {
                        Curve2::try_from(span.curve().clone())
                            .unwrap()
                            .point_at(&r!(1 / 2).into())
                    })
                    .unwrap()
                    .into_certified()
                    .coordinates()
                    .expect("a native chart sample has exact coordinates")
                    .clone()
                })
                .collect::<Vec<_>>();
            let outcome = crate::support::under(&policy, || {
                path.fillet_vertex(
                    1,
                    &hypercurve::CurveFillet2::new(r!(1 / 2)),
                    CurveCornerMode2::TrimOrExtend,
                )
            })
            .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            let candidates = {
                let solutions = outcome.value;
                let candidates = solutions.into_solutions();
                assert!(
                    !candidates.is_empty(),
                    "expected at least one isolated fillet"
                );
                candidates
            };
            // For the counterclockwise source the fillet touches the
            // extended parabola at t = 6/5. Adding half the unit normal
            // (−12/13, 5/13) gives the fillet center F = (48/65, 1061/650).
            // For source center O and radius R, |F−O| = R−1/2, so the
            // other contact is O + R(F−O)/(R−1/2). Reversing just the
            // authored circle would reverse its tangent at that join.
            let exact_contact = CurvePoint2::from(Point2::new(r!(6 / 5), r!(36 / 25)));
            let arc_contact =
                CurvePoint2::from(Point2::new(r!(15229 / 45370), r!(303089 / 226850)));
            let (start, end) = if reversed {
                (arc_end.clone(), pt!(0, 0))
            } else {
                (pt!(0, 0), arc_end.clone())
            };
            for candidate in &candidates {
                assert_open_path(candidate, &start, &end, &policy);
            }
            let closing = Curve2::try_from(LineSeg2::try_new(end, start).unwrap()).unwrap();
            let selected = candidates
                .iter()
                .filter(|candidate| {
                    clockwise
                        || candidate.curves().iter().any(|curve| {
                            let (first, second) = if reversed {
                                (curve.end(), curve.start())
                            } else {
                                (curve.start(), curve.end())
                            };
                            let meets = |point: CurvePoint2, expected: &CurvePoint2| {
                                crate::support::under_outcome_classification(&policy, || {
                                    point.coincides_with(expected)
                                })
                                .into_certified()
                                    == Classification::Decided(true)
                            };
                            meets(first, &exact_contact) && meets(second, &arc_contact)
                        })
                })
                .find_map(|candidate| {
                    let mut curves = candidate.curves().to_vec();
                    curves.push(closing.clone());
                    let closed =
                        crate::support::under(&policy, || CurvePath2::try_new(curves)).unwrap();
                    assert_eq!(closed.certainty, CurveCertainty::Certified);
                    untouched
                        .iter()
                        .all(|point| {
                            let location = crate::support::under(&policy, || {
                                closed.value.classify_point(&point.clone().into())
                            })
                            .unwrap();
                            assert_eq!(location.certainty, CurveCertainty::Certified);

                            location.value == ContourPointLocation::Boundary
                        })
                        .then_some(closed.value)
                });
            assert!(
                selected.is_some(),
                "the fillet preserves the complete source sweep: clockwise={clockwise}, reversed={reversed}, policy={policy:?}"
            );
        }
    }
}

/// Construct a finite semicircle with a zero-weight middle control, also as a
/// NURBS and after elevation. Clip, edit, offset and clip again. Check each
/// Boolean result at material, exterior and boundary points.
#[test]
fn homogeneous_boundary_closes_through_boolean_corners_and_offset() {
    use hypercurve::{FillRule, HomogeneousControl2, OffsetCornerStyle2, RationalBezier2};
    let admit = |path, policy: &PredicatePolicy| {
        let admitted = crate::support::under(policy, || {
            CurveRegion2::try_from_boundary_paths_with_loop_semantics(
                &[path],
                &[hypercurve::CurveRegionLoopRole::Material],
                &[FillRule::NonZero],
            )
        })
        .unwrap();
        assert_eq!(admitted.certainty, CurveCertainty::Certified);
        admitted.into_certified()
    };
    let check = |region: &CurveRegion2, policy: &PredicatePolicy| {
        assert_eq!(region.boundary_loops().len(), 1);
        for (point, expected) in [
            (
                Point2::new(r!(1 / 4), r!(1 / 4)),
                RegionPointLocation::Inside,
            ),
            (
                Point2::new(r!(-1 / 2), r!(1 / 2)),
                RegionPointLocation::Outside,
            ),
        ] {
            let result =
                crate::support::under(policy, || region.classify_point(&point.clone().into()))
                    .unwrap();
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert_eq!(result.value, expected);
        }
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        // The middle homogeneous control is at infinity; the exact upper
        // semicircle and its complete authored denominator remain finite.
        let Classification::Decided(curve) =
            crate::support::under_outcome_classified(&policy, || {
                RationalBezier2::from_homogeneous_controls(vec![
                    HomogeneousControl2::new(Real::one(), Real::zero(), Real::one()),
                    HomogeneousControl2::new(Real::zero(), Real::one(), Real::zero()),
                    HomogeneousControl2::new(-Real::one(), Real::zero(), Real::one()),
                ])
            })
            .unwrap()
            .into_certified()
        else {
            panic!("the homogeneous semicircle must construct");
        };
        assert!(curve.affine_control_points().unwrap().is_none());
        // In degree 12 the coefficients of t and t² are i/12 and
        // i(i−1)/(12·11). Form X = 1−2t, Y = 2t(1−t), W = 1−Y
        // directly and check every elevated control before rebuilding
        // without the elevation cache or source lineage.
        let controls = (0..=12)
            .map(|i| {
                let x = (Real::from(6 - i) / Real::from(6)).unwrap();
                let y = (Real::from(i * (12 - i)) / Real::from(66)).unwrap();
                HomogeneousControl2::new(x, y.clone(), Real::one() - y)
            })
            .collect::<Vec<_>>();
        assert_eq!(
            curve.elevated_to_degree(12).unwrap().homogeneous_controls(),
            controls
        );
        let Classification::Decided(elevated) =
            crate::support::under_outcome_classified(&policy, || {
                RationalBezier2::from_homogeneous_controls(controls)
            })
            .unwrap()
            .into_certified()
        else {
            panic!("the elevated homogeneous semicircle must construct");
        };
        let nurbs = crate::support::under(&policy, || {
            hypercurve::NurbsCurve2::from_homogeneous_controls(
                2,
                curve.homogeneous_controls().to_vec(),
                vec![
                    Real::zero(),
                    Real::zero(),
                    Real::zero(),
                    Real::one(),
                    Real::one(),
                    Real::one(),
                ],
                hypercurve::SplinePeriodicity2::NonPeriodic,
            )
        })
        .unwrap()
        .into_certified();
        for curve in [
            Curve2::try_from(curve).unwrap(),
            Curve2::try_from(elevated).unwrap(),
            Curve2::try_from(
                crate::support::under(&policy, || nurbs.elevated_to_degree(12))
                    .unwrap()
                    .into_certified(),
            )
            .unwrap(),
            Curve2::try_from(nurbs).unwrap(),
        ] {
            let material = admit(
                CurvePath2::try_new(vec![
                    curve,
                    Curve2::try_from(LineSeg2::try_new(pt!(-1, 0), pt!(1, 0)).unwrap()).unwrap(),
                ])
                .unwrap(),
                &policy,
            );
            let rectangle = admit(
                CurvePath2::try_new(
                    [pt!(0, -1), pt!(2, -1), pt!(2, 2), pt!(0, 2), pt!(0, -1)]
                        .windows(2)
                        .map(|points| {
                            Curve2::try_from(
                                LineSeg2::try_new(points[0].clone(), points[1].clone()).unwrap(),
                            )
                            .unwrap()
                        })
                        .collect(),
                )
                .unwrap(),
                &policy,
            );
            let results =
                crate::support::under(&policy, || material.boolean_regions(&rectangle)).unwrap();
            assert_eq!(results.certainty, CurveCertainty::Certified);
            let clipped = results.value.intersection();
            check(clipped, &policy);
            for fillet in [false, true] {
                let regions = if fillet {
                    let outcome = crate::support::under(&policy, || {
                        clipped.fillet_loop_vertex(
                            0,
                            1,
                            &hypercurve::CurveFillet2::new(r!(1 / 8)),
                            CurveCornerMode2::TrimOnly,
                        )
                    })
                    .unwrap();
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    outcome.value.into_solutions()
                } else {
                    let outcome = crate::support::under(&policy, || {
                        clipped.chamfer_loop_vertex_by_setbacks(
                            0,
                            1,
                            r!(1 / 8),
                            r!(1 / 8),
                            CurveCornerMode2::TrimOnly,
                        )
                    })
                    .unwrap();
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                    match outcome.value {
                        CurveCornerSolutions2::Unique(region) => vec![region],
                        CurveCornerSolutions2::Multiple(regions) => regions,
                        CurveCornerSolutions2::NoSolution(reason) => {
                            panic!("no chamfer: {reason:?}")
                        }
                    }
                };
                assert!(!regions.is_empty());
                for edited in regions {
                    check(&edited, &policy);
                    let displaced = crate::support::under(&policy, || {
                        edited.offset(r!(1 / 32), &OffsetCornerStyle2::Round)
                    })
                    .unwrap();
                    assert_eq!(displaced.certainty, CurveCertainty::Certified);
                    let replay = crate::support::under(&policy, || {
                        displaced.value.boolean_regions(&rectangle)
                    })
                    .unwrap();
                    assert_eq!(replay.certainty, CurveCertainty::Certified);
                    check(replay.value.intersection(), &policy);
                    // Exercise every result of the shared arrangement, including
                    // XOR's two filled sectors at an authored curve junction.
                    // The first four samples cover all operand membership pairs;
                    // the last checks ownership of the clipping boundary.
                    use RegionPointLocation::{Boundary, Inside, Outside};
                    for (point, expected) in [
                        (
                            Point2::new(r!(1 / 4), r!(1 / 4)),
                            [Inside, Inside, Outside, Outside],
                        ),
                        (
                            Point2::new(r!(-1 / 64), r!(1 / 2)),
                            [Inside, Outside, Inside, Inside],
                        ),
                        (
                            Point2::new(r!(3 / 2), r!(1 / 2)),
                            [Inside, Outside, Outside, Inside],
                        ),
                        (Point2::new(r!(-1 / 2), r!(1 / 2)), [Outside; 4]),
                        (
                            Point2::new(Real::zero(), r!(1 / 2)),
                            [Inside, Boundary, Boundary, Boundary],
                        ),
                    ] {
                        for (region, expected) in [
                            replay.value.union(),
                            replay.value.intersection(),
                            replay.value.difference(),
                            replay.value.xor(),
                        ]
                        .into_iter()
                        .zip(expected)
                        {
                            let location = crate::support::under(&policy, || {
                                region.classify_point(&point.clone().into())
                            })
                            .unwrap();
                            assert_eq!(location.certainty, CurveCertainty::Certified);
                            assert_eq!(location.value, expected);
                        }
                    }
                }
            }
        }
    }
}

/// Offset a short parabolic arc to its left by 1/64. Bit zero selects
/// an exterior parameter interval and bit one selects rational weights.
/// Keep the chart's own bounds even when they extend beyond [0, 1].
fn cap(chart: usize, policy: &PredicatePolicy) -> Curve2 {
    use hypercurve::{BezierParameter2, BezierParameterRange2, RationalBezier2};
    assert!(chart < 4);
    // All four charts cover P(t)=(-1/8+t^2,t), 0<=t<=1/8.
    // The rational exterior chart has t=(s-2)/(2s-1), s in [2,5/2].
    // Its genuine pole at s=1/2 is outside the requested interval.
    let exterior = chart & 1 != 0;
    let rational = chart & 2 != 0;
    let (parallel, start, end) = if rational {
        let (points, weights, start, end) = if exterior {
            (
                vec![
                    Point2::new(r!(31 / 8), 2.into()),
                    Point2::new(r!(-17 / 8), r!(1 / 2)),
                    Point2::new(r!(7 / 8), (-1).into()),
                ],
                vec![1.into(), (-1).into(), 1.into()],
                Real::from(2),
                r!(5 / 2),
            )
        } else {
            (
                vec![
                    Point2::new(r!(-1 / 8), Real::zero()),
                    Point2::new(r!(-1 / 8), r!(1 / 16)),
                    Point2::new(r!(-7 / 64), r!(1 / 8)),
                ],
                vec![9.into(), 12.into(), 16.into()],
                Real::zero(),
                Real::one(),
            )
        };
        (
            RationalBezier2::try_new(points, weights)
                .unwrap()
                .parallel_left(r!(1 / 64))
                .unwrap(),
            start,
            end,
        )
    } else {
        let (source, start, end) = if exterior {
            (
                QuadraticBezier2::new(
                    Point2::new(r!(31 / 8), (-2).into()),
                    Point2::new(r!(15 / 8), r!(-3 / 2)),
                    Point2::new(r!(7 / 8), (-1).into()),
                ),
                Real::from(2),
                r!(17 / 8),
            )
        } else {
            (
                QuadraticBezier2::new(
                    Point2::new(r!(-1 / 8), Real::zero()),
                    Point2::new(r!(-1 / 8), r!(1 / 16)),
                    Point2::new(r!(-7 / 64), r!(1 / 8)),
                ),
                Real::zero(),
                Real::one(),
            )
        };
        (source.parallel_left(r!(1 / 64)).unwrap(), start, end)
    };
    let range = support::under(policy, || {
        BezierParameterRange2::try_new(BezierParameter2::Exact(start), BezierParameter2::Exact(end))
    })
    .unwrap()
    .into_certified();
    support::under(policy, || Curve2::try_analytic_parallel(parallel, range))
        .unwrap()
        .into_certified()
}

/// Check chord setbacks on equivalent restricted parallel images.
mod finite_fixed_distance_domains {
    use hypercurve::*;

    use super::{assert_same_point as same, cap};
    use crate::support::IntoCertified;

    /// Exercise one chart in both directions under both policies. Verify the
    /// line setback, adjacent ends and source parameters. Optionally chamfer
    /// the generated chord at its join with the surviving parallel.
    fn run(chart: usize, repeat: bool) {
        let (mut cases, mut successes, mut replays, mut failures) = (0, 0, 0, 0);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let curved = cap(chart, &policy);
            let corner = Point2::new(r!(-9 / 64), Real::zero());
            same(&curved.start(), &corner.clone().into(), &policy);
            let line = LineSeg2::try_new(
                Point2::new(corner.x() - Real::one(), Real::zero()),
                corner.clone(),
            )
            .unwrap();
            let original =
                CurvePath2::try_new(vec![line.try_into().unwrap(), curved.clone()]).unwrap();
            for reversed in [false, true] {
                cases += 1;
                let path = if reversed {
                    IntoCertified::into_certified(
                        crate::support::under(&policy, || original.reversed()).unwrap(),
                    )
                } else {
                    original.clone()
                };
                println!(
                    "begin chart={chart} reversed={reversed} repeat={repeat} policy={policy:?}"
                );
                let result = crate::support::under(&policy, || {
                    path.chamfer_vertex_by_setbacks(
                        1,
                        r!(1 / 128),
                        r!(1 / 128),
                        CurveCornerMode2::TrimOnly,
                    )
                });
                let modified = match result {
                    Ok(crate::support::Outcome {
                        certainty: CurveCertainty::Certified,
                        value: CurveCornerSolutions2::Unique(path),
                    }) => path,
                    other => {
                        failures += 1;
                        println!("first chamfer: {other:?}");
                        continue;
                    }
                };
                println!("first chamfer returned");
                assert_eq!(modified.curves().len(), 3);
                same(&modified.start(), &path.start(), &policy);
                same(&modified.end(), &path.end(), &policy);
                let chord = &modified.curves()[1];
                assert_eq!(chord.family(), CurveFamily2::Line);
                let expected_line_cut: CurvePoint2 =
                    Point2::new(r!(-19 / 128), Real::zero()).into();
                same(
                    &if reversed { chord.end() } else { chord.start() },
                    &expected_line_cut,
                    &policy,
                );
                for adjacent in modified.curves().windows(2) {
                    same(&adjacent[0].end(), &adjacent[1].start(), &policy);
                    replays += 1;
                }
                let survivor = &modified.curves()[if reversed { 0 } else { 2 }];
                for endpoint in [
                    survivor.parameter_domain().start(),
                    survivor.parameter_domain().end(),
                ] {
                    let first = IntoCertified::into_certified(
                        crate::support::under(&policy, || survivor.point_at(endpoint)).unwrap(),
                    );
                    let original_curve = &path.curves()[if reversed { 0 } else { 1 }];
                    same(
                        &first,
                        &IntoCertified::into_certified(
                            crate::support::under(&policy, || original_curve.point_at(endpoint))
                                .unwrap(),
                        ),
                        &policy,
                    );
                    replays += 1;
                }
                if repeat {
                    println!("begin repeated chamfer");
                    let index = if reversed { 1 } else { 2 };
                    match crate::support::under(&policy, || {
                        modified.chamfer_vertex_by_setbacks(
                            index,
                            r!(1 / 256),
                            r!(1 / 256),
                            CurveCornerMode2::TrimOnly,
                        )
                    }) {
                        Ok(crate::support::Outcome {
                            certainty: CurveCertainty::Certified,
                            value: CurveCornerSolutions2::Unique(next),
                        }) => {
                            assert_eq!(next.curves().len(), 4);
                            same(&next.start(), &path.start(), &policy);
                            same(&next.end(), &path.end(), &policy);
                            for adjacent in next.curves().windows(2) {
                                same(&adjacent[0].end(), &adjacent[1].start(), &policy);
                                replays += 1;
                            }
                        }
                        other => {
                            failures += 1;
                            println!("repeated chamfer: {other:?}");
                            continue;
                        }
                    }
                }
                successes += 1;
                println!("complete chart={chart} reversed={reversed} policy={policy:?}");
            }
        }
        println!(
            "{{\"cases\":{cases},\"successes\":{successes},\"point_replays\":{replays},\"failures\":{failures}}}"
        );
        assert_eq!(failures, 0);
        assert_eq!(
            (cases, successes, replays),
            (4, 4, if repeat { 28 } else { 16 })
        );
    }

    /// Require a single certified first edit and four endpoint replays per
    /// case on all four finite charts.
    #[test]
    fn finite_chamfers_preserve_equivalent_source_charts() {
        for chart in 0..4 {
            run(chart, false);
        }
    }

    /// Require the second, smaller edit to preserve connectivity and both
    /// remote endpoints in all sixteen cases.
    #[test]
    fn repeated_finite_chamfers_preserve_selected_cuts() {
        for chart in 0..4 {
            run(chart, true);
        }
    }
}

/// Check contact replay when an incident circle has the fillet radius.
mod finite_selected_point_domains {
    use hypercurve::*;

    use super::{assert_same_point as same, cap};
    use crate::support::IntoCertified;

    /// Fillet the clockwise arc against a restricted parallel. Require one
    /// certified path in each traversal and policy, then compare the retained
    /// interval endpoints with the original source.
    fn run(chart: usize) {
        let (mut cases, mut successes, mut replays, mut failures) = (0, 0, 0, 0);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let curved = cap(chart, &policy);
            let corner = Point2::new(r!(-9 / 64), Real::zero());
            let center = Point2::new(r!(-9 / 64), r!(-1 / 32));
            let arc = CircularArc2::try_from_center(
                Point2::new(r!(-11 / 64), r!(-1 / 32)),
                corner.clone(),
                center,
                true,
            )
            .unwrap();
            let original = CurvePath2::try_new(vec![arc.try_into().unwrap(), curved]).unwrap();
            for reversed in [false, true] {
                cases += 1;
                let path = if reversed {
                    IntoCertified::into_certified(
                        crate::support::under(&policy, || original.reversed()).unwrap(),
                    )
                } else {
                    original.clone()
                };
                println!("begin chart={chart} reversed={reversed} policy={policy:?}");
                let edited = match crate::support::under(&policy, || {
                    path.fillet_vertex(
                        1,
                        &hypercurve::CurveFillet2::new(r!(1 / 32)),
                        CurveCornerMode2::TrimOnly,
                    )
                }) {
                    Ok(crate::support::Outcome {
                        certainty: CurveCertainty::Certified,
                        value,
                    }) if value.solutions().len() == 1 => value.into_solutions().pop().unwrap(),
                    other => {
                        failures += 1;
                        println!(
                            "fillet did not return one certified isolated edit; error={}",
                            other.is_err()
                        );
                        continue;
                    }
                };
                assert_eq!(edited.curves().len(), 3);
                same(&edited.start(), &path.start(), &policy);
                same(&edited.end(), &path.end(), &policy);
                for pair in edited.curves().windows(2) {
                    same(&pair[0].end(), &pair[1].start(), &policy);
                    replays += 1;
                }
                let retained = &edited.curves()[if reversed { 0 } else { 2 }];
                let source = &path.curves()[if reversed { 0 } else { 1 }];
                for endpoint in [
                    retained.parameter_domain().start(),
                    retained.parameter_domain().end(),
                ] {
                    same(
                        &IntoCertified::into_certified(
                            crate::support::under(&policy, || retained.point_at(endpoint)).unwrap(),
                        ),
                        &IntoCertified::into_certified(
                            crate::support::under(&policy, || source.point_at(endpoint)).unwrap(),
                        ),
                        &policy,
                    );
                    replays += 1;
                }
                successes += 1;
                println!("complete chart={chart} reversed={reversed} policy={policy:?}");
            }
        }
        println!(
            "{{\"cases\":{cases},\"successes\":{successes},\"point_replays\":{replays},\"failures\":{failures}}}"
        );
        assert_eq!(failures, 0);
        assert_eq!((cases, successes, replays), (4, 4, 16));
    }

    /// Keep all four charts admissible when the circle offset collapses to its
    /// center. Verify four point replays for each edited path.
    #[test]
    fn collapsed_circle_fillet_preserves_finite_parallel_domains() {
        for chart in 0..4 {
            run(chart);
        }
    }
}

/// Observe the call's own result inside the cancelled scope. The enclosing
/// budget discards its callback value independently. Both path and material
/// edits must block before returning a candidate or a zero-design result.
#[test]
fn cancelled_corner_edits_block_and_retry() {
    use CurveOperation2::{Chamfer, Fillet};
    use hypercurve::{CurveFillet2, CurveOperation2, ExactCurveError, UncertaintyReason};
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let path = CurvePath2::try_new(
        [pt!(0, 0), pt!(4, 0), pt!(4, 4), pt!(0, 4), pt!(0, 0)]
            .windows(2)
            .map(|ends| {
                Curve2::try_from(LineSeg2::try_new(ends[0].clone(), ends[1].clone()).unwrap())
                    .unwrap()
            })
            .collect(),
    )
    .unwrap();
    let region = CurveRegion2::try_from_boundary_paths(
        std::slice::from_ref(&path),
        hypercurve::FillRule::NonZero,
    )
    .unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for size in [0, 1] {
            for (operation, material) in [
                (Chamfer, false),
                (Fillet, false),
                (Chamfer, true),
                (Fillet, true),
            ] {
                let mode = CurveCornerMode2::TrimOnly;
                let fillet = CurveFillet2::new(Real::from(size));
                let edit = || {
                    crate::support::under(&policy, || match (operation, material) {
                        (Chamfer, false) => path
                            .chamfer_vertex_by_setbacks(1, size.into(), size.into(), mode)
                            .map(|s| s.candidate_count()),
                        (Fillet, false) => path
                            .fillet_vertex(1, &fillet, mode)
                            .map(|s| s.candidate_count()),
                        (Chamfer, true) => region
                            .chamfer_loop_vertex_by_setbacks(0, 1, size.into(), size.into(), mode)
                            .map(|s| s.candidate_count()),
                        (Fillet, true) => region
                            .fillet_loop_vertex(0, 1, &fillet, mode)
                            .map(|s| s.candidate_count()),
                        _ => unreachable!(),
                    })
                };
                let cancel = CancellationToken::new();
                let denied = with_cancellable_budget(WorkBudget::UNLIMITED, &cancel, || {
                    cancel.cancel();
                    let result = edit();
                    assert!(
                        matches!(result, Err(ExactCurveError::Blocked(b)) if b.operation()==operation && b.reason()==UncertaintyReason::BudgetExhausted),
                        "{operation:?} material={material} size={size} {result:?}"
                    );
                });
                assert_eq!(denied.result.unwrap_err().kind(), WorkKind::Cancellation);
                let retry = edit().unwrap();
                assert_eq!(retry.certainty, CurveCertainty::Certified);
                assert_eq!(retry.value, size as usize);
            }
        }
    }
}
