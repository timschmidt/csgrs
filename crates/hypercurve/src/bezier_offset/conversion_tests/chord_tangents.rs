//! Exact tangent relations on two unit halves with different center fields.

use super::*;
use crate::test_support::decided_ok;
use crate::{PredicatePolicy, evaluate_under};

/// Solve directly so an axis shortcut cannot replace the map under test.
/// Both chords run right between independent algebraic endpoints. The upper
/// half starts at (1,0). The other starts southwest of the origin.
/// Both selected halves contain the two respective cuts at |y| = 4/5.
fn cuts(
    pair: bool,
    reversed: bool,
    height: Real,
    policy: &CurveContext,
) -> Vec<BezierAlgebraicCuspSemicircleRetainedChordContact2> {
    let circle = if pair {
        independent_pair_radial_unit_circle(policy)
    } else {
        synthetic_independent_unit_cusp_semicircle(policy)
    };
    let circle = if reversed {
        circle.reversed().unwrap()
    } else {
        circle
    };
    let y = if pair { -height } else { height };
    let endpoint = |x, square: Real| {
        let BezierParameter2::Algebraic(parameter) =
            algebraic_parameter(vec![-square, Real::zero(), Real::one()])
        else {
            panic!("expected an independent endpoint root")
        };
        RationalBezierAlgebraicPointImage2::from_retained_expression(
            parameter.clone(),
            parameter_representation(&parameter, policy).unwrap(),
            vec![Real::from(x), Real::one()],
            vec![y.clone()],
            vec![Real::one()],
            "horizontal circle cut",
        )
        .unwrap()
        .into()
    };
    let chord = decided_ok(BezierAlgebraicChord2::try_new(
        endpoint(-2, r!(1 / 5)),
        endpoint(1, r!(1 / 7)),
        policy,
    ));
    let intersections = decided_ok(if pair {
        circle.selected_radial_chord_intersections(&chord, true, policy)
    } else {
        circle.oblique_chord_intersections_in_domain(&chord, true, policy)
    });
    decided_ok(circle.retain_chord_intersections(&chord, intersections, policy))
}

/// For P=(±3/5,±4/5), the CCW tangent has cross and dot with the
/// rightward chord proportional to (-x,-y). Check exact cancellation
/// and both strict neighbors, including the reversed circle.
fn check_secant(pair: bool) {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for reversed in [false, true] {
            let contacts = cuts(pair, reversed, r!(4 / 5), &policy);
            assert_eq!(contacts.len(), 2);
            for (cut, branch) in contacts.iter().zip([-1, 1]) {
                let CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) = &cut.point else {
                    panic!("expected an interior chord contact")
                };
                let (map, contact) = point.map_contact();
                assert_eq!(contact.branch, branch);
                let side = if pair { -1 } else { 1 };
                let cancel = -3 * i32::from(branch) * side;
                let dot = if pair != reversed {
                    RealSign::Positive
                } else {
                    RealSign::Negative
                };
                let opposite = product_sign(dot, RealSign::Negative);
                let circle = &map.data.semicircle;
                let chord = &map.data.chord;
                assert_eq!(
                    decided_ok(cut.tangent_dot_sign(circle, chord, &policy)),
                    dot
                );
                assert_eq!(
                    decided_ok(cut.tangent_dot_sign(circle, &chord.reversed().unwrap(), &policy)),
                    opposite
                );
                for (weight, expected) in [
                    (cancel - 1, opposite),
                    (cancel, RealSign::Zero),
                    (cancel + 1, dot),
                ] {
                    assert_eq!(
                        decided_ok(map.retained_tangent_cross_dot_linear_combination_sign(
                            contact,
                            &Real::from(4),
                            &Real::from(weight),
                            &policy,
                        )),
                        expected
                    );
                }
            }
        }
    }
}

/// Compare both radical sheets against the upper unit circle.
#[test]
fn oblique_secant_tangent_signs() {
    check_secant(false);
}

/// Preserve the selector for the pair contact at the origin under both cuts.
#[test]
fn pair_radial_secant_tangent_signs() {
    check_secant(true);
}

/// A double root contributes zero cross but still has a directed tangent.
/// Replay must carry the original observation through denial and retry.
#[test]
fn double_root_tangent_replay() {
    let policy = CurveContext::APPROXIMATE_512;
    for pair in [false, true] {
        let contacts = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            policy.observe_approximate_512();
            cuts(pair, false, Real::one(), &policy)
        })
        .into_unverified();
        let [cut] = contacts.as_slice() else {
            panic!("expected a unique tangency")
        };
        let CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) = &cut.point else {
            panic!("expected an interior tangent contact")
        };
        let (map, contact) = point.map_contact();
        assert_eq!(contact.tangent_cross_sign, RealSign::Zero);
        assert_eq!(
            qualified_replay(|| map.retained_tangent_cross_dot_linear_combination_sign(
                contact,
                &Real::from(7),
                &Real::one(),
                &policy,
            )),
            if pair {
                RealSign::Positive
            } else {
                RealSign::Negative
            }
        );
    }
}

/// The magnitude comparison squares 2^40. Observe the refusal inside
/// the scope as well as the outer work receipt, then retry the same query.
fn check_magnitude_limit(query: impl Fn() -> CurveResult<Classification<RealSign>>) {
    use hypersolve::work_budget::{WorkKind, with_coefficient_bit_limit};

    let denied = with_coefficient_bit_limit(64, || {
        let result = query();
        assert!(
            matches!(
                result,
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ),
            "{result:?}"
        );
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::CoefficientGrowth
    );
    assert_eq!(decided_ok(query()), RealSign::Negative);
}

/// The two unit centers have squared separation 2-6/sqrt(10).
/// Their discriminant s(4-s) is 2/5, so 1 - 2^40 sqrt(2/5) is negative.
#[test]
fn pair_magnitude_limit() {
    let policy = CurveContext::STRICT;
    let contacts = cuts(true, false, r!(4 / 5), &policy);
    let CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) = &contacts[0].point else {
        panic!("expected the first interior cut")
    };
    let (map, _) = point.map_contact();
    let system = map.selected_radial_system().unwrap();
    assert_ne!(system.pair_branch, 0);
    let constant =
        |value| DenseTensorPolynomial::try_new(vec![1; 4], vec![Real::from(value)]).unwrap();
    let expression = SquareRootExpression {
        rational: constant(1),
        radical: constant(-i64::from(system.pair_branch) * (1_i64 << 40)),
    };
    check_magnitude_limit(|| {
        selected_radial_chord_pair_expression_sign(system, &expression, &policy)
    });
}

/// The exit branch has positive radical. Its direction length is below
/// three and its center denominator below one, so the scaled radical
/// cannot outweigh the negative constant.
#[test]
fn chord_magnitude_limit() {
    let policy = CurveContext::STRICT;
    let contacts = cuts(true, false, r!(4 / 5), &policy);
    let CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) = &contacts[1].point else {
        panic!("expected the second interior cut")
    };
    let (map, contact) = point.map_contact();
    assert_eq!(contact.branch, 1);
    let constant = |value: i64| {
        SquareRootExpression::from_rational(
            DenseTensorPolynomial::try_new(vec![1; 4], vec![Real::from(value)]).unwrap(),
        )
        .unwrap()
    };
    let expression = NestedChordExpression {
        retained: constant(-(1_i64 << 40)),
        candidate: constant(1),
    };
    check_magnitude_limit(|| map.selected_radial_nested_sign(&expression, contact.branch, &policy));
}

/// The upper unit semicircle starts upward and ends downward. Its diameter
/// runs left. Neither incidence nor a retained direction can discharge a
/// refused comparison, even when the source and target are identical.
#[test]
fn diameter_tangent_refusal_and_retry() {
    use crate::test_support::after_denial;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let arc = BezierAlgebraicCuspSemicircleFragment2::full(
            synthetic_independent_unit_cusp_semicircle(&policy),
            &policy,
        )
        .unwrap();
        let point = |start| decided_ok(arc.endpoint_point_evidence(start, &policy)).unwrap();
        let diameter = decided_ok(BezierAlgebraicChord2::try_new(
            point(true),
            point(false),
            &policy,
        ));
        for (start, sign) in [(true, RealSign::Positive), (false, RealSign::Negative)] {
            let cross =
                || arc.endpoint_tangent_cross_algebraic_chord(start, &diameter, true, &policy);
            let replay = || {
                arc.endpoint_tangent_cross_algebraic_chord_from_source(
                    &arc, start, &diameter, true, &policy,
                )
            };
            #[cfg(feature = "dispatch-trace")]
            let recording = {
                hyperreal::dispatch_trace::reset();
                hyperreal::dispatch_trace::recording_scope()
            };
            assert_eq!(decided_ok(cross()), sign);
            assert_eq!(decided_ok(replay()), sign);
            #[cfg(feature = "dispatch-trace")]
            {
                drop(recording);
                let trace = hyperreal::dispatch_trace::take_trace();
                for path in ["endpoint-tangent-direction", "authored-two-endpoint-secant"] {
                    assert_eq!(
                        trace.path_count("hypercurve", "selected-circle-chord-tangent", path),
                        1,
                        "{path}"
                    );
                }
            }
            after_denial(|| {
                for result in [cross(), replay()] {
                    assert_eq!(
                        result.unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                }
            });
            assert_eq!(decided_ok(cross()), sign);
            assert_eq!(decided_ok(replay()), sign);
        }
    }
}

/// At the right endpoint of the upper unit half, a vertical chord points
/// along the tangent. Reversing the chord negates the dot sign.
#[test]
fn vertical_tangent_refusal_and_retry() {
    use crate::test_support::after_denial;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let arc = BezierAlgebraicCuspSemicircleFragment2::full(
            synthetic_independent_unit_cusp_semicircle(&policy),
            &policy,
        )
        .unwrap();
        let up = decided_ok(BezierAlgebraicChord2::try_new(
            pt!(1, 0).into(),
            pt!(1, 2).into(),
            &policy,
        ));
        for (chord, sign) in [
            (up.clone(), RealSign::Positive),
            (up.reversed().unwrap(), RealSign::Negative),
        ] {
            let dot = || arc.endpoint_tangent_dot_algebraic_chord(true, &chord, &policy);
            let replay = || {
                arc.endpoint_tangent_dot_algebraic_chord_from_source(&arc, true, &chord, &policy)
            };
            assert_eq!(decided_ok(dot()), sign);
            assert_eq!(decided_ok(replay()), sign);
            after_denial(|| {
                for result in [dot(), replay()] {
                    assert_eq!(
                        result.unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                }
            });
            assert_eq!(decided_ok(dot()), sign);
            assert_eq!(decided_ok(replay()), sign);
        }
    }
}

/// A tangent at (1,0) meets the unit half only there. Neither a
/// refused comparison nor a missing contact is a proof of isolation.
#[test]
fn sole_chord_endpoint_refusal_and_retry() {
    use crate::test_support::after_denial;
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let arc = BezierAlgebraicCuspSemicircleFragment2::full(
            synthetic_independent_unit_cusp_semicircle(&policy),
            &policy,
        )
        .unwrap();
        let point = decided_ok(arc.endpoint_point_evidence(true, &policy)).unwrap();
        let chord = decided_ok(BezierAlgebraicChord2::try_new(
            point,
            pt!(1, 2).into(),
            &policy,
        ));
        let isolated = || arc.certified_adjacent_chord_is_endpoint_only(&chord, true, &policy);
        let contact = || arc.certified_chord_endpoint_contact(&chord, &policy);
        after_denial(|| {
            assert_eq!(
                isolated().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert!(matches!(
                contact().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert!(decided_ok(isolated()));
        let point = decided_ok(contact()).unwrap();
        assert_eq!(point.tangent_cross_sign, RealSign::Zero);
        assert_eq!(point.chord_parameter.endpoint_of(&chord), Some(false));
        crate::test_support::assert_same_point(&point.point, &pt!(1, 0).into(), &policy);
    }
}

/// A diameter authored under a qualified policy still determines both
/// secant signs. The source shortcut must consume its qualification.
#[test]
fn diameter_secant_replays_chord_qualification() {
    let policy = CurveContext::APPROXIMATE_512;
    let arc = BezierAlgebraicCuspSemicircleFragment2::full(
        synthetic_independent_unit_cusp_semicircle(&policy),
        &policy,
    )
    .unwrap();
    let point = |start| decided_ok(arc.endpoint_point_evidence(start, &policy)).unwrap();
    let diameter = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
        policy.observe_approximate_512();
        decided_ok(BezierAlgebraicChord2::try_new(
            point(true),
            point(false),
            &policy,
        ))
    })
    .into_unverified();
    for (start, sign) in [(true, RealSign::Positive), (false, RealSign::Negative)] {
        let cross = || {
            arc.endpoint_tangent_cross_algebraic_chord_from_source(
                &arc, start, &diameter, true, &policy,
            )
        };
        assert_eq!(crate::test_support::qualified_replay(cross), sign);
    }
}

/// At (1,0) the upper unit arc points up. Both the inward radius and
/// the outward continuation have one shared endpoint, yet their cross
/// signs differ. Positive concentric radii preserve those signs.
#[test]
fn radial_adjacency_preserves_concentric_cross_signs() {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let arc = BezierAlgebraicCuspSemicircleFragment2::full(
            synthetic_independent_unit_cusp_semicircle(&policy),
            &policy,
        )
        .unwrap();
        let offset = decided_ok(arc.offset_left(&r!(1 / 2), &policy)).unwrap();
        let point = decided_ok(arc.endpoint_point_evidence(true, &policy)).unwrap();
        for (end, sign) in [
            (pt!(0, 0), RealSign::Positive),
            (pt!(2, 0), RealSign::Negative),
        ] {
            let chord = decided_ok(BezierAlgebraicChord2::try_new(
                point.clone(),
                end.into(),
                &policy,
            ));
            assert!(decided_ok(arc.certified_adjacent_chord_is_endpoint_only(
                &chord, true, &policy
            )));
            assert_eq!(
                decided_ok(
                    arc.endpoint_tangent_cross_algebraic_chord(true, &chord, false, &policy)
                ),
                sign
            );
            let replay = || {
                offset.endpoint_tangent_cross_algebraic_chord_from_source(
                    &arc, true, &chord, false, &policy,
                )
            };
            assert!(!decided_ok(
                arc.certified_adjacent_chord_tangency(&chord, true, &policy)
            ));
            #[cfg(feature = "dispatch-trace")]
            let recording = {
                hyperreal::dispatch_trace::reset();
                hyperreal::dispatch_trace::recording_scope()
            };
            assert_eq!(decided_ok(replay()), sign);
            #[cfg(feature = "dispatch-trace")]
            {
                drop(recording);
                assert_eq!(
                    hyperreal::dispatch_trace::take_trace().path_count(
                        "hypercurve",
                        "selected-circle-chord-tangent",
                        "concentric-authored-adjacency"
                    ),
                    0
                );
            }
        }
    }
}

/// A retained fillet bit can settle adjacency only after the selected
/// arc and the neighboring chord have both supplied their qualifications.
#[test]
fn authored_tangent_replays_each_operand_qualification() {
    let policy = CurveContext::APPROXIMATE_512;
    for qualify_arc in [true, false] {
        let arc = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            let circle = synthetic_independent_unit_cusp_semicircle(&policy);
            if qualify_arc {
                policy.observe_approximate_512();
            }
            BezierAlgebraicCuspSemicircleFragment2::full(circle, &policy)
                .unwrap()
                .with_certified_tangent_endpoints()
                .unwrap()
        })
        .into_unverified();
        let chord = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
            if !qualify_arc {
                policy.observe_approximate_512();
            }
            decided_ok(BezierAlgebraicChord2::try_new(
                pt!(1, -1).into(),
                pt!(1, 0).into(),
                &policy,
            ))
        })
        .into_unverified();
        assert!(crate::test_support::qualified_replay(|| {
            arc.retained_authored_chord_tangency(&chord, true, &policy)
        }));
    }
}
