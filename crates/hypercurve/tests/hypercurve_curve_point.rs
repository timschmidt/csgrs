//! Selected point identity, derivative evidence on authored and generated charts, and predicate certainty.

mod support;
use std::cmp::Ordering;

use hypercurve::{
    Axis2, BezierAlgebraicParameter2, BezierParameterInterval, BezierParameterPolynomial,
    Classification, CurveCertainty, CurvePoint2, Point2, PredicatePolicy, RationalBezier2, Real,
};

use crate::support::decided;

/// Require both a certified predicate receipt and a decided point-query result.
fn certified<T: std::fmt::Debug>(outcome: crate::support::Outcome<Classification<T>>) -> T {
    assert_eq!(outcome.certainty, CurveCertainty::Certified);
    decided(outcome.value)
}

/// Select the same point on a horizontal segment using independent quintic roots in opposite parameter directions.
fn selected_point(reversed: bool) -> CurvePoint2 {
    let policy = PredicatePolicy::STRICT;
    // alpha^5 + alpha = 1 has one root in (0, 1). The second chart
    // independently selects u = 1 - alpha from (1 - u)^5 - u = 0.
    let coefficients: &[i32] = if reversed {
        &[1, -6, 10, -10, 5, -1]
    } else {
        &[-1, 1, 0, 0, 0, 1]
    };
    let polynomial = decided(
        crate::support::under_classified_result(&policy, || {
            BezierParameterPolynomial::try_new_power_basis(
                coefficients.iter().copied().map(Real::from).collect(),
            )
        })
        .unwrap(),
    );
    let interval = decided(
        crate::support::under_classified_result(&policy, || {
            BezierParameterInterval::try_new(Real::zero(), Real::one())
        })
        .unwrap(),
    );
    let parameter = decided(
        crate::support::under_classified_result(&policy, || {
            BezierAlgebraicParameter2::try_isolate(polynomial, interval)
        })
        .unwrap(),
    );
    let mut controls = vec![
        Point2::new(Real::zero(), Real::pi()),
        Point2::new(Real::one(), Real::pi()),
    ];
    if reversed {
        controls.reverse();
    }
    let curve = RationalBezier2::try_new(controls, vec![Real::one(); 2]).unwrap();
    crate::support::under(&policy, || {
        hypercurve::Curve2::try_from(curve)
            .unwrap()
            .point_at(&hypercurve::CurveParameter2::from(
                hypercurve::BezierParameter2::Algebraic(parameter.clone()),
            ))
    })
    .unwrap()
    .into_value()
}

#[test]
/// Check incidence, coordinate order and bounds for the two selected charts while their scalar coordinates remain deferred.
fn independent_selected_charts_share_the_general_point_queries() {
    let first = selected_point(false);
    let second = selected_point(true);
    assert!(first.coordinates().is_none());
    assert!(second.coordinates().is_none());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        assert!(certified(crate::support::under_outcome_classification(
            &policy,
            || first.coincides_with(&second)
        )));
        assert_eq!(
            certified(
                crate::support::under_outcome_classified(&policy, || first
                    .compare_coordinate(&second, Axis2::X))
                .unwrap()
            ),
            Ordering::Equal,
        );
        let at_height = CurvePoint2::from(Point2::new(Real::zero(), Real::pi()));
        assert_eq!(
            certified(
                crate::support::under_outcome_classified(&policy, || first
                    .compare_coordinate(&at_height, Axis2::Y))
                .unwrap()
            ),
            Ordering::Equal,
        );
        assert_eq!(
            certified(
                crate::support::under_outcome_classified(&policy, || first
                    .compare_coordinate(&at_height, Axis2::X))
                .unwrap()
            ),
            Ordering::Greater,
        );
        let bounds = certified(crate::support::under_outcome_classification(
            &policy,
            || first.bounds(),
        ));
        assert_eq!(bounds.min().y(), &Real::pi());
        assert_eq!(bounds.max().y(), &Real::pi());
    }
    // Queries keep the selected parameter representation available for reuse.
    assert!(first.coordinates().is_none());
    assert!(certified(crate::support::under_outcome_classification(
        &PredicatePolicy::STRICT,
        || first.coincides_with(&first.clone())
    )));
}

#[test]
/// Check represented transcendental coordinates, then exercise undecided and terminal equality on a separate symbolic point.
fn coordinate_view_accepts_arbitrary_exact_reals_and_preserves_certainty() {
    let coordinates = Point2::new(Real::pi(), Real::e());
    let point = CurvePoint2::from(coordinates.clone());
    assert_eq!(point.coordinates(), Some(&coordinates));
    let bounds = certified(crate::support::under_outcome_classification(
        &PredicatePolicy::APPROXIMATE_512,
        || point.bounds(),
    ));
    assert_eq!(bounds.min(), &coordinates);
    assert_eq!(bounds.max(), &coordinates);
    assert!(certified(crate::support::under_outcome_classification(
        &PredicatePolicy::APPROXIMATE_512,
        || point.coincides_with(&point.clone())
    )));

    let origin = CurvePoint2::from(Point2::new(Real::zero(), Real::zero()));
    let unresolved = CurvePoint2::from(Point2::new(
        support::terminally_unresolved_zero(),
        Real::zero(),
    ));
    let strict = crate::support::under_outcome_classification(&PredicatePolicy::STRICT, || {
        origin.coincides_with(&unresolved)
    });
    assert_eq!(strict.certainty, CurveCertainty::Certified);
    assert!(matches!(strict.value, Classification::Uncertain(_)));
    let approximate =
        crate::support::under_outcome_classification(&PredicatePolicy::APPROXIMATE_512, || {
            origin.coincides_with(&unresolved)
        });
    assert_eq!(
        approximate.certainty,
        CurveCertainty::Approximate512Consumed
    );
    assert_eq!(approximate.value, Classification::Decided(true));
    assert!(matches!(
        crate::support::under_outcome_classification(&PredicatePolicy::STRICT, || origin
            .coincides_with(&unresolved))
        .value,
        Classification::Uncertain(_),
    ));
}

/// Compare the origin to an independently written zero. Only the terminal predicate
/// decides this equality on the current proof frontier.
fn terminal_point_equality() -> bool {
    let origin = CurvePoint2::from(Point2::from_values(0, 0));
    let other = CurvePoint2::from(Point2::new(
        support::terminally_unresolved_zero(),
        Real::zero(),
    ));
    origin.coincides_with(&other).unwrap()
}

/// An explicit nested policy can consume a terminal inside a strict callback.
#[test]
fn strict_callback_keeps_nested_terminal_receipt() {
    let result = hypercurve::evaluate_under(PredicatePolicy::STRICT, || {
        hypercurve::provisional(terminal_point_equality).into_unverified()
    });
    assert!(*result.as_unverified());
    assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(result.certified(), None);
    let clean = hypercurve::evaluate_under(PredicatePolicy::STRICT, || 17);
    assert_eq!(clean.certified(), Some(17));
}

/// Mapping observes new predicates and retains the input’s qualification when the
/// callback only changes representation. Choosing a policy alone permits certification.
#[test]
fn provisional_map_combines_input_and_callback_certainty() {
    let clean = hypercurve::evaluate_under(PredicatePolicy::STRICT, || 17);
    let mapped = clean.map(|n| {
        (
            n,
            hypercurve::provisional(terminal_point_equality).into_unverified(),
        )
    });
    assert_eq!(mapped.as_unverified(), &(17, true));
    assert_eq!(mapped.certainty(), CurveCertainty::Approximate512Consumed);
    assert_eq!(mapped.map(|(n, _)| n).certified(), None);
    let certified = hypercurve::provisional(|| 17).map(|n| n + 1);
    assert_eq!(certified.certified(), Some(18));
}

/// Compare represented and algebraically selected derivatives on a quadratic arch and its signed parallels.
mod generated_derivatives {
    use hypercurve::{
        Axis2, BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
        BezierParameterPolynomial, BezierParameterRange2, Classification, Curve2, CurveParameter2,
        ExactCurveError, Point2, PredicatePolicy, QuadraticBezier2, Real, UncertaintyReason,
    };

    use crate::support::decided;

    /// Form a rational parameter from signed integers with a nonzero denominator.
    fn q(numerator: i32, denominator: i32) -> Real {
        (Real::from(numerator) / Real::from(denominator)).unwrap()
    }

    /// The root of `a t^2 - 1` in `[lower, upper]`.
    fn inverse_root(a: i32, lower: Real, upper: Real, policy: &PredicatePolicy) -> CurveParameter2 {
        let polynomial = decided(
            crate::support::under_classified_result(policy, || {
                BezierParameterPolynomial::try_new_power_basis(vec![
                    Real::from(-1),
                    Real::zero(),
                    Real::from(a),
                ])
            })
            .unwrap(),
        );
        let interval = decided(
            crate::support::under_classified_result(policy, || {
                BezierParameterInterval::try_new(lower, upper)
            })
            .unwrap(),
        );
        CurveParameter2::from(BezierParameter2::Algebraic(decided(
            crate::support::under_classified_result(policy, || {
                BezierAlgebraicParameter2::try_isolate(polynomial, interval)
            })
            .unwrap(),
        )))
    }

    /// Return the polynomial arch with derivative (2, 4 − 8t) on the unit chart.
    fn arch() -> QuadraticBezier2 {
        QuadraticBezier2::new(
            Point2::new(Real::zero(), Real::zero()),
            Point2::new(Real::one(), Real::from(2)),
            Point2::new(Real::from(2), Real::zero()),
        )
    }

    #[test]
    /// At one third, both the retained zero parallel and its source must expose the exact derivative (2, 4/3).
    fn zero_distance_generated_parallel_matches_its_source_derivative() {
        let policy = PredicatePolicy::STRICT;
        let unit = decided(
            crate::support::under_classified_result(&policy, || {
                BezierParameterRange2::try_new(
                    BezierParameter2::Exact(Real::zero()),
                    BezierParameter2::Exact(Real::one()),
                )
            })
            .unwrap(),
        );
        let generated = crate::support::under(&policy, || {
            Curve2::try_analytic_parallel(arch().parallel_left(Real::zero()).unwrap(), unit)
        })
        .unwrap()
        .into_value();
        assert!(generated.geometry().is_none());
        let parameter = CurveParameter2::from(q(1, 3));
        let expected = crate::support::under(&policy, || {
            Curve2::try_from(arch()).unwrap().derivative_at(&parameter)
        })
        .unwrap()
        .value;
        let actual = crate::support::under(&policy, || generated.derivative_at(&parameter))
            .unwrap()
            .value;
        let dx = Real::from(2);
        let dy = q(4, 3);
        for derivative in [expected, actual] {
            assert_eq!(derivative.represented_coordinates(), Some((&dx, &dy)));
        }
    }

    #[test]
    /// A cut at the positive inverse square root of two retains the source chart and derivative signs at the inverse square root of three.
    fn retained_bezier_pieces_evaluate_selected_derivatives() {
        let policy = PredicatePolicy::STRICT;
        let curve = Curve2::try_from(arch()).unwrap();
        // Split at 1/sqrt(2); the left piece keeps the source chart [0, 1/sqrt(2)].
        let cut = inverse_root(2, q(1, 2), q(3, 4), &policy);
        let (left, _) = crate::support::under(&policy, || curve.split_at(cut))
            .unwrap()
            .into_value();
        assert!(left.geometry().is_none());
        // 1/sqrt(3) lies inside the left piece; y' = 4 - 8t < 0 there, x' = 2.
        let inside = inverse_root(3, q(1, 2), q(2, 3), &policy);
        for derivative in [
            crate::support::under(&policy, || left.derivative_at(&inside))
                .unwrap()
                .value,
            crate::support::under(&policy, || curve.derivative_at(&inside))
                .unwrap()
                .value,
        ] {
            assert!(derivative.represented_coordinates().is_none());
            assert_eq!(
                crate::support::under_classified_result(&policy, || derivative
                    .coordinate_sign(Axis2::X))
                .unwrap(),
                Classification::Decided(hyperreal::RealSign::Positive)
            );
            assert_eq!(
                crate::support::under_classified_result(&policy, || derivative
                    .coordinate_sign(Axis2::Y))
                .unwrap(),
                Classification::Decided(hyperreal::RealSign::Negative)
            );
        }
    }

    /// Admit a signed parallel over the supplied endpoint selections in the arch’s original chart.
    fn arch_parallel(
        distance: Real,
        start: BezierParameter2,
        end: BezierParameter2,
        policy: &PredicatePolicy,
    ) -> Curve2 {
        let range = decided(
            crate::support::under_classified_result(policy, || {
                BezierParameterRange2::try_new(start, end)
            })
            .unwrap(),
        );
        crate::support::under(policy, || {
            Curve2::try_analytic_parallel(arch().parallel_left(distance).unwrap(), range)
        })
        .unwrap()
        .into_value()
    }

    /// Require decided x and y signs for the selected derivative under the requested policy.
    fn signs(
        derivative: &hypercurve::CurveVector2,
        policy: &PredicatePolicy,
    ) -> (hyperreal::RealSign, hyperreal::RealSign) {
        (
            decided(
                crate::support::under_classified_result(policy, || {
                    derivative.coordinate_sign(Axis2::X)
                })
                .unwrap(),
            ),
            decided(
                crate::support::under_classified_result(policy, || {
                    derivative.coordinate_sign(Axis2::Y)
                })
                .unwrap(),
            ),
        )
    }

    #[test]
    /// Checks traversal on either side of the centre of curvature at a selected cut.
    /// Missing magnitude and nonzero-threshold queries retain their operation and analytic-parallel family.
    fn selected_parallel_derivatives_orient_by_the_exact_speed_ratio() {
        use hyperreal::RealSign::{Negative, Positive};
        // The arch has v = (2, 4 - 8t) and cross(v, a) = -16, so its left
        // parallel at distance d moves along v * (1 + 16 d / |v|^3). At
        // t = 1/sqrt(3), |v|^6 is about 84.2: d = -1 passes the curvature
        // centre and reverses the tangent; d = -1/2 and d = 1 do not.
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let selected = inverse_root(3, q(1, 2), q(2, 3), &policy);
            let nearby = CurveParameter2::from(q(4, 7));
            for (distance, expected) in [
                (Real::one(), (Positive, Negative)),
                (q(-1, 2), (Positive, Negative)),
                (Real::from(-1), (Negative, Positive)),
            ] {
                // [11/20, 2/3] avoids every parallel cusp for these distances.
                let parallel = arch_parallel(
                    distance,
                    BezierParameter2::Exact(q(11, 20)),
                    BezierParameter2::Exact(q(2, 3)),
                    &policy,
                );
                let derivative =
                    crate::support::under(&policy, || parallel.derivative_at(&selected))
                        .unwrap()
                        .value;
                assert!(derivative.represented_coordinates().is_none());
                assert_eq!(signs(&derivative, &policy), expected);
                for (error, operation) in [
                    (
                        derivative.coordinate_image().unwrap_err(),
                        hypercurve::CurveOperation2::Evaluation,
                    ),
                    (
                        derivative
                            .compare_linear_form(&Real::one(), &Real::zero(), &Real::one())
                            .unwrap_err(),
                        hypercurve::CurveOperation2::Classification,
                    ),
                ] {
                    assert_eq!(
                        error.family(),
                        Some(hypercurve::CurveFamily2::AnalyticParallel)
                    );
                    assert_eq!(error.operation(), operation);
                    assert!(
                        matches!(error, hypercurve::ExactCurveError::Blocked(blocker)
                        if blocker.reason() == hypercurve::UncertaintyReason::Unsupported)
                    );
                }
                // An independent represented evaluation nearby agrees.
                let represented =
                    crate::support::under(&policy, || parallel.derivative_at(&nearby))
                        .unwrap()
                        .value;
                assert!(represented.represented_coordinates().is_some());
                assert_eq!(signs(&represented, &policy), expected);
            }
        }
    }

    #[test]
    /// Choose an algebraic cusp as an included span endpoint and require two represented zero derivative coordinates.
    fn selected_parallel_cusps_have_an_exact_zero_derivative() {
        let policy = PredicatePolicy::STRICT;
        // 64 t^2 - 64 t + 14 = 0 gives (4 - 8t)^2 = 2 and |v|^2 = 6, so the
        // speed ratio 1 + 16 d / 6^(3/2) vanishes at d = -3 sqrt(6) / 8.
        let polynomial = decided(
            crate::support::under_classified_result(&policy, || {
                BezierParameterPolynomial::try_new_power_basis(vec![
                    Real::from(14),
                    Real::from(-64),
                    Real::from(64),
                ])
            })
            .unwrap(),
        );
        let interval = decided(
            crate::support::under_classified_result(&policy, || {
                BezierParameterInterval::try_new(q(3, 10), q(7, 20))
            })
            .unwrap(),
        );
        let cusp = BezierParameter2::Algebraic(decided(
            crate::support::under_classified_result(&policy, || {
                BezierAlgebraicParameter2::try_isolate(polynomial, interval)
            })
            .unwrap(),
        ));
        let selected = CurveParameter2::from(cusp.clone());
        let distance =
            Real::zero() - (Real::from(3) * Real::from(6).sqrt().unwrap() / Real::from(8)).unwrap();
        // The parallel may end at its cusp, but not contain it.
        let derivative = crate::support::under(&policy, || {
            arch_parallel(distance, cusp, BezierParameter2::Exact(q(1, 2)), &policy)
                .derivative_at(&selected)
        })
        .unwrap()
        .value;
        let zero = Real::zero();
        assert_eq!(derivative.represented_coordinates(), Some((&zero, &zero)));
    }

    #[test]
    /// A second derivative at this selected parallel point must report the unsupported operation.
    fn selected_parallel_higher_derivatives_report_the_capability_boundary() {
        let policy = PredicatePolicy::STRICT;
        let selected = inverse_root(3, q(1, 2), q(2, 3), &policy);
        assert!(matches!(
            crate::support::under(&policy, || arch_parallel(
                Real::one(),
                BezierParameter2::Exact(Real::zero()),
                BezierParameter2::Exact(Real::one()),
                &policy
            )
            .derivatives_at(&selected, 2)),
            Err(ExactCurveError::Blocked(blocker))
                if blocker.reason() == UncertaintyReason::Unsupported
        ));
    }
}
