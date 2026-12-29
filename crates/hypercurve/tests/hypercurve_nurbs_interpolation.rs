//! Exact NURBS interpolation, parameter selection, and policy-sensitive knot operations.

mod support;
use hypercurve::{NurbsCurve2, Point2, PredicatePolicy, RationalBezier2, Real};
use proptest::prelude::*;

/// Embed a small signed integer as an exact real coefficient.
fn r(value: i32) -> Real {
    value.into()
}

/// Form a rational fixture parameter. A zero denominator fails the fixture.
fn q(numerator: i32, denominator: i32) -> Real {
    (r(numerator) / r(denominator)).unwrap()
}

/// Construct an affine sample point from integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(r(x), r(y))
}

/// At a symbolic left endpoint, only terminal equality can reject knot removal as
/// invalid. A clone replaying that rejection must report the same consumed terminal.
#[test]
fn cached_knot_removal_error_preserves_its_terminal_receipt() {
    use hypercurve::{
        CurveCertainty, CurveError, CurveFamily2, CurveOperation2, ExactCurveError,
        UncertaintyReason, evaluate_under,
    };
    let knot = support::terminally_unresolved_zero();
    for strict_first in [false, true] {
        let line =
            NurbsCurve2::interpolate_global(1, vec![p(0, 0), p(1, 0)], vec![r(0), r(1)]).unwrap();
        let strict = || {
            let result = evaluate_under(PredicatePolicy::STRICT, || line.remove_knot(knot.clone()));
            assert!(
                matches!(result.certified(), Some(Err(ExactCurveError::Blocked(b)))
                if b.operation() == CurveOperation2::KnotRemoval && b.reason() == UncertaintyReason::Ordering)
            );
        };
        if strict_first {
            strict();
        }
        for source in [&line, &line.clone()] {
            let result = evaluate_under(PredicatePolicy::APPROXIMATE_512, || {
                source.remove_knot(knot.clone())
            });
            assert!(matches!(
                result.as_unverified(),
                Err(ExactCurveError::Invalid {
                    operation: CurveOperation2::KnotRemoval,
                    family: Some(CurveFamily2::Nurbs),
                    cause: CurveError::InvalidCurveParameter,
                })
            ));
            assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
        }
        strict();
    }
}

#[test]
/// Interpolate three collinear points with transcendental abscissas and certify each coordinate at its authored parameter.
fn symbolic_interpolation_solve_and_replay_are_strictly_affine_exact() {
    let pi = Real::pi();
    let e = Real::e();
    let points = vec![
        Point2::new(pi.clone(), r(0)),
        Point2::new(e.clone(), r(0)),
        Point2::new(pi + e, r(0)),
    ];
    let parameters = vec![r(0), q(1, 2), r(1)];

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let interpolated = crate::support::under(&policy, || {
            NurbsCurve2::interpolate_global(2, points.clone(), parameters.clone())
        })
        .expect("the symbolic affine solve and authored-point replay must stay exact");
        assert_eq!(
            interpolated.certainty,
            hypercurve::CurveCertainty::Certified
        );
        for (parameter, expected) in parameters.iter().zip(&points) {
            let actual = interpolated.value.point_at(parameter).unwrap();
            for (actual, expected) in [(actual.x(), expected.x()), (actual.y(), expected.y())] {
                assert!(matches!(
                    hyperlimit::compare_reals(
                        actual,
                        expected,
                        hyperlimit::PredicatePolicy::STRICT,
                    ),
                    hyperlimit::PredicateOutcome::Decided {
                        value: std::cmp::Ordering::Equal,
                        ..
                    }
                ));
            }
        }
    }
}

#[test]
/// Require a strict ordering blocker for the symbolic endpoint and preserve both the terminal receipt and original knots on fallback.
fn explicit_interpolation_obeys_terminal_policy_and_retains_symbolic_domain() {
    let undecidable_zero = support::terminally_unresolved_zero();
    let symbolic_end = r(1) + undecidable_zero;
    let points = vec![p(0, 0), p(2, 0)];
    let parameters = vec![r(0), r(1)];
    let weights = vec![Real::one(), Real::one()];
    let knots = vec![r(0), r(0), symbolic_end.clone(), symbolic_end.clone()];

    assert!(matches!(
        crate::support::under(&PredicatePolicy::STRICT, || NurbsCurve2::interpolate_with_parameters_and_knots(
            1,
            points.clone(),
            parameters.clone(),
            weights.clone(),
            knots.clone())),
        Err(hypercurve::ExactCurveError::Blocked(blocker))
            if blocker.operation() == hypercurve::CurveOperation2::Interpolation
                && blocker.reason() == hypercurve::UncertaintyReason::Ordering
    ));

    let interpolation = crate::support::under(&PredicatePolicy::APPROXIMATE_512, || {
        NurbsCurve2::interpolate_with_parameters_and_knots(
            1,
            points,
            parameters,
            weights,
            knots.clone(),
        )
    })
    .expect("the terminal policy must validate the symbolic interpolation endpoint");
    assert_eq!(
        interpolation.certainty,
        hypercurve::CurveCertainty::Approximate512Consumed
    );
    assert_eq!(interpolation.value.knots(), knots);
    assert_eq!(interpolation.value.parameter_domain().1, &symbolic_end);
}

#[test]
/// On a line with successive chord lengths 1, 4 and 9, check interpolation at cumulative normalized lengths and square roots.
fn chord_length_and_centripetal_interpolation_retain_exact_parameters() {
    let points = vec![p(0, 0), p(1, 0), p(5, 0), p(14, 0)];
    let chord = NurbsCurve2::interpolate_chord_length(2, points.clone()).unwrap();
    let chord_parameters = [r(0), q(1, 14), q(5, 14), r(1)];
    for (parameter, point) in chord_parameters.iter().zip(&points) {
        assert_eq!(
            crate::support::under(&PredicatePolicy::STRICT, || chord.point_at(parameter))
                .unwrap()
                .into_value(),
            point.clone()
        );
    }

    let centripetal = NurbsCurve2::interpolate_centripetal(2, points.clone()).unwrap();
    let centripetal_parameters = [r(0), q(1, 6), q(1, 2), r(1)];
    for (parameter, point) in centripetal_parameters.iter().zip(points) {
        assert_eq!(
            crate::support::under(&PredicatePolicy::STRICT, || centripetal.point_at(parameter))
                .unwrap()
                .into_value(),
            point
        );
    }
}
#[test]
/// Recover a rational quadratic with weights 1, 2, 1 from three evaluations and the original clamped knot vector.
fn fixed_weight_rational_nurbs_interpolation_recovers_exact_control_net() {
    let controls = vec![p(0, 0), p(2, 4), p(4, 0)];
    let weights = vec![r(1), r(2), r(1)];
    let source_curve = RationalBezier2::try_new(controls.clone(), weights.clone()).unwrap();
    let parameters = vec![r(0), q(1, 2), r(1)];
    let data_points = parameters
        .iter()
        .map(|parameter| source_curve.point_at(parameter).unwrap())
        .collect::<Vec<_>>();
    let interpolation = NurbsCurve2::interpolate_with_parameters_and_knots(
        2,
        data_points.clone(),
        parameters.clone(),
        weights.clone(),
        vec![r(0), r(0), r(0), r(1), r(1), r(1)],
    )
    .unwrap();

    assert_eq!(
        interpolation.affine_control_points().unwrap().unwrap(),
        controls
    );
    assert!(interpolation.weights().eq(&weights));
    for (parameter, point) in parameters.iter().zip(data_points) {
        assert_eq!(
            crate::support::under(&PredicatePolicy::STRICT, || interpolation
                .point_at(parameter))
            .unwrap()
            .into_value(),
            point
        );
    }
}

#[test]
/// Check the averaged internal knots and parameterized point replay for five samples on a nonuniform domain.
fn nonuniform_global_interpolation_derives_averaged_knots_and_replays_every_point() {
    let parameters = vec![r(2), r(3), r(5), r(8), r(12)];
    let points = vec![p(0, 0), p(1, 3), p(4, 2), p(7, 5), p(9, 0)];
    let interpolation =
        NurbsCurve2::interpolate_global(2, points.clone(), parameters.clone()).unwrap();

    assert_eq!(
        interpolation.knots(),
        &[r(2), r(2), r(2), r(4), q(13, 2), r(12), r(12), r(12)]
    );
    for (parameter, point) in parameters.iter().zip(points) {
        assert_eq!(
            crate::support::under(&PredicatePolicy::STRICT, || interpolation
                .point_at(parameter))
            .unwrap()
            .into_value(),
            point
        );
    }
}
proptest! {
    #![proptest_config(ProptestConfig::with_cases(32))]

    #[test]
    /// Generate small integer cubic control nets and recover each one from four samples at thirds, with all weights one.
    fn generated_uniform_cubic_interpolation_recovers_exact_polynomial_controls(
        coordinates in prop::collection::vec(-8_i32..=8, 8)
    ) {
        let controls = coordinates
            .as_chunks::<2>()
            .0
            .iter()
            .map(|coordinate| p(coordinate[0], coordinate[1]))
            .collect::<Vec<_>>();
        let source_curve = RationalBezier2::try_new(controls.clone(), vec![r(1); 4]).unwrap();
        let parameters = [r(0), q(1, 3), q(2, 3), r(1)];
        let data_points = parameters
            .iter()
            .map(|parameter| {
                crate::support::under_value(&PredicatePolicy::STRICT, || source_curve
                    .point_at(parameter))
                    .unwrap()
            })
            .collect::<Vec<_>>();

        let interpolation = crate::support::under(&PredicatePolicy::STRICT, || NurbsCurve2::interpolate_uniform(
            3,
            data_points))
        .unwrap()
        .into_value();

        prop_assert_eq!(interpolation.affine_control_points().unwrap().unwrap(), controls.as_slice());
        prop_assert!(interpolation.weights().eq(&[r(1), r(1), r(1), r(1)]));
    }
}

/// Every interpolation entry point must expose a prior work denial on the operation
/// itself, including a uniform fit whose collocation matrix is already retained.
#[test]
fn interpolation_checks_denied_work_and_allows_exact_retry() {
    use hypercurve::{CurveFamily2, CurveOperation2, ExactCurveError, UncertaintyReason};
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let points = || vec![p(0, 0), p(2, 0)];
    let fits = || {
        [
            NurbsCurve2::interpolate_uniform(1, points()),
            NurbsCurve2::interpolate_global(1, points(), vec![r(0), r(1)]),
            NurbsCurve2::interpolate_chord_length(1, points()),
            NurbsCurve2::interpolate_centripetal(1, points()),
            NurbsCurve2::interpolate_with_parameters_and_knots(
                1,
                points(),
                vec![r(0), r(1)],
                vec![r(1); 2],
                vec![r(0), r(0), r(1), r(1)],
            ),
        ]
    };
    NurbsCurve2::interpolate_uniform(1, points()).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            for fit in hypercurve::evaluate_under(policy, fits)
                .certified()
                .unwrap()
            {
                assert!(
                    matches!(fit, Err(ExactCurveError::Blocked(b))
                    if b.reason() == UncertaintyReason::BudgetExhausted
                    && b.operation() == CurveOperation2::Interpolation
                    && b.family() == Some(CurveFamily2::Nurbs)),
                    "{fit:?}"
                );
            }
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        for fit in with_budget(WorkBudget::ZERO, || {
            hypercurve::evaluate_under(policy, fits)
        })
        .result
        .unwrap()
        .certified()
        .unwrap()
        {
            assert_eq!(fit.unwrap().point_at(&q(1, 2)).unwrap(), p(1, 0));
        }
    }
}

/// Collocation at a full interior knot selects the right span. The independent
/// left and right lines have different limits there, requiring an explicit side.
#[test]
fn explicit_interpolation_selects_the_right_row_at_a_jump() {
    use hypercurve::{CurveParameterSide2, ExactCurveError, UncertaintyReason};
    let curve = NurbsCurve2::interpolate_with_parameters_and_knots(
        1,
        vec![p(0, 0), p(1, 0), p(0, 3), p(2, 3)],
        vec![r(0), q(1, 2), r(1), r(2)],
        vec![r(1); 4],
        vec![r(0), r(0), r(1), r(1), r(2), r(2)],
    )
    .unwrap();
    assert_eq!(
        curve
            .point_at_side(&r(1), CurveParameterSide2::Left)
            .unwrap(),
        p(2, 0)
    );
    assert_eq!(
        curve
            .point_at_side(&r(1), CurveParameterSide2::Right)
            .unwrap(),
        p(0, 3)
    );
    assert!(
        matches!(curve.point_at(&r(1)), Err(ExactCurveError::Blocked(b)) if b.reason()==UncertaintyReason::Boundary)
    );
    assert_eq!(curve.point_at(&q(3, 2)).unwrap(), p(1, 3));
}
