//! Shared unit-test helpers.

#[path = "../tests/support/scalars.rs"]
mod scalars;
pub(crate) use scalars::terminally_unresolved_zero;

/// Convert signed integer coordinates directly to an exact point.
pub(crate) fn point(x: i32, y: i32) -> crate::Point2 {
    crate::Point2::from_values(x, y)
}

/// Embed a signed integer exactly in scalar expressions.
pub(crate) fn scalar(value: i32) -> crate::Real {
    value.into()
}

/// Construct an exact signed ratio. A zero denominator fails the fixture.
#[track_caller]
pub(crate) fn ratio(numerator: i64, denominator: i64) -> crate::Real {
    (crate::Real::from(numerator) / crate::Real::from(denominator)).unwrap()
}

/// Require certification before consuming the payload. The caller must still
/// check any classification or optional value carried inside the outcome.
#[track_caller]
pub(crate) fn certified<T>(outcome: crate::CurveOutcome<T>) -> T {
    assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
    outcome.value
}

/// Require a certified positive coincidence decision, including for points
/// defined by different constructions or without materialized coordinates.
#[track_caller]
pub(crate) fn assert_same_point(
    first: &crate::CurvePoint2,
    second: &crate::CurvePoint2,
    policy: &crate::CurveContext,
) {
    assert_eq!(
        certified(first.coincides_with_with_policy(second, policy)),
        crate::Classification::Decided(true)
    );
}

/// Shift the chord origin by (4/5, −3/5) so its unit left offset along
/// direction (3,4) recovers the target as a procedural point.
pub(crate) fn displaced_point(
    point: &crate::Point2,
    policy: &crate::CurveContext,
) -> crate::CurvePoint2 {
    use crate::{Point2, Real};
    let start = Point2::new(point.x() + ratio(4, 5), point.y() - ratio(3, 5));
    let end = Point2::new(start.x() + Real::from(3), start.y() + Real::from(4));
    let chord = decided_ok(crate::BezierAlgebraicChord2::try_new(
        start.into(),
        end.into(),
        policy,
    ));
    let (image, _) = crate::BezierAlgebraicChordParallelPoint2::new_pair(
        chord,
        Real::one(),
        Real::zero(),
        Real::zero(),
        policy,
    );
    image.into()
}

/// The decided value of a test classification. Uncertainty fails the test at
/// the caller, naming its reason.
#[track_caller]
pub(crate) fn decided<T>(classification: crate::Classification<T>) -> T {
    match classification {
        crate::Classification::Decided(value) => value,
        crate::Classification::Uncertain(reason) => panic!("unexpected uncertainty: {reason:?}"),
    }
}

/// Unwrap a successful result and recover its [decided value](fn@decided).
/// An error or an uncertain classification fails the test at the caller.
#[track_caller]
pub(crate) fn decided_ok<T, E: std::fmt::Debug>(result: Result<crate::Classification<T>, E>) -> T {
    match result {
        Ok(classification) => decided(classification),
        Err(error) => panic!("unexpected error: {error:?}"),
    }
}

/// Construct an algebraic parameter under strict predicates. Coefficients
/// run from the constant term upward. The closed interval must isolate a
/// single root. Any invalid input or undecided step fails the fixture.
#[track_caller]
pub(crate) fn strict_parameter(
    coefficients: Vec<crate::Real>,
    start: crate::Real,
    end: crate::Real,
) -> crate::BezierAlgebraicParameter2 {
    let policy = &crate::CurveContext::STRICT;
    let polynomial = decided_ok(
        crate::BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, policy),
    );
    let interval = decided_ok(crate::BezierParameterInterval::try_new_with_policy(
        start, end, policy,
    ));
    decided_ok(crate::BezierAlgebraicParameter2::try_isolate_with_policy(
        polynomial, interval, policy,
    ))
}

/// Use the positive root of 2t² − 1 for point and derivative projections.
/// The isolating interval [1/2, 1] does not fix an exact rational parameter.
pub(crate) fn sqrt_half_parameter() -> crate::BezierAlgebraicParameter2 {
    strict_parameter(vec![r!(-1), r!(0), r!(2)], r!(1 / 2), r!(1))
}

/// A rational cubic with increasing abscissas and weights 1 through 4.
/// Its parameter midpoint is (49/20, 9/4). Use the same authored controls
/// for line contacts, overlaps and reconstruction after multiple cuts.
pub(crate) fn weighted_cubic() -> crate::RationalBezier2 {
    use crate::Point2;
    crate::RationalBezier2::try_new(
        vec![pt!(0, 0), pt!(1, 3), pt!(3, 3), pt!(4, 0)],
        vec![r!(1), r!(2), r!(3), r!(4)],
    )
    .unwrap()
}

/// Deny work explicitly, then check the operation observed that same refusal.
pub(crate) fn after_denial(check: impl FnOnce()) {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

    let refused = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::RootRefinement, 1).unwrap_err();
        check()
    });
    assert_eq!(refused.result.unwrap_err().kind(), WorkKind::RootRefinement);
}

/// Require a qualified decision before and after denied work and a
/// forced strict pass. The strict pass must decline the dependency.
/// Return the retry value for comparison with the geometric oracle.
#[track_caller]
pub(crate) fn qualified_replay<T>(
    query: impl Fn() -> crate::CurveResult<crate::Classification<T>>,
) -> T {
    use crate::{Classification, CurveContext, UncertaintyReason};
    use crate::{CurveCertainty, PredicatePolicy, evaluate_under};

    let run = || {
        let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, &query);
        assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
        decided_ok(outcome.into_unverified())
    };
    run();
    after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    assert!(matches!(
        CurveContext::APPROXIMATE_512.strict_predicate_pass(&query),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
    run()
}

/// Build a polynomial with one row per power of x and ascending powers of y within a row.
pub(crate) fn bivariate(rows: &[&[i32]]) -> hypersolve::BivariatePolynomial {
    hypersolve::BivariatePolynomial::new(
        rows.iter()
            .map(|row| row.iter().copied().map(crate::Real::from).collect())
            .collect(),
    )
}
/// Select the positive cube root of 1/2 over the abscissa 1/2.
pub(crate) fn cube_root_half_point() -> crate::CurvePoint2 {
    crate::CurvePointDefinition2::PolynomialFiber {
        equation: bivariate(&[&[0, 0, 0, 1], &[-1]]),
        parameter: ratio(1, 2).into(),
        root: hypersolve::IsolatedRootInterval {
            lower: 0.into(),
            upper: 1.into(),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap()
}

/// A fresh homogeneous quadratic for (2t, t²) with unit weights.
/// Construction projects only the endpoints, leaving the affine net cold.
pub(crate) fn homogeneous_parabola() -> crate::RationalBezier2 {
    let controls = [(0, 0), (1, 0), (2, 1)]
        .map(|(x, y)| crate::HomogeneousControl2::new(scalar(x), scalar(y), scalar(1)));
    crate::RationalBezier2::from_homogeneous_controls(controls.into()).unwrap()
}
