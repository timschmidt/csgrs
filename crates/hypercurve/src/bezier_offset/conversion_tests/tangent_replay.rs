//! Replay of retained chord directions in turn, projection and contact predicates.

use super::chord_pair_replay::qualified_horizontal;
use super::*;

/// An exact northward chord sharing the eastward chord's terminal point.
fn north() -> BezierAlgebraicChord2 {
    BezierAlgebraicChord2::from_certified_axis_aligned_endpoints(
        pt!(3, 1).into(),
        pt!(3, 4).into(),
        BezierAlgebraicChordAxisDirection2::PositiveY,
        &CurveContext::STRICT,
    )
    .unwrap()
}

/// Swapping east and north reverses the turn but preserves qualification.
#[test]
fn cardinal_cross() {
    let (x, y) = (qualified_horizontal(), north());
    for (a, b, expected) in [(&x, &y, RealSign::Positive), (&y, &x, RealSign::Negative)] {
        assert_eq!(
            qualified_replay(|| a.tangent_cross_sign(b, &CurveContext::APPROXIMATE_512)),
            expected
        );
        assert_eq!(
            a.tangent_cross_sign(b, &CurveContext::STRICT),
            Err(CurveError::IncompatiblePredicatePolicy)
        );
    }
}

/// A vanishing projection still depends on both cardinal directions.
#[test]
fn cardinal_dot() {
    let (x, y) = (qualified_horizontal(), north());
    for (a, b) in [(&x, &y), (&y, &x)] {
        assert_eq!(
            qualified_replay(|| a.tangent_dot_sign(b, &CurveContext::APPROXIMATE_512)),
            RealSign::Zero
        );
        assert_eq!(
            a.tangent_dot_sign(b, &CurveContext::STRICT),
            Err(CurveError::IncompatiblePredicatePolicy)
        );
    }
}

/// Either operand may carry the traversal used by the weighted turn.
#[test]
fn weighted_pair() {
    let (x, y) = (qualified_horizontal(), north());
    for (a, b, expected) in [(&x, &y, RealSign::Negative), (&y, &x, RealSign::Positive)] {
        assert_eq!(
            qualified_replay(|| a.tangent_cross_dot_linear_combination_sign(
                b,
                &Real::from(-2),
                &Real::one(),
                &CurveContext::APPROXIMATE_512
            )),
            expected
        );
    }
}

/// Cancellation at an adjacent endpoint uses the directed legs.
#[test]
fn shared_endpoint() {
    let (x, y) = (qualified_horizontal(), north());
    for (a, b, expected) in [(&x, &y, RealSign::Positive), (&y, &x, RealSign::Negative)] {
        assert_eq!(
            qualified_replay(|| a
                .tangent_cross_sign_with_shared_endpoint(b, &CurveContext::APPROXIMATE_512)
                .unwrap()),
            expected
        );
    }
}

/// Reversal retains the original support, so the cross vanishes.
#[test]
fn shared_authority() {
    let x = qualified_horizontal();
    assert_eq!(
        qualified_replay(|| x
            .tangent_cross_sign_with_shared_endpoint(
                &x.reversed().unwrap(),
                &CurveContext::APPROXIMATE_512
            )
            .unwrap()),
        RealSign::Zero
    );
}

/// The cross with (−2,3) reads the second coordinate.
#[test]
fn vector_cross() {
    let x = qualified_horizontal();
    assert_eq!(
        qualified_replay(|| x.tangent_cross_vector_sign(
            &(Real::from(-2), Real::from(3)),
            &CurveContext::APPROXIMATE_512
        )),
        RealSign::Positive
    );
}

/// The dot with (−2,3) reads the first coordinate.
#[test]
fn vector_dot() {
    let x = qualified_horizontal();
    assert_eq!(
        qualified_replay(|| x.tangent_dot_vector_sign(
            &(Real::from(-2), Real::from(3)),
            &CurveContext::APPROXIMATE_512
        )),
        RealSign::Negative
    );
}

/// The weighted vector form uses the anchor first, giving −3 + 2×2.
#[test]
fn weighted_vector() {
    let x = qualified_horizontal();
    assert_eq!(
        qualified_replay(|| x.tangent_cross_dot_vector_linear_combination_sign(
            &(Real::from(2), Real::from(3)),
            &Real::one(),
            &Real::from(2),
            &CurveContext::APPROXIMATE_512
        )),
        RealSign::Positive
    );
}

/// At zero the quadratic derivative is (0,2). Its zero offset has
/// positive scale, so both the source and offset turns are positive.
#[test]
fn parallel_turn() {
    let x = qualified_horizontal();
    let parallel = crate::QuadraticBezier2::new(pt!(0, 0), pt!(0, 1), pt!(1, 2))
        .parallel_left(Real::zero())
        .unwrap();
    let parameter = CurveParameter2::from(Real::zero());
    for source in [false, true] {
        let query = if source {
            BezierAlgebraicChord2::tangent_cross_dot_parallel_source_linear_combination_sign
        } else {
            BezierAlgebraicChord2::tangent_cross_dot_parallel_linear_combination_sign
        };
        assert_eq!(
            qualified_replay(|| query(
                &x,
                &parallel,
                &parameter,
                &Real::one(),
                &Real::one(),
                &CurveContext::APPROXIMATE_512
            )),
            RealSign::Positive
        );
    }
}

/// The first direction is (1,1) over a selected origin. The second
/// is (−√(1/2),3√(1/6)), so their cross is strictly positive.
#[test]
fn selected_pair_refinement() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (first, _, _) = selected_fiber_chord_pair(&policy);
        let second = dense_chord_normal_chord(
            2,
            vec![Real::zero(), Real::one()],
            vec![Real::zero()],
            6,
            vec![Real::zero()],
            vec![Real::zero(), Real::from(3)],
            &policy,
            "independent slope",
        );
        let query = || first.tangent_cross_sign(&second, &policy);
        let attempt = with_budget(WorkBudget::ZERO, || {
            assert_eq!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            );
        });
        assert!(attempt.result.is_err());
        assert_eq!(query(), Ok(Classification::Decided(RealSign::Positive)));
    }
}

/// A selected origin cancels in the displacement (1,1). Retry the
/// horizontal projection after refusing its endpoint enclosures.
#[test]
fn selected_projection_refinement() {
    use hypersolve::work_budget::{WorkBudget, with_budget};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let (first, _, _) = selected_fiber_chord_pair(&policy);
        let query = || first.tangent_dot_vector_sign(&(Real::one(), Real::zero()), &policy);
        let attempt = with_budget(WorkBudget::ZERO, || {
            assert_eq!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            );
        });
        assert!(attempt.result.is_err());
        assert_eq!(query(), Ok(Classification::Decided(RealSign::Positive)));
    }
}
