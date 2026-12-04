//! Certificates for ragged tensors, extended parameter boxes and bounded refinement.

use super::*;

/// Omitted powers are zero on all three axes. The sign of 1 − 2xy changes
/// between opposite corners, while 1 + y + xz stays strictly positive.
#[test]
fn trivariate_bernstein_sign_covers_every_ragged_plane() {
    let mixed = TrivariatePolynomial::new(vec![
        vec![vec![Real::one()]],
        vec![vec![], vec![Real::from(-2)]],
    ]);
    let positive = TrivariatePolynomial::new(vec![
        vec![vec![Real::one()], vec![Real::one()]],
        vec![vec![Real::zero(), Real::one()]],
    ]);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        assert_eq!(
            trivariate_unit_cube_strict_bernstein_sign(mixed.clone(), &policy).unwrap(),
            None
        );
        assert_eq!(
            trivariate_unit_cube_strict_bernstein_sign(positive.clone(), &policy).unwrap(),
            Some(RealSign::Positive)
        );
        let one = BezierParameter2::Exact(Real::one());
        assert_eq!(
            trivariate_existing_symbolic_sign(&mixed, &one, &one, &one).unwrap(),
            Some(RealSign::Negative)
        );
    }
}

/// The factor 2 − x is positive on the unit cube and negative at √5.
/// A factor certificate must cover the selected parameter on an extended chart.
#[test]
fn trivariate_factor_sign_uses_the_selected_box_beyond_the_unit_cube() {
    let factor =
        TrivariatePolynomial::from_axis_polynomial(&[Real::from(2), -Real::one()], 0).unwrap();
    let root = BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(vec![
                Real::from(-5),
                Real::zero(),
                Real::one(),
            ])
            .unwrap(),
            BezierParameterInterval::try_new(Real::from(2), Real::from(3)).unwrap(),
        )
        .unwrap(),
    );
    let half = BezierParameter2::Exact(r!(1 / 2));
    for x in [BezierParameter2::Exact(Real::from(3)), root] {
        assert_eq!(
            trivariate_factored_component_sign(&factor, &x, &half, &half, 0).unwrap(),
            Classification::Decided(Some(RealSign::Negative))
        );
    }
}

/// At the positive root of 2x² − 1, 4x − 1 is positive. Two bisections
/// suffice on x, but the same box pass still requests work on y and z.
#[test]
fn trivariate_sign_preserves_denied_box_refinement() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};

    let query =
        TrivariatePolynomial::from_axis_polynomial(&[-Real::one(), Real::from(4)], 0).unwrap();
    // −2 + w + 4x specializes to the same query at w = 1.
    let lifted = DenseTensorPolynomial::try_new(
        vec![2, 1, 1, 2],
        vec![Real::from(-2), Real::one(), Real::from(4), Real::zero()],
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for specialize_fourth in [false, true] {
            let parameters = [2, 3, 5].map(|n| {
                BezierParameter2::Algebraic(
                    BezierAlgebraicParameter2::try_isolate(
                        BezierParameterPolynomial::try_new_power_basis(vec![
                            -Real::one(),
                            Real::zero(),
                            Real::from(n),
                        ])
                        .unwrap(),
                        BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap(),
                    )
                    .unwrap(),
                )
            });
            let one = BezierParameter2::Exact(Real::one());
            let sign = || {
                if specialize_fourth {
                    quadrivariate_parameter_tuple_sign_by_refinement(
                        &lifted,
                        [&parameters[0], &parameters[1], &parameters[2], &one],
                        &policy,
                    )
                } else {
                    trivariate_parameter_triple_sign_by_refinement(
                        &query,
                        &parameters[0],
                        &parameters[1],
                        &parameters[2],
                        &policy,
                    )
                }
                .unwrap()
            };
            let denied = with_budget(
                WorkBudget {
                    refinements: 2,
                    promotions: usize::MAX,
                },
                || {
                    let observed = sign();
                    assert_eq!(
                        observed,
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                },
            );
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(sign(), Classification::Decided(RealSign::Positive));
        }
    }
}
