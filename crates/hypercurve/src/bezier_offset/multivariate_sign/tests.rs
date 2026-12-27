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

/// An identically zero polynomial still needs one tensor axis per selector.
#[test]
fn quadrivariate_zero_shortcut_requires_four_axes() {
    let point = BezierParameter2::Exact(Real::zero());
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for rank in [0, 3, 4, 5] {
            let zero = DenseTensorPolynomial::zero(vec![1; rank]).unwrap();
            let sign =
                quadrivariate_parameter_tuple_sign_by_refinement(&zero, [&point; 4], &policy)
                    .unwrap();
            assert_eq!(
                sign,
                if rank == 4 {
                    Classification::Decided(RealSign::Zero)
                } else {
                    Classification::Uncertain(UncertaintyReason::Unsupported)
                },
                "rank {rank}"
            );
        }
    }
}

/// A prior denial remains observable at each tuple-sign shortcut. A fresh scope
/// can evaluate the same exact constant at the same selected point.
#[test]
fn tuple_sign_shortcuts_preserve_prior_work_denial() {
    use hypersolve::SelectedAlgebraContext;
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let point = BezierParameter2::Exact(Real::one());
    let root = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    let two = BivariatePolynomial::new(vec![]);
    let three = TrivariatePolynomial::new(vec![]);
    let four = DenseTensorPolynomial::zero(vec![1; 4]).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let signs = || {
            [
                policy
                    .univariate_sign_at_root(&[Real::zero()], &root)
                    .unwrap(),
                signed_bivariate_at_parameter_pair(&two, &point, &point, &policy).unwrap(),
                trivariate_parameter_triple_sign_by_refinement(
                    &three, &point, &point, &point, &policy,
                )
                .unwrap(),
                quadrivariate_parameter_tuple_sign_by_refinement(&four, [&point; 4], &policy)
                    .unwrap(),
            ]
        };
        #[cfg(feature = "dispatch-trace")]
        let signs = || {
            hyperreal::dispatch_trace::reset();
            let result = hyperreal::dispatch_trace::with_recording(signs);
            let expected = u64::from(result[0].is_decided());
            assert_eq!(
                hyperreal::dispatch_trace::take_trace().path_count(
                    "hypercurve",
                    "dense-polynomial-tuple-sign",
                    "retained-univariate-parameter"
                ),
                expected
            );
            result
        };
        let denied = with_budget(WorkBudget::ZERO, || {
            consume(WorkKind::RootRefinement, 1).unwrap_err();
            assert_eq!(
                signs(),
                [Classification::Uncertain(UncertaintyReason::BudgetExhausted); 4]
            );
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(signs(), [Classification::Decided(RealSign::Zero); 4]);
    }
}

/// For 1 + y + xz, dropping the last plane or losing a column must
/// stop both the cube and selected-box tests before they can publish
/// a sign. The complete cube has eight strictly positive controls.
#[test]
fn trivariate_bernstein_storage_and_retry() {
    use crate::storage::with_refused_workspace;
    let polynomial = TrivariatePolynomial::new(vec![
        vec![vec![Real::one()], vec![Real::one()]],
        vec![vec![Real::zero(), Real::one()]],
    ]);
    let a = Real::from(2);
    let b = Real::from(-1);
    let box_query =
        || trivariate_restrict_to_box_bounds(&polynomial, [(&a, &b), (&b, &b), (&b, &a)]);
    let point = BezierParameter2::Exact(Real::one());
    let selected = || trivariate_restrict_to_parameter_box(&polynomial, &point, &point, &point);
    let symbol = || trivariate_existing_symbolic_sign(&polynomial, &point, &point, &point);
    assert!(matches!(
        refuse_matching_row::<Vec<Vec<Real>>, _>(2, 0, selected),
        Err(CurveError::StorageUnavailable)
    ));
    assert!(matches!(
        refuse_matching_row::<Vec<Vec<Real>>, _>(2, 0, symbol),
        Err(CurveError::StorageUnavailable)
    ));
    assert_eq!(selected().unwrap().coefficients[0][0][0], Real::from(3));
    assert_eq!(symbol().unwrap(), Some(RealSign::Positive));
    // 1 − 1 + (2 − 3u)(−1 + 3w) has no v terms.
    let expected = vec![
        vec![vec![Real::from(-2), Real::from(6)], vec![Real::zero(); 2]],
        vec![vec![Real::from(3), Real::from(-9)], vec![Real::zero(); 2]],
    ];
    assert_eq!(box_query().unwrap().coefficients, expected);
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || trivariate_unit_cube_strict_bernstein_sign(polynomial.clone(), &policy);
        assert_eq!(
            crate::storage::interrupt_growth::<Vec<Real>, _>(0, None, run),
            Err(CurveError::StorageUnavailable)
        );
        // Three rows are converted before the zero padding and shared column.
        for skip in [3, 4] {
            assert_eq!(
                with_refused_workspace(2, skip, run),
                Err(CurveError::StorageUnavailable)
            );
        }
        assert_eq!(run().unwrap(), Some(RealSign::Positive));
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace;
            dispatch_trace::reset();
            let restricted = dispatch_trace::with_recording(box_query).unwrap();
            let trace = dispatch_trace::take_trace();
            assert_eq!(restricted.coefficients, expected);
            assert_eq!(trace.path_count("real", "add", "same-symbolic-basis"), 36);
            assert_eq!(trace.path_count("real", "mul", "exact-rational"), 24);
            assert_eq!(trace.path_count("real", "sub", "same-symbolic-basis"), 12);
            dispatch_trace::reset();
            let sign = dispatch_trace::with_recording(run).unwrap();
            let trace = dispatch_trace::take_trace();
            assert_eq!(sign, Some(RealSign::Positive));
            assert_eq!(trace.path_count("real", "add", "same-symbolic-basis"), 11);
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                8
            );
        }
    }
}
