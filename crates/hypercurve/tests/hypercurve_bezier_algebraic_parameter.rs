//! Root isolation, ordering, scalar promotion and multiplicity of Bézier parameters.

/// Shared adapters for observing classified operations under a chosen policy.
mod support;
use std::cmp::Ordering;

use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, BezierParameterRange2, Classification, CurveError, ExactCurveError,
    PredicatePolicy, Real, UncertaintyReason,
};
use proptest::prelude::*;

/// Embed a small signed integer exactly in the coefficient domain.
fn r(value: i32) -> Real {
    value.into()
}

/// Form an exact ratio with nonzero integer denominator.
fn q(numerator: i32, denominator: i32) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Use the strict predicate policy for construction and root-count assertions.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

use crate::support::decided;

/// Require a decided power-basis polynomial from ascending coefficients.
fn polynomial(coefficients: Vec<Real>) -> BezierParameterPolynomial {
    match crate::support::under_classified_result(&policy(), || {
        BezierParameterPolynomial::try_new_power_basis(coefficients)
    })
    .unwrap()
    {
        Classification::Decided(value) => value,
        Classification::Uncertain(reason) => {
            panic!("polynomial unexpectedly uncertain: {reason:?}")
        }
    }
}

/// Check (1+t)³ and a degree-64 constant after conversion to ascending powers.
#[test]
fn bernstein_conversion_preserves_high_degree_constant_identity() {
    let cubic = decided(
        crate::support::under_classified_result(&policy(), || {
            BezierParameterPolynomial::try_new_bernstein_basis(vec![r(1), r(2), r(4), r(8)])
        })
        .unwrap(),
    );
    let polynomial = decided(
        crate::support::under_classified_result(&policy(), || {
            BezierParameterPolynomial::try_new_bernstein_basis(vec![r(1); 65])
        })
        .unwrap(),
    );

    assert_eq!(cubic.coefficients(), &[r(1), r(3), r(3), r(1)]);
    assert_eq!(polynomial.degree(), 0);
    assert_eq!(polynomial.coefficients(), &[r(1)]);
}

/// Order 1/2 before the positive root of 2t²−1, and bound that root by the unit endpoints.
#[test]
fn unit_root_isolation_orders_represented_and_algebraic_roots() {
    let polynomial = polynomial(vec![q(1, 4), q(-1, 2), q(-1, 2), r(1)]);
    let roots = match crate::support::under_classified_result(&policy(), || {
        polynomial.isolate_unit_interval_roots()
    })
    .unwrap()
    {
        Classification::Decided(roots) => roots,
        Classification::Uncertain(reason) => panic!("root isolation was uncertain: {reason:?}"),
    };

    assert_eq!(roots.len(), 2);
    assert_eq!(roots[0], BezierParameter2::Exact(q(1, 2)));
    assert!(matches!(roots[1], BezierParameter2::Algebraic(_)));
    assert_eq!(
        crate::support::under_classified_result(&policy(), || roots[0].cmp_by_interval(&roots[1]))
            .unwrap(),
        Classification::Decided(Ordering::Less)
    );
    let zero = BezierParameter2::Exact(r(0));
    let one = BezierParameter2::Exact(r(1));
    assert_eq!(
        crate::support::under_classified_result(&policy(), || zero.cmp_by_interval(&roots[1]))
            .unwrap(),
        Classification::Decided(Ordering::Less)
    );
    assert_eq!(
        crate::support::under_classified_result(&policy(), || roots[1].cmp_by_interval(&one))
            .unwrap(),
        Classification::Decided(Ordering::Less)
    );
}

/// Separate endpoint, repeated and nearby roots at scales 2⁻³⁰⁰ and 2⁻⁶⁰⁰ under both policies and
/// replay their values after positive, negative or symbolic coefficient scaling.
#[test]
fn unit_root_isolation_has_no_fixed_dyadic_depth_limit() {
    for bits in [300_usize, 600] {
        let epsilon = Real::new(
            hyperreal::Rational::from_bigint_fraction(
                num::BigInt::from(1),
                num::BigUint::from(1_u8) << bits,
            )
            .unwrap(),
        );
        let half = q(1, 2);
        let third_epsilon = (&epsilon / r(3)).unwrap();
        let irrational = &epsilon * r(2).sqrt().unwrap();
        let cases = [
            (vec![-epsilon.clone(), r(1)], vec![epsilon.clone()]),
            (vec![&epsilon - r(1), r(1)], vec![r(1) - &epsilon]),
            (
                vec![&half * (&half + &epsilon), -(r(1) + &epsilon), r(1)],
                vec![half.clone(), &half + &epsilon],
            ),
            (
                vec![&epsilon * &epsilon, -r(2) * &epsilon, r(1)],
                vec![epsilon.clone()],
            ),
            (
                vec![-r(2) * &epsilon * &epsilon, r(0), r(1)],
                vec![irrational],
            ),
            (vec![-third_epsilon.clone(), r(1)], vec![third_epsilon]),
        ];
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for scale in [r(1), r(-3), Real::pi()] {
                for (case, (coefficients, expected)) in cases.iter().enumerate() {
                    let polynomial = polynomial(
                        coefficients
                            .iter()
                            .map(|coefficient| coefficient * &scale)
                            .collect(),
                    );
                    let result = match crate::support::under_classified_result(&policy, || {
                        polynomial.isolate_unit_interval_roots_with_trace()
                    })
                    .unwrap()
                    {
                        Classification::Decided(result) => result,
                        Classification::Uncertain(reason) => panic!(
                            "bits={bits}, case={case}, scale={scale:?}, policy={policy:?}: {reason:?}"
                        ),
                    };
                    assert_eq!(result.roots().len(), expected.len());
                    if scale.exact_rational_ref().is_some() {
                        assert!(result.trace().maximum_depth() > 256);
                    }
                    for (root, expected) in result.roots().iter().zip(expected) {
                        assert_eq!(
                            crate::support::under_classified_result(&policy, || root
                                .cmp_by_interval(&BezierParameter2::Exact(expected.clone())))
                            .unwrap(),
                            Classification::Decided(Ordering::Equal),
                            "bits={bits}, case={case}, scale={scale:?}, policy={policy:?}"
                        );
                    }
                }
            }
        }
    }
}

/// Recover the five specified sevenths and check that the interval counts share Sturm sequences.
#[test]
fn quintic_root_isolation_trace_reuses_sturm_certificates() {
    // (7t-1)(7t-2)(7t-3)(7t-5)(7t-6)
    let polynomial = polynomial(vec![
        r(-180),
        r(2772),
        r(-15043),
        r(36701),
        r(-40817),
        r(16807),
    ]);
    let result = decided(
        crate::support::under_classified_result(&policy(), || {
            polynomial.isolate_unit_interval_roots_with_trace()
        })
        .unwrap(),
    );

    assert_eq!(
        result.roots(),
        &[
            BezierParameter2::Exact(q(1, 7)),
            BezierParameter2::Exact(q(2, 7)),
            BezierParameter2::Exact(q(3, 7)),
            BezierParameter2::Exact(q(5, 7)),
            BezierParameter2::Exact(q(6, 7)),
        ]
    );
    assert!(result.trace().interval_root_counts() > 5);
    assert!(
        result.trace().sturm_sequence_builds() < result.trace().interval_root_counts(),
        "one Sturm certificate should serve multiple interval counts: {:?}",
        result.trace()
    );
    assert!(result.trace().rational_reconstruction_refinements() > 0);
    assert!(result.trace().bisections() > 0);
    assert!(result.trace().maximum_depth() > 0);
}

/// Keep the positive root of 2t²−1 selected with zero rational-reconstruction refinements.
#[test]
fn irrational_root_isolation_skips_rational_reconstruction_refinement() {
    let polynomial = polynomial(vec![r(-1), r(0), r(2)]);
    let result = decided(
        crate::support::under_classified_result(&policy(), || {
            polynomial.isolate_unit_interval_roots_with_trace()
        })
        .unwrap(),
    );

    assert_eq!(result.roots().len(), 1);
    assert!(matches!(result.roots()[0], BezierParameter2::Algebraic(_)));
    assert_eq!(result.trace().rational_reconstruction_refinements(), 0);
}

/// Separate two simple roots of a π-scaled quartic by Bernstein subdivision without a Sturm build.
#[test]
fn nonrational_quartic_uses_exact_bernstein_root_certificates() {
    // pi(2t² - 1)(3t² - 1) has the two simple unit roots
    // sqrt(1/3) and sqrt(1/2). The non-rational common factor exercises the
    // exact Bernstein path that replaces four expensive field remainders.
    let pi = Real::pi();
    let polynomial = polynomial(vec![pi.clone(), r(0), &pi * r(-5), r(0), &pi * r(6)]);
    let result = decided(
        crate::support::under_classified_result(&policy(), || {
            polynomial.isolate_unit_interval_roots_with_trace()
        })
        .unwrap(),
    );

    assert_eq!(result.roots().len(), 2);
    assert!(
        result
            .roots()
            .iter()
            .all(|root| matches!(root, BezierParameter2::Algebraic(_)))
    );
    assert_eq!(result.trace().sturm_sequence_builds(), 0);
    assert!(result.trace().bisections() > 0);
}

/// Recover the double root at 1/2 by Sturm isolation when the scaled quartic touches zero.
#[test]
fn repeated_nonrational_quartic_falls_back_to_complete_sturm_isolation() {
    // pi(2t - 1)²(t² + 1) has one repeated unit root. A sign-variation
    // certificate cannot prove it simple, so completeness comes from the
    // existing Sturm path.
    let pi = Real::pi();
    let polynomial = polynomial(vec![
        pi.clone(),
        &pi * r(-4),
        &pi * r(5),
        &pi * r(-4),
        &pi * r(4),
    ]);
    let result = decided(
        crate::support::under_classified_result(&policy(), || {
            polynomial.isolate_unit_interval_roots_with_trace()
        })
        .unwrap(),
    );

    assert_eq!(result.roots(), &[BezierParameter2::Exact(q(1, 2))]);
    assert!(result.trace().sturm_sequence_builds() > 0);
}

/// Isolate the five stationary distance parameters of the specified cubic using a single Sturm sequence.
#[test]
fn cubic_distance_stationary_quintic_isolates_all_five_candidates() {
    // (B(t)-P) dot B'(t) for controls (0,0), (6,10), (-8,-8),
    // (-4,10) and query point (-3,3). All five roots lie in (0,1).
    let polynomial = polynomial(vec![
        r(-36),
        r(1368),
        r(-11034),
        r(31728),
        r(-38280),
        r(16620),
    ]);
    let result = decided(
        crate::support::under_classified_result(&policy(), || {
            polynomial.isolate_unit_interval_roots_with_trace()
        })
        .unwrap(),
    );

    assert_eq!(result.roots().len(), 5);
    assert!(
        result
            .roots()
            .iter()
            .all(|root| matches!(root, BezierParameter2::Algebraic(_)))
    );
    // The quintic changes sign across each of these disjoint dyadic brackets.
    // Five distinct crossings exhaust degree five, including the three near 0.7.
    for (root, lower) in result.roots().iter().zip([2, 11, 42, 44, 46]) {
        for (bound, expected) in [(lower, Ordering::Greater), (lower + 1, Ordering::Less)] {
            assert_eq!(
                crate::support::under_value(&policy(), || {
                    root.cmp_by_refinement(&BezierParameter2::Exact(q(bound, 64)))
                })
                .unwrap(),
                expected,
            );
        }
    }
    assert_eq!(result.trace().sturm_sequence_builds(), 1);
    assert!(result.trace().interval_root_counts() > result.trace().sturm_sequence_builds());
}

/// Require a decided interval from the supplied ordered scalar bounds.
fn interval(start: Real, end: Real) -> BezierParameterInterval {
    match crate::support::under_classified_result(&policy(), || {
        BezierParameterInterval::try_new(start, end)
    })
    .unwrap()
    {
        Classification::Decided(value) => value,
        Classification::Uncertain(reason) => panic!("interval unexpectedly uncertain: {reason:?}"),
    }
}

/// Validate one interior root of the given polynomial against the supplied bracket.
fn isolate(
    polynomial: BezierParameterPolynomial,
    interval: BezierParameterInterval,
) -> BezierAlgebraicParameter2 {
    match crate::support::under_classified_result(&policy(), || {
        BezierAlgebraicParameter2::try_isolate(polynomial, interval)
    })
    .unwrap()
    {
        Classification::Decided(value) => value,
        Classification::Uncertain(reason) => panic!("isolator unexpectedly uncertain: {reason:?}"),
    }
}

/// Keep the original unit bracket and a singleton certificate for the root of 2t−1.
#[test]
fn linear_midpoint_root_is_a_valid_algebraic_parameter() {
    let polynomial = polynomial(vec![r(-1), r(2)]);
    let interval = interval(r(0), r(1));
    let parameter = isolate(polynomial, interval);

    assert_eq!(parameter.root_count(), 1);
    assert_eq!(parameter.polynomial().degree(), 1);
    assert_eq!(parameter.interval().start(), &r(0));
    assert_eq!(parameter.interval().end(), &r(1));
}

/// Pin the storage size of an algebraic parameter handle to one native word.
#[test]
fn algebraic_parameter_is_a_clone_shared_handle() {
    assert_eq!(
        std::mem::size_of::<BezierAlgebraicParameter2>(),
        std::mem::size_of::<usize>()
    );
}

/// Recover 1/2 through the original and cloned parameters, then promote it to an exact scalar.
#[test]
fn algebraic_parameter_recovers_represented_linear_root() {
    let parameter = isolate(polynomial(vec![r(-1), r(2)]), interval(q(2, 5), q(3, 5)));
    let clone = parameter.clone();

    let represented =
        crate::support::under_classified_result(&policy(), || parameter.represented_exact_point())
            .unwrap();
    assert_eq!(represented, Classification::Decided(Some(q(1, 2))));
    assert_eq!(
        crate::support::under_classified_result(&policy(), || clone.represented_exact_point())
            .unwrap(),
        represented
    );
    assert_eq!(
        crate::support::under_classified_result(&policy(), || BezierParameter2::Algebraic(clone)
            .promote_represented_exact_point())
        .unwrap(),
        Classification::Decided(BezierParameter2::Exact(q(1, 2)))
    );
}

/// Promote the selected root of t−1/π to an exact nonrational scalar.
#[test]
fn nonrational_linear_parameter_uses_exact_point_api() {
    let value = (Real::one() / Real::pi()).unwrap();
    let parameter = isolate(
        polynomial(vec![-value, Real::one()]),
        interval(q(1, 4), q(1, 2)),
    );

    let exact = decided(
        crate::support::under_classified_result(&policy(), || parameter.represented_exact_point())
            .unwrap(),
    )
    .expect("a linear scalar-tower root must materialize exactly");
    assert!(exact.exact_rational_ref().is_none());
    assert_eq!(
        decided(
            crate::support::under_classified_result(&policy(), || BezierParameter2::Algebraic(
                parameter
            )
            .promote_represented_exact_point())
            .unwrap(),
        ),
        BezierParameter2::Exact(exact)
    );
}

/// Retain the isolation of √(1/2) when ordinary scalar promotion has no represented value.
#[test]
fn irrational_nonlinear_parameter_remains_algebraic() {
    let parameter = isolate(
        polynomial(vec![r(-1), r(0), r(2)]),
        interval(q(2, 3), q(3, 4)),
    );

    assert_eq!(
        crate::support::under_classified_result(&policy(), || parameter.represented_exact_point())
            .unwrap(),
        Classification::Decided(None)
    );
    assert!(matches!(
        crate::support::under_classified_result(&policy(), || BezierParameter2::Algebraic(
            parameter
        )
        .promote_represented_exact_point())
        .unwrap(),
        Classification::Decided(BezierParameter2::Algebraic(_))
    ));
}

/// Check the selected start and reversed traversal of the range from √(1/2) to one.
#[test]
fn oriented_parameter_range_retains_irrational_boundary() {
    let start = BezierParameter2::Algebraic(isolate(
        polynomial(vec![r(-1), r(0), r(2)]),
        interval(q(2, 3), q(3, 4)),
    ));
    let range = match crate::support::under_classified_result(&policy(), || {
        BezierParameterRange2::try_new(start.clone(), BezierParameter2::Exact(Real::one()))
    })
    .unwrap()
    {
        Classification::Decided(range) => range,
        Classification::Uncertain(reason) => panic!("range unexpectedly uncertain: {reason:?}"),
    };

    assert_eq!(range.start(), &start);
    assert_eq!(range.end(), &Real::one());
    assert_eq!(range.reversed().start(), &Real::one());
    assert!(range.scalar_endpoints().is_none());
    let promoted = decided(
        crate::support::under_classified_result(&policy(), || {
            range.promote_represented_exact_endpoints()
        })
        .unwrap(),
    );
    assert!(promoted.scalar_endpoints().is_none());
    assert_eq!(promoted.start(), &start);
}

/// Promote the selected start to 1/2 while retaining the upper bound at one.
#[test]
fn parameter_range_promotes_represented_rational_boundary() {
    let start = BezierParameter2::Algebraic(isolate(
        polynomial(vec![r(-1), r(2)]),
        interval(q(2, 5), q(3, 5)),
    ));
    let range = decided(
        crate::support::under_classified_result(&policy(), || {
            BezierParameterRange2::try_new(start, BezierParameter2::Exact(Real::one()))
        })
        .unwrap(),
    );

    let promoted = decided(
        crate::support::under_classified_result(&policy(), || {
            range.promote_represented_exact_endpoints()
        })
        .unwrap(),
    );

    assert_eq!(promoted.scalar_endpoints(), Some((&q(1, 2), &r(1))));
}

/// A learned witness for the starting root must not change equality with
/// an independently built range, or with scalar endpoints in either order.
/// Explicit promotion does produce a directly represented range.
#[test]
fn range_equality_ignores_a_shared_scalar_cache() {
    use crate::support::{IntoCertified, under};
    use hypercurve::ParamRange;

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let make = || {
            let root = isolate(polynomial(vec![r(-1), r(2)]), interval(q(2, 5), q(3, 5)));
            under(&policy, || {
                BezierParameterRange2::try_new(
                    BezierParameter2::Algebraic(root),
                    BezierParameter2::Exact(r(1)),
                )
            })
            .unwrap()
            .into_certified()
        };
        let first = make();
        let second = make();
        let scalar = ParamRange::new(q(1, 2), r(1));
        let descending = ParamRange::new(r(1), q(1, 2));
        assert_eq!(first, second);
        assert_eq!(first.scalar_endpoints(), None);
        assert_ne!(first, scalar);

        let promoted = under(&policy, || {
            second.clone().promote_represented_exact_endpoints()
        })
        .unwrap()
        .into_certified();
        assert_eq!(first.scalar_endpoints(), None);
        assert_eq!(
            second.scalar_endpoints(),
            Some((scalar.start(), scalar.end()))
        );
        assert_eq!(first, second);
        assert_eq!(first == scalar, second == scalar);
        assert_ne!(second, scalar);
        assert_ne!(second.reversed(), descending);
        assert_ne!(second.start(), scalar.start());
        assert_ne!(promoted, second);
        assert_eq!(promoted, scalar);
        assert_eq!(promoted.reversed(), descending);
        assert_ne!(promoted, descending);
        assert_eq!(
            under(&policy, || second
                .start()
                .cmp_by_refinement(promoted.start()))
            .unwrap()
            .into_certified(),
            Ordering::Equal
        );
    }
}

/// A cached cubic root at the end of a descending range still compares
/// structurally as a selection. Its scalar projection remains available.
#[test]
fn range_equality_keeps_the_selected_end_after_reconstruction() {
    use hypercurve::ParamRange;

    let root = isolate(
        polynomial(vec![r(-1), r(3), r(-1), r(3)]),
        interval(q(1, 4), q(1, 2)),
    );
    let range = BezierParameterRange2::try_new(
        BezierParameter2::Exact(r(1)),
        BezierParameter2::Algebraic(root.clone()),
    )
    .unwrap();
    let scalar = ParamRange::new(r(1), q(1, 3));
    assert_ne!(range, scalar);
    assert_eq!(root.represented_exact_point().unwrap(), Some(q(1, 3)));
    assert_eq!(
        range.scalar_endpoints(),
        Some((scalar.start(), scalar.end()))
    );
    assert_eq!(range.start(), scalar.start());
    assert_ne!(range.end(), scalar.end());
    assert_ne!(range, scalar);
    assert_eq!(range.promote_represented_exact_endpoints().unwrap(), scalar);
}

/// Reject coincident range endpoints and retain the exact extension from −1 to one.
#[test]
fn parameter_range_rejects_equal_and_accepts_affine_extension_boundaries() {
    let midpoint = BezierParameter2::Exact(q(1, 2));
    assert!(matches!(
        crate::support::under_classified_result(&policy(), || BezierParameterRange2::try_new(
            midpoint.clone(),
            midpoint
        ))
        .unwrap_err(),
        ExactCurveError::Invalid {
            cause: CurveError::InvalidBezierRange,
            ..
        }
    ));
    let extension = decided(
        crate::support::under_classified_result(&policy(), || {
            BezierParameterRange2::try_new(
                BezierParameter2::Exact(r(-1)),
                BezierParameter2::Exact(r(1)),
            )
        })
        .unwrap(),
    );
    let (start, end) = extension
        .scalar_endpoints()
        .expect("represented affine extension boundaries stay exact");
    assert_eq!(start, &r(-1));
    assert_eq!(end, &r(1));
}

/// Recover 1/3 from a cubic root certificate and use its exact scalar representation.
#[test]
fn nonlinear_algebraic_parameter_reconstructs_exact_rational_root() {
    // (3t - 1)(t^2 + 1) has the sole real root t = 1/3. The cubic defining
    // polynomial ensures promotion does not rely on a linear representation.
    let parameter = isolate(
        polynomial(vec![r(-1), r(3), r(-1), r(3)]),
        interval(q(1, 4), q(1, 2)),
    );

    assert_eq!(
        crate::support::under_classified_result(&policy(), || parameter.represented_exact_point())
            .unwrap(),
        Classification::Decided(Some(q(1, 3)))
    );
    assert_eq!(
        crate::support::under_classified_result(&policy(), || BezierParameter2::Algebraic(
            parameter
        )
        .promote_represented_exact_point())
        .unwrap(),
        Classification::Decided(BezierParameter2::Exact(q(1, 3)))
    );
}

/// Carry an independently proved scalar through a cloned selection with irrational
/// bracket endpoints, including after an earlier optional reconstruction attempt.
#[test]
fn nonrational_bounds_preserve_a_later_rational_root_witness() {
    use crate::support::IntoCertified;

    let bound = r(2).sqrt().unwrap();
    let root = isolate(
        polynomial(vec![r(-1), r(3), r(-1), r(3)]),
        interval(-bound.clone(), bound),
    );
    let expected = q(1, 3);
    if let Some(value) = root.represented_exact_point().unwrap() {
        assert_eq!(value, expected);
    }
    let selected = BezierParameter2::Algebraic(root.clone());
    let order = crate::support::under(&policy(), || {
        selected.cmp_by_interval(&BezierParameter2::Exact(expected.clone()))
    })
    .unwrap()
    .into_certified();
    assert_eq!(order, Ordering::Equal);
    assert_eq!(root.represented_exact_point().unwrap(), Some(expected));
}

/// Certify exactly one root of t²−2t+1/2 in the bracket from zero to 1/2.
#[test]
fn quadratic_singleton_isolator_is_validated_by_sturm_count() {
    // p(t) = t^2 - 2t + 1/2 has one root in [0, 1/2] and the other outside
    // that interval. The exact value is intentionally not materialized.
    let polynomial = polynomial(vec![q(1, 2), r(-2), r(1)]);
    let interval = interval(r(0), q(1, 2));
    let parameter = isolate(polynomial, interval);

    assert_eq!(parameter.root_count(), 1);
}

/// Reject a unit bracket containing both distinct roots of t²−t+1/16.
#[test]
fn multi_root_bracket_is_rejected_as_not_an_isolator() {
    // p(t) = t^2 - t + 1/16 has two distinct roots inside [0, 1].
    let polynomial = polynomial(vec![q(1, 16), r(-1), r(1)]);
    let interval = interval(r(0), r(1));
    let error = crate::support::under_classified_result(&policy(), || {
        BezierAlgebraicParameter2::try_isolate(polynomial, interval)
    })
    .expect_err("two roots in one bracket must not certify a parameter");

    assert!(matches!(
        error,
        ExactCurveError::Invalid {
            cause: CurveError::InvalidBezierAlgebraicParameter,
            ..
        }
    ));
}

/// Zero is selectable from a straddling bracket. It is invalid at either
/// endpoint, even if it is the polynomial's only real root.
#[test]
fn endpoint_root_is_rejected_for_algebraic_isolators() {
    let polynomial = polynomial(vec![r(0), r(1)]);
    for (lo, hi) in [(0, 1), (-1, 0), (0, 0)] {
        let bracket = interval(r(lo), r(hi));
        let error = crate::support::under_value(&policy(), || {
            BezierAlgebraicParameter2::try_isolate(polynomial.clone(), bracket)
        })
        .expect_err("a root at a bracket endpoint cannot be an interior selection");
        assert!(matches!(
            error,
            ExactCurveError::Invalid {
                operation: hypercurve::CurveOperation2::Construction,
                cause: CurveError::InvalidBezierAlgebraicParameter,
                ..
            }
        ));
    }
    let selected = isolate(polynomial, interval(r(-1), r(1)));
    assert_eq!(
        crate::support::under_value(&policy(), || selected.represented_exact_point()).unwrap(),
        Some(r(0))
    );
}

/// Require a typed range error for descending isolation bounds.
#[test]
fn reversed_parameter_intervals_are_rejected() {
    let reversed = crate::support::under_classified_result(&policy(), || {
        BezierParameterInterval::try_new(q(3, 4), q(1, 4))
    })
    .expect_err("reversed intervals are invalid");
    assert!(matches!(
        reversed,
        ExactCurveError::Invalid {
            cause: CurveError::InvalidBezierRange,
            ..
        }
    ));
}

/// Order a separated scalar against the selected half and prove equality for a scalar inside its bracket.
#[test]
fn exact_and_algebraic_parameters_compare_only_when_certified() {
    let left = BezierParameter2::Exact(q(1, 4));

    let polynomial = polynomial(vec![r(-1), r(2)]);
    let algebraic = BezierParameter2::Algebraic(isolate(polynomial, interval(q(2, 5), q(3, 5))));

    assert_eq!(
        crate::support::under_classified_result(&policy(), || left.cmp_by_interval(&algebraic))
            .unwrap(),
        Classification::Decided(Ordering::Less)
    );

    let overlapping = BezierParameter2::Exact(q(1, 2));
    assert_eq!(
        crate::support::under_classified_result(&policy(), || overlapping
            .cmp_by_interval(&algebraic))
        .unwrap(),
        Classification::Decided(Ordering::Equal)
    );
}

/// Order the two interior roots in both directions when their brackets meet at a nonroot.
#[test]
fn endpoint_touching_singleton_isolators_have_strict_order() {
    let defining = polynomial(vec![r(-112), r(576), r(-576)]);
    let left = BezierParameter2::Algebraic(isolate(defining.clone(), interval(q(1, 4), q(1, 2))));
    let right = BezierParameter2::Algebraic(isolate(defining, interval(q(1, 2), q(3, 4))));

    assert_eq!(
        crate::support::under_classified_result(&policy(), || left.cmp_by_interval(&right))
            .unwrap(),
        Classification::Decided(Ordering::Less)
    );
    assert_eq!(
        crate::support::under_classified_result(&policy(), || right.cmp_by_interval(&left))
            .unwrap(),
        Classification::Decided(Ordering::Greater)
    );
}

/// Prove equality of independently selected positive roots of (2t²−1) and (t+1)(2t²−1).
#[test]
fn equivalent_irrational_roots_compare_equal_across_polynomials_and_isolators() {
    let quadratic = BezierParameter2::Algebraic(isolate(
        polynomial(vec![r(-1), r(0), r(2)]),
        interval(q(2, 3), q(3, 4)),
    ));
    let cubic = BezierParameter2::Algebraic(isolate(
        polynomial(vec![r(-1), r(-1), r(2), r(2)]),
        interval(q(7, 10), q(4, 5)),
    ));

    assert_eq!(
        crate::support::under_classified_result(&policy(), || quadratic.cmp_by_interval(&cubic))
            .unwrap(),
        Classification::Decided(Ordering::Equal)
    );
    assert_eq!(
        crate::support::under_classified_result(&policy(), || cubic.cmp_by_interval(&quadratic))
            .unwrap(),
        Classification::Decided(Ordering::Equal)
    );
}

/// Distinguish an inconclusive bracket comparison from the refined strict order near √(1/2).
#[test]
fn overlapping_distinct_parameters_compare_by_certified_refinement() {
    let irrational = BezierParameter2::Algebraic(isolate(
        polynomial(vec![r(-1), r(0), r(2)]),
        interval(q(2, 3), q(3, 4)),
    ));
    let close_rational = BezierParameter2::Exact(q(353_553, 500_000));

    assert_eq!(
        crate::support::under_classified_result(&policy(), || close_rational
            .cmp_by_interval(&irrational))
        .unwrap(),
        Classification::Uncertain(UncertaintyReason::Ordering)
    );
    assert_eq!(
        crate::support::under_classified_result(&policy(), || close_rational
            .cmp_by_refinement(&irrational))
        .unwrap(),
        Classification::Decided(Ordering::Less)
    );
}

/// Check sign crossing at the same positive algebraic parameter for a simple and a double root.
#[test]
fn algebraic_root_sign_change_tracks_multiplicity_parity() {
    let simple = polynomial(vec![r(-1), r(0), r(2)]);
    let simple_root =
        BezierParameter2::Algebraic(isolate(simple.clone(), interval(q(2, 3), q(3, 4))));
    assert_eq!(
        crate::support::under_classified_result(&policy(), || simple
            .changes_sign_at_root(&simple_root))
        .unwrap(),
        Classification::Decided(true)
    );

    let double = polynomial(vec![r(1), r(0), r(-4), r(0), r(4)]);
    let double_root =
        BezierParameter2::Algebraic(isolate(double.clone(), interval(q(2, 3), q(3, 4))));
    assert_eq!(
        crate::support::under_classified_result(&policy(), || double
            .changes_sign_at_root(&double_root))
        .unwrap(),
        Classification::Decided(false)
    );
}

/// Distinguish a double from a triple root at the represented scalar 1/2.
#[test]
fn represented_root_sign_change_tracks_high_multiplicity_parity() {
    let double = polynomial(vec![q(1, 4), r(-1), r(1)]);
    let triple = polynomial(vec![q(-1, 8), q(3, 4), q(-3, 2), r(1)]);
    let root = BezierParameter2::Exact(q(1, 2));

    assert_eq!(
        crate::support::under_classified_result(&policy(), || double.changes_sign_at_root(&root))
            .unwrap(),
        Classification::Decided(false)
    );
    assert_eq!(
        crate::support::under_classified_result(&policy(), || triple.changes_sign_at_root(&root))
            .unwrap(),
        Classification::Decided(true)
    );
}

proptest! {
    /// Count a root exactly when the nonzero endpoint signs differ. Either zero endpoint invalidates the bracket.
    #[test]
    fn linear_root_count_agrees_with_integer_endpoint_signs(
        constant in -32_i32..=32,
        slope in -32_i32..=32,
        start_n in 0_i32..=15,
        width_n in 1_i32..=16,
    ) {
        prop_assume!(slope != 0);
        let end_n = (start_n + width_n).min(16);
        prop_assume!(start_n < end_n);

        let p = polynomial(vec![r(constant), r(slope)]);
        let bracket = interval(q(start_n, 16), q(end_n, 16));
        let result = crate::support::under_classified_result(&policy(), || {
            p.root_count_in_interval(&bracket)
        });
        let left = 16 * constant + slope * start_n;
        let right = 16 * constant + slope * end_n;
        if left == 0 || right == 0 {
            prop_assert!(matches!(result, Err(ExactCurveError::Invalid {
                cause: CurveError::InvalidBezierAlgebraicParameter, ..
            })), "a root at a bound must invalidate this Sturm count");
        } else {
            let expected = usize::from(left.signum() != right.signum());
            prop_assert_eq!(result.unwrap(), Classification::Decided(expected));
        }
    }
}
