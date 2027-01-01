//! Repeated roots, ownership and degree drops over independently selected bases.

use super::*;
use crate::algebraic_fiber::polynomial_matrix;
use crate::algebraic_fiber::tests::{rational, real, represented_exact_root, represented_root};

/// Count distinct roots of a quartic with a repeated selected factor on three intervals under
/// either sign of the polynomial.
#[test]
fn sturm_rows_preserve_variations_and_repeated_roots() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for scale_sign in [-1_i64, 1] {
            let root = represented_root(
                vec![real(-2), Real::zero(), Real::one()],
                Real::one(),
                real(2),
                policy,
            );
            let mut field = LocalAlgebraicField::new(&root, policy).unwrap();
            let element =
                |coefficients| LocalFieldElement::from_polynomial(coefficients, &field).unwrap();
            let one = element(vec![Real::one()]);
            let selected_factor = vec![element(vec![Real::zero(), real(-1)]), one.clone()];
            let mut polynomial = vec![element(vec![real(-scale_sign), real(scale_sign)])];
            // Either sign of (alpha-1)*(u+1/2)*(u-alpha)^2*(u-3).
            // Positive row scaling must retain all three distinct roots.
            for factor in [
                vec![element(vec![rational(1, 2)]), one.clone()],
                selected_factor.clone(),
                selected_factor,
                vec![element(vec![real(-3)]), one],
            ] {
                polynomial = polynomial_matrix::multiply(&polynomial, &factor, &mut field).unwrap();
            }
            let sequence = local_sturm_sequence(polynomial, &mut field).unwrap();
            for (lower, upper, expected) in [
                (real(-1), real(4), 3),
                (Real::zero(), real(2), 1),
                (rational(3, 2), real(2), 0),
            ] {
                assert!(
                    matches!(count_local_sturm_sequence_roots(&sequence, &lower, &upper, &mut field).unwrap(), LocalRootCountOutcome::Counted { count, .. } if count == expected)
                );
            }
            assert_eq!(field.certainty, Certainty::Exact);
        }
    }
}

/// Count a repeated contact between the selected cube roots of 1/2 and 1/4 on either axis and
/// check a disjoint interval.
#[test]
fn local_field_sturm_counts_even_multiplicity_in_both_orientations() {
    // alpha = cbrt(1/2), beta = alpha^2 = cbrt(1/4).
    let relation = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(1)],
        vec![],
        vec![real(0), real(-2)],
        vec![],
        vec![real(1)],
    ]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-1), real(0), real(0), real(2)],
            rational(3, 4),
            rational(4, 5),
            policy,
        );
        let beta = represented_root(
            vec![real(-1), real(0), real(0), real(4)],
            rational(3, 5),
            rational(2, 3),
            policy,
        );

        let retained_first = count_bivariate_fiber_roots_at_algebraic_parameter(
            &relation,
            CurveResultantParameter::First,
            &alpha,
            &beta.interval.lower,
            &beta.interval.upper,
            policy,
        );
        assert_eq!(
            retained_first.status,
            AlgebraicFiberRootCountStatus::Counted
        );
        assert_eq!(retained_first.distinct_root_count, Some(1));
        assert_eq!(retained_first.certainty, Certainty::Exact);

        let retained_second = count_bivariate_fiber_roots_at_algebraic_parameter(
            &relation,
            CurveResultantParameter::Second,
            &beta,
            &alpha.interval.lower,
            &alpha.interval.upper,
            policy,
        );
        assert_eq!(
            retained_second.status,
            AlgebraicFiberRootCountStatus::Counted
        );
        assert_eq!(retained_second.distinct_root_count, Some(1));
        assert_eq!(retained_second.certainty, Certainty::Exact);

        let empty_interval = count_bivariate_fiber_roots_at_algebraic_parameter(
            &relation,
            CurveResultantParameter::First,
            &alpha,
            &real(0),
            &rational(1, 2),
            policy,
        );
        assert_eq!(
            empty_interval.status,
            AlgebraicFiberRootCountStatus::Counted
        );
        assert_eq!(empty_interval.distinct_root_count, Some(0));
    }
}

/// Check the benchmark's eight unsorted, overlapping intervals and a reversed
/// interval in one batch. Cubing the positive endpoints gives each expected
/// count independently of both the single and batched implementations.
#[test]
fn local_field_sturm_batches_candidate_intervals_without_changing_reports() {
    // At alpha = cbrt(1/2), this relation specializes to
    // (beta-alpha^2)^2. The sole distinct beta root is cbrt(1/4).
    let relation = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(1)],
        vec![],
        vec![real(0), real(-2)],
        vec![],
        vec![real(1)],
    ]);
    let zero = real(0);
    let half = rational(1, 2);
    let three_fifths = rational(3, 5);
    let two_thirds = rational(2, 3);
    let one = real(1);
    let reversed_lower = rational(4, 5);
    let reversed_upper = rational(3, 4);
    let intervals = [
        (&zero, &half),
        (&three_fifths, &two_thirds),
        (&two_thirds, &one),
        (&reversed_lower, &reversed_upper),
        (&rational(1, 10), &rational(11, 20)),
        (&rational(31, 50), &rational(13, 20)),
        (&rational(7, 10), &rational(9, 10)),
        (&rational(29, 50), &rational(33, 50)),
        (&rational(1, 4), &rational(3, 4)),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-1), real(0), real(0), real(2)],
            rational(3, 4),
            rational(4, 5),
            policy,
        );
        let batched = count_bivariate_fiber_roots_at_algebraic_parameter_intervals(
            &relation,
            CurveResultantParameter::First,
            &alpha,
            &intervals,
            policy,
        )
        .expect("reserve fiber count batch");
        assert_eq!(batched.len(), intervals.len());
        for ((lower, upper), batch_report) in intervals.iter().zip(&batched) {
            let independent = count_bivariate_fiber_roots_at_algebraic_parameter(
                &relation,
                CurveResultantParameter::First,
                &alpha,
                lower,
                upper,
                policy,
            );
            assert_eq!(batch_report.status, independent.status);
            assert_eq!(
                batch_report.distinct_root_count,
                independent.distinct_root_count
            );
            if batch_report.status != AlgebraicFiberRootCountStatus::InvalidInterval {
                assert_eq!(
                    batch_report.sturm_sequence_length,
                    independent.sturm_sequence_length
                );
            }
            assert_eq!(batch_report.certainty, independent.certainty);
        }
        for (index, count) in [
            (0, 0),
            (1, 1),
            (2, 0),
            (4, 0),
            (5, 1),
            (6, 0),
            (7, 1),
            (8, 1),
        ] {
            let report = &batched[index];
            assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
            assert_ne!(report.certainty, Certainty::Approximate);
            assert_eq!(report.distinct_root_count, Some(count), "interval {index}");
        }
        assert_eq!(batched[3].distinct_root_count, None);
        assert_eq!(
            batched[3].status,
            AlgebraicFiberRootCountStatus::InvalidInterval
        );
    }
}

/// Require one endpoint-root report per interval for a double root on either boundary, on both
/// axes and with two base presentations.
#[test]
fn local_field_sturm_batches_preserve_endpoint_reports_in_both_orientations() {
    let retained_first = BivariatePolynomial::new(vec![vec![real(1), real(-2), real(1)]]);
    let retained_second =
        BivariatePolynomial::new(vec![vec![real(1)], vec![real(-2)], vec![real(1)]]);
    let zero = real(0);
    let one = real(1);
    let two = real(2);
    let three = real(3);
    let intervals = [(&one, &two), (&one, &three), (&zero, &one)];

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for defining_polynomial in [
            vec![real(-2), real(0), real(1)],
            vec![real(6), real(-2), real(-3), real(1)],
        ] {
            let retained_root = represented_root(defining_polynomial, real(1), real(2), policy);
            for (relation, retained_parameter) in [
                (&retained_first, CurveResultantParameter::First),
                (&retained_second, CurveResultantParameter::Second),
            ] {
                let batched = count_bivariate_fiber_roots_at_algebraic_parameter_intervals(
                    relation,
                    retained_parameter,
                    &retained_root,
                    &intervals,
                    policy,
                )
                .expect("reserve fiber count batch");
                assert_eq!(batched.len(), intervals.len());
                for ((lower, upper), batch_report) in intervals.iter().zip(&batched) {
                    let independent = count_bivariate_fiber_roots_at_algebraic_parameter(
                        relation,
                        retained_parameter,
                        &retained_root,
                        lower,
                        upper,
                        policy,
                    );
                    assert_eq!(batch_report, &independent);
                    assert_eq!(batch_report.certainty, Certainty::Exact);
                }
                assert!(batched.iter().all(|report| {
                    report.status == AlgebraicFiberRootCountStatus::EndpointRoot
                        && report.distinct_root_count.is_none()
                }));
            }
        }
    }
}

/// Recognize an identically vanishing specialization and leave its distinct-root count
/// unspecified.
#[test]
fn local_field_sturm_reports_an_identically_zero_specialization() {
    let policy = PredicatePolicy::STRICT;
    let alpha = represented_root(
        vec![real(-1), real(0), real(2)],
        rational(2, 3),
        rational(3, 4),
        policy,
    );
    let defining = BivariatePolynomial::new(vec![vec![real(-1)], vec![real(0)], vec![real(2)]]);
    let report = count_bivariate_fiber_roots_at_algebraic_parameter(
        &defining,
        CurveResultantParameter::First,
        &alpha,
        &real(0),
        &real(1),
        policy,
    );
    assert_eq!(
        report.status,
        AlgebraicFiberRootCountStatus::IdenticallyZeroFiber
    );
    assert_eq!(report.distinct_root_count, None);
}

/// Select √2 from a reducible cubic and check fiber and common-root counts over the selected
/// factor.
#[test]
fn local_field_sturm_handles_a_reducible_defining_polynomial() {
    // (a^2 - 2)(a - 3) defines sqrt(2) locally on (7/5, 3/2).
    // The quotient by the whole cubic is not a field, so this exercises
    // denominator signing and exact common-root zero detection at the
    // selected factor rather than assuming global irreducibility.
    let relation = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(1)],
        vec![real(0), real(-2)],
        vec![real(1)],
    ]);
    let repeated_two_root_fiber = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(0), real(0), real(1)],
        vec![real(0), real(0), real(-2)],
        vec![real(1)],
    ]);
    let common_first =
        BivariatePolynomial::new(vec![vec![real(0), real(0), real(1)], vec![real(-1)]]);
    let common_second = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(1), real(1)],
        vec![real(-1), real(-1)],
    ]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(6), real(-2), real(-3), real(1)],
            rational(7, 5),
            rational(3, 2),
            policy,
        );
        for retained_parameter in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            let report = count_bivariate_fiber_roots_at_algebraic_parameter(
                &relation,
                retained_parameter,
                &alpha,
                &real(1),
                &real(2),
                policy,
            );
            assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
            assert_eq!(report.distinct_root_count, Some(1));
            assert_eq!(report.certainty, Certainty::Exact);
        }

        let two_roots = count_bivariate_fiber_roots_at_algebraic_parameter(
            &repeated_two_root_fiber,
            CurveResultantParameter::First,
            &alpha,
            &real(-2),
            &real(2),
            policy,
        );
        assert_eq!(two_roots.status, AlgebraicFiberRootCountStatus::Counted);
        assert_eq!(two_roots.distinct_root_count, Some(2));
        assert_eq!(two_roots.certainty, Certainty::Exact);

        let common = count_bivariate_common_fiber_roots_at_algebraic_parameter(
            &common_first,
            &common_second,
            CurveResultantParameter::First,
            &alpha,
            &real(1),
            &rational(5, 4),
            policy,
        );
        assert_eq!(common.status, AlgebraicFiberRootCountStatus::Counted);
        assert_eq!(common.distinct_root_count, Some(1));
        assert_eq!(common.certainty, Certainty::Exact);
    }
}

/// Count common roots after both generic leading terms vanish at the selected base, using either
/// axis as the retained coordinate.
#[test]
fn local_field_gcd_handles_specialized_degree_drops_in_both_orientations() {
    // A=2*a^3-1 and B=4*b^3-1 vanish at alpha=cuberoot(1/2)
    // and beta=alpha^2=cuberoot(1/4). Both equations have generic degree
    // three in either fiber, but their A*B leading terms disappear at the
    // selected retained root. The specialized GCD is b-a^2 (or b-a^2 as
    // a polynomial in a), so generic-degree subresultants are unnecessary.
    let first = BivariatePolynomial::new(vec![
        vec![real(1), real(1), real(0), real(-4)],
        vec![],
        vec![real(-1)],
        vec![real(-2), real(0), real(0), real(8)],
    ]);
    let second = BivariatePolynomial::new(vec![
        vec![real(1), real(2), real(0), real(-4)],
        vec![],
        vec![real(-2)],
        vec![real(-2), real(0), real(0), real(8)],
    ]);
    let rootless_after_drop = BivariatePolynomial::new(vec![
        vec![real(1), real(0), real(-1)],
        vec![],
        vec![],
        vec![real(0), real(0), real(2)],
    ]);
    let beta_defining = BivariatePolynomial::new(vec![vec![real(-1), real(0), real(0), real(4)]]);
    let alpha_defining =
        BivariatePolynomial::new(vec![vec![real(-1)], vec![], vec![], vec![real(2)]]);
    let alpha_relation =
        BivariatePolynomial::new(vec![vec![real(0), real(1)], vec![], vec![real(-1)]]);

    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let alpha = represented_root(
            vec![real(-1), real(0), real(0), real(2)],
            rational(3, 4),
            rational(4, 5),
            policy,
        );
        let beta = represented_root(
            vec![real(-1), real(0), real(0), real(4)],
            rational(3, 5),
            rational(2, 3),
            policy,
        );
        for (retained_parameter, retained_root, lower, upper) in [
            (
                CurveResultantParameter::First,
                &alpha,
                &beta.interval.lower,
                &beta.interval.upper,
            ),
            (
                CurveResultantParameter::Second,
                &beta,
                &alpha.interval.lower,
                &alpha.interval.upper,
            ),
        ] {
            let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
                &first,
                &second,
                retained_parameter,
                retained_root,
                lower,
                upper,
                policy,
            );
            assert_eq!(report.status, AlgebraicFiberRootCountStatus::Counted);
            assert_eq!(report.distinct_root_count, Some(1));
            assert_eq!(report.certainty, Certainty::Exact);
        }

        let rootless = count_bivariate_common_fiber_roots_at_algebraic_parameter(
            &rootless_after_drop,
            &beta_defining,
            CurveResultantParameter::First,
            &alpha,
            &beta.interval.lower,
            &beta.interval.upper,
            policy,
        );
        assert_eq!(rootless.status, AlgebraicFiberRootCountStatus::Counted);
        assert_eq!(rootless.distinct_root_count, Some(0));

        let one_zero_equation = count_bivariate_common_fiber_roots_at_algebraic_parameter(
            &alpha_defining,
            &alpha_relation,
            CurveResultantParameter::First,
            &alpha,
            &beta.interval.lower,
            &beta.interval.upper,
            policy,
        );
        assert_eq!(
            one_zero_equation.status,
            AlgebraicFiberRootCountStatus::Counted
        );
        assert_eq!(one_zero_equation.distinct_root_count, Some(1));

        let both_zero = count_bivariate_common_fiber_roots_at_algebraic_parameter(
            &alpha_defining,
            &alpha_defining,
            CurveResultantParameter::First,
            &alpha,
            &beta.interval.lower,
            &beta.interval.upper,
            policy,
        );
        assert_eq!(
            both_zero.status,
            AlgebraicFiberRootCountStatus::IdenticallyZeroFiber
        );
    }
}

/// Compare closed and endpoint-reporting counts at repeated and simple boundary roots. Check
/// reversed bounds, a π coefficient and invalid root evidence.
#[test]
fn local_field_sturm_reports_rational_endpoint_roots_and_input_boundaries() {
    let policy = PredicatePolicy::STRICT;
    let half = rational(1, 2);
    let alpha = represented_exact_root(half.clone(), policy);
    let relation = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(1)],
        vec![real(0), real(-2)],
        vec![real(1)],
    ]);

    let counted = count_bivariate_fiber_roots_at_algebraic_parameter(
        &relation,
        CurveResultantParameter::First,
        &alpha,
        &real(0),
        &real(1),
        policy,
    );
    assert_eq!(counted.status, AlgebraicFiberRootCountStatus::Counted);
    assert_eq!(counted.distinct_root_count, Some(1));

    let endpoint = count_bivariate_fiber_roots_at_algebraic_parameter(
        &relation,
        CurveResultantParameter::First,
        &alpha,
        &half,
        &real(1),
        policy,
    );
    assert_eq!(endpoint.status, AlgebraicFiberRootCountStatus::EndpointRoot);
    let repeated_endpoint_owned = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
        &relation,
        CurveResultantParameter::First,
        &alpha,
        &half,
        &real(1),
        policy,
    );
    assert_eq!(
        repeated_endpoint_owned.status,
        AlgebraicFiberRootCountStatus::Counted
    );
    assert_eq!(repeated_endpoint_owned.distinct_root_count, Some(1));

    // b(b-a)(b-1) has three distinct roots at a=1/2. The closed
    // contract owns rational roots at either bound and counts each once.
    let endpoint_owned_relation = BivariatePolynomial::new(vec![
        vec![real(0), real(0), real(-1), real(1)],
        vec![real(0), real(1), real(-1)],
    ]);
    let lower_closed = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
        &endpoint_owned_relation,
        CurveResultantParameter::First,
        &alpha,
        &real(0),
        &rational(3, 4),
        policy,
    );
    assert_eq!(lower_closed.status, AlgebraicFiberRootCountStatus::Counted);
    assert_eq!(lower_closed.distinct_root_count, Some(2));
    let both_closed = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
        &endpoint_owned_relation,
        CurveResultantParameter::First,
        &alpha,
        &real(0),
        &real(1),
        policy,
    );
    assert_eq!(both_closed.status, AlgebraicFiberRootCountStatus::Counted);
    assert_eq!(both_closed.distinct_root_count, Some(3));

    let reversed = count_bivariate_fiber_roots_at_algebraic_parameter(
        &relation,
        CurveResultantParameter::First,
        &alpha,
        &real(1),
        &real(0),
        policy,
    );
    assert_eq!(
        reversed.status,
        AlgebraicFiberRootCountStatus::InvalidInterval
    );

    let real_coefficient = count_bivariate_fiber_roots_at_algebraic_parameter(
        &BivariatePolynomial::new(vec![vec![Real::pi(), real(1)]]),
        CurveResultantParameter::First,
        &alpha,
        &real(0),
        &real(1),
        policy,
    );
    assert_eq!(
        real_coefficient.status,
        AlgebraicFiberRootCountStatus::Counted
    );
    assert_eq!(real_coefficient.distinct_root_count, Some(0));

    let mut nonunit = alpha;
    nonunit.interval.distinct_root_count = 2;
    let invalid = count_bivariate_fiber_roots_at_algebraic_parameter(
        &relation,
        CurveResultantParameter::First,
        &nonunit,
        &real(0),
        &real(1),
        policy,
    );
    assert_eq!(
        invalid.status,
        AlgebraicFiberRootCountStatus::InvalidEvidence
    );
}
