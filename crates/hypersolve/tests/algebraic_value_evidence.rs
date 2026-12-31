//! Exact value, sign and domain evidence under both root-evaluation policies.

#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
use fixture_order::real_order;

use hyperreal::Real;
use hypersolve::{
    AlgebraicRootAffineTransformStatus, AlgebraicRootArithmeticOp, AlgebraicRootArithmeticStatus,
    AlgebraicRootRationalEvaluationStatus, AlgebraicRootRationalImageStatus,
    AlgebraicRootRationalMap, AlgebraicRootRepresentation, PredicatePolicy,
    arithmetic_algebraic_root_representations, evaluate_polynomial_at_algebraic_root,
    evaluate_rational_expression_at_algebraic_root, transform_algebraic_root_affine,
    transform_algebraic_root_rational_image, transform_algebraic_root_rational_images,
};
use std::cmp::Ordering;

/// Shared exact roots and a policy context that counts consumed approximations.
#[path = "support/represented_roots.rs"]
mod represented_roots;
include!("support/hidden_positive.rs");

/// At x=1 the linear polynomial h*x equals h=2⁻²⁰⁴⁸ even when the sign of h is unresolved.
/// Evaluating the same polynomial at zero provides an independently decidable point result.
#[test]
fn horner_evaluation_retains_a_coefficient_with_unresolved_sign() {
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let h = hidden_positive();
        let polynomial = [Real::zero(), h.clone()];
        for x in [Real::one(), Real::zero()] {
            let point = AlgebraicRootRepresentation::from_exact_value(&x).unwrap();
            let value = evaluate_polynomial_at_algebraic_root(&point, &polynomial, policy);
            assert_eq!(
                value.exact_value,
                Some(if x == Real::zero() {
                    Real::zero()
                } else {
                    h.clone()
                })
            );
            if x == Real::one() {
                assert!(matches!(value.sign, None | Some(Ordering::Greater)));
            } else {
                assert_eq!(value.sign, Some(Ordering::Equal));
            }
        }
    }
}

/// A constant nonzero denominator may exhaust a sign decision. Only a genuine
/// zero can produce the certified-pole outcome, including after preparing or batching the map.
#[test]
fn rational_images_preserve_the_domain_of_a_tiny_nonzero_denominator() {
    let point = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let numerator = [Real::one()];
        for (den, zero) in [(hidden_positive(), false), (Real::zero(), true)] {
            let denominator = [den];
            let eval = evaluate_rational_expression_at_algebraic_root(
                &point,
                &numerator,
                &denominator,
                policy,
            );
            assert_eq!(
                eval.status == AlgebraicRootRationalEvaluationStatus::CertifiedZeroDenominator,
                zero
            );
            let prepared = AlgebraicRootRationalMap::new(
                point.polynomial_coefficients.clone(),
                numerator.to_vec(),
                denominator.to_vec(),
                policy,
            );
            let [batched] = transform_algebraic_root_rational_images(
                &point,
                [&numerator],
                &denominator,
                policy,
            );
            for image in [
                transform_algebraic_root_rational_image(&point, &numerator, &denominator, policy),
                prepared.transform(&point),
                batched,
            ] {
                assert_eq!(
                    image.status == AlgebraicRootRationalImageStatus::CertifiedZeroDenominator,
                    zero
                );
            }
        }
    }
}

/// Multiplying the selected positive root of x²−2 by h cannot yield exact zero.
#[test]
fn scalar_arithmetic_never_replaces_a_nonzero_product_with_zero() {
    let root = represented_roots::sqrt2();
    assert!(root.exact_point_witness().is_none());
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        let h = AlgebraicRootRepresentation::from_exact_value(&hidden_positive()).unwrap();
        let product = arithmetic_algebraic_root_representations(
            &root,
            Some(&h),
            AlgebraicRootArithmeticOp::Multiply,
            policy,
        );
        assert!(matches!(
            product.status,
            AlgebraicRootArithmeticStatus::Undecided
                | AlgebraicRootArithmeticStatus::ComputedRepresentation
        ));
        assert_ne!(product.exact_result, Some(Real::zero()));
    }
}

/// The affine map x ↦ h*x+1 is invertible. The distinct constant map x ↦ 1 has scale zero.
#[test]
fn affine_orientation_requires_certified_scale_evidence() {
    let root = represented_roots::sqrt2();
    for policy in [PredicatePolicy::APPROXIMATE_512, PredicatePolicy::STRICT] {
        for (scale, zero) in [(hidden_positive(), false), (Real::zero(), true)] {
            let image = transform_algebraic_root_affine(&root, scale, Real::one(), policy);
            assert_eq!(
                image.status == AlgebraicRootAffineTransformStatus::ZeroScale,
                zero
            );
        }
    }
}

/// Select the positive quadratic root between √(1/2 ± 2⁻²⁰⁴⁸).
/// The second quadratic optionally adds a distinct root just outside those bounds.
fn tightly_selected_quadratic(neighbor: bool) -> AlgebraicRootRepresentation {
    let half = represented_roots::q(1, 2);
    let epsilon = Real::from(2).powi_i64(-2048).unwrap();
    let coefficients = if neighbor {
        let next = &half + &epsilon * Real::from(2);
        vec![
            &half * &next,
            Real::zero(),
            -(&half + next),
            Real::zero(),
            Real::one(),
        ]
    } else {
        vec![-&half, Real::zero(), Real::one()]
    };
    let mut source = represented_roots::unchecked_root(
        coefficients,
        (&half - &epsilon).sqrt().unwrap(),
        (&half + &epsilon).sqrt().unwrap(),
    );
    source.constraint_index = 3;
    source.interval_index = 2;
    source.symbol = hypersolve::SymbolId(7);
    assert!(source.has_valid_local_evidence());
    source
}

/// Deny the new isolation attempt, then admit exactly one unit and retry the
/// same source. Directly ordered affine bounds require no new isolation.
#[test]
fn affine_enclosure_retries_after_a_refinement_denial() {
    use hypersolve::classification::{Classification, UncertaintyReason};
    use hypersolve::work_budget::{self, CancellationToken, WorkBudget, WorkKind};
    let source = tightly_selected_quadratic(false);
    let one = Real::one();
    let offset = Real::pi();
    let select = || hypersolve::represented_affine_coordinate(&[(&source, &one)], &offset);
    let denied = work_budget::with_budget(WorkBudget::ZERO, || {
        assert_eq!(
            select(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
        let image = transform_algebraic_root_affine(
            &source,
            one.clone(),
            offset.clone(),
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            image.status,
            AlgebraicRootAffineTransformStatus::BudgetExhausted
        );
        assert!(image.representation.is_none());
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let retry = work_budget::with_budget(
        WorkBudget {
            refinements: 1,
            promotions: 0,
        },
        select,
    );
    assert_eq!(retry.usage.refinements, 1);
    assert!(retry.result.unwrap().is_decided());
    let token = CancellationToken::new();
    let cancelled = work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        let image = transform_algebraic_root_affine(
            &source,
            one.clone(),
            offset.clone(),
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            image.status,
            AlgebraicRootAffineTransformStatus::BudgetExhausted
        );
        assert!(image.representation.is_none());
    });
    assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    let easy = work_budget::with_budget(WorkBudget::ZERO, || {
        transform_algebraic_root_affine(
            &represented_roots::sqrt2(),
            one,
            offset,
            PredicatePolicy::STRICT,
        )
    });
    assert_eq!(easy.usage.refinements, 0);
    assert_eq!(
        easy.result.unwrap().status,
        AlgebraicRootAffineTransformStatus::Transformed
    );
}

/// A translated simple root can be selected by its defining polynomial on
/// independently ordered bounds. Check the branch, coefficients and provenance.
#[test]
fn affine_image_recovers_a_separated_translated_root() {
    let source = tightly_selected_quadratic(false);
    let half = represented_roots::q(1, 2);
    for (scale, offset) in [
        (1, Real::pi()),
        (1, Real::from(3).sqrt().unwrap()),
        (-1, Real::pi()),
    ] {
        let expected = &offset + Real::from(scale) * half.clone().sqrt().unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let image =
                transform_algebraic_root_affine(&source, Real::from(scale), offset.clone(), policy);
            assert_eq!(
                image.status,
                AlgebraicRootAffineTransformStatus::Transformed
            );
            let image = image.representation.unwrap();
            assert!(image.has_valid_local_evidence());
            assert_eq!(image.symbol, source.symbol);
            assert_eq!(image.interval_index, source.interval_index);
            assert_eq!(image.constraint_index, source.constraint_index);
            assert_eq!(image.polynomial_coefficients.len(), 3);
            for (actual, expected) in image.polynomial_coefficients.iter().zip([
                &offset * &offset - &half,
                Real::from(-2) * &offset,
                Real::one(),
            ]) {
                represented_roots::assert_equal(actual, &expected);
            }
            if scale > 0 {
                represented_roots::assert_strictly_between(
                    &image.interval.lower,
                    &offset,
                    &expected,
                );
            } else {
                represented_roots::assert_strictly_between(
                    &image.interval.upper,
                    &expected,
                    &offset,
                );
            }
            represented_roots::assert_strictly_between(
                &expected,
                &image.interval.lower,
                &image.interval.upper,
            );
        }
    }
}

/// An enclosure containing both nearby roots cannot justify selecting either.
/// Preserve the original undecided payload through direct and arithmetic reports.
#[test]
fn affine_image_keeps_unresolved_translated_neighbors_distinct() {
    use hypersolve::classification::{Classification, UncertaintyReason};
    use hypersolve::{AlgebraicRootValidationStatus, represented_affine_coordinate};
    let source = tightly_selected_quadratic(true);
    let offset = Real::pi();
    let scalar = AlgebraicRootRepresentation::from_exact_value(&offset).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let image = transform_algebraic_root_affine(&source, Real::one(), offset.clone(), policy);
        assert_eq!(image.status, AlgebraicRootAffineTransformStatus::Undecided);
        let diagnostic = image.representation.unwrap();
        assert_eq!(
            diagnostic.validation.status,
            AlgebraicRootValidationStatus::Undecided
        );
        for (left, right) in [(&source, &scalar), (&scalar, &source)] {
            let sum = arithmetic_algebraic_root_representations(
                left,
                Some(right),
                AlgebraicRootArithmeticOp::Add,
                policy,
            );
            assert_eq!(sum.status, AlgebraicRootArithmeticStatus::Undecided);
            assert!(sum.exact_result.is_none());
            assert_eq!(sum.result_representation.as_ref(), Some(&diagnostic));
        }
    }
    assert_eq!(
        represented_affine_coordinate(&[(&source, &Real::one())], &offset),
        Classification::Uncertain(UncertaintyReason::Predicate)
    );
}

/// Select π ± 1/t at t = √(1/2). The two orientations have the same
/// defining equation (y−π)² = 2 but select different roots.
#[test]
fn mobius_image_recovers_the_selected_reciprocal_branch() {
    use hypersolve::{
        AlgebraicRootMobiusTransformStatus as Status, transform_algebraic_root_mobius,
    };
    let source = tightly_selected_quadratic(false);
    let offset = Real::pi();
    let half = represented_roots::q(1, 2);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for sign in [-1, 1] {
            let report = transform_algebraic_root_mobius(
                &source,
                offset.clone(),
                Real::from(sign),
                Real::one(),
                Real::zero(),
                policy,
            );
            assert_eq!(report.status, Status::Transformed, "{:?}", report.message);
            let image = report.representation.unwrap();
            assert!(image.has_valid_local_evidence());
            assert_eq!(
                (image.constraint_index, image.symbol, image.interval_index),
                (
                    source.constraint_index,
                    source.symbol,
                    source.interval_index
                )
            );
            let expected = &offset + Real::from(sign) * Real::from(2).sqrt().unwrap();
            represented_roots::assert_strictly_between(
                &expected,
                &image.interval.lower,
                &image.interval.upper,
            );
            let coefficients = [
                Real::one() - &half * &offset * &offset,
                offset.clone(),
                -&half,
            ];
            assert_eq!(image.polynomial_coefficients.len(), coefficients.len());
            for (actual, expected) in image.polynomial_coefficients.iter().zip(coefficients) {
                represented_roots::assert_equal(actual, &expected);
            }
            let inverse = transform_algebraic_root_mobius(
                &image,
                Real::zero(),
                Real::from(sign),
                Real::one(),
                -&offset,
                policy,
            );
            assert_eq!(inverse.status, Status::Transformed);
            represented_roots::assert_selects(
                &inverse.representation.unwrap(),
                &half.clone().sqrt().unwrap(),
            );
        }
        let pair = tightly_selected_quadratic(true);
        let report = transform_algebraic_root_mobius(
            &pair,
            offset.clone(),
            -Real::one(),
            Real::one(),
            Real::zero(),
            policy,
        );
        assert_eq!(report.status, Status::Undecided);
        assert_eq!(
            report.representation.unwrap().validation.status,
            hypersolve::AlgebraicRootValidationStatus::Undecided
        );
    }
}

/// Distinguish a selected pole from a pole in the outer interval, including
/// an unwitnessed singleton and a shared endpoint owned by just one partition.
#[test]
fn mobius_reports_a_certified_selected_pole() {
    use hypersolve::transform_algebraic_root_mobius;
    let two = Real::from(2);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for root in [
            AlgebraicRootRepresentation::from_exact_value(&two).unwrap(),
            represented_roots::point_isolator(&[-2, 1], two.clone()),
            represented_roots::root(&[6, -5, 1], Real::one(), two.clone()),
        ] {
            let report = transform_algebraic_root_mobius(
                &root,
                Real::zero(),
                Real::one(),
                Real::one(),
                -&two,
                policy,
            );
            assert_eq!(
                report.status,
                hypersolve::AlgebraicRootMobiusTransformStatus::CertifiedZeroDenominator
            );
            assert!(report.representation.is_none());
        }
        let other = represented_roots::root(&[6, -5, 1], two.clone(), Real::from(3));
        let report = transform_algebraic_root_mobius(
            &other,
            Real::zero(),
            Real::one(),
            Real::one(),
            -&two,
            policy,
        );
        assert_eq!(
            report.status,
            hypersolve::AlgebraicRootMobiusTransformStatus::Transformed
        );
        represented_roots::assert_selects(&report.representation.unwrap(), &Real::one());
        let radical = Real::from(2).sqrt().unwrap();
        let at_radical = AlgebraicRootRepresentation::from_exact_value(&radical).unwrap();
        let report = transform_algebraic_root_mobius(
            &at_radical,
            Real::zero(),
            Real::one(),
            Real::one(),
            -radical,
            policy,
        );
        assert_eq!(
            report.status,
            hypersolve::AlgebraicRootMobiusTransformStatus::CertifiedZeroDenominator
        );
        assert!(report.representation.is_none());
    }
}

/// Refusing the bisection that separates 3/2 from √2 says nothing about
/// a pole at the selected root. A fresh scope can isolate the reciprocal.
#[test]
fn mobius_foreign_pole_refinement_can_retry() {
    use hypersolve::{
        transform_algebraic_root_mobius,
        work_budget::{self, CancellationToken, WorkBudget, WorkKind},
    };
    let source = represented_roots::sqrt2();
    let map = || {
        transform_algebraic_root_mobius(
            &source,
            Real::zero(),
            Real::one(),
            Real::one(),
            represented_roots::q(-3, 2),
            PredicatePolicy::STRICT,
        )
    };
    let denied = work_budget::with_budget(WorkBudget::ZERO, || {
        let report = map();
        assert_eq!(
            report.status,
            hypersolve::AlgebraicRootMobiusTransformStatus::BudgetExhausted
        );
        assert!(report.representation.is_none());
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let token = CancellationToken::new();
    let cancelled = work_budget::with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        // Even a rational point needs permission to publish its exact witness.
        let point = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
        let report = transform_algebraic_root_mobius(
            &point,
            Real::zero(),
            Real::one(),
            Real::one(),
            Real::zero(),
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            report.status,
            hypersolve::AlgebraicRootMobiusTransformStatus::BudgetExhausted
        );
        assert!(report.representation.is_none());
    });
    assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
    let retry = work_budget::with_budget(WorkBudget::UNLIMITED, map);
    let report = retry.result.unwrap();
    assert_eq!(
        report.status,
        hypersolve::AlgebraicRootMobiusTransformStatus::Transformed
    );
    represented_roots::assert_selects(
        &report.representation.unwrap(),
        &(Real::from(-6) - Real::from(4) * Real::from(2).sqrt().unwrap()),
    );
}

/// For r just below √2, the positive root of (r²−2)y²+2ry+1
/// selects 1/(√2−r). Its other root is negative. Preserve the foreign
/// pole refusal for symbolic bounds and require successful separation
/// with the original rational bounds after a budget denial.
#[test]
fn mobius_unseparated_foreign_pole_does_not_certify_zero() {
    use hypersolve::{
        AlgebraicRootMobiusTransformStatus as Status, transform_algebraic_root_mobius,
        work_budget::{WorkBudget, WorkKind, with_budget},
    };
    use represented_roots::{int, ints, rational, sturm_root_count};
    let [lower, _] = Real::from(2)
        .sqrt()
        .unwrap()
        .certified_dyadic_interval(-2048)
        .unwrap();
    let r = Real::new(lower);
    let two = int(2);
    assert!(real_order(&(&r * &r), &two).is_lt() && real_order(&r, &int(1)).is_gt());
    let quadratic = [int(1), &two * &r, &r * &r - &two];
    let symbolic =
        represented_roots::unchecked_root(ints(&[-2, 0, 1]), int(1), represented_roots::sqrt(3));
    let source = represented_roots::sqrt2();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let map = |root| {
            transform_algebraic_root_mobius(
                root,
                Real::zero(),
                Real::one(),
                Real::one(),
                -r.clone(),
                policy,
            )
        };
        let report = map(&symbolic);
        assert_eq!(report.status, Status::DenominatorMayVanish);
        assert!(report.representation.is_none());
        let stopped = with_budget(
            WorkBudget {
                refinements: 64,
                promotions: 0,
            },
            || {
                let report = map(&source);
                assert_eq!(report.status, Status::BudgetExhausted);
                assert!(report.representation.is_none());
            },
        );
        assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(stopped.usage.refinements, 64);
        let retry = with_budget(WorkBudget::UNLIMITED, || map(&source));
        let report = retry.result.unwrap();
        assert_eq!(report.status, Status::Transformed);
        assert_eq!(retry.usage.refinements, 4096);
        let image = report.representation.unwrap();
        assert!(image.has_valid_local_evidence());
        assert_eq!(image.polynomial_coefficients, quadratic);
        let lo = rational(&image.interval.lower);
        let hi = rational(&image.interval.upper);
        assert!(lo.is_positive());
        assert_eq!(
            sturm_root_count(&quadratic.each_ref().map(rational), &lo, &hi),
            1
        );
    }
}

/// Both t+π and t−π have constant nonzero sign on the selected positive
/// branch. Their endpoint values can be too close to order after translation.
#[test]
fn mobius_accepts_a_same_sign_denominator_on_unordered_mapped_bounds() {
    use hypersolve::{
        AlgebraicRootMobiusTransformStatus as Status, transform_algebraic_root_mobius,
    };
    let source = tightly_selected_quadratic(false);
    let alpha = represented_roots::q(1, 2).sqrt().unwrap();
    for offset in [Real::pi(), -Real::pi()] {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report = transform_algebraic_root_mobius(
                &source,
                Real::zero(),
                Real::one(),
                Real::one(),
                offset.clone(),
                policy,
            );
            assert_eq!(report.status, Status::Transformed, "{:?}", report.message);
            let root = report.representation.unwrap();
            let expected = (Real::one() / (&alpha + &offset)).unwrap();
            represented_roots::assert_strictly_between(
                &expected,
                &root.interval.lower,
                &root.interval.upper,
            );
            // (1−offset*y)² − y²/2 = 0.
            let coefficients = [
                Real::one(),
                Real::from(-2) * &offset,
                &offset * &offset - represented_roots::q(1, 2),
            ];
            assert_eq!(root.polynomial_coefficients.len(), coefficients.len());
            for (actual, expected) in root.polynomial_coefficients.iter().zip(coefficients) {
                represented_roots::assert_equal(actual, &expected);
            }
        }
    }
}

/// Feed the same source-pole relation through the one-axis tensor quotient.
/// A foreign pole can be separated on retry; a selected pole is a boundary.
#[test]
fn mobius_tensor_ratio_preserves_pole_and_refinement_outcomes() {
    use hypersolve::{
        classification::{Classification, UncertaintyReason},
        represented_tensor_ratio,
        work_budget::{self, WorkBudget, WorkKind},
    };
    let num = represented_roots::tensor(&[1, 1], vec![Real::one()]);
    let den = represented_roots::tensor(&[2, 1], vec![represented_roots::q(-3, 2), Real::one()]);
    let pole = represented_roots::root(&[-3, 2], Real::one(), Real::from(2));
    assert_eq!(
        represented_tensor_ratio(&num, &den, &[pole]),
        Classification::Uncertain(UncertaintyReason::Boundary)
    );
    let sources = [represented_roots::sqrt2()];
    let ratio = || represented_tensor_ratio(&num, &den, &sources);
    let denied = work_budget::with_budget(WorkBudget::ZERO, || {
        assert_eq!(
            ratio(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    let image = represented_roots::decided(ratio());
    represented_roots::assert_selects(
        &image,
        &(Real::from(-6) - Real::from(4) * Real::from(2).sqrt().unwrap()),
    );
}

/// Empty and all-real reports have no point witnesses. Reuse must bind their
/// verdict to the current active equality, even when the row index survives an edit.
#[test]
fn retained_locus_checks_the_current_source_row() {
    use hypersolve::{
        AlgebraicRootRepresentationStatus as Status, Constraint, ConstraintKind, Expr, Problem,
        RootIsolationConfig, SymbolId, isolate_univariate_polynomial_roots_with_config,
        represent_univariate_algebraic_roots_from_reports,
    };
    let policy = PredicatePolicy::STRICT;
    for everywhere in [false, true] {
        let mut problem = Problem::default();
        let x = Expr::anonymous_symbol(SymbolId::from(problem.add_variable("x", Real::zero())));
        let source = if everywhere {
            Expr::int(0)
        } else {
            x.clone().powi(2) + Expr::int(1)
        };
        problem.add_constraint(Constraint::equality("source", source));
        let reports = isolate_univariate_polynomial_roots_with_config(
            &problem.analyze(),
            RootIsolationConfig {
                policy,
                ..Default::default()
            },
        );
        let replay = |p: &Problem| {
            represent_univariate_algebraic_roots_from_reports(&p.analyze(), &reports, policy)
                .remove(0)
                .status
        };
        assert_eq!(
            replay(&problem),
            if everywhere {
                Status::IdenticallyZero
            } else {
                Status::NoRealRoots
            }
        );
        problem.constraints[0].active = false;
        assert_eq!(replay(&problem), Status::MissingPolynomial);
        problem.constraints[0].active = true;
        problem.constraints[0].kind = ConstraintKind::GreaterThan;
        assert_eq!(replay(&problem), Status::MissingPolynomial);
        problem.constraints[0].kind = ConstraintKind::Equality;
        problem.constraints[0].residual = if everywhere {
            Expr::int(1)
        } else {
            x.powi(2) - Expr::int(1)
        };
        assert_eq!(replay(&problem), Status::InvalidEvidence);
        if !everywhere {
            problem.variables.clear();
            assert_eq!(replay(&problem), Status::MissingSymbol);
        }
        problem.constraints.clear();
        assert_eq!(replay(&problem), Status::MissingPolynomial);
    }
}

/// Both conjugates of x²−2 are required exactly once. Permuting their
/// selectors preserves the set. Duplicating, omitting or moving one changes it.
#[test]
fn retained_finite_census_replays_root_ownership_and_completeness() {
    use hypersolve::{
        AlgebraicRootRepresentationStatus as Status, Constraint, Expr, Problem,
        RootIsolationConfig, SymbolId, isolate_univariate_polynomial_roots_with_config,
        represent_univariate_algebraic_roots_from_reports,
    };
    let mut problem = Problem::default();
    let x = Expr::anonymous_symbol(SymbolId::from(problem.add_variable("x", Real::zero())));
    problem.add_constraint(Constraint::equality(
        "repeated conjugates",
        (x.powi(2) - Expr::int(2)).powi(2),
    ));
    let analysis = problem.analyze();
    let [original] =
        isolate_univariate_polynomial_roots_with_config(&analysis, RootIsolationConfig::default())
            .try_into()
            .unwrap();
    let replay = |row| {
        represent_univariate_algebraic_roots_from_reports(
            &analysis,
            &[row],
            PredicatePolicy::STRICT,
        )
        .remove(0)
        .status
    };
    let mut row = original.clone();
    assert_eq!(row.intervals.len(), 2);
    row.intervals.reverse();
    assert_eq!(replay(row), Status::Represented);
    let mut row = original.clone();
    row.intervals.pop();
    assert_eq!(replay(row), Status::InvalidEvidence);
    let mut row = original.clone();
    row.intervals[0] = row.intervals[1].clone();
    assert_eq!(replay(row), Status::InvalidEvidence);
    let mut row = original;
    row.intervals[0].lower = Real::from(-9);
    row.intervals[0].upper = Real::from(-8);
    assert_eq!(replay(row), Status::InvalidEvidence);
}

/// A reversed target has no admitted interval ordering. A point target admits
/// an equal exact image, and a distinct ordered interval proves exclusion.
#[test]
fn rational_map_pruning_checks_its_closed_target() {
    use hypersolve::{
        AlgebraicPolynomialValueInterval, transform_algebraic_root_rational_image_in_interval,
    };
    let source = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    let coefficients = [Real::one()];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let map = AlgebraicRootRationalMap::new(
            source.polynomial_coefficients.clone(),
            coefficients.to_vec(),
            coefficients.to_vec(),
            policy,
        );
        for (lower, upper) in [(2, 0), (1, 1), (2, 3)] {
            let target = AlgebraicPolynomialValueInterval {
                lower: Real::from(lower),
                upper: Real::from(upper),
            };
            for report in [
                map.transform_in_interval(&source, &target),
                transform_algebraic_root_rational_image_in_interval(
                    &source,
                    &coefficients,
                    &coefficients,
                    &target,
                    policy,
                ),
            ] {
                if lower > upper {
                    assert_eq!(
                        report.status,
                        AlgebraicRootRationalImageStatus::InvalidTargetInterval
                    );
                    assert!(report.representation.is_none());
                } else if lower == upper {
                    assert_eq!(report.status, AlgebraicRootRationalImageStatus::Transformed);
                } else {
                    assert_eq!(
                        report.status,
                        AlgebraicRootRationalImageStatus::ImageIntervalDisjoint
                    );
                }
            }
        }
    }
}

/// Only the explicitly qualified sign may round the hidden positive point to zero.
/// A strict pass of an approximate operation must leave the receipt untouched.
#[test]
fn tiny_point_terminal_records_approximation_only_when_authorized() {
    use hyperreal::RealSign;
    use hypersolve::{classification::Classification, represented_policy_sign};
    use represented_roots::{Mode, Policy};
    let point = AlgebraicRootRepresentation::from_exact_value(&hidden_positive()).unwrap();
    let policy = Policy::new(Mode::Approximate);
    assert_eq!(
        represented_policy_sign(&point, &policy),
        Classification::Decided(RealSign::Zero)
    );
    assert_eq!(policy.observed.get(), 1);
    for mode in [Mode::Strict, Mode::StrictPassOfApproximate] {
        let policy = Policy::new(mode);
        assert!(!matches!(
            represented_policy_sign(&point, &policy),
            Classification::Decided(RealSign::Zero)
        ));
        assert_eq!(policy.observed.get(), 0);
    }
}

/// Stored exact witnesses use closed bounds. A bare partition instead excludes
/// its lower endpoint, even when that endpoint is another polynomial root.
#[test]
fn retained_census_respects_witnessed_and_partitioned_endpoints() {
    use hypersolve::{
        AlgebraicRootRepresentationStatus as Status, Constraint, Expr, IsolatedRootInterval,
        Problem, RootIsolationConfig, SymbolId, isolate_univariate_polynomial_roots_with_config,
        represent_univariate_algebraic_roots_from_reports,
    };
    let mut problem = Problem::default();
    let x = Expr::anonymous_symbol(SymbolId::from(problem.add_variable("x", Real::zero())));
    problem.add_constraint(Constraint::equality(
        "zero and two",
        x.clone() * (x - Expr::int(2)),
    ));
    let analysis = problem.analyze();
    let mut reports =
        isolate_univariate_polynomial_roots_with_config(&analysis, RootIsolationConfig::default());
    let interval = |lower: i64, upper: i64, point: Option<i64>| IsolatedRootInterval {
        lower: Real::from(lower),
        upper: Real::from(upper),
        exact_root: point.map(Real::from),
        distinct_root_count: 1,
    };
    for (second, expected) in [
        (interval(2, 3, Some(2)), Status::Represented),
        (interval(0, 2, None), Status::Represented),
        (interval(0, 2, Some(2)), Status::InvalidEvidence),
        (interval(2, 3, None), Status::InvalidEvidence),
    ] {
        reports[0].intervals = vec![interval(0, 0, Some(0)), second];
        assert_eq!(
            represent_univariate_algebraic_roots_from_reports(
                &analysis,
                &reports,
                PredicatePolicy::STRICT
            )[0]
            .status,
            expected
        );
    }
}

/// A nonzero constant term excludes zero from every root of x²±x−1.
/// The interval (−1, 1] selects one root in each case, with opposite signs.
/// Both quotient identities need only the nonvanishing proof.
#[test]
fn quotient_identities_use_nonvanishing_without_ordering_the_root() {
    let zero = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
    for linear in [-1, 1] {
        let root = represented_roots::root(&[-1, linear, 1], (-1).into(), 1.into());
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for (left, expected) in [(&zero, Real::zero()), (&root, Real::one())] {
                let report = arithmetic_algebraic_root_representations(
                    left,
                    Some(&root),
                    AlgebraicRootArithmeticOp::Divide,
                    policy,
                );
                assert_eq!(
                    report.status,
                    AlgebraicRootArithmeticStatus::ComputedExactRationalWitness
                );
                assert_eq!(report.exact_result, Some(expected));
                assert!(report.result_representation.is_none());
            }
        }
    }
}

/// Witnessed, identical and independent selections of zero are proved poles.
/// An undecided constant term in x−h with h=2⁻²⁰⁴⁸ cannot certify a pole.
#[test]
fn arithmetic_division_distinguishes_a_selected_zero_from_an_unresolved_domain() {
    let zero = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
    let one = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    let tiny_point = AlgebraicRootRepresentation::from_exact_value(&hidden_positive()).unwrap();
    let selected_zero = represented_roots::root(&[0, 1, 1], (-1).into(), 1.into());
    let other = represented_roots::sqrt2();
    let tiny = represented_roots::unchecked_root(
        vec![-hidden_positive(), Real::one()],
        (-1).into(),
        1.into(),
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (left, right) in [
            (&one, &zero),
            (&other, &zero),
            (&zero, &selected_zero),
            (&one, &selected_zero),
            (&tiny_point, &selected_zero),
            (&selected_zero, &selected_zero),
            (&other, &selected_zero),
        ] {
            let report = arithmetic_algebraic_root_representations(
                left,
                Some(right),
                AlgebraicRootArithmeticOp::Divide,
                policy,
            );
            assert_eq!(
                report.status,
                AlgebraicRootArithmeticStatus::CertifiedZeroDenominator
            );
            assert!(report.exact_result.is_none() && report.result_representation.is_none());
        }
        for (left, expected) in [(&zero, Real::zero()), (&tiny, Real::one())] {
            let report = arithmetic_algebraic_root_representations(
                left,
                Some(&tiny),
                AlgebraicRootArithmeticOp::Divide,
                policy,
            );
            match report.status {
                AlgebraicRootArithmeticStatus::ComputedExactRationalWitness => {
                    assert_eq!(report.exact_result, Some(expected))
                }
                AlgebraicRootArithmeticStatus::Undecided => assert!(report.exact_result.is_none()),
                status => panic!("unexpected tiny-divisor outcome {status:?}"),
            }
            assert!(report.result_representation.is_none());
        }
    }
}

/// A proved pole still requires admitted operands and an available work
/// scope. Retrying the original roots recovers the domain diagnostic.
#[test]
fn zero_denominator_preserves_admission_and_work_failures() {
    use hypersolve::work_budget::{self, WorkBudget, WorkKind};
    let zero = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
    let one = AlgebraicRootRepresentation::from_exact_value(&Real::one()).unwrap();
    let mut stale = one.clone();
    stale.polynomial_coefficients[0] = Real::zero();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let divide = |left: &AlgebraicRootRepresentation| {
            arithmetic_algebraic_root_representations(
                left,
                Some(&zero),
                AlgebraicRootArithmeticOp::Divide,
                policy,
            )
        };
        let invalid = divide(&stale);
        assert_eq!(
            invalid.status,
            AlgebraicRootArithmeticStatus::InvalidEvidence
        );
        assert!(invalid.exact_result.is_none() && invalid.result_representation.is_none());
        let denied = work_budget::with_budget(WorkBudget::ZERO, || {
            work_budget::consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
            let report = divide(&one);
            assert_eq!(
                report.status,
                AlgebraicRootArithmeticStatus::BudgetExhausted
            );
            assert!(report.exact_result.is_none() && report.result_representation.is_none());
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        let retry = work_budget::with_budget(WorkBudget::ZERO, || divide(&one));
        assert_eq!(retry.usage.promotions, 0);
        assert_eq!(
            retry.result.unwrap().status,
            AlgebraicRootArithmeticStatus::CertifiedZeroDenominator
        );
    }
}
