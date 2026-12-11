//! Exact value, sign and domain evidence under both root-evaluation policies.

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
            let point = AlgebraicRootRepresentation::from_exact_value(&x);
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
    let point = AlgebraicRootRepresentation::from_exact_value(&Real::one());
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
                &point.polynomial_coefficients,
                &numerator,
                &denominator,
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
        let h = AlgebraicRootRepresentation::from_exact_value(&hidden_positive());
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
    let source = AlgebraicRootRepresentation::from_exact_value(&Real::one());
    let coefficients = [Real::one()];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let map = AlgebraicRootRationalMap::new(
            &source.polynomial_coefficients,
            &coefficients,
            &coefficients,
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
    let point = AlgebraicRootRepresentation::from_exact_value(&hidden_positive());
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
    let zero = AlgebraicRootRepresentation::from_exact_value(&Real::zero());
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
    let zero = AlgebraicRootRepresentation::from_exact_value(&Real::zero());
    let one = AlgebraicRootRepresentation::from_exact_value(&Real::one());
    let tiny_point = AlgebraicRootRepresentation::from_exact_value(&hidden_positive());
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
    let zero = AlgebraicRootRepresentation::from_exact_value(&Real::zero());
    let one = AlgebraicRootRepresentation::from_exact_value(&Real::one());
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
