//! Retained image equations for rational maps on fibers over the positive root of x² − 2.

/// Independent Sturm selection for the shared positive square-root base.
#[path = "support/represented_roots.rs"]
mod represented_roots;

use hyperlimit::{Certainty, PredicatePolicy};
use hyperreal::Real;
use hypersolve::bivariate_arithmetic::{bivariate_specialize_first, bivariate_swap_parameters};
use hypersolve::*;

/// Lift a ragged ascending-power integer grid into the authored bivariate equation.
fn p(rows: &[&[i64]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|r| r.iter().copied().map(Real::from).collect())
            .collect(),
    )
}

/// Permit the small local norms and both degrees of the retained quadratic base.
fn config() -> AlgebraicFiberPolynomialImageProjectionConfig {
    AlgebraicFiberPolynomialImageProjectionConfig {
        max_fiber_degree: 8,
        max_retained_degree: 8,
        max_image_degree_bound: 8,
    }
}

/// Check every coefficient up to one nonzero rational scale, treating omitted entries as zero.
/// The expected polynomial must have a nonzero coefficient.
fn proportional(actual: &BivariatePolynomial, expected: &BivariatePolynomial) {
    let get = |p: &BivariatePolynomial, i: usize, j: usize| {
        p.coefficients
            .get(i)
            .and_then(|row| row.get(j))
            .cloned()
            .unwrap_or_else(Real::zero)
    };
    let (i, j, unit) = expected
        .coefficients
        .iter()
        .enumerate()
        .find_map(|(i, row)| {
            row.iter()
                .enumerate()
                .find(|(_, x)| !x.definitely_zero())
                .map(|(j, x)| (i, j, x.clone()))
        })
        .unwrap();
    let factor = (get(actual, i, j) / unit).unwrap();
    assert!(!factor.exact_rational_normal_form().unwrap().is_zero());
    let width = actual
        .coefficients
        .iter()
        .chain(&expected.coefficients)
        .map(Vec::len)
        .max()
        .unwrap();
    for i in 0..actual.coefficients.len().max(expected.coefficients.len()) {
        for j in 0..width {
            assert!(
                (get(actual, i, j) - &factor * get(expected, i, j))
                    .exact_rational_normal_form()
                    .unwrap()
                    .is_zero()
            );
        }
    }
}

/// Check mixed and coincident images coefficient by coefficient with either retained input axis.
#[test]
fn mixed_images_keep_the_base_field_on_both_axes() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (f, n, d, expected) in [
            // y^3=x, z=x+y => z^3-3*x*z^2+6*z-3*x, x^2=2.
            (
                p(&[&[0, 0, 0, 1], &[-1]]),
                p(&[&[0, 1], &[1]]),
                p(&[&[1]]),
                p(&[&[0, 6, 0, 1], &[-3, 0, -3]]),
            ),
            // y^2=3, z=(x+y)/(1+y) => -2*z^2+(6-2*x)*z-1.
            (
                p(&[&[-3, 0, 1]]),
                p(&[&[0, 1], &[1]]),
                p(&[&[1, 1]]),
                p(&[&[-1, 6, -2], &[0, -2]]),
            ),
            // The two y roots have the same image y^2=x.
            (
                p(&[&[0, 0, 1], &[-1]]),
                p(&[&[0, 0, 1]]),
                p(&[&[1]]),
                p(&[&[2, 0, 1], &[0, -2]]),
            ),
        ] {
            for swap in [false, true] {
                let oriented = |value: &BivariatePolynomial| {
                    if swap {
                        bivariate_swap_parameters(value).unwrap()
                    } else {
                        value.clone()
                    }
                };
                let report = project_algebraic_fiber_rational_image_relation(
                    &oriented(&f),
                    if swap {
                        CurveResultantParameter::Second
                    } else {
                        CurveResultantParameter::First
                    },
                    &oriented(&n),
                    &oriented(&d),
                    &represented_roots::sqrt2(),
                    config(),
                    policy,
                );
                assert_eq!(
                    report.status,
                    AlgebraicFiberPolynomialImageProjectionStatus::Constructed
                );
                assert_eq!(report.certainty, Certainty::Exact);
                assert!(report.coefficients.is_empty(), "no global image norm");
                assert!(report.identically_zero_fiber_factor.is_none());
                proportional(report.retained_relation.as_ref().unwrap(), &expected);
            }
        }
    }
}

/// Remove a common zero from the image norm and retain the excluded source factor.
#[test]
fn source_poles_and_zero_image_components_remain_explicit() {
    // F=y(y^2-x); N=y(x+y), D=y. The undefined y=0 source cannot
    // contribute the entire image line after saturation.
    let report = project_algebraic_fiber_rational_image_relation(
        &p(&[&[0, 0, 0, 1], &[0, -1]]),
        CurveResultantParameter::First,
        &p(&[&[0, 0, 1], &[0, 1]]),
        &p(&[&[0, 1]]),
        &represented_roots::sqrt2(),
        config(),
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        report.status,
        AlgebraicFiberPolynomialImageProjectionStatus::Constructed
    );
    proportional(
        report.retained_relation.as_ref().unwrap(),
        // The norm retains Norm(y)=-x, a nonzero field unit at sqrt(2):
        // -x*((z-x)^2-x) = 2+4*z-2*x-x*z^2.
        &p(&[&[2, 4], &[-2, 0, -1]]),
    );
    proportional(
        report.identically_zero_fiber_factor.as_ref().unwrap(),
        &p(&[&[0, 1]]),
    );
    let all_zero = project_algebraic_fiber_rational_image_relation(
        &p(&[&[0, 0, 1], &[-1]]),
        CurveResultantParameter::First,
        &p(&[&[0]]),
        &p(&[&[0]]),
        &represented_roots::sqrt2(),
        config(),
        PredicatePolicy::STRICT,
    );
    assert_eq!(
        all_zero.status,
        AlgebraicFiberPolynomialImageProjectionStatus::IdenticallyZeroImageRelation
    );
    assert!(all_zero.retained_relation.is_none());
}

/// Saturating a repeated base-dependent pole returns its full source multiplicity
/// in authored axis order. The residual equation uses (base, image) order even
/// when the authored axes are reversed. A pure pole at the surviving source
/// point leaves a nonzero constant equation with no finite image.
#[test]
fn repeated_poles_preserve_source_axes_and_finite_image_semantics() {
    // F=(u-x)²(u-1), N=(u-x)(u+x), with x=√2.
    let fiber = p(&[&[0, 0, -1, 1], &[0, 2, -2], &[-1, 1]]);
    let numerator = p(&[&[0, 0, 1], &[], &[-1]]);
    let base = represented_roots::sqrt2();
    let alpha = represented_roots::sqrt(2);
    for (axis, swap) in [
        (CurveResultantParameter::First, false),
        (CurveResultantParameter::Second, true),
    ] {
        let authored = |p: &BivariatePolynomial| {
            if swap {
                bivariate_swap_parameters(p).unwrap()
            } else {
                p.clone()
            }
        };
        for (denominator, finite) in [
            (p(&[&[0, 1], &[-1]]), true),         // D=u-x
            (p(&[&[0, -1, 1], &[1, -1]]), false), // D=(u-x)(u-1)
        ] {
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let report = project_algebraic_fiber_rational_image_relation(
                    &authored(&fiber),
                    axis,
                    &authored(&numerator),
                    &authored(&denominator),
                    &base,
                    config(),
                    policy,
                );
                assert_eq!(
                    report.status,
                    AlgebraicFiberPolynomialImageProjectionStatus::Constructed
                );
                assert_eq!(report.certainty, Certainty::Exact);
                assert_eq!((report.fiber_degree, report.image_degree_bound), (3, 3));
                assert!(report.coefficients.is_empty());
                let removed = authored(report.identically_zero_fiber_factor.as_ref().unwrap());
                let removed = bivariate_specialize_first(&removed, &alpha).unwrap();
                // Any nonzero scale in Q(√2) defines the same primary factor.
                let [constant, linear, scale] = removed.as_slice() else {
                    panic!("expected a quadratic pole factor: {removed:?}");
                };
                assert_ne!(
                    represented_roots::certified_sign(scale),
                    hyperreal::RealSign::Zero
                );
                represented_roots::assert_equal(constant, &(scale * Real::from(2)));
                represented_roots::assert_equal(linear, &(scale * &alpha * Real::from(-2)));
                let relation =
                    bivariate_specialize_first(report.retained_relation.as_ref().unwrap(), &alpha)
                        .unwrap();
                if finite {
                    let [_, linear] = relation.as_slice() else {
                        panic!("expected a linear image: {relation:?}")
                    };
                    assert_ne!(
                        represented_roots::certified_sign(linear),
                        hyperreal::RealSign::Zero
                    );
                    represented_roots::assert_exact_zero(&Real::eval_poly(
                        &relation,
                        &(&alpha + Real::one()),
                    ));
                } else {
                    let [constant] = relation.as_slice() else {
                        panic!("expected a constant image equation: {relation:?}")
                    };
                    assert_ne!(
                        represented_roots::certified_sign(constant),
                        hyperreal::RealSign::Zero
                    );
                }
            }
        }
    }
}

/// Distinguish degree limits, invalid base evidence and denied promotion, then retry in a fresh scope.
#[test]
fn rational_image_limits_and_budget_recovery() {
    let f = p(&[&[0, 0, 0, 1], &[-1]]);
    let n = p(&[&[0, 1], &[1]]);
    let d = p(&[&[1]]);
    let root = represented_roots::sqrt2();
    let project = |root: &AlgebraicRootRepresentation, config| {
        project_algebraic_fiber_rational_image_relation(
            &f,
            CurveResultantParameter::First,
            &n,
            &d,
            root,
            config,
            PredicatePolicy::STRICT,
        )
    };
    let expected = project(&root, config());
    for limit in [
        AlgebraicFiberPolynomialImageProjectionConfig {
            max_fiber_degree: 2,
            ..config()
        },
        AlgebraicFiberPolynomialImageProjectionConfig {
            max_retained_degree: 1,
            ..config()
        },
        AlgebraicFiberPolynomialImageProjectionConfig {
            max_image_degree_bound: 2,
            ..config()
        },
    ] {
        let report = project(&root, limit);
        assert_eq!(
            report.status,
            AlgebraicFiberPolynomialImageProjectionStatus::DegreeLimitExceeded
        );
        assert!(report.retained_relation.is_none());
        assert!(report.coefficients.is_empty());
    }
    let mut bad = root.clone();
    bad.interval.exact_root = Some(Real::one());
    assert_eq!(
        project(&bad, config()).status,
        AlgebraicFiberPolynomialImageProjectionStatus::InvalidEvidence
    );
    let denied = work_budget::with_budget(
        work_budget::WorkBudget {
            refinements: 4096,
            promotions: 0,
        },
        || {
            let report = project(&root, config());
            assert_eq!(
                report.status,
                AlgebraicFiberPolynomialImageProjectionStatus::BudgetExhausted
            );
            assert!(report.retained_relation.is_none());
            assert!(report.identically_zero_fiber_factor.is_none());
            assert!(report.coefficients.is_empty());
        },
    );
    assert_eq!(
        denied.result.unwrap_err().kind(),
        work_budget::WorkKind::AlgebraicPromotion
    );
    let retry = work_budget::with_budget(
        work_budget::WorkBudget {
            refinements: 4096,
            promotions: 1,
        },
        || project(&root, config()),
    );
    assert_eq!(retry.result.unwrap(), expected);
    assert_eq!(retry.usage.promotions, 1);
}

/// Both map rows can vanish after base specialization even when neither
/// authored polynomial is zero. Preserve the whole repeated source, in
/// its original axis order, without constructing a multiplication matrix.
#[test]
fn everywhere_undefined_map_keeps_the_specialized_source_without_promotion() {
    let root = represented_roots::sqrt2();
    // F=(u-x)²+(x²-2)u³, N=x²-2 and D=u(x²-2).
    let fiber = p(&[&[0, 0, 1, -2], &[0, -2], &[1, 0, 0, 1]]);
    let numerator = p(&[&[-2], &[], &[1]]);
    let denominator = p(&[&[0, -2], &[], &[0, 1]]);
    let expected = p(&[&[2, 0, 1], &[0, -2]]);
    for axis in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        let orient = |p: &BivariatePolynomial| match axis {
            CurveResultantParameter::First => p.clone(),
            CurveResultantParameter::Second => bivariate_swap_parameters(p).unwrap(),
        };
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let scope = work_budget::with_budget(work_budget::WorkBudget::ZERO, || {
                project_algebraic_fiber_rational_image_relation(
                    &orient(&fiber),
                    axis,
                    &orient(&numerator),
                    &orient(&denominator),
                    &root,
                    AlgebraicFiberPolynomialImageProjectionConfig {
                        max_image_degree_bound: 0,
                        ..config()
                    },
                    policy,
                )
            });
            assert_eq!(scope.usage, Default::default());
            let report = scope.result.unwrap();
            assert_eq!(
                report.status,
                AlgebraicFiberPolynomialImageProjectionStatus::IdenticallyZeroImageRelation
            );
            assert_eq!((report.fiber_degree, report.image_degree_bound), (2, 0));
            assert_eq!(report.certainty, Certainty::Exact);
            assert!(report.retained_relation.is_none());
            assert!(report.coefficients.is_empty());
            proportional(
                report
                    .identically_zero_fiber_factor
                    .as_ref()
                    .expect("missing whole undefined source"),
                &orient(&expected),
            );
        }
    }
}
