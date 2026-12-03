//! Qualify rational Horner zero exclusion for a polynomial and its derivative against the frozen solver and Hyperinterval implementations.

use super::*;

/// Compare the production and Hyperinterval exclusion decisions with the frozen recurrence on all 702 inputs, including unavailable comparisons.
#[test]
fn rational_horner_exclusion_exact_differential() {
    for (polynomial, lower, upper) in crate::test_support::rational_horner_cases() {
        assert_eq!(
            super::exact_rational_polynomial_interval_excludes_zero(&polynomial, &lower, &upper),
            legacy_exact_rational_polynomial_interval_excludes_zero(&polynomial, &lower, &upper)
        );
        assert_eq!(
            super::exact_rational_polynomial_derivative_interval_excludes_zero(
                &polynomial,
                &lower,
                &upper
            ),
            legacy_exact_rational_polynomial_derivative_interval_excludes_zero(
                &polynomial,
                &lower,
                &upper
            )
        );
        assert_eq!(
            candidate_exact_rational_polynomial_interval_excludes_zero(&polynomial, &lower, &upper),
            legacy_exact_rational_polynomial_interval_excludes_zero(&polynomial, &lower, &upper)
        );
        assert_eq!(
            candidate_exact_rational_polynomial_derivative_interval_excludes_zero(
                &polynomial,
                &lower,
                &upper
            ),
            legacy_exact_rational_polynomial_derivative_interval_excludes_zero(
                &polynomial,
                &lower,
                &upper
            )
        );
    }
}

/// The polynomial x²+1 stays positive on [-1,1], but interval Horner reaches
/// zero there. A derivative with rational positive-power terms can still
/// exclude zero when its discarded constant is π.
#[test]
fn zero_exclusion_uses_the_enclosure_and_only_the_needed_coefficients() {
    let lower = Real::from(-1);
    let upper = Real::one();
    let positive = [Real::one(), Real::zero(), Real::one()];
    assert_eq!(
        super::exact_rational_polynomial_interval_excludes_zero(&positive, &lower, &upper),
        Some(false)
    );
    let affine = [Real::pi(), Real::one()];
    assert_eq!(
        super::exact_rational_polynomial_interval_excludes_zero(&affine, &lower, &upper),
        None
    );
    assert_eq!(
        super::exact_rational_polynomial_derivative_interval_excludes_zero(&affine, &lower, &upper),
        Some(true)
    );
}

/// Collect two value and two derivative observations per case and compare the full ordered result and dispatch logs from separate backend processes.
#[cfg(feature = "dispatch-trace")]
#[test]
fn rational_horner_exclusion_dispatch_differential() {
    let count = crate::test_support::rational_horner_cases().len() * 4;
    crate::test_support::compare_horner_processes(
        "root_isolation::interval_migration::rational_horner_exclusion_dispatch_differential",
        count,
        |legacy| {
            for (polynomial, lower, upper) in crate::test_support::rational_horner_cases() {
                for _ in 0..2 {
                    for derivative in [false, true] {
                        hyperreal::dispatch_trace::reset();
                        hyperreal::dispatch_trace::reset_rational_stats();
                        let result = hyperreal::dispatch_trace::with_recording(|| {
                            match (legacy, derivative) {
                                (true, false) => legacy_exact_rational_polynomial_interval_excludes_zero(&polynomial, &lower, &upper),
                                (true, true) => legacy_exact_rational_polynomial_derivative_interval_excludes_zero(&polynomial, &lower, &upper),
                                (false, false) => candidate_exact_rational_polynomial_interval_excludes_zero(&polynomial, &lower, &upper),
                                (false, true) => candidate_exact_rational_polynomial_derivative_interval_excludes_zero(&polynomial, &lower, &upper),
                            }
                        });
                        println!(
                            "HORNER {:?} {result:?}",
                            hyperreal::dispatch_trace::take_trace()
                        );
                    }
                }
            }
        },
    );
}

/// Fold the frozen rational product over ascending coefficients and test whether the closed enclosure lies strictly on one side of zero.
fn legacy_exact_rational_polynomial_interval_excludes_zero(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
) -> Option<bool> {
    let lower = lower.exact_rational_ref()?;
    let upper = upper.exact_rational_ref()?;
    if lower > upper {
        return None;
    }
    let mut coefficients = polynomial.iter().rev();
    let leading = coefficients.next()?.exact_rational_ref()?;
    let mut range_lower = leading.clone();
    let mut range_upper = leading.clone();
    for coefficient in coefficients {
        let coefficient = coefficient.exact_rational_ref()?;
        let (product_lower, product_upper) = crate::test_support::legacy_rational_interval_product(
            &range_lower,
            &range_upper,
            lower,
            upper,
        );
        range_lower = product_lower + coefficient;
        range_upper = product_upper + coefficient;
    }
    Some(range_lower.is_positive() || range_upper.is_negative())
}

/// Enclose the derivative with the frozen product, weighting each positive power by its degree. Constants have no derivative terms in this filter.
fn legacy_exact_rational_polynomial_derivative_interval_excludes_zero(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
) -> Option<bool> {
    let lower = lower.exact_rational_ref()?;
    let upper = upper.exact_rational_ref()?;
    if lower > upper {
        return None;
    }
    let mut coefficients = polynomial.iter().enumerate().skip(1).rev();
    let (degree, leading) = coefficients.next()?;
    let degree = HyperRational::new(i64::try_from(degree).ok()?);
    let leading = leading.exact_rational_ref()? * &degree;
    let mut range_lower = leading.clone();
    let mut range_upper = leading;
    for (degree, coefficient) in coefficients {
        let (product_lower, product_upper) = crate::test_support::legacy_rational_interval_product(
            &range_lower,
            &range_upper,
            lower,
            upper,
        );
        let degree = HyperRational::new(i64::try_from(degree).ok()?);
        let coefficient = coefficient.exact_rational_ref()? * degree;
        range_lower = product_lower + &coefficient;
        range_upper = product_upper + coefficient;
    }
    Some(range_lower.is_positive() || range_upper.is_negative())
}

/// Apply the closed Hyperinterval Horner recurrence to rational-stored coefficients. Empty input, reversed bounds or unavailable rationals return `None`.
fn candidate_exact_rational_polynomial_interval_excludes_zero(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
) -> Option<bool> {
    let lower = lower.exact_rational_ref()?;
    let upper = upper.exact_rational_ref()?;
    let point = hyperinterval::RationalInterval::new(lower.clone(), upper.clone()).ok()?;
    let mut coefficients = polynomial.iter().rev();
    let leading = coefficients.next()?.exact_rational_ref()?;
    let mut range = hyperinterval::RationalInterval::point(leading.clone());
    for coefficient in coefficients {
        let coefficient = coefficient.exact_rational_ref()?;
        range = range.mul(&point);
        range = range.add(&hyperinterval::RationalInterval::point(coefficient.clone()));
    }
    let (range_lower, range_upper) = range.bounds()?;
    Some(range_lower.is_positive() || range_upper.is_negative())
}

/// Check strict zero exclusion for the derivative using Hyperinterval. Only positive-degree coefficients require rational storage, and their degrees must fit in i64.
fn candidate_exact_rational_polynomial_derivative_interval_excludes_zero(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
) -> Option<bool> {
    let lower = lower.exact_rational_ref()?;
    let upper = upper.exact_rational_ref()?;
    let point = hyperinterval::RationalInterval::new(lower.clone(), upper.clone()).ok()?;
    let mut coefficients = polynomial.iter().enumerate().skip(1).rev();
    let (degree, leading) = coefficients.next()?;
    let degree = HyperRational::new(i64::try_from(degree).ok()?);
    let leading = leading.exact_rational_ref()? * &degree;
    let mut range = hyperinterval::RationalInterval::point(leading);
    for (degree, coefficient) in coefficients {
        range = range.mul(&point);
        let degree = HyperRational::new(i64::try_from(degree).ok()?);
        let coefficient = coefficient.exact_rational_ref()? * degree;
        range = range.add(&hyperinterval::RationalInterval::point(coefficient));
    }
    let (range_lower, range_upper) = range.bounds()?;
    Some(range_lower.is_positive() || range_upper.is_negative())
}
