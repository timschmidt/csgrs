//! Checked workloads for (x−1)(x−2)(x−3). Each constructor retains the input
//! for either timing or allocation measurement. Every invocation checks the
//! final answer and panics on a refusal or wrong result. Root counts include
//! construction of the Sturm chain. Only the isolation case builds isolators.
//! The supplied policy governs scalar decisions for counts and isolation.
//! The discriminant uses an initial refinement limit of −128 followed by
//! strict fallback. These fixtures have no total work or storage limit.

use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::{
    Expr, Problem, RootIsolationStatus, SymbolId, UnivariateRootIsolationReport,
    UnivariateSturmPoint, UnivariateSturmSequence, bivariate_arithmetic::polynomial_derivative,
    isolate_univariate_polynomial_expr, resultant_univariate_polynomials,
};

/// Ascending coefficients shared by the one-shot oracle and Rust fixtures.
pub const COEFFICIENTS: [i64; 4] = [-6, 11, -6, 1];

/// For a genuine cubic p the discriminant is −Res(p,p′) divided by its
/// leading coefficient. The caller supplies a nonzero cubic term.
/// Storage failure, an undecided resultant or refused division panics.
fn cubic_discriminant(p: &[Real; 4]) -> Real {
    let derivative = polynomial_derivative(p).expect("reserve the cubic derivative");
    let report = resultant_univariate_polynomials(p, &derivative, -128).unwrap();
    (-report.resultant / &p[3]).unwrap()
}

/// Differentiate and compute the signed, normalized discriminant. The squared
/// pairwise root differences are 1, 4 and 1 and the cubic is monic.
pub fn discriminant() -> impl Fn() -> Real {
    let p = COEFFICIENTS.map(Real::from);
    move || {
        let value = cubic_discriminant(&p);
        assert_eq!(value, Real::from(4));
        value
    }
}

/// Count all distinct real roots. The Cauchy bound 1 + max(6, 11, 6) = 12
/// strictly encloses the three roots, so half-open endpoint ownership suffices.
pub fn total(policy: PredicatePolicy) -> impl Fn() -> usize {
    let p = COEFFICIENTS.map(Real::from);
    move || {
        let sequence = UnivariateSturmSequence::from_coefficients(&p, policy).unwrap();
        let count = sequence
            .root_count(&Real::from(-12), &Real::from(12), policy)
            .unwrap();
        assert_eq!(count, 3);
        count
    }
}

/// Convert Sturm ownership of `(a,b]` to the native closed interval `[a,b]`.
/// A singleton has no half-open part. Require ordered integer endpoints.
/// A declined endpoint or count decision panics before publishing a count.
fn closed_count(
    sequence: &UnivariateSturmSequence,
    a: i64,
    b: i64,
    policy: PredicatePolicy,
) -> usize {
    assert!(a <= b);
    let lower = Real::from(a);
    let includes_lower =
        sequence.evaluate_at(&lower, policy).unwrap() == UnivariateSturmPoint::Root;
    let rest = if a == b {
        0
    } else {
        sequence.root_count(&lower, &Real::from(b), policy).unwrap()
    };
    rest + usize::from(includes_lower)
}

/// Count the two endpoint roots in `[1,2]`. A whole-line count would include 3.
pub fn closed_interval(policy: PredicatePolicy) -> impl Fn() -> usize {
    let p = COEFFICIENTS.map(Real::from);
    move || {
        let sequence = UnivariateSturmSequence::from_coefficients(&p, policy).unwrap();
        let count = closed_count(&sequence, 1, 2, policy);
        assert_eq!(count, 2);
        count
    }
}

/// Build the Horner expression once. Require successful simple-root isolation
/// and exactly one expected integer in each ordered interval, respecting the
/// solver's excluded lower bound on unwitnessed intervals.
pub fn isolation(policy: PredicatePolicy) -> impl Fn() -> UnivariateRootIsolationReport {
    let x = Expr::symbol(SymbolId(0), "x");
    let mut problem = Problem::default();
    problem.add_variable("x", Real::zero());
    let expression = COEFFICIENTS
        .iter()
        .rev()
        .fold(Expr::zero(), |v, &c| v * x.clone() + Expr::int(c));
    let roots = [1, 2, 3].map(Real::from);
    move || {
        let report = isolate_univariate_polynomial_expr(0, &expression, &problem, policy);
        assert_eq!(report.status, RootIsolationStatus::Isolated);
        assert_eq!(report.intervals.len(), roots.len());
        for (i, interval) in report.intervals.iter().enumerate() {
            assert_eq!(interval.distinct_root_count, 1);
            if let Some(witness) = &interval.exact_root {
                assert_eq!(witness, &roots[i]);
            }
            for (j, root) in roots.iter().enumerate() {
                let order = |bound: &Real| {
                    root.certified_cmp_until(bound, Real::DEFAULT_COMPARISON_FLOOR)
                        .ordering()
                        .expect("the cubic fixture has ordered rational endpoints")
                };
                let above = if interval.exact_root.is_some() {
                    order(&interval.lower).is_ge()
                } else {
                    order(&interval.lower).is_gt()
                };
                assert_eq!(above && order(&interval.upper).is_le(), i == j);
            }
        }
        report
    }
}

#[cfg(test)]
/// Independent expectations for the normalized discriminant and interval ownership.
mod tests {
    use super::*;

    /// Scaling a cubic by two multiplies the discriminant by sixteen. The
    /// second witness has a negative discriminant and two nonreal roots.
    #[test]
    fn cubic_sign_and_leading_coefficient_are_both_required() {
        assert_eq!(discriminant()(), Real::from(4));
        for (coefficients, expected) in [([-12, 22, -12, 2], 64), ([-2, 0, 0, 1], -108)] {
            assert_eq!(
                cubic_discriminant(&coefficients.map(Real::from)),
                Real::from(expected)
            );
        }
    }

    /// Compare closed Sturm counts at roots and nonroots, including singleton
    /// intervals, and require the complete isolation report under both policies.
    #[test]
    fn counts_and_isolators_respect_the_requested_domain() {
        let p = COEFFICIENTS.map(Real::from);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            total(policy)();
            closed_interval(policy)();
            let report = isolation(policy)();
            assert_eq!(report.constraint_index, 0);
            assert_eq!(report.symbol, Some(SymbolId(0)));
            assert_eq!(report.degree, Some(3));
            assert_eq!(
                report.multiplicity,
                Some(hypersolve::RootMultiplicityStatus::SquareFree)
            );
            let sequence = UnivariateSturmSequence::from_coefficients(&p, policy).unwrap();
            for (a, b, expected) in [
                (0, 4, 3),
                (1, 2, 2),
                (2, 2, 1),
                (0, 0, 0),
                (0, 2, 2),
                (2, 4, 2),
            ] {
                assert_eq!(closed_count(&sequence, a, b, policy), expected);
                assert_eq!(
                    crate::polynomial::root_count_interval(&COEFFICIENTS, a, b),
                    Ok(crate::polynomial::RealRootCount::Finite(expected))
                );
            }
        }
    }
}
