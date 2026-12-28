//! Fixed integer polynomial workloads shared by latency and memory runs.
//! Each factory retains its inputs. The closure constructs the requested
//! polynomial or report, checks the projected answer and panics on a refusal
//! or mismatch. The univariate resultant and signed chain use −128 for
//! initial refinement before strict fallback. Bivariate elimination uses
//! the default degree cap of 32 and strict refinement. Neither setting
//! limits total work or storage. Evaluating one polynomial value cannot
//! certify equality of all coefficients.

use crate::cubic_benchmark::COEFFICIENTS;
use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::{
    BivariatePolynomial, CurveIntersectionResultantConfig, CurveIntersectionResultantStatus,
    CurveResultantParameter,
    bivariate_arithmetic::{
        bivariate_specialize_second, polynomial_add, polynomial_derivative, polynomial_multiply,
        polynomial_subtract,
    },
    resultant_bivariate_polynomial_system, resultant_univariate_polynomials, square_free_part,
    subresultant_chain_univariate_polynomials,
};

/// q = (x−1)(x−2), a monic factor of the cubic p = (x−3)q.
pub const FACTOR: [i64; 3] = [2, -3, 1];
/// Monic divisor x²+1, chosen to leave a nonzero remainder with a known sign.
pub const DIVISOR: [i64; 3] = [1, 0, 1];
/// (x−1)(x+2)² exercises actual multiplicity removal.
pub const REPEATED: [i64; 4] = [-4, 0, 3, 1];
/// u−t, in ascending powers of t with the u power varying fastest.
pub const DIFFERENCE: [i64; 4] = [0, 1, -1, 0];
/// u+t−1 in the same order as [`DIFFERENCE`].
pub const SUM_MINUS_ONE: [i64; 4] = [-1, 1, 1, 0];

/// Evaluate the retained cubic. Its three factors at seven are 6, 5 and 4.
pub fn evaluate() -> impl Fn() -> Real {
    let (p, x) = (COEFFICIENTS.map(Real::from), Real::from(7));
    move || {
        let value = Real::eval_poly(&p, &x);
        assert_eq!(value, Real::from(120));
        value
    }
}

/// Retain both operands and the site. Form the coefficient vector before
/// Horner evaluation so each call includes the cost of the polynomial operation.
fn combine(op: impl Fn(&[Real], &[Real]) -> Vec<Real>, expected: i64) -> impl Fn() -> Real {
    let p = COEFFICIENTS.map(Real::from);
    let q = FACTOR.map(Real::from);
    let x = Real::from(7);
    move || {
        let result = op(&p, &q);
        let value = Real::eval_poly(&result, &x);
        assert_eq!(value, Real::from(expected));
        value
    }
}

/// Add the cubic and its quadratic factor. At seven the sum is 120 + 30.
pub fn sum() -> impl Fn() -> Real {
    combine(polynomial_add, 150)
}

/// Subtract q from p in that order, giving 120 − 30 at seven.
pub fn difference() -> impl Fn() -> Real {
    combine(polynomial_subtract, 90)
}

/// Convolve p and q, then evaluate their degree-five product at seven.
pub fn product() -> impl Fn() -> Real {
    combine(polynomial_multiply, 3600)
}

/// Compose p after q by coefficient Horner steps. Since q(7) = 30,
/// the resulting sextic at seven must give 29 × 28 × 27.
pub fn composition() -> impl Fn() -> Real {
    combine(
        |p, q| {
            let (leading, lower) = p.split_last().unwrap();
            lower.iter().rev().fold(vec![leading.clone()], |acc, c| {
                let mut row = polynomial_multiply(&acc, q);
                row[0] = &row[0] + c;
                row
            })
        },
        21924,
    )
}

/// Restore the sign of the first pseudo-remainder. This projection requires
/// inputs with no trailing zeros and a nonconstant monic divisor of
/// degree at most that of the dividend. These conditions ensure that the
/// chain neither swaps operands nor rescales the ordinary remainder.
fn monic_remainder(p: &[Real], q: &[Real]) -> Vec<Real> {
    assert!(q.len() > 1 && q.len() <= p.len());
    assert_eq!(q.last(), Some(&Real::one()));
    let chain = subresultant_chain_univariate_polynomials(p, q, -128).unwrap();
    let step = chain.steps.into_iter().next().expect("nonconstant divisor");
    assert_eq!(step.dividend_degree + 1, p.len());
    assert_eq!(step.divisor_degree + 1, q.len());
    step.remainder.into_iter().map(std::ops::Neg::neg).collect()
}

/// Compute p mod (x²+1) through the signed chain. The identity
/// p = (x−6)(x²+1) + 10x fixes the answer at seven.
pub fn remainder() -> impl Fn() -> Real {
    let p = COEFFICIENTS.map(Real::from);
    let q = DIVISOR.map(Real::from);
    let x = Real::from(7);
    move || {
        let value = Real::eval_poly(&monic_remainder(&p, &q), &x);
        assert_eq!(value, Real::from(70));
        value
    }
}

/// Differentiate the original input twice per invocation. The second
/// derivative is 6x−12, so its value at seven is 30.
pub fn second_derivative() -> impl Fn() -> Real {
    let (p, x) = (COEFFICIENTS.map(Real::from), Real::from(7));
    move || {
        let first = polynomial_derivative(&p).expect("reserve the first derivative");
        let second = polynomial_derivative(&first).expect("reserve the second derivative");
        let value = Real::eval_poly(&second, &x);
        assert_eq!(value, Real::from(30));
        value
    }
}

/// Both operands vanish at 1 and 2. Their zero resultant cannot distinguish
/// the native nonzero sign or scaling conventions.
pub fn shared_factor_resultant() -> impl Fn() -> Real {
    let p = COEFFICIENTS.map(Real::from);
    let q = FACTOR.map(Real::from);
    move || {
        let value = resultant_univariate_polynomials(&p, &q, -128)
            .unwrap()
            .resultant;
        assert_eq!(value, Real::zero());
        value
    }
}

/// The signed chain terminates at the quadratic divisor. Compare degrees
/// over the coefficient field, independent of the normalization of a GCD.
pub fn gcd_degree() -> impl Fn() -> usize {
    let p = COEFFICIENTS.map(Real::from);
    let q = FACTOR.map(Real::from);
    move || {
        let chain = subresultant_chain_univariate_polynomials(&p, &q, -128).unwrap();
        assert_eq!(chain.last_nonzero_degree, 2);
        chain.last_nonzero_degree
    }
}

/// Removing one copy of x+2 under the supplied predicate policy leaves degree two.
/// A declined reduction must stop the run before a degree is recorded.
pub fn square_free_degree(policy: PredicatePolicy) -> impl Fn() -> usize {
    let p = REPEATED.map(Real::from);
    move || {
        let result = square_free_part(p.to_vec(), policy).expect("square-free part");
        let degree = result.len().checked_sub(1).expect("nonzero polynomial");
        assert_eq!(degree, 2);
        degree
    }
}

/// Unpack the fixed 2 × 2 input as one ascending u polynomial per t power.
fn grid(flat: [i64; 4]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        flat.as_chunks::<2>()
            .0
            .iter()
            .map(|row| row.map(Real::from).to_vec())
            .collect(),
    )
}

/// Substitute u = 7, then t = 3 in u−t. The benchmark requires a
/// completed specialization and asserts the exact value on every call.
pub fn bivariate_value() -> impl Fn() -> Real {
    let p = grid(DIFFERENCE);
    let (t, u) = (Real::from(3), Real::from(7));
    move || {
        let value = Real::eval_poly(
            &bivariate_specialize_second(&p, &u).expect("reserve the specialized coefficient row"),
            &t,
        );
        assert_eq!(value, Real::from(4));
        value
    }
}

/// Require successful elimination of u and retain t. A failed report has
/// empty coefficients and cannot be evaluated as a zero polynomial.
fn eliminate(
    p: &BivariatePolynomial,
    q: &BivariatePolynomial,
    t: &Real,
    config: CurveIntersectionResultantConfig,
) -> Real {
    let report =
        resultant_bivariate_polynomial_system(p, q, CurveResultantParameter::First, config);
    assert_eq!(
        report.status,
        CurveIntersectionResultantStatus::Constructed,
        "bivariate elimination failed"
    );
    assert_eq!(report.retained_parameter, CurveResultantParameter::First);
    assert_eq!(report.eliminated_parameter, CurveResultantParameter::Second);
    Real::eval_poly(&report.resultant_coefficients, t)
}

/// For u−t and u+t−1 the determinant in u is 2t−1. Check the
/// specialization at t = 7 with the default interpolation degree cap of 32.
pub fn bivariate_resultant() -> impl Fn() -> Real {
    let (p, q, t) = (grid(DIFFERENCE), grid(SUM_MINUS_ONE), Real::from(7));
    move || {
        let value = eliminate(&p, &q, &t, CurveIntersectionResultantConfig::default());
        assert_eq!(value, Real::from(13));
        value
    }
}

#[cfg(test)]
/// Exercise projections independently of the feature-gated allocation runner.
mod tests {
    use super::*;

    /// Keep the divisible fixture and distinguish both coefficients of
    /// the nonzero remainder, including their signs.
    #[test]
    fn first_remainder_coefficients() {
        let p = COEFFICIENTS.map(Real::from);
        assert_eq!(monic_remainder(&p, &FACTOR.map(Real::from)), [Real::zero()]);
        assert_eq!(
            monic_remainder(&p, &DIVISOR.map(Real::from)),
            [Real::zero(), Real::from(10)]
        );
    }

    /// Repeat the fixed computations to catch changes in retained operands.
    #[test]
    fn checked_projections() {
        /// Invoke the same retained closure twice without rebuilding its inputs.
        fn repeat(run: impl Fn() -> Real) {
            assert_eq!(run(), run());
        }
        repeat(evaluate());
        repeat(sum());
        repeat(difference());
        repeat(product());
        repeat(composition());
        repeat(remainder());
        repeat(second_derivative());
        repeat(shared_factor_resultant());
        repeat(bivariate_value());
        repeat(bivariate_resultant());
        assert_eq!(gcd_degree()(), 2);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            assert_eq!(square_free_degree(policy)(), 2);
        }
    }

    /// Force a degree refusal and verify that it cannot become an observation.
    #[test]
    #[should_panic(expected = "bivariate elimination failed")]
    fn refused_elimination_is_not_zero() {
        eliminate(
            &grid(DIFFERENCE),
            &grid(SUM_MINUS_ONE),
            &Real::from(7),
            CurveIntersectionResultantConfig {
                max_resultant_degree: 0,
                ..Default::default()
            },
        );
    }
}
