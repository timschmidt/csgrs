//! Independent local Taylor-ODE oracle for Jacobi triplets and epsilon.
//!
//! The [Jacobi differential system](https://dlmf.nist.gov/22.13.T1) is
//! s'=c*d, c'=-s*d, d'=-m*s*c with (s,c,d)(0)=(0,1,1); epsilon'=d² starts at zero.
//! For A=max(1,|m|), induction bounds degree-n coefficients by A^n: each
//! convolution has n terms bounded by A^(n-1), division by n cancels their count,
//! and only d' multiplies by m. Epsilon's coefficient is bounded by A^(n-1)<=A^n.
//! Thus q=A*(|x|+|y|)<1 gives tail q^(N+1)/(1-q) after degree N.
//!
//! Directed MPFR endpoint arithmetic encloses coefficients, Horner evaluation and
//! the tail for valid finite input intervals in the asserted local domain. Native
//! Real interval evaluation supplies the inputs; independence concerns the ODE
//! formula, not input evaluation. There is no rectangular/amplitude algorithm,
//! analytic continuation, or production total-work guarantee in this helper.

use hyperlattice::{Complex, Real};
use rug::{Float, float::Round};

/// Shared MPFR bounds and exact overlap checks for the tests and timing harness.
#[path = "complex_interval.rs"]
pub(crate) mod interval;
use interval::{Interval, PRECISION};

/// Largest retained Taylor degree, 512; coefficients include degree zero and the tail starts at power 513.
const DEGREE: usize = 512;

/// Return six intervals in sn.re, sn.im, cn.re, cn.im, dn.re, dn.im order, or two epsilon intervals when requested.
///
/// Compute outward q=A*(maxabs(x)+maxabs(y)) and assert q<=3/4. The reference
/// requires this local domain, not m<1; compare additionally needs production's
/// parameter domain. Build all three triplet coefficient arrays through DEGREE,
/// optionally integrate the dn² convolution, and evaluate each chosen polynomial
/// by complex interval Horner. Add the symmetric geometric tail to both components.
///
/// Borrowed arithmetic retains directed rounding for radius, tail denominator,
/// quotient and endpoint widths. Coefficients cost O(DEGREE²) interval operations;
/// retained coefficient arrays cost O(DEGREE) endpoints, separate from native
/// refinement and MPFR storage/work. Invalid domain asserts and unavailable input
/// bounds unwrap-panic; no typed exhaustion or explicit cancellation is added.
pub(crate) fn reference(argument: &Complex, parameter: &Real, epsilon: bool) -> Vec<Interval> {
    let x = Interval::native(&argument.re);
    let y = Interval::native(&argument.im);
    let m = Interval::native(parameter);
    let magnitude = m.magnitude();
    let a = if magnitude > 1 {
        magnitude
    } else {
        Float::with_val(PRECISION, 1)
    };
    let (mx, my) = (x.magnitude(), y.magnitude());
    let radius = Float::with_val_round(PRECISION, &mx + &my, Round::Up).0;
    let q = Float::with_val_round(PRECISION, &a * &radius, Round::Up).0;
    assert!(
        q <= Float::with_val(PRECISION, 0.75),
        "outside this local oracle's domain"
    );
    let mut coefficients = [
        vec![Interval::integer(0)],
        vec![Interval::integer(1)],
        vec![Interval::integer(1)],
    ];
    let mut epsilon_coefficients = vec![Interval::integer(0)];
    for n in 1..=DEGREE {
        let mut sums: [Interval; 3] = std::array::from_fn(|_| Interval::integer(0));
        let mut epsilon_sum = Interval::integer(0);
        for j in 0..n {
            let k = n - 1 - j;
            for (sum, (first, second)) in sums.iter_mut().zip([(1, 2), (0, 2), (0, 1)]) {
                *sum = sum.add(&coefficients[first][j].mul(&coefficients[second][k]));
            }
            if epsilon {
                epsilon_sum = epsilon_sum.add(&coefficients[2][j].mul(&coefficients[2][k]));
            }
        }
        coefficients[0].push(sums[0].div_count(n));
        coefficients[1].push(sums[1].neg().div_count(n));
        coefficients[2].push(m.mul(&sums[2]).neg().div_count(n));
        if epsilon {
            epsilon_coefficients.push(epsilon_sum.div_count(n));
        }
    }
    let mut power = Float::with_val(PRECISION, 1);
    for _ in 0..=DEGREE {
        power = Float::with_val_round(PRECISION, &power * &q, Round::Up).0;
    }
    let remaining = Float::with_val_round(PRECISION, 1 - &q, Round::Down).0;
    let tail = Float::with_val_round(PRECISION, &power / &remaining, Round::Up).0;
    let tail = Interval {
        lo: -tail.clone(),
        hi: tail,
    };
    let terms = if epsilon {
        std::slice::from_ref(&epsilon_coefficients)
    } else {
        &coefficients
    };
    let mut result = vec![Interval::integer(0); terms.len() * 2];
    for (terms, pair) in terms.iter().zip(result.as_chunks_mut::<2>().0) {
        let mut re = Interval::integer(0);
        let mut im = Interval::integer(0);
        for coefficient in terms.iter().rev() {
            let next_re = re.mul(&x).add(&im.mul(&y).neg()).add(coefficient);
            im = re.mul(&y).add(&im.mul(&x));
            re = next_re;
        }
        pair[0] = re.add(&tail);
        pair[1] = im.add(&tail);
    }
    result
}

/// Construct the production output first, then the independent reference, and compare every component.
///
/// Production bounds use -224 and agrees_with requires widths below 2^-200.
/// The length assertion prevents silent zip truncation. Missing bounds, native
/// errors or failed comparisons panic. Inputs share native refinement with the
/// reference; the independent evidence is the local ODE construction.
pub(crate) fn compare(argument: &Complex, parameter: &Real, epsilon: bool) {
    let components = if epsilon {
        let value = argument.clone().jacobi_epsilon(parameter).unwrap();
        vec![value.re, value.im]
    } else {
        let (sn, cn, dn) = argument.clone().jacobi_sncndn(parameter).unwrap();
        vec![sn.re, sn.im, cn.re, cn.im, dn.re, dn.im]
    };
    let expected = reference(argument, parameter, epsilon);
    assert_eq!(expected.len(), components.len());
    for (reference, value) in expected.iter().zip(components) {
        let actual = value.certified_rational_interval(-224).unwrap();
        assert!(
            reference.agrees_with(&actual, 200),
            "native [{}, {}], ODE [{}, {}]",
            actual[0],
            actual[1],
            reference.lo,
            reference.hi
        );
    }
}
