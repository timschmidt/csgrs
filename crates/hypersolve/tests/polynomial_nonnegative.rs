//! Exact sign laws, including repeated and endpoint roots and narrow pockets.
use hyperlimit::PredicatePolicy;
use hyperreal::Real;
use hypersolve::{
    SturmError, UnivariateSturmSequence, prove_univariate_nonnegativity,
    root_isolation::prove_one_owned_root,
};

/// Ask for a certified sign law on a closed interval using the strict predicate policy.
fn certify(polynomial: &[Real], lower: &Real, upper: &Real) -> Result<bool, SturmError> {
    prove_univariate_nonnegativity(polynomial, lower, upper, PredicatePolicy::STRICT)
}

/// Construct an exact rational fixture endpoint or coefficient with nonzero denominator.
fn q(a: i64, b: i64) -> Real {
    (Real::from(a) / Real::from(b)).unwrap()
}

/// Convolve two nonempty ascending coefficient vectors, preserving the authored factors.
fn product(a: &[Real], b: &[Real]) -> Vec<Real> {
    let mut result = vec![Real::zero(); a.len() + b.len() - 1];
    for (i, a) in a.iter().enumerate() {
        for (j, b) in b.iter().enumerate() {
            result[i + j] += a * b;
        }
    }
    result
}

/// Check constants, linear crossings, endpoint zeros, double roots and a singleton domain on exact rational data.
#[test]
fn nonnegative_certificate_distinguishes_zeros_and_sign_changes() {
    let zero = Real::zero();
    let one = Real::one();
    for (polynomial, expected) in [
        (vec![0.into()], true),
        (vec![1.into()], true),
        (vec![(-1).into()], false),
        (vec![0.into(), 1.into()], true),
        (vec![0.into(), 1.into(), (-1).into()], true),
        (vec![0.into(), (-1).into(), 1.into()], false),
        (vec![q(1, 4), (-1).into(), 1.into()], true),
        (vec![-q(1, 4), 1.into(), (-1).into()], false),
        (vec![-q(1, 2), 1.into()], false),
    ] {
        assert_eq!(
            certify(&polynomial, &zero, &one),
            Ok(expected),
            "{polynomial:?}"
        );
    }
    assert_eq!(certify(&[], &zero, &one), Err(SturmError::EmptyPolynomial));
    assert_eq!(
        certify(std::slice::from_ref(&one), &one, &zero),
        Err(SturmError::ReversedInterval)
    );
    assert_eq!(certify(&[-one.clone(), one.clone()], &one, &one), Ok(true));
}

/// Contrast repeated roots with a negative cell of width 2⁻⁸⁰ and its nonnegative square.
#[test]
fn nonnegative_certificate_separates_multiple_algebraic_and_nearby_roots() {
    let zero = Real::zero();
    let one = Real::one();
    let sqrt_two = Real::from(2).sqrt().unwrap();
    let roots = [
        q(1, 8),
        q(1, 3),
        (&sqrt_two / Real::from(2)).unwrap(),
        q(7, 8),
    ];
    let mut square = vec![one.clone()];
    for root in roots {
        let factor = vec![-root, one.clone()];
        square = product(&square, &product(&factor, &factor));
    }
    assert_eq!(certify(&square, &zero, &one), Ok(true));
    let negative = square.iter().map(|x| -x).collect::<Vec<_>>();
    assert_eq!(certify(&negative, &zero, &one), Ok(false));

    // The quarter grid misses the negative pocket between a and a + ε.
    // Its midpoint supplies an independent exact witness of negativity.
    let epsilon = (Real::one() / Real::from(1_u128 << 80)).unwrap();
    let a = q(1, 3);
    let pocket = product(&[-a.clone(), one.clone()], &[-(&a + &epsilon), one.clone()]);
    let midpoint = &a + &epsilon * q(1, 2);
    assert_eq!(
        Real::eval_poly(&pocket, &midpoint),
        -(&epsilon * &epsilon) * q(1, 4)
    );
    assert_eq!(certify(&pocket, &zero, &one), Ok(false));
    assert_eq!(certify(&product(&pocket, &pocket), &zero, &one), Ok(true));
}

/// For each assignment of multiplicities 0, 1 and 2 at the five quarter
/// points, derive cell signs from parity and distinct counts from presence.
/// Check the two half-open halves separately so a root at 1/2 belongs
/// only to the left child. Test all endpoint choices on the full interval.
#[test]
fn nonnegative_certificate_matches_complete_rational_root_sign_cells() {
    // Every polynomial has exactly the authored root multiset. Integer sign
    // parity in the four complementary cells is an independent complete oracle.
    for code in 0..243 {
        let mut digits = code;
        let mut present = [false; 5];
        let mut polynomial = vec![Real::one()];
        let mut signs = [1_i32; 4];
        for root_index in 0..5 {
            let multiplicity = digits % 3;
            digits /= 3;
            present[root_index as usize] = multiplicity != 0;
            for _ in 0..multiplicity {
                polynomial = product(&polynomial, &[-q(root_index, 4), Real::one()]);
            }
            for (cell, sign) in signs.iter_mut().enumerate() {
                if (2 * cell + 1) < 2 * root_index as usize && multiplicity % 2 == 1 {
                    *sign = -*sign;
                }
            }
        }
        assert_eq!(
            certify(&polynomial, &Real::zero(), &Real::one()),
            Ok(signs.iter().all(|s| *s > 0))
        );
        let [at_zero, first, middle, third, at_one] = present.map(usize::from);
        let interior = first + middle + third;
        let (zero, half, one) = (Real::zero(), q(1, 2), Real::one());
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let chain = UnivariateSturmSequence::from_coefficients(&polynomial, policy).unwrap();
            for (lower, upper, count) in [
                (&zero, &half, first + middle),
                (&half, &one, third + at_one),
                (&zero, &one, interior + at_one),
            ] {
                assert_eq!(
                    chain.root_count(lower, upper, policy),
                    Ok(count),
                    "pattern {code}"
                );
            }
            for left in [false, true] {
                for right in [false, true] {
                    let owned =
                        interior + usize::from(left) * at_zero + usize::from(right) * at_one;
                    assert_eq!(
                        prove_one_owned_root(&polynomial, &zero, &one, policy, left, right),
                        Ok(owned == 1),
                        "pattern {code}, lower included {left}, upper included {right}"
                    );
                }
            }
        }
        let negative = polynomial.iter().map(|x| -x).collect::<Vec<_>>();
        assert_eq!(
            certify(&negative, &Real::zero(), &Real::one()),
            Ok(signs.iter().all(|s| *s < 0))
        );
    }
}

/// An approximate equality of a trigonometric identity cannot certify its nonnegativity, including after a terminal query.
#[test]
fn nonnegative_certificate_keeps_unknown_after_a_terminal_policy_query() {
    let zero = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    assert!(matches!(
        hyperlimit::compare_reals(&zero, &Real::zero(), PredicatePolicy::STRICT),
        hyperlimit::PredicateOutcome::Unknown { .. }
    ));
    assert_eq!(
        certify(std::slice::from_ref(&zero), &Real::zero(), &Real::one()),
        Err(SturmError::Undecided)
    );
    let terminal =
        hyperlimit::compare_reals(&zero, &Real::zero(), PredicatePolicy::APPROXIMATE_512);
    assert!(matches!(
        terminal,
        hyperlimit::PredicateOutcome::Decided {
            certainty: hyperlimit::Certainty::Approximate,
            ..
        }
    ));
    assert_eq!(
        prove_univariate_nonnegativity(
            std::slice::from_ref(&zero),
            &Real::zero(),
            &Real::one(),
            PredicatePolicy::APPROXIMATE_512,
        ),
        Err(SturmError::Undecided)
    );
    assert_eq!(
        certify(&[zero], &Real::zero(), &Real::one()),
        Err(SturmError::Undecided)
    );
    assert_eq!(
        certify(&[Real::zero(), Real::one()], &Real::zero(), &Real::one()),
        Ok(true)
    );
    assert_eq!(
        prove_univariate_nonnegativity(
            &[Real::zero(), Real::one()],
            &Real::zero(),
            &Real::one(),
            PredicatePolicy::APPROXIMATE_512,
        ),
        Ok(true)
    );
}
