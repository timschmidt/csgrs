//! Regression witnesses for sound immediate equality of exact scalars.
//!
//! Rational cases compare against independent BigRational arithmetic. A symbolic
//! trigonometric identity checks that changing refinement precision never turns
//! unresolved equality into a false inequality. These finite tests exercise the
//! cheap query and shared caches; they do not make it a complete equality solver.

use super::Real;
use crate::Rational;
use num::{BigInt, BigRational, One};

/// Compare every returned rational equality decision with an independent fraction oracle.
///
/// Build 75 small signed fractions and nine positive wide fractions at 129, 521
/// and 4097 bit shifts, then examine all 84-by-84 ordered pairs. Every `Some`
/// answer must agree with BigRational equality and with the reversed query.
/// All 5625 small ordered pairs must be decided. Pairs involving a wide
/// fraction may decline.
/// Construction failures and mismatches panic. The corpus is finite, with no
/// claim of universal equality completeness or measured performance bounds.
#[test]
fn immediate_rational_equality_matches_an_independent_fraction_oracle() {
    let mut values = Vec::new();
    for n in -7..=7 {
        for d in [1, 2, 3, 7, 11] {
            values.push((
                Real::new(Rational::fraction(n, d).unwrap()),
                BigRational::new(BigInt::from(n), BigInt::from(d)),
            ));
        }
    }
    let small_count = values.len();
    for bits in [129_usize, 521, 4097] {
        let wide = BigInt::one() << bits;
        for offset in [1, 3, 7] {
            let n: BigInt = &wide + offset;
            let d: BigInt = &wide + 11;
            values.push((
                Real::new(
                    Rational::from_bigint_fraction(n.clone(), d.magnitude().clone()).unwrap(),
                ),
                BigRational::new(n, d),
            ));
        }
    }
    for (i, (left, a)) in values.iter().enumerate() {
        for (j, (right, b)) in values.iter().enumerate() {
            let decision = left.immediate_equality(right);
            if i < small_count && j < small_count {
                assert_eq!(decision, Some(a == b), "small pair {a}, {b}");
            }
            if let Some(equal) = decision {
                assert_eq!(equal, a == b);
                assert_eq!(right.immediate_equality(left), Some(equal));
            }
        }
    }
}

/// Keep `sin(e)^2 + cos(e)^2 - 1` from being declared unequal to exact zero.
///
/// Warm the same expression's certified interval caches at binary precisions
/// -8, -128, -16 and -96, then reject `Some(false)` in both query directions.
/// `None` and `Some(true)` are both admissible: this fixture checks soundness,
/// not mandatory discovery of the identity. Missing intervals and contradictions
/// panic. The precision sequence exercises cache reuse, not a total resource bound.
#[test]
fn immediate_equality_does_not_turn_symbolic_uncertainty_into_inequality() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let zero = &sine * &sine + &cosine * &cosine - Real::one();
    let origin = Real::zero();
    for precision in [-8, -128, -16, -96] {
        zero.certified_rational_interval(precision).unwrap();
        assert_ne!(zero.immediate_equality(&origin), Some(false));
        assert_ne!(origin.immediate_equality(&zero), Some(false));
    }
}

/// Signed views must preserve the original handle and match structural
/// comparison and aggregate facts for each independently materialized sign.
/// Include units, signed zero, a wide scale and an opaque near cancellation.
#[test]
fn signed_real_views_preserve_structure_and_facts() {
    use crate::SignedRealRef;
    let wide = Rational::from_bigint((BigInt::one() << 521usize) + 1);
    let values = [
        Real::zero(),
        Real::one(),
        Real::from(-1),
        Real::new(wide),
        Real::new(Rational::fraction(7, 11).unwrap()),
        Real::new(Rational::fraction(-7, 11).unwrap()),
        Real::pi(),
        -Real::pi(),
        Real::pi() - Real::new(Rational::fraction(103_993, 33_102).unwrap()),
    ];
    let views = values
        .iter()
        .flat_map(|x| {
            let direct = SignedRealRef::from(x);
            assert!(std::ptr::eq((-direct).source(), x));
            assert!(matches!(-(-direct), SignedRealRef::Direct(_)));
            [direct, -direct]
        })
        .collect::<Vec<_>>();
    let expected = values
        .iter()
        .flat_map(|x| [x.clone(), -x])
        .collect::<Vec<_>>();
    for (view, value) in views.iter().zip(&expected) {
        assert_eq!(*view.value(), *value);
        assert_eq!(
            Real::exact_set_facts([*view]),
            Real::exact_set_facts([value])
        );
        for (other, rhs) in views.iter().zip(&expected) {
            assert_eq!(view == other, value == rhs);
        }
    }
    assert_eq!(
        Real::exact_set_facts(views),
        Real::exact_set_facts(&expected)
    );
}
