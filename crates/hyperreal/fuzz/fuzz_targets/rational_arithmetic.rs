//! Lift three bounded ratios and exercise ownership variants, ring identities,
//! inverse cancellation, truncation and signs. A bounded power must retain a
//! positive denominator. The first ratio's default display must reconstruct
//! its exact value through the promoted benchmark reader.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(input: Input) -> ()`")]
#![no_main]

use arbitrary::Arbitrary;
use hyperreal::Rational;
use libfuzzer_sys::fuzz_target;
use num::BigInt;

#[path = "../../benches/support/promoted_rational.rs"]
mod promoted_rational;

/// Encoded ratio with a signed numerator and a biased unsigned denominator.
#[derive(Clone, Copy, Debug, Arbitrary)]
struct RawRational {
    /// Unscaled exact numerator.
    numerator: i32,
    /// One less than the positive denominator, which may reach 65,536.
    denominator: u16,
}

impl RawRational {
    /// Widen both fields before constructing the normalized exact fraction.
    fn value(self) -> Rational {
        Rational::fraction(i64::from(self.numerator), u64::from(self.denominator) + 1)
            .expect("the generated denominator is positive")
    }
}

/// Three operands for ring identities and a bounded integer exponent.
#[derive(Debug, Arbitrary)]
struct Input {
    /// Left operand, also the base for the power and truncation checks.
    a: RawRational,
    /// Right operand, used as a divisor only when nonzero.
    b: RawRational,
    /// Third factor for commutativity and distributivity.
    c: RawRational,
    /// Clamped to −12 through 12. Zero bases skip negative powers.
    exponent: i8,
}

fuzz_target!(|input: Input| {
    let a = input.a.value();
    let b = input.b.value();
    let c = input.c.value();

    let add = &a + &b;
    let sub = &a - &b;
    let mul = &a * &b;

    assert_eq!(add, a.clone() + b.clone());
    assert_eq!(sub, a.clone() - b.clone());
    assert_eq!(add, &a + &b);
    assert_eq!(add, &b + &a);
    assert_eq!(sub, &a - &b);
    assert_eq!(mul, a.clone() * b.clone());
    assert_eq!(mul, &b * &a);
    assert_eq!(&a * &c, &c * &a);
    assert_eq!(&a + &Rational::zero(), a);
    assert_eq!(&a * &Rational::one(), a);
    assert_eq!(&a * (&b + &c), (&a * &b) + (&a * &c));
    let same_value = a.clone();
    assert_eq!(&a - &same_value, Rational::zero());

    if !b.is_zero() {
        let quotient = &a / &b;
        assert_eq!(&quotient * &b, a);
        assert_eq!(
            b.clone().inverse().expect("nonzero inverse") * &b,
            Rational::one()
        );
    }

    let exponent = BigInt::from(i32::from(input.exponent.clamp(-12, 12)));
    if !a.is_zero() || exponent >= BigInt::from(0) {
        let powered = a
            .clone()
            .powi(exponent)
            .expect("valid bounded rational power");
        assert!(powered.denominator() > &0_u8.into());
    }

    assert_eq!(a.trunc() + a.fract(), a);
    assert_eq!(a.is_negative(), a.sign() == num::bigint::Sign::Minus);
    assert_eq!(a.is_positive(), !a.is_zero() && !a.is_negative());
    let _ = a.dyadic_to_f64_exact();
    assert_eq!(promoted_rational::parse(&a.to_string()), Some(a));
});
