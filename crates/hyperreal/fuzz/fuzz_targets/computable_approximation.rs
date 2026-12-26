//! Check repeatability at binary precisions −32 and −96 on bounded rational
//! seeds and one of fourteen graph constructions. Structural and bounded
//! sign queries exercise their fallbacks, including the mixed term aπ + be.
//! Addition, multiplication, squaring and negation also check the sample error
//! by cross-multiplying the original integer inputs on each requested grid.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(input: Input) -> ()`")]
#![no_main]

use arbitrary::Arbitrary;
use hyperreal::{Computable, Rational};
use libfuzzer_sys::fuzz_target;
use num::{BigInt, Signed};

/// Two signed seeds, a common scale and a graph/precision selector decoded by Arbitrary.
#[derive(Clone, Copy, Debug, Arbitrary)]
struct Input {
    /// First numerator, reduced by signed remainder modulo 65.
    a: i16,
    /// Second numerator, reduced by the same signed remainder.
    b: i16,
    /// Adding one gives both seeds a positive denominator in 1..=256.
    denominator: u8,
    /// Picks the graph modulo 14 and the mixed-sign precision floor modulo 97.
    selector: u8,
}

fuzz_target!(|input: Input| {
    let left = i64::from(input.a) % 65;
    let right = i64::from(input.b) % 65;
    let denominator = u64::from(input.denominator) + 1;
    let a =
        Computable::rational(Rational::fraction(left, denominator).expect("positive denominator"));
    let b =
        Computable::rational(Rational::fraction(right, denominator).expect("positive denominator"));

    let value = match input.selector % 14 {
        0 => a.clone().add(b.clone()),
        1 => a.clone().multiply(b.clone()),
        2 => a.clone().square(),
        3 => a.clone().sin(),
        4 => a.clone().cos(),
        5 => a.clone().tan(),
        6 => a.clone().exp(),
        7 => a.clone().atan(),
        8 => a.clone().asinh(),
        9 => a.clone().erf(),
        10 => a.clone().erfc(),
        11 => a.clone().pnorm(),
        12 => Computable::normal_interval(a.clone(), b.clone()),
        _ => a.clone().negate(),
    };

    let coarse = value.approx(-32);
    assert_eq!(coarse, value.approx(-32));
    let fine = value.approx(-96);
    assert_eq!(fine, value.approx(-96));
    let fraction = match input.selector % 14 {
        0 => Some((left + right, denominator)),
        1 => Some((left * right, denominator * denominator)),
        2 => Some((left * left, denominator * denominator)),
        13 => Some((-left, denominator)),
        _ => None,
    };
    if let Some((numerator, divisor)) = fraction {
        let divisor = BigInt::from(divisor);
        for (sample, bits) in [(coarse, 32_u32), (fine, 96)] {
            let error = (sample * &divisor - (BigInt::from(numerator) << bits)).abs();
            assert!(error <= divisor);
        }
    }
    let _ = value.structural_facts();
    let _ = value.zero_status();
    let _ = value.sign_until(-96);

    // Exercise both hits and conservative fallbacks in the bounded mixed-
    // expression sign filter. The coefficients stay exact; no primitive float
    // becomes part of the value or its authoritative fallback.
    let mixed = Computable::pi()
        .multiply(a)
        .add(Computable::e().multiply(b));
    let floor = -i32::from(input.selector % 97);
    let _ = mixed.sign_until(floor);
});
