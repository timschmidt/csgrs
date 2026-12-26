//! Exercise a fixed positive interval for each pair of Hyperreal structural kinds.
//! Five input bytes also select a positive voltage scale and four raw endpoints.
//! The integer coefficients determine an independent overlap or invalidity oracle.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use hyperparts::{AssertionValue, VoltageEnvelope, VoltageRange};
use hyperreal::{Rational, Real, StructuralKind};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let values = representative_values();
    for left in &values {
        for right in &values {
            let left_end = left + right;
            let right_end = right + left;
            let assertion = AssertionValue::interval(left.clone(), left_end.clone())
                .expect("positive interval width");
            assert!(matches!(assertion, AssertionValue::ExactInterval { .. }));
            assert!(matches!(
                AssertionValue::exact_scalar(right.clone()),
                AssertionValue::ExactScalar(_)
            ));

            let voltage =
                VoltageRange::new(left.clone(), left_end.clone()).expect("positive interval width");
            let other =
                VoltageRange::new(right.clone(), right_end).expect("positive interval width");
            assert_eq!(voltage.overlaps(&other), Some(true));

            let envelope =
                VoltageEnvelope::new(left.clone(), left_end).expect("positive interval width");
            let other_envelope =
                VoltageEnvelope::new(right.clone(), left + right).expect("positive width");
            assert_eq!(envelope.overlaps(&other_envelope), Some(true));
        }
    }

    if let [scale, a, b, c, d, ..] = data {
        let scale = &values[usize::from(*scale) % values.len()];
        let voltage = |byte: u8| scale * Real::from(i32::from(byte) - 128);
        let envelope = |lo, hi| VoltageEnvelope {
            min: voltage(lo),
            max: voltage(hi),
        };
        let rating = |lo, hi| VoltageRange {
            min: voltage(lo),
            max: voltage(hi),
        };
        let expected = if a > b || c > d {
            None
        } else {
            Some(a <= d && c <= b)
        };
        assert_eq!(envelope(*a, *b).overlaps(&envelope(*c, *d)), expected);
        assert_eq!(rating(*a, *b).overlaps(&rating(*c, *d)), expected);
    }
});

/// Construct eight positive scalars and verify their expected structural families before pairwise interval tests.
fn representative_values() -> Vec<Real> {
    let pi_squared = &Real::pi() * &Real::pi();
    let values = vec![
        Real::new(Rational::fraction(3, 2).expect("valid rational")),
        Real::pi(),
        Real::e(),
        Real::new(Rational::new(2)).sqrt().expect("positive"),
        Real::new(Rational::new(3)).ln().expect("positive"),
        Real::new(Rational::fraction(1, 5).expect("valid rational")).sin_pi(),
        pi_squared * Real::e(),
        Real::new(Rational::one()).sin(),
    ];
    assert_eq!(
        values
            .iter()
            .map(|value| value.detailed_facts().symbolic.kind)
            .collect::<Vec<_>>(),
        vec![
            StructuralKind::ExactRational,
            StructuralKind::PiLike,
            StructuralKind::ExpLike,
            StructuralKind::SqrtLike,
            StructuralKind::LogLike,
            StructuralKind::TrigExact,
            StructuralKind::ProductConstant,
            StructuralKind::ComputableOpaque,
        ]
    );
    values
}
