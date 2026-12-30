//! Checks the endpoints of both pieces of a quadratic after an exact interior cut.
//! Cuts include rational sixteenths and the isolated roots `1/2` and `√(1/2)`
//! when their certificates can be constructed.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

mod support;

use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, Classification, Curve2, CurvePoint2, Point2, PredicatePolicy,
    QuadraticBezier2, Real,
};
use libfuzzer_sys::fuzz_target;

/// Maps a byte to an exact signed coordinate or coefficient between −128 and 127.
fn real_from_byte(byte: u8) -> Real {
    Real::from(byte as i32 - 128)
}

/// Chooses one of the seventeen exact sixteenths in the closed unit interval.
fn unit_from_byte(byte: u8) -> Real {
    (Real::from((byte % 17) as i32) / Real::from(16_i32)).unwrap()
}

/// Builds a planar control or vertex from two byte coordinates centered at 128.
fn point(x: u8, y: u8) -> Point2 {
    Point2::new(real_from_byte(x), real_from_byte(y))
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 10 {
        return;
    }

    let policy = PredicatePolicy::STRICT;
    let curve = QuadraticBezier2::new(
        point(data[0], data[1]),
        point(data[2], data[3]),
        point(data[4], data[5]),
    );

    let mut parameters = Vec::new();
    // Public cuts require a strict interior parameter.
    if !matches!(data[6] % 17, 0 | 16) {
        parameters.push(BezierParameter2::Exact(unit_from_byte(data[6])));
    }

    if data[9] & 1 == 1 {
        let start = unit_from_byte(data[7].min(data[8]));
        let end = unit_from_byte(data[7].max(data[8]));
        if let Ok(Classification::Decided(polynomial)) =
            support::under_classified_result(&policy, || {
                BezierParameterPolynomial::try_new_power_basis(vec![
                    Real::from(-1_i32),
                    Real::from(2_i32),
                ])
            })
            && let Ok(Classification::Decided(interval)) =
                support::under_classified_result(&policy, || {
                    BezierParameterInterval::try_new(start, end)
                })
            && let Ok(Classification::Decided(algebraic)) =
                support::under_classified_result(&policy, || {
                    BezierAlgebraicParameter2::try_isolate(polynomial, interval)
                })
        {
            parameters.push(BezierParameter2::Algebraic(algebraic));
        }
    }
    if data[9] & 2 == 2
        && let Ok(Classification::Decided(polynomial)) =
            support::under_classified_result(&policy, || {
                BezierParameterPolynomial::try_new_power_basis(vec![
                    Real::from(-1_i32),
                    Real::from(0_i32),
                    Real::from(2_i32),
                ])
            })
        && let Ok(Classification::Decided(interval)) =
            support::under_classified_result(&policy, || {
                BezierParameterInterval::try_new(
                    (Real::from(2_i32) / Real::from(3_i32)).unwrap(),
                    (Real::from(3_i32) / Real::from(4_i32)).unwrap(),
                )
            })
        && let Ok(Classification::Decided(algebraic)) =
            support::under_classified_result(&policy, || {
                BezierAlgebraicParameter2::try_isolate(polynomial, interval)
            })
    {
        parameters.push(BezierParameter2::Algebraic(algebraic));
    }

    let curve = Curve2::try_from(curve).unwrap();
    let coincide = |first: &CurvePoint2, second: &CurvePoint2| {
        assert_eq!(
            support::under_outcome_classification(&policy, || first.coincides_with(second)),
            Classification::Decided(true)
        );
    };
    for parameter in parameters {
        // Exact and selected interior cuts of an authored quadratic always
        // complete; each piece keeps exact, connected endpoint evidence.
        let (first, second) = support::under(&policy, || curve.split_at(parameter.into()))
            .expect("an interior quadratic cut must complete");
        coincide(&first.start(), &curve.start());
        coincide(&first.end(), &second.start());
        coincide(&second.end(), &curve.end());
    }
});
