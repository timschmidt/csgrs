//! Reduce six fuzz words to source bounds, shape, scale, exponent and grid for exact power and replay checks.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [i16; 6]) -> ()`")]
#![no_main]
/// Arrange thread-local cleanup for the directed MPFR point oracle.
#[path = "../../../hyperreal/tests/support/mpfr.rs"]
mod mpfr_cache;
use hyperinterval::{DyadicBudget, DyadicInterval, ExtendedInterval as E, IntervalSet2};
use libfuzzer_sys::fuzz_target;
/// Compute independent GMP branch endpoints and verify domain coverage.
#[path = "../../tests/support/power_oracle.rs"]
mod oracle;
/// Choose the binary scale independently of the five connected source shapes.
#[path = "../../tests/support/power_source.rs"]
mod power_source;
/// Construct equivalent rational endpoints through the coordinate arithmetic path.
#[cfg(feature = "rational")]
#[path = "../../tests/support/rational_coordinate.rs"]
mod rational_coordinate;
/// Build matching dyadic and GMP views of a finite interval, ray, entire line or empty set.
fn source(a: i64, b: i64, e: i32, kind: u16) -> (E<DyadicInterval>, oracle::Source) {
    use oracle::End::{Minus as M, Plus as P, Value as V};
    let point = |n: i64| DyadicInterval::point(n.into(), e).unwrap();
    match kind {
        0 => (
            E::from_finite(DyadicInterval::new(a.into(), b.into(), e).unwrap()),
            Some((V(oracle::q(&a, e)), V(oracle::q(&b, e)))),
        ),
        1 => (E::above(point(a)).unwrap(), Some((V(oracle::q(&a, e)), P))),
        2 => (E::below(point(b)).unwrap(), Some((M, V(oracle::q(&b, e))))),
        3 => (E::entire(), Some((M, P))),
        4 => (E::empty(), None),
        _ => unreachable!("invalid shape"),
    }
}
fuzz_target!(|data: [i16; 6]| {
    let [a, b, e, n, q, p] = data;
    let (a, b) = (
        i64::from(a.rem_euclid(17) - 8),
        i64::from(b.rem_euclid(17) - 8),
    );
    let (shift, shape) = power_source::scale_and_shape(e);
    let (source, exact) = source(a.min(b), a.max(b), shift, shape);
    let (n, q) = (i32::from(n % 6), i32::from(q % 7));
    let p = 4 - i32::from(p.unsigned_abs() % 37);
    let budget = || DyadicBudget::new(8192, 1_000_000_000_000);
    #[cfg(feature = "rational")]
    {
        let scale = 2_f64.powi(shift);
        let (lo, hi) = (a.min(b), a.max(b));
        let base = hyperinterval::RationalInterval::new(
            rational_coordinate::coordinate(6., lo as f64 * scale),
            rational_coordinate::coordinate(10., hi as f64 * scale),
        )
        .unwrap();
        let exact = Some((
            oracle::End::Value(oracle::q(&lo, shift)),
            oracle::End::Value(oracle::q(&hi, shift)),
        ));
        oracle::verify(
            base.pow_rational(&n.into(), &q.into(), p, &mut budget()),
            &exact,
            n,
            q,
            p,
        );
    }
    let result = source.pow_rational(&n.into(), &q.into(), p, &mut budget());
    oracle::verify(result.clone(), &exact, n, q, p);
    if let Ok(image) = result {
        let bytes = serde_json::to_vec(&image.range).unwrap();
        let restored: IntervalSet2<DyadicInterval> = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(restored, image.range);
        assert_eq!(
            restored
                .neg(&mut budget())
                .unwrap()
                .neg(&mut budget())
                .unwrap(),
            restored
        );
        if let Some((oracle::End::Value(a), oracle::End::Value(b))) = exact
            && a == b
            && a != 0
            && q > 0
            && n != 0
        {
            // Successful singleton admission includes exponents whose denominator
            // becomes odd only after reduction.
            assert!(oracle::encloses_power(&restored, &a, n, q as u32));
        }
    }
});
