//! Decode four little-endian signed lattice endpoints and check exact interval hulls.
//! The first 16 bytes exercise Q2.30. Inputs of at least 32 bytes also exercise
//! Q31.32 from the same prefix. The final pair also supplies an unsorted
//! affine coefficient and offset. Shorter-than-16-byte inputs are rejected.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> Corpus`")]
#![no_main]
use hyperinterval::{FixedInterval, IntervalError};
use libfuzzer_sys::{Corpus, fuzz_target};

#[path = "../../tests/support/fixed_hull_oracle.rs"]
mod oracle;
use oracle::check;

/// Instantiate the corner and zero-crossing oracles at one signed storage width.
/// Widen endpoints to i128 before computing the rational image in lattice units.
macro_rules! fixed_cases {
    ($name:ident, $endpoint:ty, $frac:literal) => {
        /// Order two pairs of raw endpoints, then check extrema, containment,
        /// outward rounding, overflow and rejection of division across zero.
        fn $name([a, b, c, d]: [$endpoint; 4]) {
            /// Number of stored lattice steps per unit of the represented value.
            const SCALE: i128 = 1 << $frac;
            /// Interval carrier with this harness's signed storage and binary scale.
            type I = FixedInterval<$endpoint, $frac>;
            let (a, b) = (a.min(b), a.max(b));
            let (factor, offset) = (i128::from(c), i128::from(d));
            let x = I::new(a, b).unwrap();
            check(
                x.affine(c, d),
                &[a, b].map(|p| (i128::from(p) * factor + offset * SCALE, SCALE)),
            );
            let (c, d) = (c.min(d), c.max(d));
            let y = I::new(c, d).unwrap();
            assert_eq!(x.min_image(&y).bounds(), Some((a.min(c), b.min(d))));
            assert_eq!(x.max_image(&y).bounds(), Some((a.max(c), b.max(d))));

            let [a, b, c, d] = [a, b, c, d].map(i128::from);
            let nearest_zero = 0_i128.clamp(a, b);
            let corners = [(a, c), (a, d), (b, c), (b, d)];
            check(
                x.abs(),
                &[(a.abs(), 1), (b.abs(), 1), (nearest_zero.abs(), 1)],
            );
            check(x.checked_neg(), &[(-b, 1), (-a, 1)]);
            check(
                x.square(),
                &[
                    (a * a, SCALE),
                    (b * b, SCALE),
                    (nearest_zero * nearest_zero, SCALE),
                ],
            );
            check(x.checked_add(&y), &corners.map(|(p, q)| (p + q, 1)));
            check(x.checked_sub(&y), &corners.map(|(p, q)| (p - q, 1)));
            check(x.checked_mul(&y), &corners.map(|(p, q)| (p * q, SCALE)));
            if c <= 0 && d >= 0 {
                assert_eq!(x.checked_div(&y), Err(IntervalError::ContainsZero));
            } else {
                check(x.checked_div(&y), &corners.map(|(p, q)| (p * SCALE, q)));
            }
        }
    };
}

fixed_cases!(q2_30, i32, 30);
fixed_cases!(q31_32, i64, 32);

fuzz_target!(|bytes: &[u8]| -> Corpus {
    // Keep the original four little-endian i32 endpoints as a corpus prefix.
    let Some(words) = bytes.as_chunks::<4>().0.first_chunk::<4>() else {
        return Corpus::Reject;
    };
    q2_30(words.map(i32::from_le_bytes));
    if let Some(words) = bytes.as_chunks::<8>().0.first_chunk::<4>() {
        q31_32(words.map(i64::from_le_bytes));
    }
    Corpus::Keep
});
