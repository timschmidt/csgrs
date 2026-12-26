//! Exercise native proposal arithmetic and bit-pair replay in both IEEE formats.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [u64; 4]) -> ()`")]
#![no_main]
use hyperinterval::{F32ProposalInterval, F64ProposalInterval, IntervalError};
use libfuzzer_sys::fuzz_target;

/// Interpret each word at the chosen width and check both inputs before using their proposals.
macro_rules! exercise {
    ($data:ident, $interval:ident, $float:ty, $bits:ty) => {{
        let a = <$float>::from_bits($data[0] as $bits);
        let b = <$float>::from_bits($data[1] as $bits);
        let c = <$float>::from_bits($data[2] as $bits);
        let d = <$float>::from_bits($data[3] as $bits);
        let x = $interval::new(a, b);
        let y = $interval::new(c, d);
        for (lo, hi, result) in [(a, b, x), (c, d, y)] {
            if !lo.is_finite() || !hi.is_finite() {
                assert_eq!(result, Err(IntervalError::NonFiniteEndpoint));
            } else if lo > hi {
                assert_eq!(result, Err(IntervalError::ReversedEndpoints));
            } else {
                let canonical_bits = |v: $float| if v == 0.0 { 0 } else { v.to_bits() };
                let endpoints = result.unwrap().estimates().unwrap();
                assert_eq!(endpoints.0.to_bits(), canonical_bits(lo));
                assert_eq!(endpoints.1.to_bits(), canonical_bits(hi));
            }
        }
        if let (Ok(x), Ok(y)) = (x, y) {
            let check = |result: Result<$interval, IntervalError>, corners: &[$float]| {
                if corners.iter().any(|v| !v.is_finite()) {
                    assert_eq!(result, Err(IntervalError::Overflow));
                    return;
                }
                let value = result.unwrap();
                let lo = corners.iter().copied().reduce(<$float>::min).unwrap();
                let hi = corners.iter().copied().reduce(<$float>::max).unwrap();
                assert_eq!(value.estimates(), Some((lo, hi)));
                let bytes = serde_json::to_vec(&value).unwrap();
                assert_eq!(serde_json::from_slice::<$interval>(&bytes).unwrap(), value);
            };
            check(x.add(&y), &[a + c, b + d]);
            check(x.sub(&y), &[a - d, b - c]);
            check(x.mul(&y), &[a * c, a * d, b * c, b * d]);
            check(x.affine(c, d), &[a * c + d, b * c + d]);
            if c <= 0.0 && 0.0 <= d {
                assert_eq!(x.div(&y), Err(IntervalError::ContainsZero));
            } else {
                check(x.div(&y), &[a / c, a / d, b / c, b / d]);
            }
        }
        // Bit-pattern replay must enforce exactly the same ingress contract.
        let bytes = serde_json::to_vec(&($data[0] as $bits, $data[1] as $bits)).unwrap();
        assert_eq!(serde_json::from_slice::<$interval>(&bytes).ok(), x.ok());
    }};
}

fuzz_target!(|data: [u64; 4]| {
    exercise!(data, F32ProposalInterval, f32, u32);
    exercise!(data, F64ProposalInterval, f64, u64);
});
