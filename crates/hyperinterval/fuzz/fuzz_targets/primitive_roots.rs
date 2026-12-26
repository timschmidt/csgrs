//! Check eight fixed grids and both IEEE widths against GMP and MPFR, including typed failure after replay.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [u64; 2]) -> ()`")]
#![no_main]
#[path = "../../../hyperreal/tests/support/mpfr.rs"]
mod mpfr_cache;
use hyperinterval::{DomainCoverage, F32Enclosure, F64Enclosure, FixedInterval, IntervalError};
use libfuzzer_sys::fuzz_target;
#[path = "../../tests/support/fixed_sqrt_oracle.rs"]
mod fixed_oracle;
#[path = "../../tests/support/primitive_sqrt_oracle.rs"]
mod oracle;

fuzz_target!(|data: [u64; 2]| {
    /// Feed the same input words to each fixed-point configuration as signed numerators.
    macro_rules! fixed {
        ($ty:ty, $($frac:literal),*) => {$({
            let a=data[0] as $ty;
            let b=data[1] as $ty;
            let (a,b)=(a.min(b),a.max(b));
            let result=FixedInterval::<$ty,$frac>::new(a,b).unwrap().sqrt()
                .map(|x| {let (a,b)=x.range.bounds().unwrap(); ((i64::from(a),i64::from(b)),x.domain)});
            fixed_oracle::fixed(i64::from(a),i64::from(b),$frac,i64::from(<$ty>::MAX),result);
        })*};
    }
    fixed!(i32, 0, 15, 30, 31);
    fixed!(i64, 0, 30, 62, 63);
    /// Decode both endpoint words, check their directed root image, then classify squaring after replay.
    macro_rules! ieee {
        ($float:ty, $bits:ty, $interval:ident, $root:ident, $from:ident) => {{
            let a = <$float>::from_bits(data[0] as $bits);
            let b = <$float>::from_bits(data[1] as $bits);
            let point = |value: $float| {
                let result = $interval::point(value);
                if !$interval::backend_supported() {
                    assert_eq!(result, Err(IntervalError::UnqualifiedEnvironment));
                    None
                } else if value.is_finite() {
                    Some(result.unwrap())
                } else {
                    assert_eq!(result, Err(IntervalError::NonFiniteEndpoint));
                    None
                }
            };
            if let (Some(x), Some(y)) = (point(a), point(b)) {
                let result = x.hull(&y).sqrt();
                if a.max(b) < 0.0 {
                    assert_eq!(result, Err(IntervalError::EmptyDomain));
                } else {
                    let result = result.unwrap();
                    let (lower, upper) = result.range.bounds().unwrap();
                    assert_eq!(
                        (lower.to_bits(), upper.to_bits()),
                        (
                            oracle::$root(a.min(b).max(0.0)).unwrap().0,
                            oracle::$root(a.max(b)).unwrap().1
                        )
                    );
                    assert_eq!(
                        result.domain,
                        if a.min(b) < 0.0 {
                            DomainCoverage::Partial
                        } else {
                            DomainCoverage::Complete
                        }
                    );
                    let restored: $interval =
                        serde_json::from_slice(&serde_json::to_vec(&result.range).unwrap())
                            .unwrap();
                    assert_eq!(restored, result.range);
                    // Finite squaring may legitimately overflow for a rounded
                    // upper root of MAX. A successful square contains the source.
                    let upper_squared = rug::Rational::$from(upper).unwrap().square();
                    let maximum = rug::Rational::$from(<$float>::MAX).unwrap();
                    if upper_squared > maximum {
                        assert_eq!(restored.square(), Err(IntervalError::Overflow));
                    } else {
                        let square = restored.square().unwrap();
                        assert!(
                            x.hull(&y)
                                .intersection(&$interval::new(0.0, <$float>::MAX).unwrap())
                                .subset_of(&square)
                        );
                    }
                }
            }
        }};
    }
    ieee!(f32, u32, F32Enclosure, sqrt_f32, from_f32);
    ieee!(f64, u64, F64Enclosure, sqrt_f64, from_f64);
});
