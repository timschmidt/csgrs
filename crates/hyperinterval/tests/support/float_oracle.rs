//! Independent outward rounding of exact rational fixtures to binary32 and binary64.
use hyperinterval::IntervalError;
use rug::{Float, Rational, float::Round};

/// Generate the two width-specific GMP-to-IEEE oracles. Every finite target
/// endpoint is representable at the intermediate 128-bit MPFR precision.
/// Rounding in the same direction at both stages preserves the floor or ceiling.
macro_rules! oracle {
    ($name:ident, $bits:ty, $convert:ident) => {
        /// Return the lower and upper IEEE encodings, canonicalizing either signed zero
        /// to zero bits. A non-finite rounded endpoint yields `IntervalError::Overflow`.
        pub fn $name(value: &Rational) -> Result<($bits, $bits), IntervalError> {
            crate::mpfr_cache::cleanup_on_thread_exit();
            let (lo, _) = Float::with_val_round(128, value, Round::Down);
            let (hi, _) = Float::with_val_round(128, value, Round::Up);
            let (lo, hi) = (lo.$convert(Round::Down), hi.$convert(Round::Up));
            if !lo.is_finite() || !hi.is_finite() {
                return Err(IntervalError::Overflow);
            }
            Ok((
                if lo == 0.0 { 0 } else { lo.to_bits() },
                if hi == 0.0 { 0 } else { hi.to_bits() },
            ))
        }
    };
}

oracle!(round_f32, u32, to_f32_round);
oracle!(round_f64, u64, to_f64_round);
