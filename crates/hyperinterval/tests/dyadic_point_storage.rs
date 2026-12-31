//! Fine-grid admission for exact points whose normalized parts fit one limb.
#![cfg(all(feature = "rational", feature = "dyadic"))]

use hyperinterval::{DyadicBudget, DyadicInterval, IntervalError};
use hyperreal::Rational;

#[path = "../../hyperlattice-interval/conformance/allocations.rs"]
mod allocations;

/// The stored result is tiny even when the requested grid index would need
/// thousands of bits. Keep this the only test in the process-wide counter.
#[test]
fn exact_grid_points_avoid_scaled_temporaries_without_bypassing_admission() {
    for (n, d, m, e) in [(1, 1, 1, 0), (-3, 8, -3, -3), (8, 1, 1, 3), (0, 1, 0, 0)] {
        let value = Rational::fraction(n, d).unwrap();
        let expected = DyadicInterval::point(m.into(), e).unwrap();
        let (_, num, den) = value.ratio_parts();
        let linear = 2 * num.bits().max(den.bits());
        for precision in [-64, -4096, e] {
            let width = (num.bits() + u64::from((-precision).max(0) as u32))
                .max(den.bits() + u64::from(precision.max(0) as u32))
                + 1;
            let cost = linear + 4 * width * width;
            let run = |b: &mut DyadicBudget| DyadicInterval::from_rational(&value, precision, b);
            let mut small = DyadicBudget::new(width - 1, cost);
            assert_eq!(run(&mut small), Err(IntervalError::SizeExhausted));
            assert_eq!(small.remaining_work(), cost - linear);
            let mut short = DyadicBudget::new(width, cost - 1);
            assert_eq!(run(&mut short), Err(IntervalError::WorkExhausted));
            assert_eq!(short.remaining_work(), cost - 1 - linear);
            let mut exact = DyadicBudget::new(width, cost);
            let (result, calls, bytes) = allocations::measure(|| run(&mut exact));
            assert_eq!(result.as_ref().unwrap(), &expected);
            assert_eq!(exact.remaining_work(), 0);
            assert_eq!((calls, bytes), (0, 0), "{n}/{d} on grid {precision}");
        }
    }
}
