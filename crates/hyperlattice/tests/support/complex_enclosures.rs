//! Native interval checks for complex components across cache, reader and replay boundaries.
//! Each caller supplies a defined scalar. The comparisons use exact rational
//! endpoints, with no assumption that a finer request returns nested bounds.

use hyperlattice::{Rational, Real};
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

/// Require all lower endpoints to lie at or below all upper endpoints.
/// For a finite family this checks order and a common intersection, including
/// a shared singleton. It does not establish equality or a width bound.
fn require_common(bounds: &[[Rational; 2]]) {
    for [lo, _] in bounds {
        for [_, hi] in bounds {
            assert!(lo <= hi, "inconsistent component bounds: {lo} > {hi}");
        }
    }
}

/// Exercise fixtures outside the exact-rational shortcut. A stop flag
/// must block the requested precision even with a warm cache.
/// Clear the flag, independently refine the clone, and compare its bounds
/// with four earlier requests and four scoped reads of the original.
/// Return the retried clone for the caller's additional identity checks.
/// The threads can share cached results and need not run simultaneously.
pub(super) fn check_readers(value: &Real, cancelled_floor: i32) -> Real {
    let mut bounds = Vec::with_capacity(9);
    for bits in [32, 512, 64, 256] {
        bounds.push(value.certified_rational_interval(-bits).unwrap());
    }
    let signal = Arc::new(AtomicBool::new(true));
    let mut aborted = value.clone();
    aborted.abort(signal.clone());
    assert!(
        aborted
            .certified_rational_interval(cancelled_floor)
            .is_none()
    );
    signal.store(false, Ordering::Relaxed);
    bounds.push(aborted.certified_rational_interval(-256).unwrap());
    std::thread::scope(|scope| {
        let readers = [32, 128, 256, 512]
            .map(|bits| scope.spawn(move || value.certified_rational_interval(-bits).unwrap()));
        for reader in readers {
            bounds.push(reader.join().unwrap());
        }
    });
    require_common(&bounds);
    aborted
}

/// Independently consume a decoded component and its source before any
/// subtraction can cancel equal graphs. An unavailable bound fails replay.
/// Both requests run in this process and may share global scalar state.
#[cfg(feature = "serde")]
pub(super) fn check_replay(decoded: &Real, original: &Real) {
    require_common(&[
        decoded.certified_rational_interval(-256).unwrap(),
        original.certified_rational_interval(-256).unwrap(),
    ]);
}

/// Consecutive overlaps can hide two inconsistent singleton answers.
/// A common enclosure check must reject 0, `[0,1]`, 1 in this order.
#[test]
#[should_panic(expected = "inconsistent component bounds")]
fn adjacent_overlaps_do_not_establish_common_intersection() {
    require_common(&[
        [Rational::zero(), Rational::zero()],
        [Rational::zero(), Rational::one()],
        [Rational::one(), Rational::one()],
    ]);
}
