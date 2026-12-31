//! Minimal integer-coordinate orientation query with a printed policy outcome.

use hyperlimit::{Certainty, Point2, PredicateOutcome, PredicatePolicy, Real, Sign, orient2};

/// Check the exact positive turn of the unit triangle and print its receipt.
/// An approximate sign or an unresolved result fails this example.
fn main() {
    let a = Point2::new(Real::from(0), Real::from(0));
    let b = Point2::new(Real::from(1), Real::from(0));
    let c = Point2::new(Real::from(0), Real::from(1));

    let orientation = orient2(&a, &b, &c, PredicatePolicy::STRICT);
    assert!(matches!(
        orientation,
        PredicateOutcome::Decided {
            value: Sign::Positive,
            certainty: Certainty::Exact,
            ..
        }
    ));
    println!("{orientation:?}");
}
