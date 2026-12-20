//! Independent cancellation and retry for rational translations and symbolic displacements.
#![cfg(feature = "real-ball")]

use hyperinterval::{BallRelation, IntervalError, RealBall};
use hyperreal::{Rational, Real};
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

/// Repeat refusal and retry with the same square root as query and center, for zero and positive radii.
#[test]
fn membership_preserves_cancellation_through_nonzero_rational_translation() {
    // |sqrt(2) - 7/5| < 1/4 follows by squaring the two positive endpoints.
    for radius in [Rational::zero(), Rational::fraction(1, 4).unwrap()] {
        let mut root = Real::from(2).sqrt().unwrap();
        let q = Real::from(Rational::fraction(7, 5).unwrap());
        let expected = if radius == Rational::zero() {
            BallRelation::Excluded
        } else {
            BallRelation::Contained
        };
        let stop = Arc::new(AtomicBool::new(false));
        root.abort(stop.clone());
        for (point, center) in [(&root, &q), (&q, &root)] {
            let ball = RealBall::new(center.clone(), radius.clone()).unwrap();
            for _ in 0..2 {
                stop.store(true, Ordering::Relaxed);
                assert_eq!(
                    ball.classify_point(point, -64),
                    Err(IntervalError::EnclosureUnavailable)
                );
                stop.store(false, Ordering::Relaxed);
                assert_eq!(ball.classify_point(point, -64).unwrap(), expected);
            }
        }
    }
}

/// Each operand can cancel a two-radical displacement. Retrying with
/// both signals clear must recover the correct side of either radius,
/// even after refinement has cached the symbolic operands.
#[test]
fn two_symbolic_operands_keep_independent_cancellation() {
    // sqrt(3) - sqrt(2) = 1/(sqrt(3) + sqrt(2)). The denominator
    // lies strictly between 3 and 4, so the distance is in (1/4, 1/3).
    for (denominator, expected) in [(4, BallRelation::Excluded), (3, BallRelation::Contained)] {
        let mut point = Real::from(3).sqrt().unwrap();
        let mut center = Real::from(2).sqrt().unwrap();
        let query_stop = Arc::new(AtomicBool::new(false));
        let center_stop = Arc::new(AtomicBool::new(false));
        point.abort(query_stop.clone());
        center.abort(center_stop.clone());
        let ball = RealBall::new(center, Rational::fraction(1, denominator).unwrap()).unwrap();
        for flag in [&query_stop, &center_stop, &query_stop] {
            flag.store(true, Ordering::Relaxed);
            assert_eq!(
                ball.classify_point(&point, -64),
                Err(IntervalError::EnclosureUnavailable)
            );
            flag.store(false, Ordering::Relaxed);
            assert_eq!(ball.classify_point(&point, -64), Ok(expected));
        }
    }
}
