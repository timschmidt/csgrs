//! Admission at the exact endpoints of the standard normal evaluation window.

use hyperreal::{Problem, Real};
use std::sync::{Arc, atomic::AtomicBool};

/// Values less than one binary64 ulp apart still lie on opposite sides of ten.
/// Exercise both signs, the exact endpoints, and rational and symbolic offsets.
#[test]
fn normal_window_resolves_sub_ulp_distances() {
    let ten = Real::from(10);
    let step = (Real::one() / Real::from(1_i128 << 80)).unwrap();
    for delta in [step.clone(), step * Real::pi()] {
        for sign in [Real::one(), -Real::one()] {
            let endpoint = &sign * &ten;
            let inside = &sign * (&ten - &delta);
            let outside = &sign * (&ten + &delta);
            for evaluate in [
                Real::dnorm,
                Real::pnorm,
                Real::normal_sf,
                Real::log_pnorm,
                Real::log_normal_sf,
            ] {
                assert!(evaluate(endpoint.clone()).is_ok());
                assert!(evaluate(inside.clone()).is_ok());
                assert_eq!(evaluate(outside.clone()).unwrap_err(), Problem::Exhausted);
            }
            let (lo, hi) = if sign == Real::one() {
                (&inside, &outside)
            } else {
                (&outside, &inside)
            };
            assert_eq!(
                Real::normal_interval(lo, hi).unwrap_err(),
                Problem::Exhausted
            );
        }
    }
}

/// Interrupt a nonrational window check, then retry the same selected value.
#[test]
fn stopped_normal_window_cannot_admit_a_numeric_sample() {
    let delta = (Real::pi() / Real::from(1_i128 << 80)).unwrap();
    let ten = Real::from(10);
    for (value, inside) in [(&ten - &delta, true), (&ten + &delta, false)] {
        let mut stopped = value.clone();
        let signal = Arc::new(AtomicBool::new(true));
        stopped.abort(signal.clone());
        assert_eq!(stopped.clone().pnorm().unwrap_err(), Problem::Cancelled);
        signal.store(false, std::sync::atomic::Ordering::Relaxed);
        if inside {
            assert!(stopped.pnorm().is_ok());
        } else {
            assert_eq!(stopped.pnorm().unwrap_err(), Problem::Exhausted);
        }
    }
}
