//! Exact angular and length conversions, latitude domains and context admission boundaries.

use hyperreal::Real;
use hyperspatial::{Angle, Context, Error, Latitude, Length, Limits, Longitude, PredicatePolicy};

/// Use strict ordering and the default spatial work limits.
fn context() -> Context {
    Context::new(PredicatePolicy::STRICT, Limits::default())
}

/// Decimal degrees round-trip exactly, and kilometre scaling preserves an exact metre.
#[test]
fn angular_and_linear_units_preserve_exact_input() {
    let degrees: Real = "0.000000000000000000000000000001".parse().unwrap();
    let angle = Angle::degrees(degrees.clone());
    assert_eq!(angle.as_degrees(), degrees);
    assert_eq!(
        Angle::degrees(90.into()).as_radians().clone().sin(),
        Real::one()
    );
    assert_eq!(
        Length::kilometres("0.001".parse().unwrap()).as_metres(),
        &Real::one()
    );
}

/// Both poles are admitted and values beyond either pole are rejected.
#[test]
fn latitude_endpoints_and_invalid_domain_are_distinct() {
    let mut context = context();
    for latitude in [-90, 0, 90] {
        Latitude::new(Angle::degrees(latitude.into()), &mut context).unwrap();
    }
    for latitude in [-91, 91] {
        assert!(matches!(
            Latitude::new(Angle::degrees(latitude.into()), &mut context),
            Err(Error::InvalidInput(_))
        ));
    }
}

/// Explicit wrapping maps 540 degrees to the signed lower endpoint and preserves the original input.
#[test]
fn longitude_wrap_is_explicit_and_preserves_unrolled_input() {
    let mut context = context();
    let longitude = Longitude::unrolled(Angle::degrees(540.into()));
    assert_eq!(longitude.angle().as_degrees(), Real::from(540));
    let wrapped = longitude.wrap_signed(&mut context).unwrap();
    assert_eq!(wrapped.angle().as_degrees(), Real::from(-180));
    assert!(wrapped.is_wrapped());
    assert!(!longitude.is_wrapped());
}

/// Zero available checkpoints prevents latitude validation even at the equator.
#[test]
fn exhausted_context_does_not_publish_a_validated_latitude() {
    let mut context = Context::new(
        PredicatePolicy::STRICT,
        Limits {
            max_steps: 0,
            ..Limits::default()
        },
    );
    assert!(matches!(
        Latitude::new(Angle::degrees(0.into()), &mut context),
        Err(Error::ResourceExhausted(_))
    ));
}

/// Even an empty native batch needs entry and exit checkpoints. A cancelled
/// or refused checkpoint consumes no unit, including when the budget is empty.
#[test]
fn empty_batch_charges_only_admitted_checkpoints() {
    use hyperspatial::geodetic_to_ecef_batch;
    use std::sync::atomic::Ordering;

    for (budget, completes) in [(0, false), (1, false), (2, true)] {
        let mut ctx = Context::new(
            PredicatePolicy::STRICT,
            Limits {
                max_steps: budget,
                max_batch_len: 0,
                ..Limits::default()
            },
        );
        let signal = ctx.cancellation_signal();
        signal.store(true, Ordering::Relaxed);
        assert!(matches!(
            geodetic_to_ecef_batch(&[], &mut ctx),
            Err(Error::Cancelled)
        ));
        assert_eq!(ctx.steps_used(), 0);
        signal.store(false, Ordering::Relaxed);
        let result = geodetic_to_ecef_batch(&[], &mut ctx);
        if completes {
            assert!(result.unwrap().is_empty());
        } else {
            assert!(matches!(
                result,
                Err(Error::ResourceExhausted("work checkpoints"))
            ));
        }
        assert_eq!(ctx.steps_used(), budget);
    }
}

/// A refused exit checkpoint must leave the original unrolled value
/// usable. Cancellation takes precedence even when no work remains.
#[test]
fn signed_wrap_checks_cancellation_and_both_work_boundaries() {
    let raw = Longitude::unrolled(Angle::degrees((-541).into()));
    for max_steps in 0..=2 {
        let mut ctx = Context::new(
            PredicatePolicy::STRICT,
            Limits {
                max_steps,
                ..Limits::default()
            },
        );
        let result = raw.wrap_signed(&mut ctx);
        if max_steps < 2 {
            assert!(matches!(
                result,
                Err(Error::ResourceExhausted("work checkpoints"))
            ));
        } else {
            let wrapped = result.unwrap();
            assert_eq!(wrapped.angle().as_degrees(), Real::from(179));
            assert!(wrapped.receipt().is_none());
        }
        ctx.cancellation_signal()
            .store(true, std::sync::atomic::Ordering::Relaxed);
        assert!(matches!(raw.wrap_signed(&mut ctx), Err(Error::Cancelled)));
        assert_eq!(ctx.steps_used(), max_steps);
        assert_eq!(raw.angle().as_degrees(), Real::from(-541));
    }
}
