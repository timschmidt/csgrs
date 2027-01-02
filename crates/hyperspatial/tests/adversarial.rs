//! Acceptance of inherited evidence, cooperative limits and exact local-frame geometry.

/// Exact fixture constructors and strict scalar assertions.
mod common;
use common::*;
use hyperlattice::{Point3, Vector3};
use hyperspatial::*;
use proptest::prelude::*;
use std::{
    collections::BTreeSet,
    sync::{Arc, atomic::Ordering},
};

/// A strict consumer of the extracted longitude must inherit the inverse input,
/// even with an independently authored latitude and ingress record.
#[test]
fn extracted_inverse_longitudes_retain_their_source() {
    let mut ctx = context();
    let sphere = Arc::new(Ellipsoid::sphere(Length::metres(1.into()), &mut ctx).unwrap());
    let source = InputProvenance::new("survey", InputAccuracy::Qualified("observed".into()));
    let parameters = MercatorParameters::greenwich(LongitudePolicy::Unrolled);
    let spherical =
        SphericalMercator::new(sphere.clone(), reference(), parameters.clone(), &mut ctx).unwrap();
    let prolate = Arc::new(
        Ellipsoid::from_axes(Length::metres(1.into()), Length::metres(2.into()), &mut ctx).unwrap(),
    );
    let ellipsoidal = EllipsoidalMercator::new(prolate, reference(), parameters, &mut ctx).unwrap();
    let transverse = SphericalTransverseMercator::new(
        Length::metres(1.into()),
        reference(),
        TransverseMercatorParameters::greenwich(TransverseLongitudePolicy::RejectOutsideChart),
        &mut ctx,
    )
    .unwrap();
    let xy = Point3::new(1.into(), 0.into(), 0.into());
    let spherical_point = spherical
        .position(xy.clone(), source.clone(), &mut ctx)
        .unwrap();
    let ellipsoidal_point = ellipsoidal
        .position(xy.clone(), source.clone(), &mut ctx)
        .unwrap();
    let equator = EcefPosition::new(xy, reference(), source.clone(), &mut ctx).unwrap();
    let pole = EcefPosition::new(
        Point3::new(0.into(), 0.into(), 2.into()),
        reference(),
        source.clone(),
        &mut ctx,
    )
    .unwrap();
    let chart_pole = transverse
        .position(
            Point3::new(
                0.into(),
                Angle::degrees(90.into()).as_radians().clone(),
                0.into(),
            ),
            source.clone(),
            &mut ctx,
        )
        .unwrap();
    let meridian = PoleMeridian::Use(Longitude::unrolled(Angle::radians(2.into())));
    for (inverse, radians) in [
        (spherical.unproject(&spherical_point, &mut ctx).unwrap(), 1),
        (
            ellipsoidal.unproject(&ellipsoidal_point, &mut ctx).unwrap(),
            1,
        ),
        (
            equator
                .to_geodetic_closest(sphere.clone(), PoleMeridian::Reject, &mut ctx)
                .unwrap(),
            0,
        ),
        (
            pole.to_geodetic_closest(sphere.clone(), meridian.clone(), &mut ctx)
                .unwrap(),
            2,
        ),
        (
            transverse
                .unproject(&chart_pole, meridian, &mut ctx)
                .unwrap(),
            2,
        ),
    ] {
        let longitude = inverse.longitude().clone();
        equal(longitude.angle().as_radians(), &Real::from(radians));
        let fresh = GeodeticPosition::new(
            Latitude::new(Angle::radians(0.into()), &mut ctx).unwrap(),
            longitude,
            Length::metres(0.into()),
            sphere.clone(),
            reference(),
            input(),
            &mut ctx,
        )
        .unwrap()
        .to_ecef(&mut ctx)
        .unwrap();
        let found = fresh
            .receipt()
            .ancestry()
            .any(|node| node.input() == Some(&source));
        assert!(
            found,
            "lost the source of {}",
            inverse.receipt().operation()
        );
    }
}

#[test]
/// Distinguish an unresolved pole bound under strict policy from approximate admission and trace its original input through a local round trip.
fn approximate_domain_evidence_is_sticky_through_strict_transformations() {
    let half_pi = (Real::pi() / Real::from(2)).unwrap();
    let angle = Angle::radians(half_pi + unresolved_zero());
    let mut strict = context();
    assert!(matches!(
        Latitude::new(angle.clone(), &mut strict),
        Err(Error::Unknown { .. })
    ));
    let mut approximate = Context::new(PredicatePolicy::APPROXIMATE_512, Limits::default());
    let latitude = Latitude::new(angle, &mut approximate).unwrap();
    assert_eq!(latitude.receipt().certainty(), Certainty::Approximate);
    let ellipsoid = Arc::new(Ellipsoid::sphere(Length::metres(1.into()), &mut strict).unwrap());
    let source = GeodeticPosition::new(
        latitude,
        Longitude::unrolled(Angle::degrees(0.into())),
        Length::metres(0.into()),
        ellipsoid,
        reference(),
        InputProvenance::new("uncertain observation", InputAccuracy::Unspecified),
        &mut strict,
    )
    .unwrap();
    let ecef = source.to_ecef(&mut strict).unwrap();
    assert_eq!(ecef.receipt().certainty(), Certainty::Approximate);
    let frame = LocalFrame::new(&source, LocalAxes::Enu, &mut strict).unwrap();
    let local = frame.to_local_position(&ecef, &mut strict).unwrap();
    let returned = frame.to_ecef_position(&local, &mut strict).unwrap();
    assert_eq!(returned.receipt().certainty(), Certainty::Approximate);
    let found = returned
        .receipt()
        .ancestry()
        .filter_map(Receipt::input)
        .any(|input| {
            input.source() == "uncertain observation"
                && input.accuracy() == &InputAccuracy::Unspecified
        });
    assert!(found);
}

#[test]
/// Cancel and retry forward conversion, then exhaust a two-checkpoint context while preserving the completed Cartesian point.
fn cancellation_and_small_budgets_fail_without_poisoning_results() {
    let mut ctx = context();
    let ellipsoid = Arc::new(Ellipsoid::wgs84(&mut ctx).unwrap());
    let source = position(0.into(), 0.into(), 0.into(), ellipsoid, &mut ctx);
    let retained = source.to_ecef(&mut ctx).unwrap();
    let flag = ctx.cancellation_signal();
    flag.store(true, Ordering::Relaxed);
    assert!(matches!(source.to_ecef(&mut ctx), Err(Error::Cancelled)));
    equal(&retained.coordinates().x, &r("6378137"));
    flag.store(false, Ordering::Relaxed);
    assert_eq!(
        source.to_ecef(&mut ctx).unwrap().coordinates(),
        retained.coordinates()
    );
    let mut limited = Context::new(
        PredicatePolicy::STRICT,
        Limits {
            max_steps: 2,
            ..Limits::default()
        },
    );
    assert_eq!(limited.policy(), PredicatePolicy::STRICT);
    assert_eq!(limited.steps_used(), 0);
    assert!(matches!(
        source.to_ecef(&mut limited),
        Err(Error::ResourceExhausted(_))
    ));
    assert_eq!(limited.steps_used(), limited.limits().max_steps);
    assert_eq!(
        source.to_ecef(&mut context()).unwrap().coordinates(),
        retained.coordinates()
    );
}

#[test]
/// Check error chaining for a negative square root and the distinct invalid-latitude diagnostic.
fn public_errors_retain_scalar_causes_and_domain_diagnostics() {
    use std::error::Error as _;
    let scalar = Real::from(-1).sqrt().unwrap_err();
    let wrapped = Error::from(scalar);
    assert!(wrapped.source().is_some());
    assert!(wrapped.to_string().contains("Scalar"));
    let invalid = Latitude::new(Angle::degrees(91.into()), &mut context()).unwrap_err();
    assert!(invalid.source().is_none());
    assert!(invalid.to_string().contains("latitude"));
}

#[test]
/// Check empty and complete batches and the separate length and checkpoint refusals.
fn atomic_batches_cover_empty_length_limit_and_mid_batch_exhaustion() {
    let mut ctx = context();
    let ellipsoid = Arc::new(Ellipsoid::wgs84(&mut ctx).unwrap());
    let source = position(0.into(), 0.into(), 0.into(), ellipsoid, &mut ctx);
    assert!(geodetic_to_ecef_batch(&[], &mut ctx).unwrap().is_empty());
    let sources = [source.clone(), source];
    let output = geodetic_to_ecef_batch(&sources, &mut ctx).unwrap();
    assert_eq!(output.len(), 2);
    let mut length_limited = Context::new(
        PredicatePolicy::STRICT,
        Limits {
            max_batch_len: 1,
            ..Limits::default()
        },
    );
    assert!(matches!(
        geodetic_to_ecef_batch(&sources, &mut length_limited),
        Err(Error::ResourceExhausted("batch length"))
    ));
    let mut work_limited = Context::new(
        PredicatePolicy::STRICT,
        Limits {
            max_steps: 5,
            ..Limits::default()
        },
    );
    assert!(matches!(
        geodetic_to_ecef_batch(&sources, &mut work_limited),
        Err(Error::ResourceExhausted("work checkpoints"))
    ));
    assert_eq!(
        geodetic_to_ecef_batch(&sources, &mut context())
            .unwrap()
            .len(),
        2
    );
}

#[test]
/// Round-trip an exact point until the depth cap refuses another operation, then reuse its original input.
fn repeated_composition_preserves_values_and_bounds_evidence_depth() {
    let mut ctx = context();
    let ellipsoid = Arc::new(Ellipsoid::sphere(Length::metres(10.into()), &mut ctx).unwrap());
    let source = position(0.into(), 0.into(), 0.into(), ellipsoid, &mut ctx);
    let frame = LocalFrame::new(&source, LocalAxes::Enu, &mut ctx).unwrap();
    let original = EcefPosition::new(
        Point3::new(11.into(), 2.into(), 3.into()),
        reference(),
        input(),
        &mut ctx,
    )
    .unwrap();
    let mut current = original.clone();
    let mut limited = Context::new(
        PredicatePolicy::STRICT,
        Limits {
            max_receipt_depth: 20,
            ..Limits::default()
        },
    );
    let mut exhausted = false;
    for _ in 0..20 {
        let result = frame
            .to_local_position(&current, &mut limited)
            .and_then(|local| frame.to_ecef_position(&local, &mut limited));
        match result {
            Ok(next) => {
                assert_eq!(next.coordinates(), original.coordinates());
                current = next;
            }
            Err(Error::ResourceExhausted("evidence depth")) => {
                exhausted = true;
                break;
            }
            other => panic!("unexpected composition outcome: {other:?}"),
        }
    }
    assert!(exhausted);
    assert!(frame.to_local_position(&original, &mut context()).is_ok());
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]
    #[test]
    /// On small spheroids and discrete angles, certify surface membership, orthonormal rows, zero origin displacement and retained operation names.
    fn generated_ellipsoid_surface_and_basis_invariants(a in 1i32..100, b in 1i32..100, latitude in -3i32..4, longitude in -4i32..5) {
        let mut ctx = context();
        let ellipsoid = Arc::new(Ellipsoid::from_axes(Length::metres(a.into()), Length::metres(b.into()), &mut ctx).unwrap());
        let source = position((latitude * 30).into(), (longitude * 45).into(), 0.into(), ellipsoid, &mut ctx);
        let point = source.to_ecef(&mut ctx).unwrap();
        let p = point.coordinates();
        let surface = ((&p.x * &p.x + &p.y * &p.y) / Real::from(a*a)).unwrap() + ((&p.z * &p.z) / Real::from(b*b)).unwrap();
        equal(&surface, &Real::one());
        let frame = LocalFrame::new(&source, LocalAxes::Enu, &mut ctx).unwrap();
        let basis = frame.rotation();
        for i in 0..3 {
            for j in 0..3 {
                let dot = Vector3::new(basis[i].clone()).dot(&Vector3::new(basis[j].clone()));
                equal(&dot, &Real::from(i32::from(i == j)));
            }
        }
        let local = frame.to_local_position(&point, &mut ctx).unwrap();
        equal(&local.coordinates().x, &Real::zero());
        equal(&local.coordinates().y, &Real::zero());
        equal(&local.coordinates().z, &Real::zero());
        let operations: BTreeSet<_> = local.receipt().ancestry().map(Receipt::operation).collect();
        prop_assert!(operations.contains("ellipsoid definition"));
        prop_assert!(operations.contains("latitude domain"));
    }
}

/// A longitude recovered outside the signed strip carries the survey receipt
/// even after wrapping, repeated wrapping and independent geodetic ingress.
#[test]
fn wrapping_inverse_longitude_keeps_the_observation() {
    let survey = InputProvenance::new("survey", InputAccuracy::Qualified("observed".into()));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut ctx = Context::new(policy, Limits::default());
        let sphere = Arc::new(Ellipsoid::sphere(Length::metres(1.into()), &mut ctx).unwrap());
        let chart = SphericalMercator::new(
            sphere.clone(),
            reference(),
            MercatorParameters::greenwich(LongitudePolicy::Unrolled),
            &mut ctx,
        )
        .unwrap();
        let point = chart
            .position(
                Point3::new(Real::from(3) * Real::pi(), 0.into(), 0.into()),
                survey.clone(),
                &mut ctx,
            )
            .unwrap();
        let inverse = chart.unproject(&point, &mut ctx).unwrap();
        let longitude = inverse.longitude();
        equal(&longitude.angle().as_degrees(), &Real::from(540));
        let wrapped = longitude.wrap_signed(&mut ctx).unwrap();
        let again = wrapped.wrap_signed(&mut ctx).unwrap();
        for meridian in [wrapped, again] {
            assert!(meridian.is_wrapped());
            equal(&meridian.angle().as_degrees(), &Real::from(-180));
            let independent = GeodeticPosition::new(
                Latitude::new(Angle::degrees(0.into()), &mut ctx).unwrap(),
                meridian,
                Length::metres(0.into()),
                sphere.clone(),
                reference(),
                input(),
                &mut ctx,
            )
            .unwrap();
            let selected = UtmSelection::select(&independent, &mut ctx).unwrap();
            assert_eq!(selected.zone().number(), 1);
            assert_eq!(
                selected
                    .receipt()
                    .ancestry()
                    .filter(|node| node.input() == Some(&survey))
                    .count(),
                1
            );
        }
    }
}

/// A transverse inverse at the chart centre proves zero relative longitude.
/// Reuse that proof at zero turns, but reject a wrapped point a full turn
/// away from a chart whose origin is explicitly unrolled.
#[test]
fn wrapping_preserves_only_applicable_transverse_relations() {
    let mut ctx = context();
    for degrees in [0, 360] {
        let mut parameters =
            TransverseMercatorParameters::greenwich(TransverseLongitudePolicy::RejectOutsideChart);
        parameters.central_meridian = Longitude::unrolled(Angle::degrees(degrees.into()));
        let chart = SphericalTransverseMercator::new(
            Length::metres(1.into()),
            reference(),
            parameters,
            &mut ctx,
        )
        .unwrap();
        let point = chart
            .position(Point3::new(0.into(), 0.into(), 0.into()), input(), &mut ctx)
            .unwrap();
        let inverse = chart
            .unproject(&point, PoleMeridian::Reject, &mut ctx)
            .unwrap();
        let wrapped = inverse.longitude().wrap_signed(&mut ctx).unwrap();
        equal(wrapped.angle().as_radians(), &Real::zero());
        assert!(wrapped.receipt().is_some());
        let fresh = GeodeticPosition::new(
            inverse.latitude().clone(),
            wrapped,
            Length::metres(0.into()),
            chart.ellipsoid().clone(),
            reference(),
            input(),
            &mut ctx,
        )
        .unwrap();
        let result = chart.project(&fresh, &mut ctx);
        if degrees == 0 {
            let restored = result.unwrap();
            assert_eq!(restored.coordinates(), point.coordinates());
            assert!(
                !restored
                    .receipt()
                    .decisions()
                    .iter()
                    .any(|d| d.claim() == "transverse longitude domain")
            );
        } else {
            assert!(matches!(
                result,
                Err(Error::InvalidInput("outside transverse Mercator chart"))
            ));
        }
    }
}

/// At a mathematically exact but unproved half-turn, neither policy may
/// estimate which turn to remove. Keep the scalar exhaustion category.
#[test]
fn signed_wrap_never_estimates_the_turn_count() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let mut ctx = Context::new(policy, Limits::default());
        let raw = Longitude::unrolled(Angle::radians(Real::pi() + unresolved_zero()));
        assert!(matches!(
            raw.wrap_signed(&mut ctx),
            Err(Error::Scalar(hyperreal::Problem::Exhausted))
        ));
    }
}
