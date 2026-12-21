//! Half-open Mercator strips with a symbolic scale and a nonzero false easting.

/// Shared exact coordinates, hidden identities and policy helpers.
mod common;

/// Positive scalar recipes maintained by Hyperreal.
#[path = "../../hyperreal/tests/support/representations.rs"]
mod scalar_cases;

use common::*;
use hyperlattice::Point3;
use hyperspatial::*;
use std::{cmp::Ordering, sync::Arc};

/// Exercise both projection families on the same reference surface. The
/// equator gives zero northing independently of the latitude law.
#[test]
fn symbolic_seams_remain_exact_across_ingress_inverse_and_reprojection() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for strip in [
            LongitudePolicy::RejectOutsidePrincipal,
            LongitudePolicy::WrapSigned,
        ] {
            let mut ctx = Context::new(policy, Limits::default());
            let surface = Arc::new(Ellipsoid::wgs84(&mut ctx).unwrap());
            let mut parameters = MercatorParameters::greenwich(strip);
            parameters.scale = Real::pi() * Real::pi() * Real::e();
            parameters.false_easting = Length::metres(100.into());
            let half_width = Real::from(6_378_137) * &parameters.scale * Real::pi();
            let west = Real::from(100) - &half_width;
            let east = Real::from(100) + &half_width;
            let source = position(
                0.into(),
                (-180).into(),
                (-7).into(),
                surface.clone(),
                &mut ctx,
            );
            let spherical =
                SphericalMercator::new(surface.clone(), reference(), parameters.clone(), &mut ctx)
                    .unwrap();
            let ellipsoidal =
                EllipsoidalMercator::new(surface, reference(), parameters, &mut ctx).unwrap();

            /// The two prepared projection types share a longitude law but
            /// require distinct typed points and distinct latitude inverses.
            macro_rules! check_strip {
                ($chart:ident) => {{
                    let point = $chart.project(&source, &mut ctx).unwrap();
                    equal(&point.coordinates().x, &west);
                    let inverse = $chart.unproject(&point, &mut ctx).unwrap();
                    equal(inverse.longitude().angle().as_radians(), &(-Real::pi()));
                    assert_ne!(inverse.receipt().certainty(), Certainty::Approximate);

                    let raw = Point3::new(west.clone(), 0.into(), (-7).into());
                    let fresh = $chart
                        .position(
                            raw.clone(),
                            InputProvenance::new("west edge", InputAccuracy::Unspecified),
                            &mut ctx,
                        )
                        .unwrap();
                    let physical = fresh
                        .receipt()
                        .decisions()
                        .iter()
                        .find(|decision| decision.left() == &west)
                        .unwrap();
                    equal(physical.right(), &west);
                    assert_eq!(physical.outcome().value(), Some(Ordering::Equal));
                    assert_eq!(fresh.receipt().certainty(), Certainty::Exact);
                    let recovered = $chart.unproject(&fresh, &mut ctx).unwrap();
                    equal(recovered.longitude().angle().as_radians(), &(-Real::pi()));
                    equal(recovered.height().as_metres(), &Real::from(-7));
                    let replay = $chart.project(&recovered, &mut ctx).unwrap();
                    assert_eq!(replay.coordinates(), &raw);
                    assert!(replay.receipt().ancestry().any(|node| {
                        node.input().is_some_and(|q| {
                            q.source() == "west edge" && q.accuracy() == &InputAccuracy::Unspecified
                        })
                    }));
                    let cartesian = recovered.to_ecef(&mut ctx).unwrap();
                    equal(&cartesian.coordinates().x, &Real::from(-6_378_130));
                    equal(&cartesian.coordinates().y, &Real::zero());
                    equal(&cartesian.coordinates().z, &Real::zero());

                    let gap = r("1e-40");
                    for x in [east.clone(), &east + &gap, &west - &gap] {
                        assert!(matches!(
                            $chart.position(Point3::new(x, 0.into(), 0.into()), input(), &mut ctx,),
                            Err(Error::InvalidInput(_))
                        ));
                    }
                    for x in [&west + &gap, &east - &gap] {
                        let point = $chart
                            .position(Point3::new(x, 0.into(), 0.into()), input(), &mut ctx)
                            .unwrap();
                        assert_ne!(point.receipt().certainty(), Certainty::Approximate);
                    }
                }};
            }
            check_strip!(spherical);
            check_strip!(ellipsoidal);
        }
    }
}

/// An unresolved offset cannot justify returning the exact western endpoint.
/// The approximate policy retains the actual quotient and its qualification.
#[test]
fn uncertified_seam_keeps_the_quotient_and_requires_a_fresh_strict_check() {
    let mut strict = context();
    let chart = SphericalMercator::new(
        Arc::new(Ellipsoid::sphere(Length::metres(1.into()), &mut strict).unwrap()),
        reference(),
        MercatorParameters::greenwich(LongitudePolicy::RejectOutsidePrincipal),
        &mut strict,
    )
    .unwrap();
    let x = -Real::pi() + unresolved_zero();
    let coords = Point3::new(x.clone(), 0.into(), 0.into());
    assert!(matches!(
        chart.position(coords.clone(), input(), &mut strict),
        Err(Error::Unknown { .. })
    ));
    let mut approximate = Context::new(PredicatePolicy::APPROXIMATE_512, Limits::default());
    let point = chart.position(coords, input(), &mut approximate).unwrap();
    assert_eq!(point.receipt().certainty(), Certainty::Approximate);
    assert!(matches!(
        chart.unproject(&point, &mut strict),
        Err(Error::Unknown { .. })
    ));
    let inverse = chart.unproject(&point, &mut approximate).unwrap();
    assert_eq!(inverse.longitude().angle().as_radians(), &x);
    assert_ne!(inverse.longitude().angle().as_radians(), &(-Real::pi()));
    assert_eq!(inverse.receipt().certainty(), Certainty::Approximate);
}

/// Every built-in scalar recipe can serve as a positive symbolic scale.
/// Fresh easting ingress has no forward source from which to replay a seam.
#[test]
fn physical_strip_limits_survive_the_scalar_representation_corpus() {
    let mut ctx = context();
    let radius = Real::from(3).sqrt().unwrap();
    let surface = Arc::new(Ellipsoid::sphere(Length::metres(radius.clone()), &mut ctx).unwrap());
    for case in scalar_cases::optimized_certificate_representatives() {
        assert_eq!(
            case.value.detailed_facts().symbolic.kind,
            case.public_kind,
            "{}",
            case.certificate
        );
        let mut p = MercatorParameters::greenwich(LongitudePolicy::WrapSigned);
        p.scale = case.value.abs();
        p.false_easting = Length::metres(100.into());
        let width = &radius * &p.scale * Real::pi();
        let chart = SphericalMercator::new(surface.clone(), reference(), p, &mut ctx).unwrap();
        let west = Point3::new(Real::from(100) - &width, 0.into(), 0.into());
        let east = Point3::new(Real::from(100) + &width, 0.into(), 0.into());
        let fresh = chart.position(west, input(), &mut ctx).unwrap();
        let inverse = chart.unproject(&fresh, &mut ctx).unwrap();
        equal(inverse.longitude().angle().as_radians(), &(-Real::pi()));
        assert!(
            matches!(
                chart.position(east, input(), &mut ctx),
                Err(Error::InvalidInput(_))
            ),
            "eastern endpoint accepted for {}",
            case.certificate
        );
    }
}

/// Stop on either side of the fallback predicate. No partial point escapes
/// the batch and the same source can be retried with a fresh context.
#[test]
fn physical_comparison_charges_work_and_preserves_atomic_retries() {
    let mut ctx = context();
    let mut p = MercatorParameters::greenwich(LongitudePolicy::RejectOutsidePrincipal);
    p.scale = Real::pi() * Real::pi() * Real::e();
    p.false_easting = Length::metres(100.into());
    let x = Real::from(100) - Real::from(6_378_137) * &p.scale * Real::pi();
    let chart = SphericalMercator::new(
        Arc::new(Ellipsoid::wgs84(&mut ctx).unwrap()),
        reference(),
        p,
        &mut ctx,
    )
    .unwrap();
    let coords = Point3::new(x, 0.into(), 0.into());
    for max_steps in [3, 4] {
        let mut limited = Context::new(
            PredicatePolicy::STRICT,
            Limits {
                max_steps,
                ..Limits::default()
            },
        );
        assert!(matches!(
            chart.position(coords.clone(), input(), &mut limited),
            Err(Error::ResourceExhausted("work checkpoints"))
        ));
        assert_eq!(limited.steps_used(), max_steps);
    }
    let point = chart.position(coords, input(), &mut ctx).unwrap();
    let points = [point.clone(), point];
    let mut measured = context();
    chart.unproject(&points[0], &mut measured).unwrap();
    // One batch entry, one successful inverse, then four checkpoints.
    let mut limited = Context::new(
        PredicatePolicy::STRICT,
        Limits {
            max_steps: 1 + measured.steps_used() + 4,
            ..Limits::default()
        },
    );
    assert!(matches!(
        chart.unproject_batch(&points, &mut limited),
        Err(Error::ResourceExhausted("work checkpoints"))
    ));
    let stop = ctx.cancellation_signal();
    stop.store(true, std::sync::atomic::Ordering::Relaxed);
    assert!(matches!(
        chart.unproject_batch(&points, &mut ctx),
        Err(Error::Cancelled)
    ));
    stop.store(false, std::sync::atomic::Ordering::Relaxed);
    let complete = chart.unproject_batch(&points, &mut ctx).unwrap();
    assert_eq!(complete.len(), 2);
    for restored in complete {
        equal(restored.longitude().angle().as_radians(), &(-Real::pi()));
    }
}
