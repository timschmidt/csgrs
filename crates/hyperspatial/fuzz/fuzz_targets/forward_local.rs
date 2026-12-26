//! Interpret six bytes as ellipsoid axes, surface angles, height/local axes
//! and repetition count. Verify the surface equation, inverse and independent
//! forward residuals, orthonormal frame and repeated normal displacements.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use std::{cmp::Ordering, sync::Arc};

use hyperlattice::Vector3;
use hyperlimit::{PredicateOutcome, compare_reals};
use hyperspatial::*;
use libfuzzer_sys::fuzz_target;

/// Require a decided strict equality for exact geometric identities.
fn equal(left: &Real, right: &Real) {
    assert!(matches!(
        compare_reals(left, right, PredicatePolicy::STRICT),
        PredicateOutcome::Decided {
            value: Ordering::Equal,
            ..
        }
    ));
}

/// Bound inverse and reconstructed coordinates by a strict absolute residual below 10⁻³⁰.
fn close(left: &Real, right: &Real) {
    let bound: Real = "0.000000000000000000000000000001".parse().unwrap();
    assert!(matches!(
        compare_reals(&(left - right).abs(), &bound, PredicatePolicy::STRICT),
        PredicateOutcome::Decided {
            value: Ordering::Less,
            ..
        }
    ));
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 6 {
        return;
    }
    let mut context = Context::new(PredicatePolicy::STRICT, Limits::default());
    let a = Real::from(i32::from(data[0] % 64) + 1);
    let b = Real::from(i32::from(data[1] % 64) + 1);
    let ellipsoid = Arc::new(
        Ellipsoid::from_axes(
            Length::metres(a.clone()),
            Length::metres(b.clone()),
            &mut context,
        )
        .unwrap(),
    );
    let latitude = [-90, -60, -45, -30, 0, 30, 45, 60, 90][usize::from(data[2]) % 9];
    let longitude = (i32::from(data[3] % 17) - 8) * 45;
    let source = GeodeticPosition::new(
        Latitude::new(Angle::degrees(latitude.into()), &mut context).unwrap(),
        Longitude::unrolled(Angle::degrees(longitude.into())),
        Length::metres(Real::zero()),
        ellipsoid,
        ReferenceFrame::fixed("fuzz:static").unwrap(),
        InputProvenance::new("bounded fuzz input", InputAccuracy::ExactModel),
        &mut context,
    )
    .unwrap();
    let ecef = source.to_ecef(&mut context).unwrap();
    let p = ecef.coordinates();
    let surface =
        ((&p.x * &p.x + &p.y * &p.y) / (&a * &a)).unwrap() + ((&p.z * &p.z) / (&b * &b)).unwrap();
    equal(&surface, &Real::one());
    let inverse = ecef
        .to_geodetic_closest(
            source.ellipsoid().clone(),
            PoleMeridian::Use(source.longitude().clone()),
            &mut context,
        )
        .unwrap();
    close(
        inverse.latitude().angle().as_radians(),
        source.latitude().angle().as_radians(),
    );
    close(inverse.height().as_metres(), &Real::zero());
    let evaluated = GeodeticPosition::new(
        inverse.latitude().clone(),
        inverse.longitude().clone(),
        inverse.height().clone(),
        inverse.ellipsoid().clone(),
        inverse.reference().clone(),
        InputProvenance::new("independent forward evaluation", InputAccuracy::ExactModel),
        &mut context,
    )
    .unwrap()
    .to_ecef(&mut context)
    .unwrap();
    close(&evaluated.coordinates().x, &p.x);
    close(&evaluated.coordinates().y, &p.y);
    close(&evaluated.coordinates().z, &p.z);
    let axes = if data[4] & 1 == 0 {
        LocalAxes::Enu
    } else {
        LocalAxes::Ned
    };
    let frame = LocalFrame::new(&source, axes, &mut context).unwrap();
    for i in 0..3 {
        for j in 0..3 {
            let dot = Vector3::new(frame.rotation()[i].clone())
                .dot(&Vector3::new(frame.rotation()[j].clone()));
            equal(&dot, &Real::from(i32::from(i == j)));
        }
    }
    let height = Real::from(i32::from(data[4]) - 128);
    let elevated = GeodeticPosition::new(
        source.latitude().clone(),
        source.longitude().clone(),
        Length::metres(height.clone()),
        source.ellipsoid().clone(),
        source.reference().clone(),
        InputProvenance::new("normal displacement", InputAccuracy::ExactModel),
        &mut context,
    )
    .unwrap()
    .to_ecef(&mut context)
    .unwrap();
    let expected_vertical = if axes == LocalAxes::Enu {
        height
    } else {
        -height
    };
    let mut current = elevated.clone();
    for _ in 0..=data[5] % 4 {
        let local = frame.to_local_position(&current, &mut context).unwrap();
        equal(&local.coordinates().x, &Real::zero());
        equal(&local.coordinates().y, &Real::zero());
        equal(&local.coordinates().z, &expected_vertical);
        current = frame.to_ecef_position(&local, &mut context).unwrap();
        assert_ne!(current.receipt().certainty(), Certainty::Approximate);
    }
    equal(&current.coordinates().x, &elevated.coordinates().x);
    equal(&current.coordinates().y, &elevated.coordinates().y);
    equal(&current.coordinates().z, &elevated.coordinates().z);
});
