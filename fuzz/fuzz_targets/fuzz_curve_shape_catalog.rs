//! Exercise the curve constructor catalog and its finite and mesh consumers.
//! The first byte selects one of 31 cases modulo 31 and the downstream
//! policy by parity. Tags 17–21, 27 and 28 use it for construction
//! and require a certified receipt in strict mode. Adding 31 switches
//! policy while preserving the tag.
//! Cyclic input supplies dimensions, controls and discrete shape parameters.
//! Some cases deliberately pass invalid parameters through to the constructor.
//!
//! A rejected profile ends the case. For a region, try finite profiles,
//! surface triangulation and, for nonempty input, unit extrusion independently.
//! Tag 27 checks rejection of an open cubic before closing its control
//! net and checking any available integral. Tag 28 checks the degree of
//! an admitted spline and the coordinates of a successful projection.
//! Check local mesh receipts separately from analytic fidelity.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

#[path = "support/curve_profiles.rs"]
/// Inspect material and hole coordinates on successful finite export.
mod curve_profiles;

use csgrs_fuzz::input::{at_least_tolerance, decode_real, real};
use curve_profiles::assert_curve_finite;

use csgrs::{GeometryContext, curve};
use hypercurve::{FiniteProjectionOptions, Point2};
use hyperlattice::Real;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    if bytes.len() < 4 {
        return;
    }

    let decode = |idx: &mut usize| decode_real(bytes, idx, 1000.0);
    let mut idx = 0usize;
    let context = if bytes[0] & 1 == 0 {
        GeometryContext::STRICT
    } else {
        GeometryContext::APPROXIMATE_512
    };
    let tag = bytes[idx] % 31;
    idx += 1;
    let a = decode(&mut idx);
    let b = decode(&mut idx);
    let c = decode(&mut idx);
    let segments = (bytes[idx % bytes.len()] as usize % 32) + 1;
    idx += 1;
    let teeth = (bytes[idx % bytes.len()] as usize % 24) + 1;
    let reuleaux_sides = ((bytes[(idx + 1) % bytes.len()] as usize % 7) * 2) + 3;
    let reuleaux_segments = if bytes[idx % bytes.len()] & 1 == 0 {
        reuleaux_sides * 4
    } else {
        segments.max(6)
    };
    let positive_a = at_least_tolerance(a.abs());
    let positive_b = at_least_tolerance(b.abs());
    let exponent_a = Real::from((bytes[idx % bytes.len()] % 9) as i8 - 4);
    let exponent_b = Real::from((bytes[(idx + 1) % bytes.len()] % 9) as i8 - 4);
    let curve_control = [
        [Real::zero(), Real::zero()],
        [a.clone(), b.clone()],
        [c.clone(), a.clone()],
        [Real::one(), Real::zero()],
    ];
    let native_points = [
        Point2::new(Real::zero(), Real::zero()),
        Point2::new(a.clone(), b.clone()),
        Point2::new(c.clone(), positive_a.clone()),
    ];

    let region = match tag {
        0 => {
            let Ok(region) = curve::rectangle(a, b) else {
                return;
            };
            region
        },
        1 => {
            let Ok(region) = curve::square(a) else {
                return;
            };
            region
        },
        2 => {
            let Ok(region) = curve::circle(a, segments) else {
                return;
            };
            region
        },
        3 => {
            let Ok(region) = curve::right_triangle(a, b) else {
                return;
            };
            region
        },
        4 => {
            let Ok(region) = curve::ellipse(a, b, segments) else {
                return;
            };
            region
        },
        5 => {
            let Ok(region) = curve::regular_ngon(segments, a) else {
                return;
            };
            region
        },
        6 => match curve::arrow(a, b, c, positive_b) {
            Ok(region) => region,
            Err(_) => return,
        },
        7 => match curve::trapezoid(a, b, c, real(0.25)) {
            Ok(region) => region,
            Err(_) => return,
        },
        8 => match curve::star(segments, a, b) {
            Ok(region) => region,
            Err(_) => return,
        },
        9 => {
            let Ok(region) = curve::rounded_rectangle(a, b, c, segments) else {
                return;
            };
            region
        },
        10 => match curve::squircle(a, b, segments) {
            Ok(region) => region,
            Err(_) => return,
        },
        11 => {
            let Ok(outcome) = curve::keyhole(a, b, c, segments, context) else {
                return;
            };
            outcome.into_value()
        },
        12 => {
            let Ok(outcome) = curve::reuleaux(reuleaux_sides, a, reuleaux_segments, context)
            else {
                return;
            };
            outcome.into_value()
        },
        13 => {
            let Ok(outcome) = curve::ring(a, b, segments, context) else {
                return;
            };
            outcome.into_value()
        },
        14 => match curve::pie_slice(a, b, c, segments) {
            Ok(region) => region,
            Err(_) => return,
        },
        15 => match curve::heart(a, b, segments) {
            Ok(region) => region,
            Err(_) => return,
        },
        16 => {
            let Ok(outcome) = curve::crescent(positive_a, positive_b, c, segments, context)
            else {
                return;
            };
            outcome.into_value()
        },
        17..=21 => {
            let result = match tag {
                17 => curve::airfoil_naca4(
                    a,
                    b,
                    real(12.0),
                    positive_a,
                    segments.max(2),
                    context,
                ),
                18 => curve::involute_gear(
                    a,
                    teeth,
                    b.clone(),
                    c,
                    real(0.01) * b,
                    segments.clamp(2, 6),
                    context,
                ),
                19 => curve::cycloidal_gear(
                    a,
                    teeth,
                    positive_b,
                    b,
                    segments.clamp(2, 6),
                    context,
                ),
                20 => curve::involute_rack(a, teeth, b, c.clone(), real(0.01) * c, context),
                _ => curve::cycloidal_rack(a, teeth, c, segments.clamp(4, 8), context),
            };
            let Ok(outcome) = result else { return };
            if context == GeometryContext::STRICT {
                assert_eq!(outcome.certainty, csgrs::GeometryCertainty::Certified);
            }
            outcome.value
        },
        22 => {
            if bytes[idx % bytes.len()] & 1 == 0 {
                match curve::teardrop(a, b, segments) {
                    Ok(region) => region,
                    Err(_) => return,
                }
            } else {
                match curve::teardrop(
                    positive_a.clone(),
                    positive_a + positive_b,
                    segments.max(2),
                ) {
                    Ok(region) => region,
                    Err(_) => return,
                }
            }
        },
        23 => {
            if bytes[idx % bytes.len()] & 1 == 0 {
                match curve::egg(a, b, segments) {
                    Ok(region) => region,
                    Err(_) => return,
                }
            } else {
                match curve::egg(positive_a, positive_b, segments.max(3)) {
                    Ok(region) => region,
                    Err(_) => return,
                }
            }
        },
        24 => {
            let Ok(outcome) = curve::circle_with_keyway(a, segments, b, c, context) else {
                return;
            };
            outcome.into_value()
        },
        25 => {
            let Ok(outcome) = curve::circle_with_flat(a, segments, b, context) else {
                return;
            };
            outcome.into_value()
        },
        26 => {
            let Ok(outcome) = curve::circle_with_two_flats(a, segments, b, context) else {
                return;
            };
            outcome.into_value()
        },
        27 => {
            // Endpoints (0,0) and (1,0) cannot close for any input.
            assert!(curve::bezier_region(&curve_control, context).is_err());
            let mut closed = curve_control;
            closed[3] = closed[0].clone();
            let Ok(outcome) = curve::bezier_region(&closed, context) else {
                return;
            };
            if context == GeometryContext::STRICT {
                assert_eq!(outcome.certainty, csgrs::GeometryCertainty::Certified);
            }
            // C(t) = 3t(1-t)((1-t)P + tQ) is a linear image of a simple
            // loop. Its Green integral is 3 det(P,Q)/20. A rank drop
            // leaves no regularized material.
            let determinant = &a * &a - &b * &c;
            assert_eq!(outcome.value.is_empty(), determinant == Real::zero());
            if let Ok(Some(area)) = outcome.value.signed_area() {
                assert_eq!(area.abs() * Real::from(20), determinant.abs() * Real::from(3));
            }
            outcome.value
        },
        28 => {
            let degree = bytes[idx % bytes.len()] as usize % 5;
            if let Ok(path) = curve::bspline_path(&curve_control, degree, context) {
                if context == GeometryContext::STRICT {
                    assert_eq!(path.certainty, csgrs::GeometryCertainty::Certified);
                }
                assert!((1..curve_control.len()).contains(&degree));
                let Some(hypercurve::CurveGeometry2::PolynomialBSpline(spline)) =
                    path.value.curves()[0].geometry()
                else {
                    panic!("expected a retained B-spline");
                };
                assert_eq!(spline.degree(), degree);
                let options =
                    FiniteProjectionOptions::try_new(1.0e-3).expect("positive tolerance");
                if let Ok(polyline) = path.value.project_to_finite_polyline(&options) {
                    for point in polyline.points() {
                        assert!(point[0].is_finite());
                        assert!(point[1].is_finite());
                    }
                }
            }
            return;
        },
        29 => match curve::supershape(
            positive_a,
            positive_b,
            c,
            real(2.0),
            exponent_a,
            exponent_b,
            segments,
        ) {
            Ok(region) => region,
            Err(_) => return,
        },
        _ => {
            let Ok(region) = curve::polygon_points(&native_points) else {
                return;
            };
            region
        },
    };

    assert_curve_finite(&region, context);
    if let Ok(flat) = curve::try_triangulate(&region, context) {
        csgrs_fuzz::check_triangulation(flat, context);
    }
    if !region.is_empty()
        && let Ok(solid) = curve::try_extrude(&region, Real::one(), context)
    {
        csgrs_fuzz::validate_triangle_mesh(&csgrs_fuzz::checked_mesh(solid, context), true);
    }
});
