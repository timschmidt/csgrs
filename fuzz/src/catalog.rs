//! Finite and native shape fixtures for the curve catalog driver.
//! The cubic case checks the analytic determinant independently of
//! area integration. The spline case checks exact retained controls
//! and clamped knots before any optional projection.

use crate::input::{at_least_tolerance, decode_real, real};

use csgrs::{GeometryContext, curve};
use hypercurve::{FiniteProjectionOptions, Point2};
use hyperlattice::Real;
use hypermesh::TriangleMesh;

/// Evidence returned after the catalog checks a solid or a spline.
pub enum CatalogCheck {
    /// Unit extrusion of a region, including canonical empty output.
    Extruded(
        /// Native mesh available for further modeling checks.
        TriangleMesh,
    ),
    /// The path constructor returned the expected spline or typed error.
    Spline {
        /// Degree selected by the byte after the segment count.
        degree: usize,
        /// True only when the certified path retained its defining data.
        accepted: bool,
    },
}

/// Decode a constructor and its consumers from at least four bytes.
/// The first byte modulo 31 selects the shape. Its low bit permits
/// approximation. Three cyclic signed words provide the main dimensions
/// in ±1,000, followed by segment, tooth and exponent selectors. Return
/// `None` for short inputs, rejected regions and failed extrusions.
/// Report the checked degree even for an expected spline rejection.
pub fn check_catalog(bytes: &[u8]) -> Option<CatalogCheck> {
    if bytes.len() < 4 {
        return None;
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

    let result = match tag {
        0 => curve::rectangle(a, b, context),
        1 => curve::square(a, context),
        2 => curve::circle(a, segments, context),
        3 => curve::right_triangle(a, b, context),
        4 => curve::ellipse(a, b, segments, context),
        5 => curve::regular_ngon(segments, a, context),
        6 => curve::arrow(a, b, c, positive_b, context),
        7 => curve::trapezoid(a, b, c, real(0.25), context),
        8 => curve::star(segments, a, b, context),
        9 => curve::rounded_rectangle(a, b, c, segments, context),
        10 => curve::squircle(a, b, segments, context),
        11 => curve::keyhole(a, b, c, segments, context),
        12 => curve::reuleaux(reuleaux_sides, a, reuleaux_segments, context),
        13 => curve::ring(a, b, segments, context),
        14 => curve::pie_slice(a, b, c, segments, context),
        15 => curve::heart(a, b, segments, context),
        16 => curve::crescent(positive_a, positive_b, c, segments, context),
        17 => curve::airfoil_naca4(a, b, real(12.0), positive_a, segments.max(2), context),
        18 => curve::involute_gear(
            a,
            teeth,
            b.clone(),
            c,
            real(0.01) * b,
            segments.clamp(2, 6),
            context,
        ),
        19 => curve::cycloidal_gear(a, teeth, positive_b, b, segments.clamp(2, 6), context),
        20 => curve::involute_rack(a, teeth, b, c.clone(), real(0.01) * c, context),
        21 => curve::cycloidal_rack(a, teeth, c, segments.clamp(4, 8), context),
        22 if bytes[idx % bytes.len()] & 1 == 0 => curve::teardrop(a, b, segments, context),
        22 => curve::teardrop(
            positive_a.clone(),
            positive_a + positive_b,
            segments.max(2),
            context,
        ),
        23 if bytes[idx % bytes.len()] & 1 == 0 => curve::egg(a, b, segments, context),
        23 => curve::egg(positive_a, positive_b, segments.max(3), context),
        24 => curve::circle_with_keyway(a, segments, b, c, context),
        25 => curve::circle_with_flat(a, segments, b, context),
        26 => curve::circle_with_two_flats(a, segments, b, context),
        27 => {
            // Endpoints (0,0) and (1,0) cannot close for any input.
            assert_eq!(
                curve::bezier_region(&curve_control, context).unwrap_err(),
                csgrs::Error::InvalidArguments
            );
            let mut closed = curve_control;
            closed[3] = closed[0].clone();
            let Ok(outcome) = curve::bezier_region(&closed, context) else {
                return None;
            };
            // C(t) = 3t(1-t)((1-t)P + tQ) is a linear image of a simple
            // loop. Its Green integral is 3 det(P,Q)/20. A rank drop
            // leaves no regularized material.
            let determinant = &a * &a - &b * &c;
            assert_eq!(outcome.value.is_empty(), determinant == Real::zero());
            if let Ok(Some(area)) = outcome.value.signed_area() {
                assert_eq!(area.abs() * Real::from(20), determinant.abs() * Real::from(3));
            }
            Ok(outcome)
        },
        28 => {
            let degree = bytes[idx % bytes.len()] as usize % 5;
            let result = curve::bspline_path(&curve_control, degree, context);
            let knots: &[i32] = match degree {
                0 => {
                    assert!(matches!(
                        result,
                        Err(csgrs::Error::ExactCurve(
                            hypercurve::ExactCurveError::Invalid {
                                cause: hypercurve::CurveError::InvalidBSpline,
                                ..
                            }
                        ))
                    ));
                    return Some(CatalogCheck::Spline {
                        degree,
                        accepted: false,
                    });
                },
                1 => &[0, 0, 1, 2, 3, 3],
                2 => &[0, 0, 0, 1, 2, 2, 2],
                3 => &[0, 0, 0, 0, 1, 1, 1, 1],
                _ => {
                    assert_eq!(result.unwrap_err(), csgrs::Error::InvalidArguments);
                    return Some(CatalogCheck::Spline {
                        degree,
                        accepted: false,
                    });
                },
            };
            let path = result.expect("valid degree").require_certified().unwrap();
            assert_eq!(path.curves().len(), 1);
            let Some(hypercurve::CurveGeometry2::PolynomialBSpline(spline)) =
                path.curves()[0].geometry()
            else {
                panic!("expected a retained B-spline");
            };
            assert_eq!(spline.degree(), degree);
            assert_eq!(
                spline.control_points(),
                &curve_control.map(|[x, y]| Point2::new(x, y))
            );
            assert!(
                spline
                    .knots()
                    .iter()
                    .cloned()
                    .eq(knots.iter().copied().map(Real::from))
            );
            let options =
                FiniteProjectionOptions::try_new(1.0e-3).expect("positive tolerance");
            if let Ok(polyline) = path.project_to_finite_polyline(&options) {
                for point in polyline.points() {
                    assert!(point[0].is_finite());
                    assert!(point[1].is_finite());
                }
            }
            return Some(CatalogCheck::Spline {
                degree,
                accepted: true,
            });
        },
        29 => curve::supershape(
            positive_a,
            positive_b,
            c,
            real(2.0),
            exponent_a,
            exponent_b,
            segments,
            context,
        ),
        _ => curve::polygon_points(&native_points, context),
    };
    crate::profile::check_region(result.ok()?, &csgrs::Csg::new(context))
        .map(CatalogCheck::Extruded)
}

/// Replay the original seventeen-byte inputs. Width zero used to stop
/// before the extrusion. Width one and the same height must produce
/// a closed unit extrusion with positive signed volume under both policies.
#[test]
fn catalog_keeps_collapsed_rectangles() {
    for tag in [0, 31] {
        let mut input = [0; 17];
        input[0] = tag;
        input[9..].copy_from_slice(&2_000_000_000_000_i64.to_le_bytes());
        let Some(CatalogCheck::Extruded(empty)) = check_catalog(&input) else {
            panic!("zero width is a valid empty set");
        };
        assert!(empty.positions.is_empty() && empty.triangles.is_empty());
        input[1..9].copy_from_slice(&1_000_000_000_000_i64.to_le_bytes());
        let Some(CatalogCheck::Extruded(prism)) = check_catalog(&input) else {
            panic!("positive rectangle");
        };
        crate::downstream_workloads::assert_exact_profile(&prism, "catalog rectangle");
        assert_eq!(
            crate::downstream_workloads::six_volume(&prism),
            Real::from(12)
        );
    }
}

/// Four controls with repeated interior points leave three valid
/// degrees. Each run checks the native knots or the precise rejection
/// before this path-only tag returns without a solid.
#[test]
fn catalog_spline_degree_boundaries() {
    for tag in [28, 59] {
        let mut input = [0; 27];
        input[0] = tag;
        for degree in 0..=4 {
            input[26] = degree;
            let Some(CatalogCheck::Spline {
                degree: decoded,
                accepted,
            }) = check_catalog(&input)
            else {
                panic!("expected a spline check");
            };
            assert_eq!(decoded, usize::from(degree));
            assert_eq!(accepted, (1..=3).contains(&degree));
        }
    }
}
