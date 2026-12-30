//! Sampling fidelity is separate from a certified topology decision.
//! These witnesses check selected polygonal rounded rectangles through exact area,
//! tangent vertices, composition, policy transitions and optional format boundaries.
//! Gerber region fixtures follow sampled arcs into subsequent lines and arcs.
//! These checks do not establish analytic circular-boundary fidelity for arbitrary sampling.
#![cfg(feature = "curve")]
/// Shared unresolved-expression fixtures for testing certainty and strict retries.
#[path = "support/uncertainty.rs"]
mod uncertainty;

use csgrs::{GeometryCertainty, GeometryContext, Real, curve};
use hypercurve::CurveRegion2;

/// Constructs a small exact rational fixture; the caller supplies a nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Requires one hole-free linear profile and returns each oriented edge's start point.
fn vertices(region: &CurveRegion2) -> Vec<[Real; 2]> {
    let profiles = region.boundary_profiles().unwrap();
    assert_eq!(profiles.len(), 1);
    let (material, holes) = profiles[0].linear_contours().unwrap().unwrap();
    assert!(holes.is_empty());
    material
        .segments()
        .iter()
        .map(|edge| [edge.start().x().clone(), edge.start().y().clone()])
        .collect()
}

/// Checks all eight tangent vertices and area 15/2 for a 4-by-2 one-chord-corner polygon.
/// Vertex containment and count do not assert a particular traversal order.
#[test]
fn one_chord_per_corner_retains_all_straight_sides_and_exact_area() {
    let region = curve::rounded_rectangle(4, 2, q(1, 2), 1, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    // A 4x2 rectangle minus four right triangles with legs 1/2.
    assert_eq!(region.filled_area().unwrap(), Some(q(15, 2)));
    let expected = [
        [Real::zero(), q(1, 2)],
        [q(1, 2), Real::zero()],
        [q(7, 2), Real::zero()],
        [4.into(), q(1, 2)],
        [4.into(), q(3, 2)],
        [q(7, 2), 2.into()],
        [q(1, 2), 2.into()],
        [Real::zero(), q(3, 2)],
    ];
    let actual = vertices(&region);
    assert_eq!(actual.len(), expected.len());
    assert!(expected.iter().all(|point| actual.contains(point)));
}

/// Checks horizontal/vertical capsules at the radius clamp and beyond it: six vertices, area six.
#[test]
fn clamped_capsules_keep_nonzero_straight_sides() {
    for (width, height) in [(4, 2), (2, 4)] {
        for radius in [1, 100] {
            let region =
                curve::rounded_rectangle(width, height, radius, 1, GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .unwrap();
            // The corner radius clamps to one: 8 - 4*(1/2) = 6.
            assert_eq!(region.filled_area().unwrap(), Some(6.into()));
            assert_eq!(vertices(&region).len(), 6);
        }
    }
}

/// Requires strict certification and every tangent vertex at published sampling resolutions.
/// Includes exact rational and binary64-literal ingress; does not compare every sampled edge.
#[test]
fn original_published_sampling_resolutions_retain_tangent_vertices() {
    for (label, width, height, requested_radius, radius, samples) in [
        ("benchmark", 12.into(), 8.into(), 2.into(), 2.into(), 8),
        (
            "README rational dimensions",
            q(24, 10),
            q(15, 10),
            q(28, 100),
            q(28, 100),
            12,
        ),
        (
            "README literal ingress",
            Real::try_from(2.4).unwrap(),
            Real::try_from(1.5).unwrap(),
            Real::try_from(0.28).unwrap(),
            Real::try_from(0.28).unwrap(),
            12,
        ),
        ("strict catalog", 2.into(), 1.into(), q(3, 4), q(1, 2), 4),
    ] {
        let result = curve::rounded_rectangle(
            width.clone(),
            height.clone(),
            requested_radius,
            samples,
            GeometryContext::STRICT,
        )
        .unwrap();
        assert_eq!(result.certainty, GeometryCertainty::Certified);
        let actual = vertices(&result.value);
        for expected in [
            [Real::zero(), radius.clone()],
            [radius.clone(), Real::zero()],
            [&width - &radius, Real::zero()],
            [width.clone(), radius.clone()],
            [width.clone(), &height - &radius],
            [&width - &radius, height.clone()],
            [radius.clone(), height.clone()],
            [Real::zero(), &height - &radius],
        ] {
            assert!(
                actual.contains(&expected),
                "{label}: omitted tangent {expected:?}"
            );
        }
    }
}

/// Checks the full-radius diamond and sharp-rectangle controls from zero radius or zero samples.
#[test]
fn full_radius_and_sharp_corner_controls_remain_defined() {
    let diamond = curve::rounded_rectangle(2, 2, 1, 1, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    assert_eq!(diamond.filled_area().unwrap(), Some(2.into()));
    assert_eq!(vertices(&diamond).len(), 4);
    for (radius, samples) in [(0, 3), (1, 0)] {
        let sharp = curve::rounded_rectangle(4, 2, radius, samples, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
        assert_eq!(sharp.filled_area().unwrap(), Some(8.into()));
        assert_eq!(vertices(&sharp).len(), 4);
    }
}

/// Proves independently derived areas 7 + sqrt(2)/2 and 2*pi - 2 with strict scalar comparisons.
/// These area witnesses do not alone prove equality of arbitrary represented regions.
#[test]
fn algebraic_corners_and_symbolic_dimensions_keep_independently_known_areas() {
    let octants = curve::rounded_rectangle(4, 2, q(1, 2), 2, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    // Four quarter-circle sectors become eight triangles of central angle pi/4.
    let area = Real::from(7) + q(1, 2) * Real::from(2).sqrt().unwrap();
    // Real's structural equality does not identify differently ordered sums.
    // Require a strict proof of mathematical equality, never a float tolerance.
    assert_eq!(
        hyperlimit::compare_reals(
            &octants.filled_area().unwrap().unwrap(),
            &area,
            hyperlimit::PredicatePolicy::STRICT,
        )
        .value(),
        Some(std::cmp::Ordering::Equal)
    );
    let symbolic = curve::rounded_rectangle(Real::pi(), 2, 10, 1, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    assert_eq!(
        hyperlimit::compare_reals(
            &symbolic.filled_area().unwrap().unwrap(),
            &(Real::from(2) * Real::pi() - Real::from(2)),
            hyperlimit::PredicatePolicy::STRICT,
        )
        .value(),
        Some(std::cmp::Ordering::Equal)
    );
}

/// Builds a certified dyadic rounded polygon, translates it, cuts a square hole and extrudes.
/// Checks cut/restored areas, one directed restoration difference, construction receipts,
/// and the resulting solid's edge pairing and independently derived volume.
fn pipeline() -> csgrs::TriangleMesh {
    use hypercurve::BooleanOp;
    let source = curve::rounded_rectangle(4, 2, q(1, 2), 1, GeometryContext::STRICT).unwrap();
    assert_eq!(source.certainty, GeometryCertainty::Certified);
    let translated =
        curve::translated(&source.value, 10, -3, GeometryContext::STRICT).unwrap();
    assert_eq!(translated.certainty, GeometryCertainty::Certified);
    let cutter = curve::translated(
        &curve::square(1, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap(),
        11,
        q(-5, 2),
        csgrs::GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified)
    .unwrap();
    let cut = hypercurve::evaluate_under(hyperlimit::PredicatePolicy::STRICT, || {
        translated
            .value
            .boolean_region(&cutter, BooleanOp::Difference)
    });
    assert!(cut.is_certified());
    let cut = cut.into_unverified().unwrap();
    assert_eq!(cut.filled_area().unwrap(), Some(q(13, 2)));
    let restored = cut.boolean_region(&cutter, BooleanOp::Union).unwrap();
    assert_eq!(restored.filled_area().unwrap(), Some(q(15, 2)));
    assert!(
        restored
            .boolean_region(&translated.value, BooleanOp::Difference)
            .unwrap()
            .is_empty()
    );
    let solid = curve::try_extrude(&cut, 3.into(), GeometryContext::STRICT).unwrap();
    assert_eq!(solid.certainty, GeometryCertainty::Certified);
    assert_solid(&solid.value);
    solid.value
}

/// Requires paired geometric edges and oriented six-volume 117 for the pipeline fixture.
/// Consumes the edge check's value; the caller separately checks construction certainty.
fn assert_solid(mesh: &csgrs::TriangleMesh) {
    assert!(
        mesh.has_paired_geometric_edges(&GeometryContext::STRICT.mesh_context())
            .unwrap()
            .value
    );
    let six_volume = mesh.triangles.iter().fold(Real::zero(), |sum, triangle| {
        let [a, b, c] = triangle.indices().map(|i| mesh.positions[i].to_vector());
        sum + a.dot(&b.cross(&c))
    });
    assert_eq!(six_volume, Real::from(117));
}

/// Exercises the rounded-profile composition pipeline through a hole and solid extrusion.
#[test]
fn corrected_profiles_compose_with_transforms_holes_booleans_and_extrusion() {
    pipeline();
}

/// Checks exact position preservation, certified import and solid invariants for this dyadic OBJ case.
/// Does not claim lossless interchange of arbitrary coordinates or analytic curves.
#[cfg(feature = "obj-io")]
#[test]
fn dyadic_profile_pipeline_survives_the_obj_boundary_without_value_loss() {
    let mesh = pipeline();
    let exported = csgrs::io::obj::to_obj(&mesh, "rounded-hole").unwrap();
    let restored =
        csgrs::io::obj::from_obj_with_context(exported.as_bytes(), GeometryContext::STRICT)
            .unwrap();
    assert_eq!(restored.certainty, GeometryCertainty::Certified);
    // All coordinates in this fixture are dyadic and exactly representable at
    // the finite export boundary. This is not a losslessness claim for curves.
    assert_eq!(restored.value.positions, mesh.positions);
    assert_solid(&restored.value);
}

/// Requires an unresolved clamp to fail strict, succeed with qualification, then fail strict again.
#[test]
fn approximate_clamp_facts_remain_qualified_and_do_not_warm_strict_success() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let radius = Real::one()
        + uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
    assert!(
        curve::rounded_rectangle(2, 4, radius.clone(), 1, GeometryContext::STRICT).is_err()
    );
    let result =
        curve::rounded_rectangle(2, 4, radius.clone(), 1, GeometryContext::APPROXIMATE_512)
            .unwrap();
    assert_eq!(result.certainty, GeometryCertainty::Approximate512Consumed);
    assert!(!result.value.is_empty());
    assert!(curve::rounded_rectangle(2, 4, radius, 1, GeometryContext::STRICT).is_err());
}

/// Requires corner-endpoint capacity validation before the zero-width empty shortcut.
#[test]
fn capacity_covers_every_corner_endpoint_even_before_empty_shortcuts() {
    let count = (isize::MAX as usize) / (4 * std::mem::size_of::<[Real; 2]>());
    assert!(matches!(
        curve::rounded_rectangle(
            Real::zero(),
            Real::one(),
            Real::one(),
            count,
            GeometryContext::STRICT
        )
        .and_then(csgrs::GeometryOutcome::require_certified),
        Err(csgrs::errors::ValidationError::CapacityOverflow)
    ));
}

/// Checks four tangent boundary points and inside/outside probes across obround Gerber replay.
/// Both policies must certify the initial import; the finite probes do not prove
/// complete source/replay equality or an analytic approximation bound.
#[cfg(feature = "gerber-io")]
#[test]
fn public_gerber_obrounds_retain_straight_sides_through_format_roundtrip() {
    use csgrs::io::gerber;
    use hypercurve::{Point2, RegionPointLocation};
    let source = b"%FSLAX46Y46*%\n%MOMM*%\n%ADD10O,4.0X2.0*%\nD10*\nX0Y0D03*\nM02*\n";
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let imported = gerber::import_gerber_with_context(source, context).unwrap();
        assert_eq!(imported.certainty, GeometryCertainty::Certified);
        let exported = gerber::export_gerber(&imported.value.0).unwrap();
        let restored = gerber::import_gerber_with_context(&exported, context).unwrap();
        for region in [&imported.value.0, &restored.value.0] {
            for (x, y, expected) in [
                (-1, -1, RegionPointLocation::Boundary),
                (1, -1, RegionPointLocation::Boundary),
                (-1, 1, RegionPointLocation::Boundary),
                (1, 1, RegionPointLocation::Boundary),
                (0, 0, RegionPointLocation::Inside),
                (3, 0, RegionPointLocation::Outside),
            ] {
                assert_eq!(
                    region
                        .classify_point(&Point2::from_values(x, y).into())
                        .unwrap(),
                    expected
                );
            }
        }
    }
}

/// A quarter turn followed by a vertical edge must retain both the commanded
/// vertex and the whole axis-aligned side, including after image reflection.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_region_arc_meets_the_commanded_straight_side() {
    use csgrs::io::gerber;
    use hypercurve::{Point2, RegionPointLocation};
    for (mirror, y) in [("", 2), ("%MIA0B1*%\n", -2)] {
        let source = format!(
            "%FSLAX46Y46*%\n%MOMM*%\n{mirror}G75*\nG36*\nX2000000Y0D02*\n\
             G03*\nX0Y2000000I-2000000J0D01*\nG01*\nY0D01*\nX2000000D01*\nG37*\nM02*\n"
        );
        for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            let imported =
                gerber::import_gerber_with_context(source.as_bytes(), context).unwrap();
            assert_eq!(imported.certainty, GeometryCertainty::Certified);
            let region = &imported.value.0;
            assert!(vertices(region).contains(&[0.into(), y.into()]));
            assert_eq!(
                region
                    .classify_point(&Point2::from_values(0, y / 2).into())
                    .unwrap(),
                RegionPointLocation::Boundary
            );
        }
    }
}

/// A full turn from the positive X axis takes 48 steps. Closing its contour
/// must not introduce a 49th edge between two representations of the start.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_region_arc_full_turn_closes_at_the_move() {
    use csgrs::io::gerber;
    for mode in ["G02", "G03"] {
        let source = format!(
            "%FSLAX46Y46*%\n%MOMM*%\nG75*\nG36*\nX1000000Y0D02*\n\
             {mode}*\nX1000000Y0I-1000000J0D01*\nG37*\nM02*\n"
        );
        for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            let imported =
                gerber::import_gerber_with_context(source.as_bytes(), context).unwrap();
            assert_eq!(imported.certainty, GeometryCertainty::Certified);
            let ring = vertices(&imported.value.0);
            assert_eq!(ring.len(), 48);
            assert!(ring.contains(&[1.into(), 0.into()]));
        }
    }
}

/// A 1 mm arc after a 1000 mm quarter turn uses the commanded start for
/// its center and radius. A one-grid-step radial mismatch must still fail.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_region_arc_uses_the_commanded_start_for_the_next_radius() {
    use csgrs::io::{IoError, gerber};
    let drawing = |second_arc: &str| {
        format!(
            "%FSLAX46Y46*%\n%MOMM*%\nG75*\nG36*\nX1000000000Y0D02*\n\
             G03*\nX0Y1000000000I-1000000000J0D01*\n{second_arc}\n\
             X-2000000Y0D01*\nX1000000000Y0D01*\nG37*\nM02*\n"
        )
    };
    let quarter =
        drawing("X-1000000Y1001000000I-1000000J0D01*\nG01*\nX-2000000Y1001000000D01*");
    let semicircle = drawing("X-2000000Y1000000000I-1000000J0D01*\nG01*");
    let invalid = drawing("X-2000001Y1000000000I-1000000J0D01*\nG01*");
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for (data, x, y) in [(&semicircle, -2, 1000), (&quarter, -1, 1001)] {
            let imported =
                gerber::import_gerber_with_context(data.as_bytes(), context).unwrap();
            assert_eq!(imported.certainty, GeometryCertainty::Certified);
            let ring = vertices(&imported.value.0);
            assert!(ring.contains(&[0.into(), 1000.into()]));
            assert!(ring.contains(&[x.into(), y.into()]));
        }
        assert!(matches!(
            gerber::import_gerber_with_context(invalid.as_bytes(), context),
            Err(IoError::MalformedInput(detail)) if detail.contains("center radius")
        ));
    }
}

/// Translate a short arc until its two distinct Y values round to one.
/// The aperture and region paths must both refuse a spurious full turn.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_sweep_rejects_coincident_images_of_distinct_endpoints() {
    use csgrs::io::{IoError, gerber};
    for (open, close) in [("G36*\n", "G37*\n"), ("%ADD10C,2*%\nD10*\n", "")] {
        let drawing = format!(
            "%FSLAX46Y46*%\n%MOMM*%\n%OFB100000000000*%\nG75*\n{open}X0Y0D02*\n\
             G03*\nX0Y2I-1000000J1D01*\n{close}M02*\n"
        );
        for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            assert!(matches!(
                gerber::import_gerber_with_context(drawing.as_bytes(), policy),
                Err(IoError::UnrepresentableCoordinate {
                    format: "Gerber",
                    field: "circular interpolation endpoints",
                    target: "f64",
                })
            ));
        }
    }
}

/// Scaling must not turn distinct points on the same ray into a full
/// circle or admit a command that ends at its own center.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_sweep_rejects_radial_motion_even_below_the_radius_allowance() {
    use csgrs::io::{IoError, gerber};
    for (start, end) in [(1000000, 1000001), (1, 0)] {
        let drawing = format!(
            "%FSLAX46Y46*%\n%MOMM*%\n%SFA0.000000001B0.000000001*%\nG75*\n\
             G36*\nX{start}Y0D02*\nG03*\nX{end}Y0I-{start}J0D01*\nG37*\nM02*\n"
        );
        for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            assert!(matches!(
                gerber::import_gerber_with_context(drawing.as_bytes(), policy),
                Err(IoError::MalformedInput(detail)) if detail.contains("radius")
            ));
        }
    }
}

/// The three nonidentity image rotations map the two cardinal ends
/// of the quarter circle to signed axes, with no transverse displacement.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_sweep_quadrant_rotations_keep_cardinal_vertices() {
    use csgrs::io::gerber;
    for (degrees, a, b) in [
        (90, [0, 1], [-1, 0]),
        (180, [-1, 0], [0, -1]),
        (270, [0, -1], [1, 0]),
    ] {
        let drawing = format!(
            "%FSLAX46Y46*%\n%MOMM*%\n%IR{degrees}*%\nG75*\nG36*\nX1000000Y0D02*\n\
             G03*\nX0Y1000000I-1000000J0D01*\nG01*\nX0Y0D01*\nX1000000Y0D01*\nG37*\nM02*\n"
        );
        for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            let imported =
                gerber::import_gerber_with_context(drawing.as_bytes(), policy).unwrap();
            assert_eq!(imported.certainty, GeometryCertainty::Certified);
            let ring = vertices(&imported.value.0);
            for endpoint in [a, b] {
                assert!(ring.contains(&endpoint.map(Real::from)));
            }
        }
    }
}

/// The reflected quarter disk stays in the upper left quadrant, even
/// when squaring its image scale would overflow or underflow binary64.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_sweep_reflection_survives_extreme_image_scales() {
    use csgrs::io::gerber;
    use hypercurve::{Point2, RegionPointLocation};
    for scale in [
        format!("0.{}1", "0".repeat(169)),
        format!("1{}", "0".repeat(160)),
    ] {
        let drawing = format!(
            "%FSLAX46Y46*%\n%MOMM*%\n%MIA1B0*%\n%SFA{scale}B{scale}*%\nG75*\nG36*\n\
             X1000000Y0D02*\nG03*\nX0Y1000000I-1000000J0D01*\nG01*\n\
             X0Y0D01*\nX1000000Y0D01*\nG37*\nM02*\n"
        );
        let half = Real::try_from(scale.parse::<f64>().unwrap() * 0.5).unwrap();
        for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            let imported =
                gerber::import_gerber_with_context(drawing.as_bytes(), policy).unwrap();
            assert_eq!(imported.certainty, GeometryCertainty::Certified);
            let region = &imported.value.0;
            for (x, expected) in [
                (-&half, RegionPointLocation::Inside),
                (half.clone(), RegionPointLocation::Outside),
            ] {
                assert_eq!(
                    region
                        .classify_point(&Point2::from_values(x, half.clone()).into())
                        .unwrap(),
                    expected
                );
            }
        }
    }
}

/// Two incremental moves of 0.1 and 0.2 reach the same source grid point
/// as a single move of 0.3 before a full circle with zero displacement.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_sweep_resolves_incremental_motion_before_projection() {
    use csgrs::io::gerber;
    for (unit, end) in [("MM", 0.3), ("IN", 7.62)] {
        let drawing = format!(
            "%FSLIX46Y46*%\n%MO{unit}*%\nG75*\nX100000Y0D02*\nX200000Y0D02*\n\
             G36*\nX0Y0D02*\nG03*\nX0Y0I-300000J0D01*\nG37*\nM02*\n"
        );
        for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            let imported =
                gerber::import_gerber_with_context(drawing.as_bytes(), policy).unwrap();
            assert_eq!(imported.certainty, GeometryCertainty::Certified);
            let ring = vertices(&imported.value.0);
            assert_eq!(ring.len(), 48);
            assert!(ring.contains(&[Real::try_from(end).unwrap(), Real::zero()]));
        }
    }
}

/// The source radial vectors (1, -3) and (3, -1) have equal squared
/// length and positive cross product. Translation drops Y in the image,
/// leaving distinct endpoints with the same polar angle about the center.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_sweep_rejects_a_partial_arc_projected_onto_one_ray() {
    use csgrs::io::{IoError, gerber};
    let drawing = b"%FSLAX46Y46*%\n%MOMM*%\n%SFA0.000000001B0.000000001*%\n\
                    %OFB1000*%\nG75*\nG36*\nX0Y0D02*\nG03*\nX2Y2I-1J3D01*\nG37*\nM02*\n";
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        assert!(matches!(
            gerber::import_gerber_with_context(drawing, policy),
            Err(IoError::UnrepresentableCoordinate {
                format: "Gerber",
                field: "circular interpolation sweep",
                target: "f64",
            })
        ));
    }
}

/// All sampled Y coordinates round to the translated center. Neither
/// a whole circle nor a semicircle may vanish into empty material.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_sweep_rejects_flattened_circle_samples() {
    use csgrs::io::{IoError, gerber};
    for (open, arc, close) in [
        ("G36*\n", "X1Y0I-1J0D01*\n", "G37*\n"),
        ("G36*\n", "X-1Y0I-1J0D01*\nG01*\nX1Y0D01*\n", "G37*\n"),
        ("%ADD10C,0.000002*%\nD10*\n", "X1Y0I-1J0D01*\n", ""),
    ] {
        let drawing = format!(
            "%FSLAX46Y46*%\n%MOMM*%\n%OFB100000000000*%\nG75*\n{open}X1Y0D02*\n\
             G03*\n{arc}{close}M02*\n"
        );
        for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            assert!(matches!(
                gerber::import_gerber_with_context(drawing.as_bytes(), policy),
                Err(IoError::UnrepresentableCoordinate {
                    format: "Gerber",
                    field: "sampled boundary",
                    target: "f64",
                })
            ));
        }
    }
}

/// A real zero-length interpolation flashes the selected aperture.
/// A nonzero stroke whose two image coordinates coincide must fail.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_sweep_distinguishes_a_collapsed_line_from_a_flash() {
    use csgrs::io::{IoError, gerber};
    let drawing = |y| {
        format!(
            "%FSLAX46Y46*%\n%MOMM*%\n%OFB100000000000*%\n%ADD10C,2*%\nD10*\n\
         X0Y0D02*\nG01*\nX0Y{y}D01*\nM02*\n"
        )
    };
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let flash = gerber::import_gerber_with_context(drawing(0).as_bytes(), policy).unwrap();
        assert_eq!(flash.certainty, GeometryCertainty::Certified);
        assert_eq!(vertices(&flash.value.0).len(), 64);
        assert!(matches!(
            gerber::import_gerber_with_context(drawing(2).as_bytes(), policy),
            Err(IoError::UnrepresentableCoordinate {
                format: "Gerber",
                field: "linear interpolation endpoints",
                target: "f64",
            })
        ));
    }
}

/// The same source endpoints select complementary sectors. A swap,
/// negative scale or mirror changes the image orientation by its parity.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_sweep_preserves_minor_and_major_sectors() {
    use csgrs::io::gerber;
    use hypercurve::{Point2, RegionPointLocation};
    for (setup, x, y) in [
        ("", 1, 1),
        ("%ASAYBX*%\n", 1, 1),
        ("%SFA-1B1*%\n", -1, 1),
        ("%ASAYBX*%\n%MIA0B1*%\n", 1, -1),
        ("%MIA1B1*%\n", -1, -1),
    ] {
        for (mode, inside) in [("G03", true), ("G02", false)] {
            let drawing = format!(
                "%FSLAX46Y46*%\n%MOMM*%\n{setup}G75*\nG36*\nX1000000Y0D02*\n\
                 {mode}*\nX0Y1000000I-1000000J0D01*\nG01*\nX0Y0D01*\nX1000000Y0D01*\nG37*\nM02*\n"
            );
            for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
                let imported =
                    gerber::import_gerber_with_context(drawing.as_bytes(), policy).unwrap();
                assert_eq!(imported.certainty, GeometryCertainty::Certified);
                for (sign, contained) in [(1, inside), (-1, !inside)] {
                    let point = Point2::from_values(q(sign * x, 2), q(sign * y, 2));
                    assert_eq!(
                        imported.value.0.classify_point(&point.into()).unwrap(),
                        if contained {
                            RegionPointLocation::Inside
                        } else {
                            RegionPointLocation::Outside
                        }
                    );
                }
            }
        }
    }
}

/// A singular scale cannot define circular interpolation. A nonsingular
/// anisotropic scale has a well-defined image outside the circular subset.
#[cfg(feature = "gerber-io")]
#[test]
fn gerber_sweep_distinguishes_singular_from_anisotropic_images() {
    use csgrs::io::{IoError, gerber};
    let drawing = |scale| {
        format!(
            "%FSLAX46Y46*%\n%MOMM*%\n%SF{scale}*%\nG75*\nG36*\nX1000000Y0D02*\n\
         G03*\nX1000000Y0I-1000000J0D01*\nG37*\nM02*\n"
        )
    };
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        assert!(matches!(
            gerber::import_gerber_with_context(drawing("A0B0").as_bytes(),policy),
            Err(IoError::MalformedInput(detail)) if detail.contains("image scales")
        ));
        assert!(matches!(
            gerber::import_gerber_with_context(drawing("A1B2").as_bytes(),policy),
            Err(IoError::Unsupported { format:"Gerber", detail }) if detail.contains("non-uniform")
        ));
    }
}
