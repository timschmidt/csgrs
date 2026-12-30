//! Mechanical profile admission, exact sampled expectations and downstream composition.
//!
//! Tests retain full original example resolutions and distinguish invalid,
//! undecided, exhausted and qualified outcomes from successful geometry.

#![cfg(feature = "curve")]

#[path = "support/uncertainty.rs"]
mod uncertainty;

use csgrs::{
    GeometryCertainty, GeometryContext, GeometryOutcome, Real, TriangleMesh, curve,
    errors::{ValidationError, ValidationErrorKind},
    solid,
};
use hypercurve::{BooleanOp, CurveRegion2};

/// Promotes an integer fixture value exactly.
fn r(n: i32) -> Real {
    n.into()
}
/// Promotes a finite binary64 fixture literal exactly, preserving its binary value.
fn f(n: f64) -> Real {
    Real::try_from(n).unwrap()
}
/// Forms an exact integer ratio; fixture denominators must be nonzero.
fn q(n: i32, d: i32) -> Real {
    (r(n) / r(d)).unwrap()
}
/// Checks the legacy trigonometric zero before returning an independent strict-undecided zero.
fn unresolved_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - r(1))
}
/// Requires construction failure with the specified public category, never successful empty geometry.
fn failure<T: std::fmt::Debug>(result: Result<T, ValidationError>, kind: ValidationErrorKind) {
    assert_eq!(
        result
            .expect_err("failed construction became geometry")
            .kind(),
        kind
    );
}
/// Requires certification and one nonempty, hole-free linear profile, then returns the region.
///
/// These admission assertions do not alone establish equality with an intended
/// analytic gear, rack or airfoil.
fn profile(outcome: GeometryOutcome<CurveRegion2>) -> CurveRegion2 {
    assert_eq!(outcome.certainty, GeometryCertainty::Certified);
    assert!(!outcome.value.is_empty());
    let profiles = outcome.value.boundary_profiles().unwrap();
    assert_eq!(profiles.len(), 1);
    let (material, holes) = profiles[0].linear_contours().unwrap().unwrap();
    assert!(holes.is_empty());
    assert!(!material.segments().is_empty());
    outcome.value
}

/// The same policy-bearing constructors accept borrowed exact dimensions,
/// integers and finite floats. Nonfinite inputs fail during conversion,
/// before even a zero tooth or sample count can reach validation.
#[test]
fn mechanical_profiles_convert_exact_inputs_before_shape_validation() {
    let m = q(1, 2);
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for result in [
            curve::involute_gear(&m, 16, 20, 0.0, 0, 2, context),
            curve::cycloidal_gear(&m, 16, &m, 0, 2, context),
            curve::involute_rack(&m, 2, 20, 0, 0, context),
            curve::cycloidal_rack(&m, 2, 0.0, 4, context),
            curve::airfoil_naca4(0, 0, 12, &m, 10, context),
        ] {
            profile(result.unwrap());
        }
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            for result in [
                curve::involute_gear(&m, 0, 20, 0, bad, 2, context),
                curve::cycloidal_gear(&m, 0, bad, 0, 2, context),
                curve::involute_rack(&m, 0, bad, 0, 0, context),
                curve::cycloidal_rack(&m, 0, bad, 4, context),
                curve::airfoil_naca4(0, 0, 12, bad, 0, context),
            ] {
                assert!(matches!(result, Err(ValidationError::InvalidNumber(_))));
            }
        }
    }
}

/// A warm strict ring can skip polygon admission under either policy.
/// The sampler still has to validate every parameter and derived branch.
#[cfg(feature = "dispatch-trace")]
#[test]
fn cached_profiles_retain_their_parameter_decisions() {
    use hyperreal::dispatch_trace as trace;

    let build = |context| {
        [
            curve::involute_gear(1, 16, 20, 0, 0, 2, context),
            curve::cycloidal_gear(1, 16, 1, 0, 2, context),
            curve::involute_rack(1, 2, 20, 0, 0, context),
            curve::cycloidal_rack(1, 2, 0, 4, context),
            curve::airfoil_naca4(0, 0, 12, 1, 10, context),
        ]
    };
    let expected = build(GeometryContext::STRICT).map(|result| profile(result.unwrap()));
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        trace::reset();
        let results = trace::with_recording(|| build(context));
        let trace = trace::take_trace();
        assert_eq!(trace.layer_count("hyperlimit"), 11 + 10 + 8 + 4 + 7);
        assert_eq!(
            trace.path_count(
                "hyperlimit",
                "resolve_real_sign_direct",
                "structural-real-facts"
            ),
            7 + 4 + 5 + 2 + 4
        );
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            1 + 4 + 1 + 3
        );
        assert_eq!(results.map(|result| profile(result.unwrap())), expected);
    }
}

/// A five-tooth gear distinguishes opposite quarter turns. Halfway through
/// a signed half turn, every base vertex must have rotated by exactly a
/// quarter turn, even when the extrusion travels down the Z axis.
#[test]
fn helical_gear_uses_total_rotation_independently_of_thickness() {
    use hyperlattice::Point3;

    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for (height, twist) in [(2, 180), (-4, 180), (2, -180)] {
            let result = solid::helical_involute_gear(
                r(1),
                5,
                r(20),
                r(0),
                r(0),
                2,
                r(height),
                r(twist),
                2,
                context,
            )
            .unwrap();
            assert_eq!(result.certainty, GeometryCertainty::Certified);
            let mesh = result.value;
            assert!(mesh.has_paired_indexed_edges().unwrap());
            let base = mesh.positions.iter().filter(|p| p.z == r(0));
            let count = base.clone().count();
            assert!(count > 0);
            assert_eq!(mesh.positions.len(), 3 * count);
            for point in base {
                let (x, y) = (point.x.clone(), point.y.clone());
                let (u, v) = if twist > 0 {
                    (-y.clone(), x.clone())
                } else {
                    (y.clone(), -x.clone())
                };
                assert!(mesh.positions.contains(&Point3::new(u, v, r(height / 2))));
                assert!(mesh.positions.contains(&Point3::new(-x, -y, r(height))));
            }
        }
    }
}

#[test]
/// Checks primary and derived invalid inputs across all five planar families.
///
/// Also checks both policies and three solid gear constructors, where zero
/// extrusion height must not conceal an invalid profile.
fn invalid_inputs_and_derived_geometry_fail_through_every_primary_family() {
    use ValidationErrorKind::InvalidInput;
    for result in [
        curve::involute_gear(r(0), 16, r(20), r(0), r(0), 4, GeometryContext::STRICT),
        curve::involute_gear(r(1), 3, r(20), r(0), r(0), 4, GeometryContext::STRICT),
        curve::involute_gear(r(1), 16, r(90), r(0), r(0), 4, GeometryContext::STRICT),
        curve::involute_gear(r(1), 16, r(20), r(100), r(0), 4, GeometryContext::STRICT),
        curve::cycloidal_gear(r(1), 2, r(1), r(0), 4, GeometryContext::STRICT),
        curve::cycloidal_gear(r(1), 16, q(3, 4), r(0), 8, GeometryContext::STRICT),
        curve::involute_rack(r(1), 0, r(20), r(0), r(0), GeometryContext::STRICT),
        curve::involute_rack(r(1), 4, r(20), r(0), r(4), GeometryContext::STRICT),
        curve::cycloidal_rack(r(1), 4, r(0), 3, GeometryContext::STRICT),
        curve::cycloidal_rack(r(1), 4, r(100), 8, GeometryContext::STRICT),
        curve::airfoil_naca4(r(2), r(4), r(12), r(1), 9, GeometryContext::STRICT),
        curve::airfoil_naca4(r(2), r(0), r(12), r(1), 20, GeometryContext::STRICT),
        curve::airfoil_naca4(r(2), r(4), r(100), r(1), 20, GeometryContext::STRICT),
    ] {
        failure(result, InvalidInput);
    }
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for result in [
            curve::involute_gear(r(-1), 16, r(20), r(0), r(0), 4, context),
            curve::cycloidal_gear(r(1), 16, r(-1), r(0), 4, context),
            curve::involute_rack(r(1), 4, r(0), r(0), r(0), context),
            curve::cycloidal_rack(r(1), 4, r(-1), 8, context),
            curve::airfoil_naca4(r(-1), r(4), r(12), r(1), 20, context),
        ] {
            failure(result, InvalidInput);
        }
        for height in [r(0), r(1)] {
            for result in [
                solid::spur_gear_involute(
                    r(0),
                    16,
                    r(20),
                    r(0),
                    r(0),
                    4,
                    height.clone(),
                    context,
                ),
                solid::spur_gear_cycloid(r(0), 16, r(1), r(0), 4, height.clone(), context),
                solid::helical_involute_gear(
                    r(0),
                    16,
                    r(20),
                    r(0),
                    r(0),
                    4,
                    height.clone(),
                    r(10),
                    3,
                    context,
                ),
            ] {
                failure(result, InvalidInput);
            }
        }
    }
}

#[test]
/// Checks extreme counts retain capacity failures through planar and solid constructors.
///
/// Both policies are exercised, followed by a normal rack construction to
/// confirm the failure attempts do not prevent subsequent completion.
fn every_sampling_family_rejects_capacity_overflow_before_allocation() {
    for count in [usize::MAX, usize::MAX / 2] {
        for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            for result in [
                curve::involute_gear(r(1), 16, r(20), r(0), r(0), count, context),
                curve::involute_gear(r(1), count, r(20), r(0), r(0), 4, context),
                curve::cycloidal_gear(r(1), 16, r(1), r(0), count, context),
                curve::cycloidal_gear(r(1), count, r(1), r(0), 4, context),
                curve::involute_rack(r(1), count, r(20), r(0), r(0), context),
                curve::cycloidal_rack(r(1), 4, r(0), count, context),
                curve::cycloidal_rack(r(1), count, r(0), 8, context),
                curve::airfoil_naca4(r(0), r(0), r(12), r(1), count, context),
            ] {
                assert!(matches!(result, Err(ValidationError::CapacityOverflow)));
            }
            for result in [
                solid::spur_gear_involute(r(1), 16, r(20), r(0), r(0), count, r(1), context),
                solid::spur_gear_cycloid(r(1), 16, r(1), r(0), count, r(1), context),
                solid::helical_involute_gear(
                    r(1),
                    16,
                    r(20),
                    r(0),
                    r(0),
                    count,
                    r(1),
                    r(10),
                    3,
                    context,
                ),
            ] {
                failure(result, ValidationErrorKind::ResourceExhausted);
            }
        }
    }
    assert!(
        !profile(
            curve::involute_rack(r(1), 2, r(30), r(0), r(0), GeometryContext::STRICT).unwrap()
        )
        .is_empty()
    );
}

#[test]
/// Repeats strict unresolved-parameter requests across all planar families and solid gear wrappers.
///
/// Every result must remain explicitly undecided rather than successful empty geometry.
fn undecided_parameters_do_not_become_empty_profiles_or_solids() {
    for _ in 0..2 {
        for result in [
            curve::involute_gear(
                unresolved_zero(),
                16,
                r(20),
                r(0),
                r(0),
                4,
                GeometryContext::STRICT,
            ),
            curve::cycloidal_gear(
                unresolved_zero(),
                16,
                r(1),
                r(0),
                4,
                GeometryContext::STRICT,
            ),
            curve::involute_rack(
                unresolved_zero(),
                4,
                r(20),
                r(0),
                r(0),
                GeometryContext::STRICT,
            ),
            curve::cycloidal_rack(unresolved_zero(), 4, r(0), 8, GeometryContext::STRICT),
            curve::airfoil_naca4(
                r(2),
                r(4),
                r(12),
                unresolved_zero(),
                20,
                GeometryContext::STRICT,
            ),
        ] {
            failure(result, ValidationErrorKind::Undecided);
        }
        for result in [
            solid::spur_gear_involute(
                unresolved_zero(),
                16,
                r(20),
                r(0),
                r(0),
                4,
                r(1),
                GeometryContext::STRICT,
            ),
            solid::spur_gear_cycloid(
                unresolved_zero(),
                16,
                r(1),
                r(0),
                4,
                r(1),
                GeometryContext::STRICT,
            ),
            solid::helical_involute_gear(
                unresolved_zero(),
                16,
                r(20),
                r(0),
                r(0),
                4,
                r(1),
                r(10),
                3,
                GeometryContext::STRICT,
            ),
        ] {
            failure(result, ValidationErrorKind::Undecided);
        }
    }
}

/// Requires certified scalar equality down to precision exponent -1024; undecided is failure.
fn exact(a: &Real, b: &Real) {
    assert_eq!(a.certified_eq_until(b, -1024).as_bool(), Some(true));
}
/// Checks native geometric edge pairing and six times the expected signed volume.
///
/// Exact face determinants provide the volume sum; this is not by itself a
/// complete geometric set-equality witness.
fn volume_and_topology(mesh: &TriangleMesh, expected_volume: &Real) {
    assert!(
        mesh.has_paired_geometric_edges(&GeometryContext::STRICT.mesh_context())
            .unwrap()
            .value
    );
    let six_volume = mesh.triangles.iter().fold(r(0), |sum, triangle| {
        let [a, b, c] = triangle.indices().map(|i| mesh.positions[i].to_vector());
        sum + a.dot(&b.cross(&c))
    });
    exact(&six_volume, &(r(6) * expected_volume));
}

#[test]
/// Checks a two-tooth rack against an independent backing-plus-trapezoids area formula.
///
/// Both policies must certify interior, exterior and boundary probes; translation,
/// empty union, extrusion and self-difference exercise subsequent consumption.
fn independent_rack_area_membership_and_extrusion_compose() {
    // Two 30-degree teeth: backing width 3*pi/2+5/(2*sqrt(3));
    // two trapezoids of height 9/4 and average width pi/2+1/(4*sqrt(3)).
    let area = q(15, 4) * Real::pi() + q(29, 24) * r(3).sqrt().unwrap();
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let rack = profile(curve::involute_rack(r(1), 2, r(30), r(0), r(0), context).unwrap());
        exact(&rack.filled_area().unwrap().unwrap(), &area);
        for (x, y, expected) in [
            (r(0), r(0), curve::RegionPointLocation::Inside),
            (Real::pi(), r(0), curve::RegionPointLocation::Inside),
            (
                (Real::pi() / r(2)).unwrap(),
                r(0),
                curve::RegionPointLocation::Outside,
            ),
            (
                (Real::pi() / r(2)).unwrap(),
                r(-2),
                curve::RegionPointLocation::Inside,
            ),
            (r(0), r(1), curve::RegionPointLocation::Boundary),
        ] {
            let location = curve::classify_xy(&rack, x, y, context).unwrap();
            assert_eq!(location.certainty, GeometryCertainty::Certified);
            assert_eq!(location.value, expected);
        }
        let translated = curve::translated(&rack, r(5), r(-3), csgrs::GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .unwrap();
        exact(&translated.filled_area().unwrap().unwrap(), &area);
        let union = translated
            .boolean_region(&curve::empty(), BooleanOp::Union)
            .unwrap();
        let extruded = curve::try_extrude(&union, r(2), context).unwrap();
        assert_eq!(extruded.certainty, GeometryCertainty::Certified);
        volume_and_topology(&extruded.value, &(r(2) * &area));
        let empty = union
            .boolean_region(&translated, BooleanOp::Difference)
            .unwrap();
        assert!(empty.is_empty());
        assert!(
            curve::try_extrude(&empty, r(2), context)
                .unwrap()
                .value
                .triangles
                .is_empty()
        );
    }
}

#[test]
/// Checks gear origin/exterior probes and exact symmetric-airfoil sample contacts.
///
/// The airfoil ordinate at one-quarter chord is independently reduced from the
/// represented binary64 coefficients to a rational; boundary, interior and
/// exterior probes distinguish that polygonal contract from analytic expectations.
fn independent_gear_and_airfoil_membership_matches_the_sampled_contract() {
    for region in [
        profile(
            curve::involute_gear(r(1), 16, r(20), r(0), r(0), 4, GeometryContext::STRICT)
                .unwrap(),
        ),
        profile(
            curve::cycloidal_gear(r(1), 16, r(1), r(0), 4, GeometryContext::STRICT).unwrap(),
        ),
    ] {
        assert_eq!(
            curve::classify_xy(&region, r(0), r(0), csgrs::GeometryContext::STRICT)
                .unwrap()
                .value,
            curve::RegionPointLocation::Inside
        );
        // The addendum radius is 9; no sampled edge extends to radius 10.
        for (x, y) in [(r(10), r(0)), (r(-10), r(0)), (r(0), r(10)), (r(0), r(-10))] {
            assert_eq!(
                curve::classify_xy(&region, x, y, csgrs::GeometryContext::STRICT)
                    .unwrap()
                    .value,
                curve::RegionPointLocation::Outside
            );
        }
    }
    let airfoil = profile(
        curve::airfoil_naca4(r(0), r(0), r(12), r(1), 20, GeometryContext::STRICT).unwrap(),
    );
    // Exact evaluation at x=1/4 of the existing represented binary64 NACA
    // coefficients with t=3/25, independently reduced to one rational.
    let ordinate = (Real::from(547_982_870_563_693_971_u64)
        / Real::from(9_223_372_036_854_775_808_u64))
    .unwrap();
    for (x, y, expected) in [
        (r(0), r(0), curve::RegionPointLocation::Boundary),
        (
            q(1, 4),
            ordinate.clone(),
            curve::RegionPointLocation::Boundary,
        ),
        (q(1, 4), -ordinate, curve::RegionPointLocation::Boundary),
        (q(1, 4), r(0), curve::RegionPointLocation::Inside),
        (q(1, 4), q(1, 5), curve::RegionPointLocation::Outside),
        (q(1, 4), q(-1, 5), curve::RegionPointLocation::Outside),
    ] {
        assert_eq!(
            curve::classify_xy(&airfoil, x, y, csgrs::GeometryContext::STRICT)
                .unwrap()
                .value,
            expected
        );
    }
}

#[test]
/// Checks approximate camber selection remains qualified after warming the strict symmetric ring.
///
/// A certified strict extrusion cannot upgrade the chain. Later strict
/// profile calls must remain undecided. Approximate clearance evidence also
/// survives each solid gear wrapper in a strict/approximate/strict sequence.
fn approximate_validation_receipts_survive_cache_reuse_and_solid_composition() {
    // Warm the exact symmetric ring before consuming approximate camber-zero evidence.
    profile(
        curve::airfoil_naca4(r(0), r(0), r(12), r(1), 20, GeometryContext::STRICT).unwrap(),
    );
    for _ in 0..2 {
        failure(
            curve::airfoil_naca4(
                unresolved_zero(),
                r(0),
                r(12),
                r(1),
                20,
                GeometryContext::STRICT,
            ),
            ValidationErrorKind::Undecided,
        );
        let outcome = curve::airfoil_naca4(
            unresolved_zero(),
            r(0),
            r(12),
            r(1),
            20,
            GeometryContext::APPROXIMATE_512,
        )
        .unwrap();
        assert_eq!(outcome.certainty, GeometryCertainty::Approximate512Consumed);
        assert!(!outcome.value.is_empty());
        let solid = outcome
            .and_then(|region| {
                let extrusion = curve::try_extrude(&region, r(1), GeometryContext::STRICT)?;
                assert_eq!(extrusion.certainty, GeometryCertainty::Certified);
                Ok::<_, ValidationError>(extrusion)
            })
            .unwrap();
        assert_eq!(solid.certainty, GeometryCertainty::Approximate512Consumed);
        assert!(solid.value.has_paired_indexed_edges().unwrap());
    }
    failure(
        curve::airfoil_naca4(
            unresolved_zero(),
            r(0),
            r(12),
            r(1),
            20,
            GeometryContext::STRICT,
        ),
        ValidationErrorKind::Undecided,
    );
    for context in [
        GeometryContext::STRICT,
        GeometryContext::APPROXIMATE_512,
        GeometryContext::STRICT,
    ] {
        for result in [
            solid::spur_gear_involute(
                r(1),
                16,
                r(20),
                unresolved_zero(),
                r(0),
                3,
                r(1),
                context,
            ),
            solid::spur_gear_cycloid(r(1), 16, r(1), unresolved_zero(), 3, r(1), context),
            solid::helical_involute_gear(
                r(1),
                16,
                r(20),
                unresolved_zero(),
                r(0),
                3,
                r(2),
                r(15),
                3,
                context,
            ),
        ] {
            if context == GeometryContext::STRICT {
                failure(result, ValidationErrorKind::Undecided);
            } else {
                let outcome = result.unwrap();
                assert_eq!(outcome.certainty, GeometryCertainty::Approximate512Consumed);
                assert!(!outcome.value.triangles.is_empty());
            }
        }
    }
}

#[test]
/// Checks all ten original example/benchmark profiles under both policies at unchanged resolutions.
///
/// Each must be certified with one nonempty hole-free linear profile; this test
/// does not measure runtime or compare against an independent full-set oracle.
fn original_full_resolution_readme_and_benchmark_profiles_remain_certified() {
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        for outcome in [
            curve::involute_gear(f(0.22), 14, f(20.0), f(0.02), f(0.01), 5, context),
            curve::cycloidal_gear(f(0.22), 14, f(0.275), f(0.02), 8, context),
            curve::involute_rack(f(0.32), 7, f(20.0), f(0.02), f(0.01), context),
            curve::cycloidal_rack(f(0.32), 7, f(0.02), 12, context),
            curve::airfoil_naca4(f(2.0), f(4.0), f(12.0), f(3.0), 96, context),
            curve::involute_gear(r(2), 20, r(20), r(0), r(0), 4, context),
            curve::cycloidal_gear(r(2), 12, r(2), r(0), 4, context),
            curve::involute_rack(r(2), 4, r(20), r(0), r(0), context),
            curve::cycloidal_rack(r(2), 4, r(0), 8, context),
            curve::airfoil_naca4(r(2), r(4), r(12), r(20), 80, context),
        ] {
            profile(outcome.unwrap());
        }
    }
}
