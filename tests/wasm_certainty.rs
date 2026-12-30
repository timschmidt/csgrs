//! Host Rust witnesses for JS-facing receipt and query-state wrappers.
//! These exercise native wrapper methods, not generated JavaScript or a browser runtime.
#![cfg(feature = "wasm")]

/// Shared unresolved-expression fixtures for strict/terminal-policy transitions.
#[path = "support/uncertainty.rs"]
mod uncertainty;

use csgrs::wasm::{
    context_js::{GeometryBoolResultJs, GeometryCertaintyJs, GeometryQueryStatusJs},
    curve_js::{CurveRegionJs, GeometryMeshResultJs},
    mesh_js::MeshJs,
    point_js::Point3Js,
};
use csgrs::{GeometryCertainty, GeometryOutcome, Real, curve, solid};
use hyperlattice::Point3;

/// Native callers keep integer count types even though JS must validate binary64 first.
#[test]
fn native_count_signatures_and_integer_results_are_preserved() {
    let levels: u32 = 1;
    let segments: usize = 3;
    let cube = MeshJs::cube(1.0).unwrap();
    assert_eq!(cube.subdivide(levels).unwrap().triangle_count(), 48);
    let cylinder = MeshJs::cylinder(1.0, -1.0, segments).unwrap();
    assert_eq!(cylinder.triangle_count(), 12);
    for policy in [false, true] {
        let circle = CurveRegionJs::circle(0.0, segments, policy).unwrap();
        assert_eq!(circle.certainty(), GeometryCertaintyJs::Certified);
        assert!(circle.into_region().is_empty());
        let result = CurveRegionJs::new().revolve(90.0, segments, policy).unwrap();
        assert_eq!(result.certainty(), GeometryCertaintyJs::Certified);
        assert!(result.into_mesh().is_empty());
    }
}

/// Hides the sine/cosine identity behind the shared terminal-zero fixture.
fn unresolved_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one())
}

/// Requires an actually consumed hull terminal to remain in mesh evidence after outcome extraction.
#[test]
fn actual_approximate_mesh_evidence_survives_js_outcome_extraction() {
    let cube = solid::cube(Real::one()).unwrap();
    let mut points = cube.positions.to_vec();
    points.push(Point3::new(unresolved_zero(), 0.into(), 0.into()));
    let hull = hypermesh::convex_hull(
        &csgrs::GeometryContext::APPROXIMATE_512.mesh_context(),
        &points,
    )
    .unwrap();
    assert_eq!(
        hull.certainty,
        hypermesh::MeshCertainty::Approximate512Consumed
    );
    let mesh = GeometryMeshResultJs::from(GeometryOutcome {
        value: hull.value,
        certainty: GeometryCertainty::Approximate512Consumed,
    })
    .into_mesh();
    let evidence = mesh.construction_evidence();
    assert!(evidence.approximate_512_consumed());
    assert_eq!(
        evidence.predicate_certainty(),
        Some(GeometryCertaintyJs::Approximate512Consumed)
    );
}

/// Checks both manually supplied receipt variants and value/status transport through named wrappers.
/// The supplied mesh receipt alone is not evidence that this cube consumed an approximate decision.
#[test]
fn named_receipts_preserve_both_certainty_values() {
    for certainty in [
        GeometryCertainty::Certified,
        GeometryCertainty::Approximate512Consumed,
    ] {
        let expected = GeometryCertaintyJs::from(certainty);
        let query = GeometryBoolResultJs::from(GeometryOutcome {
            value: false,
            certainty,
        });
        assert_eq!(query.status(), GeometryQueryStatusJs::Decided);
        assert_eq!(query.certainty(), Some(expected));
        assert_eq!(query.value(), Some(false));
        assert_eq!(query.reason(), None);
        use curve::RegionPointLocation::{Boundary, Inside, Outside};
        for (location, status, value) in [
            (Inside, GeometryQueryStatusJs::Decided, Some(true)),
            (Outside, GeometryQueryStatusJs::Decided, Some(false)),
            (Boundary, GeometryQueryStatusJs::Boundary, None),
        ] {
            let query = GeometryBoolResultJs::from(GeometryOutcome {
                value: location,
                certainty,
            });
            assert_eq!(query.status(), status);
            assert_eq!(query.certainty(), Some(expected));
            assert_eq!(query.value(), value);
            assert_eq!(query.reason(), None);
        }
        let result = GeometryMeshResultJs::from(GeometryOutcome {
            value: solid::cube(Real::one()).expect("valid primitive fixture"),
            certainty,
        });
        assert_eq!(result.certainty(), expected);
        assert_eq!(
            result.approximate_512_consumed(),
            certainty == GeometryCertainty::Approximate512Consumed
        );
        assert_eq!(result.into_mesh().triangle_count(), 12);
    }
}

/// Distinguishes certified curve boundary absence from decided outside/empty false under both policies.
#[test]
fn curve_boundary_is_distinct_from_empty_and_outside() {
    let square = CurveRegionJs::from(
        curve::square(Real::one(), csgrs::GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture"),
    );
    let empty = CurveRegionJs::new();
    for approximate in [false, true] {
        let boundary = square.classify_xy(0.0, 0.5, approximate).unwrap();
        assert_eq!(boundary.status(), GeometryQueryStatusJs::Boundary);
        assert_eq!(boundary.value(), None);
        assert_eq!(boundary.certainty(), Some(GeometryCertaintyJs::Certified));
        for outside in [
            square.classify_xy(-1.0, 0.5, approximate).unwrap(),
            empty.classify_xy(0.0, 0.0, approximate).unwrap(),
        ] {
            assert_eq!(outside.status(), GeometryQueryStatusJs::Decided);
            assert_eq!(outside.value(), Some(false));
            assert_eq!(outside.certainty(), Some(GeometryCertaintyJs::Certified));
            assert_eq!(outside.reason(), None);
        }
    }
    assert_eq!(
        empty.classify_xy(0.0, 0.0, false).unwrap().value(),
        Some(false)
    );
    assert_eq!(
        curve::classify_xy(
            &curve::empty(),
            Real::zero(),
            Real::zero(),
            csgrs::GeometryContext::STRICT
        )
        .unwrap()
        .value,
        csgrs::curve::RegionPointLocation::Outside
    );
}

/// Requires strict uncertainty, qualified approximate boundary, then strict uncertainty on the same source.
#[test]
fn curve_uncertainty_survives_a_warm_approximate_boundary_query() {
    let square = curve::translated(
        &curve::square(Real::one(), csgrs::GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid planar fixture"),
        unresolved_zero(),
        Real::zero(),
        csgrs::GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified)
    .unwrap();
    let square = CurveRegionJs::from(square);
    for approximate in [false, true, false] {
        let result = square.classify_xy(0.0, 0.5, approximate).unwrap();
        assert_eq!(result.value(), None);
        if approximate {
            assert_eq!(result.status(), GeometryQueryStatusJs::Boundary);
            assert_eq!(
                result.certainty(),
                Some(GeometryCertaintyJs::Approximate512Consumed)
            );
            assert!(result.approximate_512_consumed());
            assert_eq!(result.reason(), None);
        } else {
            assert_eq!(result.status(), GeometryQueryStatusJs::Uncertain);
            assert_eq!(result.certainty(), None);
            assert!(result.reason().is_some());
        }
    }
}

/// Keeps strict mesh Unknown receipt-free before and after qualified approximate noncontainment.
#[test]
fn unknown_mesh_query_does_not_claim_a_certified_value() {
    let cube = MeshJs::from(solid::cube(Real::one()).expect("valid primitive fixture"));
    let half = (Real::one() / Real::from(2)).unwrap();
    let point = Point3Js::from(Point3::new(unresolved_zero(), half.clone(), half));
    for approximate in [false, true, false] {
        let result = cube.contains_point_with_context(&point, approximate).unwrap();
        if approximate {
            assert_eq!(result.status(), GeometryQueryStatusJs::Decided);
            assert_eq!(result.value(), Some(false));
            assert_eq!(
                result.certainty(),
                Some(GeometryCertaintyJs::Approximate512Consumed)
            );
        } else {
            assert_eq!(result.status(), GeometryQueryStatusJs::Unknown);
            assert_eq!(result.value(), None);
            assert_eq!(result.certainty(), None);
            assert!(result.reason().is_some());
        }
    }
}
