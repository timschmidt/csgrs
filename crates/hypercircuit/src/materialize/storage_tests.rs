//! Refuse individual profile buffers without rejecting scalar allocations.
//! A retry must still produce the full geometry under either policy.

use super::{
    GeometryMaterializationError, MaterializationContext, MaterializationDecisions,
    finite_stroked_polyline_profile, finite_swept_polyline_profile, profile_table, projection,
};
use crate::test_allocation::{refuse, try_refuse};
use csgrs::errors::{ValidationError, ValidationErrorKind};
use hyperlattice::Point2;
use hyperreal::Real;
use std::alloc::Layout;
use std::error::Error;

/// Require the named projection stage, total requested rows and type-erased
/// error chain to describe the same refused reservation.
fn allocation(error: GeometryMaterializationError, label: &str, rows: usize) {
    let GeometryMaterializationError::ProjectionStorage { field, source } = &error else {
        panic!("unexpected error {error:?}");
    };
    assert_eq!(field, label);
    assert_eq!(
        *source,
        ValidationError::AllocationFailed { elements: rows }
    );
    assert_eq!(source.kind(), ValidationErrorKind::ResourceUnavailable);
    assert_eq!(
        error.source().unwrap().downcast_ref::<ValidationError>(),
        Some(source)
    );
}

/// Addressability failures precede allocator access. A failed extension
/// includes the existing prefix in its row count and preserves that prefix.
#[test]
fn profile_table_limits_and_retry() {
    assert_eq!(
        profile_table::<[Real; 2]>(usize::MAX).unwrap_err(),
        ValidationError::CapacityOverflow
    );
    let mut rows = vec![[0.0, 1.0]];
    for requested in [usize::MAX, isize::MAX as usize] {
        assert!(matches!(
            projection::grow(&mut rows, requested, "endpoints"),
            Err(GeometryMaterializationError::ProjectionStorage {
                source: ValidationError::CapacityOverflow,
                ..
            })
        ));
    }
    let error = refuse(None, 0, || projection::grow(&mut rows, 11, "endpoints")).unwrap_err();
    allocation(error, "endpoints", 12);
    assert_eq!(rows, [[0.0, 1.0]]);
    projection::grow(&mut rows, 11, "endpoints").unwrap();
    assert!(rows.capacity() >= 12);
}

/// Eight collinear points and two twelve-edge caps require 38 vertices.
/// Refuse both binary64 tables and the final promoted ring independently.
/// Storage denial must not select the rectangle and joint retry.
#[test]
fn stroke_storage_keeps_the_stage_and_retries() {
    let points: Vec<_> = (0..8)
        .map(|i| Point2::new(i.into(), Real::zero()))
        .collect();
    let width = Real::from(2);
    for context in [
        MaterializationContext::STRICT,
        MaterializationContext::APPROXIMATE_512,
    ] {
        let decisions = MaterializationDecisions::new(&context);
        let trace = || finite_stroked_polyline_profile(&points, &width, "trace", &decisions);
        for (layout, label, rows) in [
            (
                Layout::array::<[f64; 2]>(8).unwrap(),
                "trace projected centerline",
                8,
            ),
            (Layout::array::<[f64; 2]>(7).unwrap(), "trace directions", 7),
            (Layout::array::<[Real; 2]>(38).unwrap(), "trace outline", 38),
        ] {
            allocation(refuse(Some(layout), 0, trace).unwrap_err(), label, rows);
        }
        let (result, refused) = try_refuse(Some(Layout::array::<[f64; 2]>(38).unwrap()), 0, trace);
        // This layout is now reached in region construction, after the
        // promoted outline. Preserve that independent downstream blocker.
        assert!(refused.is_some());
        assert!(matches!(result, Err(GeometryMaterializationError::Profile {
            ref feature, source: csgrs::errors::CurveOperationError::Exact(hypercurve::ExactCurveError::Blocked(ref blocker)),
        }) if feature == "trace" && blocker.reason() == hypercurve::UncertaintyReason::StorageUnavailable));
        let region = trace().unwrap();
        let paths = region.boundary_paths().unwrap();
        assert_eq!(paths.len(), 1);
        // Admission merges each straight side into one edge. The two
        // twelve-edge caps must still reach their outermost tips.
        assert_eq!(paths[0].curves().len(), 26);
        for x in [-1, 8] {
            let tip = hypercurve::Point2::new(Real::from(x), Real::zero());
            assert!(
                paths[0]
                    .curves()
                    .iter()
                    .any(|edge| edge.start().coordinates().unwrap() == &tip)
            );
        }
        assert_eq!(decisions.certainty(), csgrs::GeometryCertainty::Certified);
    }
}

/// A refused scratch table cannot publish the rectangles without the joints.
/// The successful retry must include both axial cap tips.
#[test]
fn swept_storage_refuses_before_partial_union() {
    let decisions = MaterializationDecisions::new(&MaterializationContext::STRICT);
    let trace = || finite_swept_polyline_profile(&[[0., 0.], [1., 0.]], 1., "trace", &decisions);
    let layout = Layout::array::<[Real; 2]>(16).unwrap();
    allocation(
        refuse(Some(layout), 0, trace).unwrap_err(),
        "trace swept vertices",
        16,
    );
    let region = trace().unwrap();
    let paths = region.boundary_paths().unwrap();
    assert_eq!(paths.len(), 1);
    for x in [-1, 2] {
        let tip = hypercurve::Point2::new(Real::from(x), Real::zero());
        assert!(
            paths[0]
                .curves()
                .iter()
                .any(|edge| edge.start().coordinates().unwrap() == &tip)
        );
    }
}

/// The subdivision stack and the returned endpoint list are distinct
/// reservations. A straight cubic must retry as one exact endpoint.
#[test]
fn cubic_storage_preserves_the_failing_table() {
    let point = |x: i32| Point2::new(x.into(), Real::zero());
    let curve = hyperpath::CubicBezier::new(point(0), point(1), point(2), point(3));
    let run = || projection::project_cubic_bezier(&curve, 0.01, "C[2]");
    for (layout, field) in [
        (
            Layout::array::<[[f64; 2]; 4]>(4).unwrap(),
            "C[2] cubic subdivision",
        ),
        (Layout::array::<Point2>(4).unwrap(), "C[2] cubic endpoints"),
    ] {
        allocation(refuse(Some(layout), 0, run).unwrap_err(), field, 1);
    }
    assert_eq!(run().unwrap(), [curve.end().clone()]);
}

/// A quarter turn of radius five with requested sagitta 1/20 needs
/// six chords. Refuse its initial rows and the six-endpoint extension
/// separately. A subsequent exportable profile retains the arc receipt.
#[test]
fn route_storage_keeps_the_arc_segment_and_projection() {
    use super::{MaterializationOptions, MaterializationProjection, route_profile};
    let arc = hyperpath::ExplicitCircularArc::new(
        Point2::origin(),
        Real::from(5),
        Point2::new(5.into(), 0.into()),
        Point2::new(0.into(), 5.into()),
        hyperpath::ArcDirection::Ccw,
        hyperlimit::PredicatePolicy::STRICT,
    )
    .unwrap();
    let route = crate::PcbRoute {
        id: crate::RouteId::new("bend").unwrap(),
        net: crate::NetId::new("N").unwrap(),
        layer: hyperpath::TraceLayer(0),
        width: Real::one(),
        segments: vec![arc.into()],
    };
    let options = MaterializationOptions {
        route_arc_chord_error: 0.05,
        ..Default::default()
    };
    for context in [
        MaterializationContext::STRICT,
        MaterializationContext::APPROXIMATE_512,
    ] {
        let decisions = MaterializationDecisions::new(&context);
        let run = || route_profile(&route, &options, &decisions);
        for (count, label) in [(2, "bend centerline"), (7, "bend[0] arc endpoints")] {
            let table = Layout::array::<Point2>(count).unwrap();
            allocation(refuse(Some(table), 0, run).unwrap_err(), label, count);
        }
        let (profile, receipts) = run().unwrap();
        assert_eq!(profile.boundary_paths().unwrap().len(), 1);
        assert_eq!(
            receipts,
            [MaterializationProjection::CircularRoutePolyline {
                source: "bend".into(),
                chord_error: "0.05".into()
            }]
        );
        assert_eq!(decisions.certainty(), csgrs::GeometryCertainty::Certified);
    }
}
