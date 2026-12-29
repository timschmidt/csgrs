//! Exhaust every cold chart allocation and verify allocation-free replay.
//!
//! Keep this ordinal probe in its own test executable. Concurrent modeling
//! tests can trigger an unrelated allocation on this thread before
//! the point list, displacing a chart request from the measured sequence.

use csgrs::errors::{ValidationError, ValidationErrorKind};
use hypercurve::UncertaintyReason;
#[path = "../crates/hypermesh/src/test_allocation.rs"]
mod test_allocation;
use test_allocation::refuse;

/// Each n-quarter sweep needs two vectors, a circle and its equation,
/// n−1 intermediate endpoints and n controls. Deny all 2n+3 allocations
/// independently. A retry through a clone must populate the shared cache.
#[test]
fn circular_chart_storage_retries_through_a_clone() {
    use hypercurve::{
        CircularArc2, CurveFamily2, CurveOperation2, ExactCurveError, Point2, PredicatePolicy,
        Real, evaluate_under,
    };
    let points =
        [(2, 0), (0, 2), (-2, 0), (0, -2), (2, 0)].map(|(x, y)| Point2::from_values(x, y));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for n in 1..=4 {
            let arc = || {
                CircularArc2::try_from_center(
                    points[0].clone(),
                    points[n].clone(),
                    Point2::from_values(0, 0),
                    false,
                )
                .unwrap()
            };
            // Warm small exact scalars without warming any arc under test.
            let seed = arc();
            evaluate_under(policy, || seed.rational_bezier_decomposition())
                .certified()
                .unwrap()
                .unwrap();
            for request in 0..2 * n + 3 {
                let arc = arc();
                let alias = arc.clone();
                let run = || {
                    evaluate_under(policy, || arc.rational_bezier_decomposition())
                        .certified()
                        .unwrap()
                };
                let denied = refuse(None, request, run)
                    .expect_err("refusal must block chart construction");
                assert!(matches!(&denied, ExactCurveError::Blocked(b)
                if b.operation() == CurveOperation2::BezierDecomposition
                    && b.family() == Some(CurveFamily2::CircularArc)
                    && b.reason() == UncertaintyReason::StorageUnavailable));
                let error = ValidationError::from(denied.clone());
                assert_eq!(error.kind(), ValidationErrorKind::ResourceUnavailable);
                assert_eq!(
                    std::error::Error::source(&error)
                        .unwrap()
                        .downcast_ref::<ExactCurveError>(),
                    Some(&denied)
                );
                let charts = alias.rational_bezier_decomposition().unwrap();
                assert_eq!(charts.spans().len(), n);
                for (i, point) in points[..=n].iter().enumerate() {
                    let t = (Real::from(i as i32) / Real::from(n as i32)).unwrap();
                    assert_eq!(&charts.point_at(&t).unwrap(), point);
                }
                let (warm, request) = test_allocation::try_refuse(None, 0, run);
                assert_eq!(request, None);
                assert!(std::ptr::eq(charts, warm.unwrap()));
            }
        }
    }
}
