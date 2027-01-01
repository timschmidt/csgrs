//! GJK preserves projection refusal across its support-map boundary.

#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

use hyperphysics::{
    AxisAlignedBox3, GjkClassification3, PhysicsError, Real, Vector3, gjk_query_3d,
};
use hypersolve::SimplexProjectionError;
use std::alloc::Layout;

/// The first projection needs a singleton subset. Refusing that index
/// stops the query before contact or separation can be reported.
#[test]
fn projection_storage_and_retry() {
    let point = |x: i32| {
        let v = Vector3::new([Real::from(x), Real::zero(), Real::zero()]);
        AxisAlignedBox3::new(v.clone(), v).unwrap()
    };
    let a = point(1);
    let b = point(4);
    let query = || gjk_query_3d(&a, &b);
    let stopped = test_allocation::refuse(Some(Layout::new::<usize>()), 0, query);
    assert!(matches!(
        stopped,
        Err(PhysicsError::SimplexProjection(
            SimplexProjectionError::StorageUnavailable
        ))
    ));
    let retry = query().unwrap();
    assert_eq!(retry.classification, GjkClassification3::Separated);
    assert_eq!(retry.squared_distance, Some(Real::from(9)));
    assert_eq!(retry.distance, Some(Real::from(3)));
}
