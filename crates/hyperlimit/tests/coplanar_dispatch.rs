//! Run this dispatch baseline in its own process. Concurrent report tests
//! can change which retained rational facts are visible to the measured
//! thread. Keep both policy passes together so the second reuses the
//! original points and any facts learned by the first.

/// Pin the rational predicate calls for one reversed common edge. Changing
/// fact storage and joining decisions must preserve the original dispatch.
#[cfg(feature = "dispatch-trace")]
#[test]
fn coplanar_contact_retains_the_rational_predicate_counts() {
    use hyperlimit::{CoplanarTriangleRelation, Point3, PredicatePolicy};
    use hyperreal::dispatch_trace as trace;

    let [left, right] = [[(0_i64, 0_i64), (4, 0), (0, 4)], [(4, 0), (0, 0), (0, -4)]]
        .map(|triangle| triangle.map(|(x, y)| Point3::new(x.into(), y.into(), 0_i64.into())));
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        trace::reset();
        let report = trace::with_recording(|| {
            hyperlimit::classify_coplanar_triangle_points(left.each_ref(), right.each_ref(), policy)
        });
        let counts = trace::take_trace();
        assert_eq!(report.relation, CoplanarTriangleRelation::Overlapping);
        assert_eq!(counts.dispatch.len(), 3, "{:?}", counts.dispatch);
        assert_eq!(
            counts.path_count("hyperlimit", "compare_reals", "exact-rational"),
            74
        );
        assert_eq!(
            counts.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
            31
        );
        assert_eq!(
            counts.path_count("hyperlimit", "orient2d", "exact-word-rational-det2-filter"),
            30
        );
    }
}
