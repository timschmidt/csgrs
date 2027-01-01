//! Count exact scalar work in one process with a fixed query order.

#![cfg(feature = "dispatch-trace")]

use hyperphysics::{
    AxisAlignedBox3, FluidFixture3, FluidMaterial, FluidParticle3, FluidPolicy, ForceAccumulator3,
    ForceContribution3, GjkConfig3, Real, StepReplayReport3, Vector3, gjk_query_3d_with_config,
};

/// Counts in the order of the five calls below. Rational caches and
/// unit shifts have their own events. Check the individual paths so
/// a change in one cannot offset a change in another.
const RATIONAL_PATHS: &[(&str, &str, [u64; 5])] = &[
    ("add", "word-sized", [1, 0, 3, 10, 0]),
    ("arithmetic-reuse", "first-observation", [2, 0, 1, 12, 0]),
    ("div", "word-sized", [0, 2, 0, 0, 0]),
    ("dot_product", "word-sized", [0, 1, 1, 1, 0]),
    (
        "integer-cross-difference",
        "exact-divisible",
        [0, 0, 0, 2, 0],
    ),
    ("integer-cross-difference", "unit-divisor", [0, 0, 5, 5, 0]),
    ("inverse", "pooled-reciprocal", [0, 0, 0, 1, 0]),
    ("linear", "retained-difference", [0, 0, 0, 1, 0]),
    ("linear", "retained-sum", [0, 0, 1, 4, 0]),
    ("mul", "retained-product", [0, 0, 0, 8, 0]),
    ("mul", "retained-secondary-product", [0, 0, 0, 3, 0]),
    ("mul", "word-dyadic-general-cross-cancel", [0, 1, 0, 2, 0]),
    ("mul", "word-sized", [2, 3, 2, 11, 0]),
    ("mul-div", "proven-reduced-word-product", [0, 2, 0, 0, 0]),
    ("neg", "inline-miss", [0, 0, 3, 1, 0]),
    ("neg", "pooled-fraction", [0, 0, 3, 0, 0]),
    ("neg", "pooled-integer", [0, 0, 0, 13, 1]),
    ("square_extraction", "pooled-integer", [0, 0, 0, 1, 0]),
    ("square_extraction", "reuse-observed", [0, 0, 0, 1, 0]),
    ("sub", "word-sized", [0, 0, 0, 4, 0]),
    ("unit-shift", "published-integer", [0, 1, 0, 0, 0]),
    ("unit-shift", "word-complement", [0, 0, 0, 5, 1]),
    ("word-result", "cached-small-dyadic", [0, 1, 0, 0, 0]),
    (
        "word-result",
        "cached-small-general-fraction",
        [0, 1, 0, 0, 0],
    ),
    ("word-result", "cached-small-integer", [3, 4, 2, 21, 1]),
    ("word-result", "uncached-integer-128-255", [0, 0, 0, 3, 0]),
    ("word-result", "uncached-integer-65-127", [0, 0, 0, 2, 0]),
    ("word-result", "unit", [0, 0, 2, 2, 0]),
    ("word-result", "zero", [0, 0, 2, 0, 0]),
];

/// Record only the requested operation, excluding setup and result assertions.
fn check_counts<T>(case: usize, other_events: u64, predicates: u64, run: impl FnOnce() -> T) {
    hyperreal::dispatch_trace::reset();
    let recording = hyperreal::dispatch_trace::recording_scope();
    let _result = run();
    drop(recording);
    let snapshot = hyperreal::dispatch_trace::snapshot_trace();
    let trace = snapshot.correlation_summary();
    let mut rational = 0;
    for &(operation, path, counts) in RATIONAL_PATHS {
        assert_eq!(
            snapshot.path_count("rational", operation, path),
            counts[case],
            "case {case}, {operation}/{path}"
        );
        rational += counts[case];
    }
    assert_eq!(snapshot.layer_count("rational"), rational);
    assert_eq!(trace.dispatch_events, other_events + rational);
    assert_eq!(trace.predicate_events, predicates);
    assert_eq!(trace.approximation_events, 0);
    assert_eq!(trace.unknown_fact_events, 0);
}

/// Compare particle totals, a velocity-first step and three support query exits
/// in one process. The non-rational counts and all predicate counts
/// match the original migration fixture. Keep the boxes alive across
/// queries because rebuilding them changes rational cache reuse.
#[test]
fn physical_reports_preserve_exact_dispatch() {
    let v = |x: i32, y: i32, z: i32| Vector3::new([x.into(), y.into(), z.into()]);
    let a = AxisAlignedBox3::new(v(0, 0, 0), v(1, 1, 1)).unwrap();
    let b = AxisAlignedBox3::new(v(4, 5, 0), v(5, 6, 1)).unwrap();
    let fixture = FluidFixture3::new(
        "tank",
        FluidMaterial::new("water", 1000.into(), 1.into()).unwrap(),
        FluidPolicy::Dfsph,
    )
    .with_particle(FluidParticle3::new("a", v(0, 0, 0), v(2, 0, 0), 3.into(), 1.into()).unwrap())
    .with_particle(FluidParticle3::new("b", v(1, 0, 0), v(0, -5, 0), 4.into(), 1.into()).unwrap());
    let mut forces = ForceAccumulator3::default();
    forces.push(ForceContribution3 {
        source: "force".into(),
        force: v(6, 0, 0),
    });

    check_counts(0, 38, 0, || fixture.particle_totals());
    check_counts(1, 82, 2, || {
        StepReplayReport3::symplectic_euler_replay(
            Real::from(3),
            Real::one(),
            v(0, 0, 0),
            v(1, 0, 0),
            &forces,
        )
        .unwrap()
    });
    check_counts(2, 439, 24, || {
        gjk_query_3d_with_config(&a, &a, GjkConfig3::default()).unwrap()
    });
    check_counts(3, 432, 36, || {
        gjk_query_3d_with_config(&a, &b, GjkConfig3::default()).unwrap()
    });
    check_counts(4, 32, 12, || {
        gjk_query_3d_with_config(
            &a,
            &b,
            GjkConfig3 {
                max_iterations: 0,
                ..Default::default()
            },
        )
        .unwrap()
    });
}
