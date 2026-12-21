//! Count exact scalar work in one process with a fixed query order.

#![cfg(feature = "dispatch-trace")]

use hyperphysics::{
    AxisAlignedBox3, FluidFixture3, FluidMaterial, FluidParticle3, FluidPolicy, ForceAccumulator3,
    ForceContribution3, GjkConfig3, Real, StepReplayReport3, Vector3, gjk_query_3d_with_config,
};

/// Record only the requested operation, excluding setup and result assertions.
fn check_counts<T>(dispatch: u64, predicates: u64, run: impl FnOnce() -> T) {
    hyperreal::dispatch_trace::reset();
    let recording = hyperreal::dispatch_trace::recording_scope();
    let _result = run();
    drop(recording);
    let trace = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
    assert_eq!(trace.dispatch_events, dispatch);
    assert_eq!(trace.predicate_events, predicates);
    assert_eq!(trace.approximation_events, 0);
    assert_eq!(trace.unknown_fact_events, 0);
}

/// Compare particle totals, a velocity-first step and three support query exits
/// with their recorded dispatch counts before the API migration.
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

    check_counts(46, 0, || fixture.particle_totals());
    check_counts(97, 2, || {
        StepReplayReport3::symplectic_euler_replay(
            Real::from(3),
            Real::one(),
            v(0, 0, 0),
            v(1, 0, 0),
            &forces,
        )
        .unwrap()
    });
    check_counts(459, 24, || {
        gjk_query_3d_with_config(&a, &a, GjkConfig3::default()).unwrap()
    });
    check_counts(531, 36, || {
        gjk_query_3d_with_config(&a, &b, GjkConfig3::default()).unwrap()
    });
    check_counts(33, 12, || {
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
