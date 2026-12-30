//! Exercise the native tensor cache, exact replay and dispatch before and after range preparation.
use super::*;
use crate::geometry::RationalBezierSurface;
use crate::{ArchiveLimits, ArenaModelBuilder, ImportedModel};
use hyperlattice::Matrix4;
use triomphe::Arc;

/// Give one tensor preparation or query fresh entry and structural work limits.
fn graph() -> ExpressionBudget {
    ExpressionBudget::new(1_000_000, 100_000_000)
}
/// Allow bounded exact dyadic stages for an independent range query.
fn arithmetic() -> DyadicBudget {
    DyadicBudget::new(16384, 1_000_000_000_000)
}
/// Construct closed UV or coordinate bounds from two ordered dyadic mantissas.
fn d(lo: i64, hi: i64, exponent: i32) -> DyadicInterval {
    DyadicInterval::new(lo.into(), hi.into(), exponent).unwrap()
}
/// Represent (u,2v,uv) with unit weights and a two-by-two tensor net.
fn patch() -> Surface {
    Surface::rational_bezier(
        vec![
            vec![
                Point3::new(0.into(), 0.into(), 0.into()),
                Point3::new(1.into(), 0.into(), 0.into()),
            ],
            vec![
                Point3::new(0.into(), 2.into(), 0.into()),
                Point3::new(1.into(), 2.into(), 1.into()),
            ],
        ],
        vec![vec![1.into(); 2]; 2],
    )
    .unwrap()
}
/// Borrow the rational Bézier data to observe the homogeneous-control cache for this tensor fixture.
fn native(source: &Surface) -> &RationalBezierSurface {
    let SurfaceGeometry::RationalBezier(surface) = &source.data.geometry else {
        panic!("tensor fixture")
    };
    surface
}

/// Check cache identity across preparation, mid-build exhaustion, cancellation and later native evaluation.
#[test]
fn cold_warm_failed_and_cancelled_preparation_preserve_native_cache_identity() {
    let source = patch();
    assert!(native(&source).homogeneous_controls.get().is_none());
    let cold = prepare_rational_bezier_surface_ranges(&source, &mut graph()).unwrap();
    assert!(native(&source).homogeneous_controls.get().is_none());
    assert!(Arc::ptr_eq(&cold.source.data, &source.data));
    // Fail after native coefficient conversion, while emitting the graph.
    assert!(matches!(
        prepare_rational_bezier_surface_ranges(
            &source,
            &mut ExpressionBudget::new(1_000_000, 1153)
        ),
        Err(SurfaceRangeError::Expression(
            ExpressionError::WorkExhausted
        ))
    ));
    assert!(native(&source).homogeneous_controls.get().is_none());
    let token = hypersolve::work_budget::CancellationToken::new();
    token.cancel();
    let mut cancelled = graph();
    cancelled.cancellation = Some(token);
    assert!(matches!(
        prepare_rational_bezier_surface_ranges(&source, &mut cancelled),
        Err(SurfaceRangeError::Expression(ExpressionError::Cancelled))
    ));
    assert!(native(&source).homogeneous_controls.get().is_none());
    source
        .evaluate_real(&Point2::new(0.into(), 0.into()))
        .unwrap();
    let cache = native(&source).homogeneous_controls.get().unwrap() as *const _;
    let warm = prepare_rational_bezier_surface_ranges(&source, &mut graph()).unwrap();
    assert_eq!(
        native(&source).homogeneous_controls.get().unwrap() as *const _,
        cache
    );
    assert_eq!(
        cold.program().program().definition(),
        warm.program().program().definition()
    );
    let domain = BoxN::new([d(0, 1, 0), d(0, 1, 0)]).unwrap();
    let first = cold
        .enclose(&domain, -64, &mut graph(), &mut arithmetic())
        .unwrap();
    let second = warm
        .enclose(&domain, -64, &mut graph(), &mut arithmetic())
        .unwrap();
    assert!(Arc::ptr_eq(&first.source.data, &source.data));
    assert_eq!(first.evidence().values(), second.evidence().values());
    assert_eq!(
        native(&source).homogeneous_controls.get().unwrap() as *const _,
        cache
    );
}

/// Compare the transformed chart and its exact reconstruction with the independently mapped point and partial vectors.
#[test]
fn affine_transform_reversal_and_exact_reconstruction_feed_the_next_range_query() {
    // Anisotropic affine map (x,y,z)->(2x+3,-y+4,3z-1).
    let transform = Matrix4::new([
        [2.into(), 0.into(), 0.into(), 3.into()],
        [0.into(), (-1).into(), 0.into(), 4.into()],
        [0.into(), 0.into(), 3.into(), (-1).into()],
        [0.into(), 0.into(), 0.into(), 1.into()],
    ]);
    let changed = patch()
        .transformed(&super::super::TransformMetric::new(&transform), true)
        .unwrap();
    let rebuilt = Surface::from_exact_data(changed.exact_data()).unwrap();
    for source in [&changed, &rebuilt] {
        assert!(native(source).homogeneous_controls.get().is_none());
        let prepared = prepare_rational_bezier_surface_ranges(source, &mut graph()).unwrap();
        let report = prepared
            .enclose(
                &BoxN::new([d(1, 1, -2), d(1, 1, -1)]).unwrap(),
                -64,
                &mut graph(),
                &mut arithmetic(),
            )
            .unwrap();
        // u reflection: (5-2u,4-2v,3(1-u)v-1).
        assert_eq!(
            report.coordinates(),
            [&d(9, 9, -1), &d(3, 3, 0), &d(1, 1, -3)]
        );
        assert_eq!(
            report.partials()[0],
            [&d(-2, -2, 0), &d(0, 0, 0), &d(-3, -3, -1)]
        );
        assert_eq!(
            report.partials()[1],
            [&d(0, 0, 0), &d(-2, -2, 0), &d(9, 9, -2)]
        );
        assert!(native(source).homogeneous_controls.get().is_none());
        assert!(Arc::ptr_eq(&report.source.data, &source.data));
    }
}

/// Send a subdivided tensor through a native archive and rederive coordinates, partials and box corners in the child process.
#[test]
fn fresh_process_native_archive_replay_rebuilds_surface_and_range_authority() {
    use crate::geometry::model_replay;
    use std::io::Read;
    /// Signals that the test must read the native archive from standard input.
    const KEY: &str = "HYPERBREP_INTERVAL_SURFACE_REPLAY_CHILD";
    if std::env::var_os(KEY).is_none() {
        let half = (Real::one() / Real::from(2)).unwrap();
        let (left, _) = patch().split_u_at(&half).unwrap();
        let (lower, _) = left.split_v_at(&half).unwrap();
        let mut builder = ArenaModelBuilder::new();
        builder.surface(lower).unwrap();
        let archive = builder.finish().unwrap().to_json().unwrap();
        model_replay::send(
            "geometry::interval_ranges::tests::fresh_process_native_archive_replay_rebuilds_surface_and_range_authority",
            KEY,
            "1",
            &archive,
        );
        return;
    }
    let mut archive = String::new();
    std::io::stdin().read_to_string(&mut archive).unwrap();
    let model = ImportedModel::from_json(&archive, &ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(model.to_json().unwrap(), archive);
    let source = model.surfaces().next().unwrap().1;
    assert!(native(source).homogeneous_controls.get().is_none());
    let prepared = prepare_rational_bezier_surface_ranges(source, &mut graph()).unwrap();
    let report = prepared
        .enclose(
            &BoxN::new([d(0, 1, 0), d(0, 1, 0)]).unwrap(),
            -64,
            &mut graph(),
            &mut arithmetic(),
        )
        .unwrap();
    assert_eq!(
        report.coordinates(),
        [&d(0, 1, -1), &d(0, 1, 0), &d(0, 1, -2)]
    );
    assert_eq!(
        report.partials()[0],
        [&d(1, 1, -1), &d(0, 0, 0), &d(0, 1, -2)]
    );
    assert_eq!(
        report.partials()[1],
        [&d(0, 0, 0), &d(1, 1, 0), &d(0, 1, -2)]
    );
    assert!(native(source).homogeneous_controls.get().is_none());
    assert!(Arc::ptr_eq(&report.source.data, &source.data));
    let projected = report
        .native_bounds(&mut graph(), &mut arithmetic())
        .unwrap();
    assert_eq!(
        projected.bounds().unwrap().maxs,
        Point3::new(
            (Real::one() / Real::from(2)).unwrap(),
            1.into(),
            (Real::one() / Real::from(4)).unwrap()
        )
    );
    model_replay::confirm(KEY);
}

/// Compare complete dispatch snapshots and the nine certified midpoint
/// values under both policies for each cache state and preparation history.
/// Also pin the total sums, differences and products across cache paths.
#[cfg(feature = "dispatch-trace")]
#[test]
fn native_dispatch_and_certainty_survive_preparation_in_fresh_processes() {
    use hyperreal::dispatch_trace;
    /// Selects one cache lifecycle and preparation action in a fresh test process.
    const KEY: &str = "HYPERBREP_INTERVAL_SURFACE_TRACE_CHILD";
    let Ok(mode) = std::env::var(KEY) else {
        for lifecycle in ["cold", "warm"] {
            for action in ["baseline", "prepare", "fail", "cancel"] {
                let output = std::process::Command::new(std::env::current_exe().unwrap())
                    .args([
                        "--exact",
                        "geometry::interval_ranges::tests::native_dispatch_and_certainty_survive_preparation_in_fresh_processes",
                        "--nocapture",
                        "--test-threads=1",
                    ])
                    .env(KEY, format!("{lifecycle}-{action}"))
                    .output()
                    .unwrap();
                assert!(
                    output.status.success(),
                    "{}\n{}",
                    String::from_utf8_lossy(&output.stdout),
                    String::from_utf8_lossy(&output.stderr)
                );
                let stdout = String::from_utf8(output.stdout).unwrap();
                let snapshots = stdout
                    .lines()
                    .filter(|line| line.starts_with("NATIVE_TRACE "))
                    .collect::<Vec<_>>()
                    .join("\n");
                assert_eq!(snapshots.lines().count(), 2);
                // Preparation can warm a shared scalar's write-once arithmetic
                // facts without populating the native homogeneous-control cache.
                // Pin every count for each actual cache lifecycle, including
                // the one first-observation difference; omit no trace fields.
                let expected = match (lifecycle, action) {
                    ("cold", "baseline" | "cancel") => include_str!("trace-cold-baseline.txt"),
                    ("cold", "prepare" | "fail") => include_str!("trace-cold-prepare.txt"),
                    ("warm", "baseline" | "cancel") => include_str!("trace-warm-baseline.txt"),
                    ("warm", "prepare" | "fail") => include_str!("trace-warm-prepare.txt"),
                    _ => unreachable!("enumerated lifecycle"),
                };
                assert_eq!(snapshots, expected.trim_end(), "{lifecycle}-{action}");
            }
        }
        return;
    };
    for policy in [
        hyperlimit::PredicatePolicy::STRICT,
        hyperlimit::PredicatePolicy::APPROXIMATE_512,
    ] {
        let source = patch();
        let half = (Real::one() / Real::from(2)).unwrap();
        let parameter = Point2::new(half.clone(), half);
        let uv = hypercurve::Point2::new(parameter.x.clone(), parameter.y.clone()).into();
        if mode.starts_with("warm-") {
            source.evaluate_real(&parameter).unwrap();
        }
        let prepared = if mode.ends_with("-prepare") {
            Some(prepare_rational_bezier_surface_ranges(&source, &mut graph()).unwrap())
        } else if mode.ends_with("-fail") {
            assert!(matches!(
                prepare_rational_bezier_surface_ranges(
                    &source,
                    &mut ExpressionBudget::new(1_000_000, 1153)
                ),
                Err(SurfaceRangeError::Expression(
                    ExpressionError::WorkExhausted
                ))
            ));
            None
        } else if mode.ends_with("-cancel") {
            let token = hypersolve::work_budget::CancellationToken::new();
            token.cancel();
            let mut cancelled = graph();
            cancelled.cancellation = Some(token);
            assert!(matches!(
                prepare_rational_bezier_surface_ranges(&source, &mut cancelled),
                Err(SurfaceRangeError::Expression(ExpressionError::Cancelled))
            ));
            None
        } else {
            None
        };
        assert_eq!(
            native(&source).homogeneous_controls.get().is_some(),
            mode.starts_with("warm-")
        );
        dispatch_trace::reset();
        let outcome = dispatch_trace::with_recording(|| {
            hypercurve::evaluate_under(policy, || {
                (
                    source.evaluate_real(&parameter).unwrap(),
                    source.partials_at(&uv).unwrap(),
                )
            })
        });
        let snapshot = dispatch_trace::take_trace();
        let certainty = outcome.certainty();
        assert_eq!(certainty, hypercurve::CurveCertainty::Certified);
        let (point, partials) = outcome.certified().unwrap();
        let u = Point3::from(partials.u().try_coordinates().unwrap().clone());
        let v = Point3::from(partials.v().try_coordinates().unwrap().clone());
        let values = [point.x, point.y, point.z, u.x, u.y, u.z, v.x, v.y, v.z]
            .map(|value| value.exact_rational_normal_form().unwrap());
        let half = hyperreal::Rational::from(1) / hyperreal::Rational::from(2);
        assert_eq!(
            values,
            [
                half.clone(),
                1.into(),
                hyperreal::Rational::from(1) / hyperreal::Rational::from(4),
                1.into(),
                0.into(),
                half.clone(),
                0.into(),
                2.into(),
                half
            ]
        );
        // Reusing a rational result replaces one word operation. Keep
        // the workload fixed independently of the per-path snapshots.
        let count = |operation, path| snapshot.path_count("rational", operation, path);
        assert_eq!(
            count("add", "word-sized") + count("linear", "retained-sum"),
            9
        );
        assert_eq!(
            count("sub", "word-sized") + count("linear", "retained-difference"),
            2
        );
        assert_eq!(
            count("mul", "word-sized") + count("mul", "retained-product"),
            6
        );

        // In serial mode libtest writes the test name without a newline.
        println!("\nNATIVE_TRACE {policy:?} {certainty:?} {values:?} {snapshot:?}");
        drop(prepared);
    }
}

/// A refused temporary row must propagate the original geometry error
/// without filling the source cache, even when a retry completes.
#[test]
fn iso_storage_range_grid() {
    let surface = patch();
    let result =
        crate::reservation::with_refused_reservation::<crate::geometry::HomogeneousPoint3, _>(
            1,
            || prepare_rational_bezier_surface_ranges(&surface, &mut graph()),
        );
    assert!(matches!(
        result,
        Err(SurfaceRangeError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::Exhausted
        )))
    ));
    assert!(native(&surface).homogeneous_controls.get().is_none());
    // The v row table and all four u-power tables come after the
    // temporary homogeneous net. No failed conversion warms the source.
    for skip in 0..5 {
        let result =
            crate::reservation::with_refused_reservation::<Vec<hyperreal::Real>, _>(skip, || {
                prepare_rational_bezier_surface_ranges(&surface, &mut graph())
            });
        assert!(matches!(
            result,
            Err(SurfaceRangeError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
        assert!(native(&surface).homogeneous_controls.get().is_none());
    }
    prepare_rational_bezier_surface_ranges(&surface, &mut graph()).unwrap();
    assert!(native(&surface).homogeneous_controls.get().is_none());
}
