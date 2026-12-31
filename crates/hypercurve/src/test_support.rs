//! Shared unit-test helpers.

#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
pub(crate) use fixture_order::real_order;

#[path = "../tests/support/scalars.rs"]
mod scalars;
pub(crate) use scalars::terminally_unresolved_zero;

/// Convert signed integer coordinates directly to an exact point.
pub(crate) fn point(x: i32, y: i32) -> crate::Point2 {
    crate::Point2::from_values(x, y)
}

/// Embed a signed integer exactly in scalar expressions.
pub(crate) fn scalar(value: i32) -> crate::Real {
    value.into()
}

/// Construct an exact signed ratio. A zero denominator fails the fixture.
#[track_caller]
pub(crate) fn ratio(numerator: i64, denominator: i64) -> crate::Real {
    (crate::Real::from(numerator) / crate::Real::from(denominator)).unwrap()
}

/// Require certification before consuming the payload. The caller must still
/// check any classification or optional value carried inside the outcome.
#[track_caller]
pub(crate) fn certified<T>(outcome: crate::CurveOutcome<T>) -> T {
    assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
    outcome.value
}

/// Require a certified positive coincidence decision, including for points
/// defined by different constructions or without materialized coordinates.
#[track_caller]
pub(crate) fn assert_same_point(
    first: &crate::CurvePoint2,
    second: &crate::CurvePoint2,
    policy: &crate::CurveContext,
) {
    assert_eq!(
        certified(first.coincides_with_with_policy(second, policy)),
        crate::Classification::Decided(true)
    );
}

/// Shift the chord origin by (4/5, −3/5) so its unit left offset along
/// direction (3,4) recovers the target as a procedural point.
pub(crate) fn displaced_point(
    point: &crate::Point2,
    policy: &crate::CurveContext,
) -> crate::CurvePoint2 {
    use crate::{Point2, Real};
    let start = Point2::new(point.x() + ratio(4, 5), point.y() - ratio(3, 5));
    let end = Point2::new(start.x() + Real::from(3), start.y() + Real::from(4));
    let chord = decided_ok(crate::BezierAlgebraicChord2::try_new(
        start.into(),
        end.into(),
        policy,
    ));
    let (image, _) = crate::BezierAlgebraicChordParallelPoint2::new_pair(
        chord,
        Real::one(),
        Real::zero(),
        Real::zero(),
        policy,
    )
    .unwrap();
    image.into()
}

/// The decided value of a test classification. Uncertainty fails the test at
/// the caller, naming its reason.
#[track_caller]
pub(crate) fn decided<T>(classification: crate::Classification<T>) -> T {
    match classification {
        crate::Classification::Decided(value) => value,
        crate::Classification::Uncertain(reason) => panic!("unexpected uncertainty: {reason:?}"),
    }
}

/// Unwrap a successful result and recover its [decided value](fn@decided).
/// An error or an uncertain classification fails the test at the caller.
#[track_caller]
pub(crate) fn decided_ok<T, E: std::fmt::Debug>(result: Result<crate::Classification<T>, E>) -> T {
    match result {
        Ok(classification) => decided(classification),
        Err(error) => panic!("unexpected error: {error:?}"),
    }
}

/// Construct an algebraic parameter under strict predicates. Coefficients
/// run from the constant term upward. The closed interval must isolate a
/// single root. Any invalid input or undecided step fails the fixture.
#[track_caller]
pub(crate) fn strict_parameter(
    coefficients: Vec<crate::Real>,
    start: crate::Real,
    end: crate::Real,
) -> crate::BezierAlgebraicParameter2 {
    let policy = &crate::CurveContext::STRICT;
    let polynomial = decided_ok(
        crate::BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, policy),
    );
    let interval = decided_ok(crate::BezierParameterInterval::try_new_with_policy(
        start, end, policy,
    ));
    decided_ok(crate::BezierAlgebraicParameter2::try_isolate_with_policy(
        polynomial, interval, policy,
    ))
}

/// Use the positive root of 2t² − 1 for point and derivative projections.
/// The isolating interval [1/2, 1] does not fix an exact rational parameter.
pub(crate) fn sqrt_half_parameter() -> crate::BezierAlgebraicParameter2 {
    strict_parameter(vec![r!(-1), r!(0), r!(2)], r!(1 / 2), r!(1))
}

/// A rational cubic with increasing abscissas and weights 1 through 4.
/// Its parameter midpoint is (49/20, 9/4). Use the same authored controls
/// for line contacts, overlaps and reconstruction after multiple cuts.
pub(crate) fn weighted_cubic() -> crate::RationalBezier2 {
    use crate::Point2;
    crate::RationalBezier2::try_new(
        vec![pt!(0, 0), pt!(1, 3), pt!(3, 3), pt!(4, 0)],
        vec![r!(1), r!(2), r!(3), r!(4)],
    )
    .unwrap()
}

/// The weighted cubic reaches (49/20, 9/4) at t = 1/2. Return along the
/// chord with its midpoint as the quadratic control to close the cycle.
pub(crate) fn cubic_loop(policy: &crate::CurveContext) -> crate::CurveRegionBoundaryLoop2 {
    use crate::{
        BezierParameter2, BezierSplitFragment2, BezierSubcurve2, CurveRegionBoundaryLoop2, Point2,
    };
    let start = BezierParameter2::Exact(r!(0));
    let arc = BezierSplitFragment2::RetainedBezier {
        start: start.clone(),
        end: BezierParameter2::Exact(r!(1 / 2)),
        reversed: false,
        source_curve: BezierSubcurve2::Rational(weighted_cubic()),
        start_image: None,
        end_image: None,
    };
    let chord = BezierSplitFragment2::Materialized {
        start,
        end: BezierParameter2::Exact(r!(1)),
        curve: BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
            Point2::new(r!(49 / 20), r!(9 / 4)),
            Point2::new(r!(49 / 40), r!(9 / 8)),
            pt!(0, 0),
        )),
    };
    CurveRegionBoundaryLoop2::try_new_from_certified_connected_chain(vec![arc, chord], None, policy)
        .unwrap()
}

/// Two positively oriented right triangles, one strictly inside the other.
/// Even-odd fill selects a hole regardless of the input winding.
pub(crate) fn perforated_triangle() -> crate::CurveRegion2 {
    crate::CurveRegion2::try_from_boundary_paths(
        &[triangle_path(0, 10), triangle_path(1, 2)],
        crate::FillRule::EvenOdd,
    )
    .unwrap()
}

/// A positive right triangle with equal legs of length `n` at (x,x).
/// Use small positive lengths and coordinates whose sums fit in i32.
pub(crate) fn triangle_path(x: i32, n: i32) -> crate::CurvePath2 {
    use crate::{CurvePath2, LineSeg2, Point2};
    let v = [(x, x), (x + n, x), (x, x + n)].map(|(x, y)| Point2::from_values(x, y));
    CurvePath2::try_new(
        (0..3)
            .map(|i| {
                LineSeg2::try_new(v[i].clone(), v[(i + 1) % 3].clone())
                    .unwrap()
                    .try_into()
                    .unwrap()
            })
            .collect(),
    )
    .unwrap()
}

/// Deny work explicitly, then check the operation observed that same refusal.
pub(crate) fn after_denial(check: impl FnOnce()) {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

    let refused = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::RootRefinement, 1).unwrap_err();
        check()
    });
    assert_eq!(refused.result.unwrap_err().kind(), WorkKind::RootRefinement);
}

/// Observe one use of qualified geometry, including a blocked decision.
/// End the observation before constructing independent test inputs on
/// the same thread. The caller checks the returned value or error.
#[track_caller]
pub(crate) fn qualified_observation<T>(query: impl FnOnce() -> T) -> T {
    use crate::{CurveCertainty, PredicatePolicy, evaluate_under};

    let outcome = evaluate_under(PredicatePolicy::APPROXIMATE_512, query);
    assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
    outcome.into_unverified()
}

/// Require a qualified decision before and after denied work and a
/// forced strict pass. The strict pass must decline the dependency.
/// Return the retry value for comparison with the geometric oracle.
#[track_caller]
pub(crate) fn qualified_replay<T>(
    query: impl Fn() -> crate::CurveResult<crate::Classification<T>>,
) -> T {
    use crate::{Classification, CurveContext, UncertaintyReason};

    let run = || decided_ok(qualified_observation(&query));
    run();
    after_denial(|| {
        assert!(matches!(
            query(),
            Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted
            ))
        ));
    });
    assert!(matches!(
        CurveContext::APPROXIMATE_512.strict_predicate_pass(&query),
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    ));
    run()
}

/// Build a polynomial with one row per power of x and ascending powers of y within a row.
pub(crate) fn bivariate(rows: &[&[i32]]) -> hypersolve::BivariatePolynomial {
    hypersolve::BivariatePolynomial::new(
        rows.iter()
            .map(|row| row.iter().copied().map(crate::Real::from).collect())
            .collect(),
    )
}
/// Select the positive cube root of 1/2 over the abscissa 1/2.
pub(crate) fn cube_root_half_point() -> crate::CurvePoint2 {
    crate::CurvePointDefinition2::PolynomialFiber {
        equation: bivariate(&[&[0, 0, 0, 1], &[-1]]),
        parameter: ratio(1, 2).into(),
        root: hypersolve::IsolatedRootInterval {
            lower: 0.into(),
            upper: 1.into(),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap()
}

/// A fresh homogeneous quadratic for (2t, t²) with unit weights.
/// Construction projects only the endpoints, leaving the affine net cold.
pub(crate) fn homogeneous_parabola() -> crate::RationalBezier2 {
    let controls = [(0, 0), (1, 0), (2, 1)]
        .map(|(x, y)| crate::HomogeneousControl2::new(scalar(x), scalar(y), scalar(1)));
    crate::RationalBezier2::from_homogeneous_controls(controls.into()).unwrap()
}

/// Start one scoped thread per reader and release them together. Preserve
/// reader order in the results and propagate every worker panic. A WASM
/// host that rejects the first spawn as unsupported runs the same reads
/// serially. That run checks reuse, without claiming concurrency coverage.
pub(crate) fn shared_reads<T: Send>(count: usize, read: impl Fn(usize) -> T + Sync) -> Vec<T> {
    use std::sync::{Barrier, OnceLock};
    use std::thread;

    let start = OnceLock::<Barrier>::new();
    thread::scope(|scope| {
        let mut workers = Vec::with_capacity(count);
        for index in 0..count {
            let start = &start;
            let read = &read;
            match thread::Builder::new().spawn_scoped(scope, move || {
                start.wait().wait();
                read(index)
            }) {
                Ok(worker) => workers.push(worker),
                Err(error)
                    if cfg!(target_family = "wasm")
                        && index == 0
                        && error.kind() == std::io::ErrorKind::Unsupported =>
                {
                    return (0..count).map(read).collect();
                }
                Err(error) => {
                    // Release earlier workers before the scope joins them.
                    start.set(Barrier::new(index.max(1))).unwrap();
                    panic!("could not start reader {index}: {error}");
                }
            }
        }
        start.set(Barrier::new(count)).unwrap();
        workers
            .into_iter()
            .map(|worker| worker.join().unwrap())
            .collect()
    })
}

/// Select the single graph of an integer equation over x in [−1,1]
/// and y in [−2,2]. The fixture must have exactly one branch there.
pub(crate) fn polynomial_graph(rows: &[&[i32]]) -> crate::Curve2 {
    use hypersolve::bivariate_topology::{
        BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
    };

    let topology = decompose_bivariate_curve(
        &bivariate(rows),
        &BivariateCurveDomain {
            first: [(-1).into(), 1.into()],
            second: [(-2).into(), 2.into()],
        },
        BivariateTopologyConfig::default(),
    )
    .unwrap();
    let set = crate::PolynomialCurveSet2::from_topology(
        topology,
        hypersolve::AlgebraicFiberRootIsolationConfig::default(),
    )
    .unwrap();
    assert_eq!(set.curves().len(), 1);
    set.curves()[0].clone()
}

/// The selected graph y = x with source parameter x in [−1,1].
pub(crate) fn polynomial_diagonal() -> crate::Curve2 {
    polynomial_graph(&[&[0, 1], &[-1]])
}

/// Select 1/2 as the only real zero of (1−8t³)² in (−1,1].
/// Omit the scalar witness so comparison with zero reaches the shared
/// root proof and its seven-entry coefficient table.
pub(crate) fn repeated_half_root() -> hypersolve::AlgebraicRootRepresentation {
    use crate::Real;
    let mut parameter =
        hypersolve::AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
    parameter.polynomial_coefficients = [1, 0, 0, -16, 0, 0, 64].map(Real::from).to_vec();
    parameter.interval.lower = Real::from(-1);
    parameter.interval.upper = Real::one();
    parameter.interval.exact_root = None;
    parameter.validation = hypersolve::validate_algebraic_root_representation(
        &parameter,
        hypersolve::PredicatePolicy::STRICT,
    );
    assert!(parameter.is_valid());
    assert!(parameter.has_valid_local_evidence());
    parameter
}

/// Keep the repeated half in its native two-step isolator with a cold
/// Sturm chain. Equal endpoint signs rule out simple sign bisection.
pub(crate) fn repeated_half_parameter() -> crate::BezierAlgebraicParameter2 {
    let root = repeated_half_root();
    strict_parameter(
        root.polynomial_coefficients,
        root.interval.lower,
        root.interval.upper,
    )
}

/// Reject success, invalid geometry, misattributed failures and work
/// exhaustion at a refused reservation in an exact curve operation.
#[track_caller]
pub(crate) fn assert_storage_blocker<T>(
    result: crate::ExactCurveResult<T>,
    kind: crate::CurveOperation2,
) {
    let Err(crate::ExactCurveError::Blocked(blocker)) = result else {
        panic!("expected a storage blocker during {kind:?}")
    };
    assert_eq!(
        blocker.reason(),
        crate::UncertaintyReason::StorageUnavailable
    );
    assert_eq!(blocker.operation(), kind);
}

/// Pin exact rational comparisons and products of one completed query.
/// Neither policy needs an approximation for these fixtures.
pub(crate) fn check_rational_dispatch<T>(counts: (u64, u64), query: impl FnOnce() -> T) -> T {
    #[cfg(feature = "dispatch-trace")]
    {
        use hyperreal::dispatch_trace as trace;
        trace::reset();
        let result = trace::with_recording(query);
        let snapshot = trace::take_trace();
        assert_eq!(
            snapshot.path_count("hyperlimit", "compare_reals", "exact-rational"),
            counts.0
        );
        assert_eq!(
            snapshot.path_count("real", "mul", "exact-rational"),
            counts.1
        );
        assert_eq!(snapshot.correlation_summary().approximation_events, 0);
        result
    }
    #[cfg(not(feature = "dispatch-trace"))]
    {
        let _ = counts;
        query()
    }
}
