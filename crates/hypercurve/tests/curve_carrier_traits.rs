//! This integration test is a separate consumer crate with Rust's default
//! recursion limit. A larger limit in the library must not hide a failure to
//! use its native carriers with standard thread and unwind bounds.
//! Treat the compiler's future-incompatibility warning as a test failure.
#![deny(warnings)]

#[cfg(not(all(target_arch = "wasm32", not(target_feature = "atomics"))))]
#[path = "support/semicircle.rs"]
mod semicircle;
#[cfg(not(all(target_arch = "wasm32", not(target_feature = "atomics"))))]
mod support;

use hypercurve::{
    BezierParallel2, BezierParallelVerificationOptions, BoundaryIntersectionResult2, BudgetOutcome,
    Curve2, CurveGeometry2, CurveIntersectionOverlap2, CurveIntersectionResult2,
    CurveParallelFidelityMetric2, CurveParameter2, CurveParameterRange2, CurvePath2,
    CurvePathIntersectionResult2, CurvePoint2, CurvePointDefinition2, CurveRegion2,
    CurveRegionBoundaryLoop2, ExactCurveResult, LineSeg2, NativeBezierFragment2, Point2,
    PolynomialCurveBranch2, Provisional, RationalBezier2, Real,
};

/// Compile only when the carrier satisfies thread transfer, shared access and unwind bounds.
fn standard_traits<T: Send + Sync + std::panic::UnwindSafe + std::panic::RefUnwindSafe>() {}

/// Check the bounds on each native carrier and a mutex-protected collection of regions.
#[test]
fn native_curve_carriers_keep_standard_consumer_traits() {
    standard_traits::<Curve2>();
    standard_traits::<CurvePath2>();
    standard_traits::<CurveRegionBoundaryLoop2>();
    standard_traits::<CurveRegion2>();
    standard_traits::<std::sync::Arc<std::sync::Mutex<Vec<CurveRegion2>>>>();
}

/// Workers may receive a source or a retained fragment before it enters a path.
#[test]
fn individual_sources_and_fragments_keep_standard_consumer_traits() {
    standard_traits::<CurveGeometry2>();
    standard_traits::<RationalBezier2>();
    standard_traits::<BezierParallel2>();
    standard_traits::<NativeBezierFragment2>();
    standard_traits::<hypercurve::CurveParallelFidelity2<'static>>();
    standard_traits::<hypercurve::CurveParallelFidelityTransform2<'static>>();
    standard_traits::<PolynomialCurveBranch2>();
}

/// A worker can transfer the selected point, its replay data and its cuts independently.
#[test]
fn selected_points_and_parameters_keep_standard_consumer_traits() {
    standard_traits::<CurvePoint2>();
    standard_traits::<CurvePointDefinition2>();
    standard_traits::<CurveParameter2>();
    standard_traits::<CurveParameterRange2>();
}

/// Reports can outlive both operands. Include the enclosing policy receipt and failure path.
#[test]
fn intersection_reports_keep_standard_consumer_traits() {
    standard_traits::<CurveIntersectionOverlap2>();
    standard_traits::<CurveIntersectionResult2>();
    standard_traits::<CurvePathIntersectionResult2>();
    standard_traits::<BoundaryIntersectionResult2>();
    standard_traits::<Provisional<ExactCurveResult<CurveIntersectionResult2>>>();
    standard_traits::<BudgetOutcome<Provisional<ExactCurveResult<CurveIntersectionResult2>>>>();
}

/// Reverse a unit parallel, then reuse its bounds and exact-image receipt.
/// Exercise transfer on threaded targets and abandon a consumer operation
/// by panic on unwinding targets. Single-threaded Wasm still checks the
/// reversed curve and its provenance in the calling execution context.
#[test]
fn generated_curve_keeps_source_across_reversal_and_reuse() {
    let source = CurvePath2::try_new(vec![
        LineSeg2::try_new(Point2::from_values(0, 0), Point2::from_values(2, 0))
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    let options =
        BezierParallelVerificationOptions::try_new((Real::one() / Real::from(20)).unwrap(), 16)
            .unwrap();
    let output = source
        .approximate_parallel_blend2d_certified(Real::one(), &options)
        .unwrap();
    let curve = output.path().curves()[0].clone();
    #[cfg(all(target_arch = "wasm32", not(target_feature = "atomics")))]
    let curve = curve.reversed().unwrap();
    #[cfg(not(all(target_arch = "wasm32", not(target_feature = "atomics"))))]
    let curve = std::thread::spawn(move || curve.reversed().unwrap())
        .join()
        .unwrap();
    assert_eq!(
        curve.start().coordinates(),
        Some(&Point2::from_values(2, 1))
    );
    assert_eq!(curve.end().coordinates(), Some(&Point2::from_values(0, 1)));
    let original_bounds = curve.bounds().unwrap();
    #[cfg(panic = "unwind")]
    {
        /// Identifies the intentional unwind after the consumer has checked the bounds.
        struct DiscardOperation;
        let panic = std::panic::catch_unwind(|| {
            assert_eq!(curve.bounds().unwrap(), original_bounds);
            std::panic::panic_any(DiscardOperation);
        })
        .expect_err("the consumer should discard its operation");
        if !panic.is::<DiscardOperation>() {
            std::panic::resume_unwind(panic);
        }
    }
    assert_eq!(curve.bounds().unwrap(), original_bounds);
    let receipt = curve.parallel_fidelity().unwrap();
    assert_eq!(receipt.source_path(), &source);
    assert_eq!(receipt.source_curve_index(), 0);
    assert_eq!(receipt.source_distance(), &Real::one());
    assert_eq!(receipt.metric(), CurveParallelFidelityMetric2::ExactImage);
    assert_eq!(receipt.error_bound(), Real::zero());
}

/// The worker starts strict even inside a provisional caller. Transfer its own
/// receipt with the complete report and retry strictly against the shared arc.
#[test]
#[cfg(not(all(target_arch = "wasm32", not(target_feature = "atomics"))))]
fn complete_worker_report_keeps_its_own_terminal_receipt() {
    use hypercurve::{CurveCertainty, ExactCurveError, UncertaintyReason};

    let (arc, line) = semicircle::ambiguous_semicircle_and_line();
    let worker_arc = arc.clone();
    let worker_line = line.clone();
    let outer = hypercurve::provisional(|| {
        std::thread::spawn(move || {
            assert!(matches!(
                worker_arc.intersect_curve(&worker_line),
                Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::RealSign
            ));
            hypercurve::provisional(|| worker_arc.intersect_curve(&worker_line))
        })
        .join()
        .unwrap()
    });
    let worker = outer
        .certified()
        .expect("the caller made no predicate decisions");
    assert_eq!(worker.certainty(), CurveCertainty::Approximate512Consumed);
    let report = worker.as_unverified().as_ref().unwrap();
    assert!(report.is_complete());
    assert!(!report.is_disjoint());
    assert_eq!(report.contacts().len(), 1);
    assert!(worker.certified().is_none());
    assert!(matches!(
        arc.intersect_curve(&line),
        Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::RealSign
    ));
}
