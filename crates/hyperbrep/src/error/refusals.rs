//! Replay real Hypercurve blockers at optional proof boundaries. The
//! original operation and support must survive the BREP error conversion.
//! These tests exercise consumers, independent of the resources needed
//! by the small successful geometry fixtures.

use hypercurve::{
    BezierFlatteningOptions, CurveCertainty, ExactCurveBlocker, ExactCurveError, ExactCurveResult,
    Point2, PredicatePolicy, QuadraticBezier2, RationalBezier2, UncertaintyReason, evaluate_under,
};
use hyperreal::Real;

/// One exact planar decision to replace after a successful query.
#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Query {
    /// Clip a retained spatial section through one operand's chart.
    RetainedTrim,
    /// Clip a supporting line in the parameter plane of a face.
    LineTrim,
    /// Clip one rational quarter of a full conic on a plane.
    ConicTrim,
    /// Extract the native span of a clipped rational quarter.
    ConicSpan,
    /// Outer chart extents for the face witness grid.
    Bounds,
    /// Outer wire membership of an interior candidate.
    Witness,
    /// Membership of one periodic lift in the filled chart.
    Lift,
    /// Native spans of a projected boundary after clipping.
    Spans,
    /// Directed angle of an arc in the single-disk proof.
    Sweep,
    /// Membership of a chord endpoint in an arc.
    Arc,
    /// Side of a native supporting line before inverse evaluation.
    Side,
    /// Closed retained boundary of a planar tensor cap or hole.
    CapBoundary,
    /// Source definition of a mapped polynomial branch point.
    BranchSource,
    /// First coordinate agreement after evaluating a candidate branch image.
    BranchX,
    /// Second coordinate agreement after the first has succeeded.
    BranchY,
}

thread_local! {
    /// Consume one substitution on the current test thread.
    static NEXT: std::cell::Cell<Option<(Query, ExactCurveBlocker)>> = const { std::cell::Cell::new(None) };
}

impl Query {
    /// Leave other stages and subsequent calls unchanged. Require the
    /// underlying decision to succeed before replacing it.
    pub(crate) fn inject<T>(self, result: ExactCurveResult<T>) -> ExactCurveResult<T> {
        if let Some((target, blocker)) = NEXT.get()
            && self == target
        {
            NEXT.set(None);
            assert!(result.is_ok());
            Err(ExactCurveError::Blocked(blocker))
        } else {
            result
        }
    }
}

/// Run each refusal under both policies. Check the recorded reason,
/// original operation and curve family through the consumer's error type.
/// A missing native representation still permits a fallback or inapplicability.
pub(crate) fn check<T, E>(
    query: Query,
    run: impl Fn() -> Result<T, E>,
    cause: impl Fn(E) -> super::GeometryError,
) {
    let p = Point2::from_values;
    let line = RationalBezier2::try_new(vec![p(0, 0), p(1, 0)], vec![Real::one(); 2]).unwrap();
    let arch = QuadraticBezier2::new(p(0, 0), p(8, 16), p(16, 0));
    let depth =
        BezierFlatteningOptions::try_new((Real::one() / Real::from(8)).unwrap(), 1).unwrap();
    for (error, reason) in [
        (
            line.elevated_to_degree(usize::MAX).unwrap_err(),
            UncertaintyReason::StorageUnavailable,
        ),
        (
            arch.flatten_certified(&depth).unwrap_err(),
            UncertaintyReason::BudgetExhausted,
        ),
        (
            hypercurve::Curve2::try_from(arch)
                .unwrap()
                .native_segment()
                .unwrap_err(),
            UncertaintyReason::Unsupported,
        ),
    ] {
        let ExactCurveError::Blocked(blocker) = error else {
            panic!("{error:?}")
        };
        assert_eq!(blocker.reason(), reason);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let receipt = evaluate_under(policy, || {
                assert!(NEXT.replace(Some((query, blocker))).is_none());
                let result = run();
                assert!(NEXT.take().is_none(), "decision was not reached");
                if reason == UncertaintyReason::Unsupported {
                    assert!(result.is_ok(), "geometric fallback was lost");
                    return;
                }
                let Err(observed) = result else {
                    panic!("success after {reason:?}")
                };
                assert_eq!(
                    cause(observed),
                    super::GeometryError::PlanarCurve(error.clone())
                );
            });
            assert_eq!(receipt.certainty(), CurveCertainty::Certified);
        }
    }
}
