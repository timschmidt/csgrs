//! Regression tests for region clipping across independent predicate observations.

use super::*;
use crate::test_support::{after_denial, decided_ok};
use crate::{CurveCertainty, LineSeg2, Point2, QuadraticBezier2};

/// Finish the operation which removed the last boundary before replaying it.
fn qualified_empty() -> CurveRegion2 {
    let policy = CurveContext::APPROXIMATE_512;
    crate::provisional(|| {
        policy.observe_approximate_512();
        CurveRegion2::empty()
            .with_regularized_filled_left_topology(&policy)
            .unwrap()
    })
    .into_unverified()
}

/// A shared chord junction at (1,1) retains its earlier frame policy.
fn qualified_junction() -> CurvePoint2 {
    let policy = CurveContext::APPROXIMATE_512;
    crate::provisional(|| {
        policy.observe_approximate_512();
        crate::BezierAnalyticParallelPoint2::new(
            QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 0))
                .parallel_left(r!(1))
                .unwrap(),
            crate::BezierParameter2::Exact(r!(1 / 2)),
            &policy,
        )
        .into()
    })
    .into_unverified()
}

/// Two unit segments meet at the same retained point, with distinct outer endpoints.
fn connected_chords() -> Vec<Curve2> {
    let policy = &CurveContext::APPROXIMATE_512;
    let join = qualified_junction();
    vec![
        decided_ok(Curve2::try_line_with_policy(
            pt!(0, 1).into(),
            join.clone(),
            policy,
        )),
        decided_ok(Curve2::try_line_with_policy(join, pt!(2, 1).into(), policy)),
    ]
}

/// Require the exact refusal, including the operation which consumed the evidence.
#[track_caller]
fn blocked<T>(result: ExactCurveResult<T>, operation: CurveOperation2, reason: UncertaintyReason) {
    let Err(ExactCurveError::Blocked(blocker)) = result else {
        panic!("expected {operation:?} to block on {reason:?}")
    };
    assert_eq!(blocker.operation(), operation);
    assert_eq!(blocker.reason(), reason);
}

/// No strict proof of the removed faces can be recovered from an empty loop list.
#[test]
fn curve_trim_checks_empty_topology() {
    let source = Curve2::try_from(LineSeg2::try_new(pt!(0, 0), pt!(2, 0)).unwrap()).unwrap();
    let region = qualified_empty();
    blocked(
        source.trim_inside_region(&region),
        CurveOperation2::Subdivision,
        UncertaintyReason::Predicate,
    );
    blocked(
        source.trim_inside_region_with_parameters(&region),
        CurveOperation2::Subdivision,
        UncertaintyReason::Predicate,
    );
    let result = crate::provisional(|| source.trim_inside_region(&region).unwrap());
    assert!(!result.is_certified());
    assert!(result.into_unverified().is_empty());
    assert!(
        source
            .trim_inside_region(&CurveRegion2::empty())
            .unwrap()
            .is_empty()
    );
}

/// Both public curve views and path grouping must account for earlier normalization.
#[test]
fn empty_trim_retains_qualification() {
    let line = Curve2::try_from(LineSeg2::try_new(pt!(0, 0), pt!(2, 0)).unwrap()).unwrap();
    let path = CurvePath2::try_new(vec![line.clone()]).unwrap();
    let region = qualified_empty();
    let policy = &CurveContext::APPROXIMATE_512;
    let pieces = line
        .trim_inside_region_with_parameters_with_policy(&region, policy)
        .unwrap();
    assert!(pieces.value.is_empty());
    assert_eq!(pieces.certainty, CurveCertainty::Approximate512Consumed);
    let paths = path
        .trim_inside_region_with_policy(&region, policy)
        .unwrap();
    assert!(paths.value.is_empty());
    assert_eq!(paths.certainty, CurveCertainty::Approximate512Consumed);
    blocked(
        path.trim_inside_region(&region),
        CurveOperation2::Subdivision,
        UncertaintyReason::Predicate,
    );
    let exact = path
        .trim_inside_region_with_policy(&CurveRegion2::empty(), policy)
        .unwrap();
    assert!(exact.value.is_empty());
    assert_eq!(exact.certainty, CurveCertainty::Certified);
}

/// An exact subpass cannot spend the caller's terminal permission, even on a cached role list.
#[test]
fn strict_subpass_cannot_consume_normalization() {
    let region = qualified_empty();
    let policy = &CurveContext::APPROXIMATE_512;
    assert!(matches!(
        policy.strict_predicate_pass(|| region.loop_roles_raw(policy)),
        Err(crate::CurveError::IncompatiblePredicatePolicy)
    ));
    let result = region.loop_roles_with_policy(policy).unwrap();
    assert!(crate::test_support::decided(result.value).is_empty());
    assert_eq!(result.certainty, CurveCertainty::Approximate512Consumed);
}

/// Every joint needs a valid image even if both incident carriers share its storage.
#[test]
fn shared_trim_junction_needs_a_valid_frame() {
    let path = CurvePath2::try_new_with_policy(connected_chords(), &CurveContext::APPROXIMATE_512)
        .unwrap()
        .value;
    let empty = CurveRegion2::empty();
    blocked(
        path.trim_inside_region(&empty),
        CurveOperation2::Subdivision,
        UncertaintyReason::Unsupported,
    );
    let result = crate::provisional(|| path.trim_inside_region(&empty).unwrap());
    assert!(!result.is_certified());
    assert!(result.into_unverified().is_empty());
}

/// A qualified endpoint is required even for a single segment with no internal joins.
#[test]
fn empty_trim_validates_retained_source() {
    let source = connected_chords().remove(0);
    let empty = CurveRegion2::empty();
    blocked(
        source.trim_inside_region(&empty),
        CurveOperation2::Subdivision,
        UncertaintyReason::Unsupported,
    );
    let result = crate::provisional(|| source.trim_inside_region(&empty).unwrap());
    assert!(!result.is_certified());
    assert!(result.into_unverified().is_empty());
}

/// Connectivity consumes its endpoint policies before caching a path certificate.
#[test]
fn shared_chord_junction_cannot_certify_connectivity() {
    let chords = connected_chords();
    blocked(
        CurvePath2::try_new(chords.clone()),
        CurveOperation2::Construction,
        UncertaintyReason::Unsupported,
    );
    let policy = &CurveContext::APPROXIMATE_512;
    let path = CurvePath2::try_new_with_policy(chords, policy).unwrap();
    assert_eq!(path.certainty, CurveCertainty::Approximate512Consumed);
    assert_eq!(
        crate::curve::validate_curve_path_connectivity(&path.value, &CurveContext::STRICT).unwrap(),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
    assert_eq!(
        policy
            .strict_predicate_pass(|| crate::curve::validate_curve_path_connectivity(
                &path.value,
                policy
            ))
            .unwrap(),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
}

/// A denied predicate is a resource failure even for a point equal to itself.
#[test]
fn path_join_preserves_work_refusal() {
    let policy = &CurveContext::APPROXIMATE_512;
    let join = qualified_junction();
    let compare = || {
        trim_path_points_equal(
            join.clone(),
            join.clone(),
            crate::CurveFamily2::Line,
            policy,
        )
    };
    after_denial(|| {
        blocked(
            compare(),
            CurveOperation2::Subdivision,
            UncertaintyReason::BudgetExhausted,
        );
    });
    assert!(compare().unwrap());
}

/// No clipping API may publish an empty vector after a refused operation.
#[test]
fn empty_trim_preserves_work_refusal_and_retries() {
    let source = Curve2::try_from(LineSeg2::try_new(pt!(0, 0), pt!(2, 0)).unwrap()).unwrap();
    let path = CurvePath2::try_new(vec![source.clone()]).unwrap();
    let empty = CurveRegion2::empty();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        after_denial(|| {
            blocked(
                source.trim_inside_region_with_policy(&empty, &policy),
                CurveOperation2::Subdivision,
                UncertaintyReason::BudgetExhausted,
            );
            blocked(
                path.trim_inside_region_with_policy(&empty, &policy),
                CurveOperation2::Subdivision,
                UncertaintyReason::BudgetExhausted,
            );
        });
        assert!(
            source
                .trim_inside_region_with_policy(&empty, &policy)
                .unwrap()
                .value
                .is_empty()
        );
        assert!(
            path.trim_inside_region_with_policy(&empty, &policy)
                .unwrap()
                .value
                .is_empty()
        );
    }
}

/// An open-path constructor may defer the optional seam proof. Closed queries
/// must admit its endpoints even if their handles are identical.
#[test]
fn structural_seam_does_not_certify_a_qualified_endpoint() {
    let policy = &CurveContext::APPROXIMATE_512;
    let join = qualified_junction();
    let chords = vec![
        decided_ok(Curve2::try_line_with_policy(
            join.clone(),
            pt!(2, 1).into(),
            policy,
        )),
        decided_ok(Curve2::try_line_with_policy(pt!(2, 1).into(), join, policy)),
    ];
    let path = CurvePath2::try_new_with_policy(chords, policy)
        .unwrap()
        .value;
    let closed = |attempt: &CurveContext| crate::curve::curve_path_is_closed(&path, attempt);
    assert_eq!(
        closed(&CurveContext::STRICT),
        Classification::Uncertain(UncertaintyReason::Unsupported)
    );
    let replay = crate::policy::resolve_certified_value(policy, closed);
    assert_eq!(replay.value, Classification::Decided(true));
    assert_eq!(replay.certainty, CurveCertainty::Approximate512Consumed);
}

/// When the terminal is disabled, replay must try the original endpoint
/// witnesses again. The strict comparison does not identify a hidden zero.
#[test]
fn strict_subpass_rechecks_path_certificate() {
    let policy = &CurveContext::APPROXIMATE_512;
    let hidden = Point2::new(crate::test_support::terminally_unresolved_zero(), r!(0));
    let curves = vec![
        Curve2::try_from(LineSeg2::try_new(pt!(-1, 0), pt!(0, 0)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(hidden, pt!(1, 0)).unwrap()).unwrap(),
    ];
    let path = CurvePath2::try_new_with_policy(curves, policy).unwrap();
    assert_eq!(path.certainty, CurveCertainty::Approximate512Consumed);
    let verify = |attempt: &CurveContext| {
        crate::curve::validate_curve_path_connectivity(&path.value, attempt).unwrap()
    };
    let strict = verify(&CurveContext::STRICT);
    assert!(matches!(strict, Classification::Uncertain(_)));
    assert_eq!(policy.strict_predicate_pass(|| verify(policy)), strict);
    let replay = crate::policy::resolve_certified_value(policy, verify);
    assert_eq!(replay.value, Classification::Decided(()));
    assert_eq!(replay.certainty, CurveCertainty::Approximate512Consumed);
}

/// Certifying a shared endpoint, replaying the certificate and checking
/// closure are all decisions, even for native segments with exact vertices.
#[test]
fn denied_connectivity_cannot_use_warm_certificates() {
    let curves = vec![
        Curve2::try_from(LineSeg2::try_new(pt!(0, 0), pt!(1, 0)).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(pt!(1, 0), pt!(0, 0)).unwrap()).unwrap(),
    ];
    let path = CurvePath2::try_new(curves.clone()).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let check = || crate::curve::validate_curve_path_connectivity(&path, &policy).unwrap();
        let closed = || crate::curve::curve_path_is_closed(&path, &policy);
        after_denial(|| {
            blocked(
                CurvePath2::try_new_with_policy(curves.clone(), &policy),
                CurveOperation2::Construction,
                UncertaintyReason::BudgetExhausted,
            );
            assert_eq!(
                check(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
            assert_eq!(
                closed(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(check(), Classification::Decided(()));
        assert_eq!(closed(), Classification::Decided(true));
    }
}

/// Even an exactly matching pair of overlap endpoints cannot clear a
/// denied scope. Replaying the same interval independently proves coverage.
#[test]
fn overlap_coverage_keeps_work_refusal() {
    let source = Curve2::try_from(LineSeg2::try_new(pt!(0, 0), pt!(2, 0)).unwrap()).unwrap();
    let start = CurveParameter2::from(r!(0));
    let end = CurveParameter2::from(r!(1));
    let overlaps = [PendingBoundaryOverlap {
        span_index: 0,
        start: start.clone(),
        end: end.clone(),
    }];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let covered = || {
            fragment_is_covered_by_boundary_overlap(&overlaps, 0, &start, &end, &source, &policy)
        };
        after_denial(|| {
            blocked(
                covered(),
                CurveOperation2::Subdivision,
                UncertaintyReason::BudgetExhausted,
            );
        });
        assert!(covered().unwrap());
    }
}

/// A denied join cannot become malformed topology or a successful display
/// path. Retrying the same source without the denial recovers both endpoints.
#[test]
fn projection_preserves_denied_path_replay() {
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(LineSeg2::try_new(pt!(0, 0), pt!(2, 0)).unwrap()).unwrap(),
    ])
    .unwrap();
    let options = crate::FiniteProjectionOptions::try_new(0.01).unwrap();
    for _ in 0..2 {
        after_denial(|| {
            blocked(
                path.project_to_finite_polyline(&options),
                CurveOperation2::Evaluation,
                UncertaintyReason::BudgetExhausted,
            )
        });
        let line = path.project_to_finite_polyline(&options).unwrap();
        assert!(!line.is_closed());
        assert_eq!(line.points(), &[[0.0, 0.0], [2.0, 0.0]]);
    }
}

/// A qualified junction is an unavailable strict proof. It does not
/// establish a gap in the path or license projecting disconnected pieces.
#[test]
fn projection_preserves_unavailable_junction_evidence() {
    let path = CurvePath2::try_new_with_policy(connected_chords(), &CurveContext::APPROXIMATE_512)
        .unwrap()
        .value;
    let options = crate::FiniteProjectionOptions::try_new(0.01).unwrap();
    blocked(
        path.project_to_finite_polyline(&options),
        CurveOperation2::Evaluation,
        UncertaintyReason::Unsupported,
    );
}
