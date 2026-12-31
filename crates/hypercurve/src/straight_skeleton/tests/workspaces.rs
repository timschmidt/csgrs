//! Deny allocations at exact scheduler rows. Observe the inner error,
//! the enclosing cancellation receipt and a certified retry on the same input.
use super::*;
use crate::bezier_offset::refuse_matching_row;
use crate::storage::{interrupt_growth, interrupt_workspace_for};
use crate::test_support::assert_storage_blocker;
use crate::{
    CancellationToken, CurveOperation2, ExactCurveError, ExactCurveResult, PredicatePolicy,
    UncertaintyReason, WorkBudget, WorkKind, evaluate_under, evaluate_with_cancellable_budget,
};

/// Check the native allocator refusal separately from the typed cancellation
/// hook. A failed allocation must never become an empty prediction.
fn row<T, R: PartialEq + std::fmt::Debug>(len: usize, query: impl Fn() -> ExactCurveResult<R>) {
    assert_storage_blocker(
        refuse_matching_row::<T, _>(len, 0, &query),
        CurveOperation2::StraightSkeleton,
    );
    checked_row::<T, _>(len, 0, query);
}

/// Interrupt a specific occurrence when distinct stages allocate the same
/// layout. A successful retry must recover all original entries in order.
fn checked_row<T, R: PartialEq + std::fmt::Debug>(
    len: usize,
    skip: usize,
    query: impl Fn() -> ExactCurveResult<R>,
) {
    let expected = query().unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        interrupted(policy, |cancel| {
            interrupt_workspace_for::<T, _>(len, skip, cancel, &query)
        });
        assert_eq!(
            evaluate_under(policy, &query).certified().unwrap().unwrap(),
            expected
        );
    }
}

/// On cancellation inspect the query before its caller replaces the result
/// with the exhausted work receipt. Rejection without a token is storage failure.
fn interrupted<R>(
    policy: PredicatePolicy,
    run: impl Fn(Option<CancellationToken>) -> ExactCurveResult<R>,
) {
    let refused = evaluate_under(policy, || run(None)).certified().unwrap();
    assert_storage_blocker(refused, CurveOperation2::StraightSkeleton);
    let token = CancellationToken::new();
    let attempt = evaluate_with_cancellable_budget(policy, WorkBudget::UNLIMITED, &token, || {
        assert!(
            matches!(run(Some(token.clone())), Err(ExactCurveError::Blocked(b))
            if b.operation()==CurveOperation2::StraightSkeleton && b.family().is_none()
            && b.reason()==UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
}

/// The initial oriented supports and vertex trajectories have equal length
/// but different layouts. The first vertex follows the angle bisector x = y.
#[test]
fn refused_oriented_supports() {
    let source = contour(&[(0, 0), (4, 0), (0, 4)]);
    let run = || source.straight_skeleton_vertex_trajectories();
    row::<ShapePreservingSupport2, _>(3, run);
    let paths = run().unwrap();
    assert_eq!(paths.len(), 3);
    assert_eq!(paths[0].source_vertex(), 0);
    assert_eq!(paths[0].left_source_edge(), 2);
    assert_eq!(paths[0].right_source_edge(), 0);
    assert_eq!(paths[0].kind(), StraightSkeletonTrajectoryKind2::Linear);
    assert_eq!(
        paths[0]
            .affine_time()
            .unwrap()
            .evaluate(&Point2::from_values(1, 1)),
        Real::one()
    );
}

/// Refuse the result after the input normals have been constructed.
#[test]
fn refused_trajectory_output() {
    let source = contour(&[(0, 0), (4, 0), (0, 4)]);
    row::<StraightSkeletonVertexTrajectory2, _>(3, || {
        source.straight_skeleton_vertex_trajectories()
    });
}

/// Both lines and moving supports remain necessary for a polygon schedule.
#[test]
fn refused_line_references() {
    let source = contour(&[(0, 0), (4, 0), (0, 4)]);
    row::<&LineSeg2, _>(3, || source.straight_skeleton());
}

/// A global line query must preserve the refusal from its nested schedule.
#[test]
fn refused_moving_lines() {
    let source = contour(&[(0, 0), (4, 0), (0, 4)]);
    row::<MovingSupport2, _>(3, || source.straight_skeleton_global_contact_events());
}

/// No circular event exists, but an allocation failure still blocks the query.
#[test]
fn refused_local_turns() {
    let source = contour(&[(0, 0), (4, 0), (0, 4)]);
    let run = || source.straight_skeleton_local_arc_events();
    row::<bool, _>(3, run);
    checked_row::<bool, _>(3, 1, run);
    assert!(run().unwrap().is_empty());
    #[cfg(feature = "dispatch-trace")]
    {
        count_dispatch(4, 12, run);
        count_dispatch(4, 14, || source.straight_skeleton_splice_events());
    }
}

/// Exercise the first growth of an event or reflex list. The same input
/// must still produce its complete certified output after each interruption.
pub(super) fn growing<T, R: PartialEq + std::fmt::Debug>(query: impl Fn() -> ExactCurveResult<R>) {
    let expected = query().unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        interrupted(policy, |cancel| interrupt_growth::<T, _>(0, cancel, &query));
        assert_eq!(
            evaluate_under(policy, &query).certified().unwrap().unwrap(),
            expected
        );
    }
}

/// The three edges of the sector fill the first support row. Its arc
/// then needs a second row in predecessor, arc, successor order.
pub(super) fn sector(source: &Contour2) {
    let run = || source.straight_skeleton_local_arc_events();
    assert_storage_blocker(
        refuse_matching_row::<ShapePreservingSupport2, _>(3, 1, run),
        CurveOperation2::StraightSkeleton,
    );
    checked_row::<ShapePreservingSupport2, _>(3, 1, run);
    growing::<StraightSkeletonLocalArcEvent2, _>(run);
}

/// A smooth pair emits two independent vanish receipts at one common
/// collapse. Failure to reserve both must never truncate that list.
#[test]
fn refused_smooth_events() {
    let p = Point2::from_values;
    let arc = |x: i32| {
        Segment2::Arc(CircularArc2::try_from_center(p(x, 0), p(-x, 0), p(0, 0), false).unwrap())
    };
    let source = Contour2::try_new(vec![arc(1_i32), arc(-1)]).unwrap();
    let run = || source.straight_skeleton_local_arc_events();
    row::<StraightSkeletonLocalArcEvent2, _>(2, run);
    #[cfg(feature = "dispatch-trace")]
    count_dispatch(3, 1, run);
    let events = run().unwrap();
    assert_eq!(events.len(), 2);
    for (index, event) in events.iter().enumerate() {
        assert_eq!(event.source_edge(), index);
        assert_eq!(event.kind(), StraightSkeletonLocalArcEventKind2::Vanish);
        assert_eq!(event.point(), &p(0, 0));
        assert_eq!(event.time(), &Real::one());
    }
}

/// Two junctions of a radius-five arc and its chord at y=3 trace the
/// parabola x² + 16y − 64 = 0 until they meet at (0,4), at time one.
#[test]
fn refused_conic_branch() {
    let p = Point2::from_values;
    let source = Contour2::try_new(vec![
        Segment2::Arc(CircularArc2::try_from_center(p(4, 3), p(-4, 3), p(0, 0), false).unwrap()),
        Segment2::Line(LineSeg2::try_new(p(-4, 3), p(4, 3)).unwrap()),
    ])
    .unwrap();
    let run = || source.straight_skeleton();
    checked_row::<StraightSkeletonNode2, _>(2, 0, run);
    checked_row::<StraightSkeletonArc2, _>(2, 0, run);
    checked_row::<usize, _>(2, 0, run);
    checked_row::<ShapePreservingSupport2, _>(2, 1, run);
    growing::<StraightSkeletonNode2, _>(run);
    #[cfg(feature = "dispatch-trace")]
    {
        count_dispatch(5, 8, || source.straight_skeleton_local_arc_events());
        count_dispatch(2, 13, || source.straight_skeleton_vertex_trajectories());
    }
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for skip in 0..2 {
            let refusal = evaluate_under(policy, || {
                refuse_matching_row::<StraightSkeletonConicBranch2, _>(1, skip, run)
            });
            assert_storage_blocker(
                refusal.certified().unwrap(),
                CurveOperation2::StraightSkeleton,
            );
        }
        let graph = evaluate_under(policy, run)
            .certified()
            .unwrap()
            .unwrap()
            .into_skeleton()
            .unwrap();
        assert_eq!(graph.arcs().len(), 2);
        assert_eq!(graph.maximum_time(), &r(1));
        assert_eq!(graph.nodes()[2].point(), &p(0, 4));
        for (edge, x) in graph.arcs().iter().zip([4, -4]) {
            let StraightSkeletonArcGeometry2::ConicBranch(branch) = edge.geometry() else {
                panic!("missing parabola")
            };
            assert_eq!(branch.kind(), StraightSkeletonTrajectoryKind2::Parabolic);
            let interior = Point2::new(r(x / 2), crate::test_support::ratio(15, 4));
            assert_eq!(graph.nodes()[edge.start_node()].point(), &p(x, 3));
            assert_eq!(edge.end_node(), 2);
            assert_eq!(
                branch.affine_time().unwrap().evaluate(&interior),
                crate::test_support::ratio(3, 4)
            );
            for point in [p(x, 3), interior, p(0, 4)] {
                assert_eq!(branch.equation().evaluate(&point), Real::zero());
            }
            assert_eq!(branch.affine_time().unwrap().evaluate(&p(0, 4)), r(1));
        }
    }
}

/// Count decisions and zero constructions after the same successful warm query used in the release
/// comparison. No predicate may be added to establish storage availability.
#[cfg(feature = "dispatch-trace")]
fn count_dispatch<T>(expected: u64, zeros: u64, query: impl Fn() -> ExactCurveResult<T>) {
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        evaluate_under(policy, || {
            query().unwrap();
            dispatch_trace::reset();
            dispatch_trace::with_recording(&query).unwrap();
            let trace = dispatch_trace::take_trace();
            assert_eq!(trace.layer_count("hyperlimit"), expected);
            assert_eq!(trace.path_count("real", "constructor", "zero"), zeros);
        })
        .certified()
        .unwrap();
    }
}

/// Refuse each stage of the independent trial transition for the reflex
/// fixture, including the row copy and extra slots for the generated arc.
pub(super) fn splice(source: &Contour2) {
    let count = source.segments().len();
    let run = || source.straight_skeleton_splice_events();
    checked_row::<ShapePreservingSupportRecord2, _>(count, 0, run);
    checked_row::<ShapePreservingSupportRecord2, _>(count, 1, run);
    checked_row::<StraightSkeletonNode2, _>(count, 0, run);
    checked_row::<StraightSkeletonNode2, _>(count, 1, run);
    checked_row::<usize, _>(count, 0, run);
    growing::<StraightSkeletonNode2, _>(run);
    growing::<ShapePreservingSupportRecord2, _>(run);
    growing::<usize, _>(run);
    growing::<StraightSkeletonArc2, _>(run);
    growing::<StraightSkeletonSpliceEvent2, _>(run);
    #[cfg(feature = "dispatch-trace")]
    count_dispatch(8, 37, run);
}

/// Preserve the global contact when retrying after interruption of
/// the prediction state or the final finite-edge squeeze list.
pub(super) fn squeeze(source: &Contour2) {
    let count = source.segments().len();
    let run = || source.straight_skeleton_global_contact_events();
    checked_row::<ShapePreservingSupportRecord2, _>(count, 0, run);
    checked_row::<StraightSkeletonNode2, _>(count, 0, run);
    checked_row::<usize, _>(count, 0, run);
    growing::<StraightSkeletonGlobalContactEvent2, _>(run);
    #[cfg(feature = "dispatch-trace")]
    count_dispatch(96, 127, run);
}
