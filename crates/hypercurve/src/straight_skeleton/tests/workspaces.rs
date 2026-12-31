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

/// Cancel when the result row is reserved. Inspect the inner loop
/// directly so the public boundary cannot hide a missed work poll.
fn cancelled_output<T>(
    len: usize,
    query: impl Fn(&CurveContext) -> CurveResult<Classification<Vec<T>>>,
) {
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let token = CancellationToken::new();
        let attempt = evaluate_with_cancellable_budget(
            policy.predicate_policy(),
            WorkBudget::UNLIMITED,
            &token,
            || {
                let result =
                    interrupt_workspace_for::<T, _>(len, 0, Some(token.clone()), || query(&policy));
                assert!(matches!(
                    result,
                    Err(crate::CurveError::UncertainFiniteCurveProjection {
                        reason: UncertaintyReason::BudgetExhausted
                    })
                ));
            },
        );
        assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
    }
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
    cancelled_output(3, |policy| {
        source.straight_skeleton_vertex_trajectories_with_policy(policy)
    });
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
    let graph = || source.straight_skeleton();
    checked_row::<Junction, _>(3, 0, graph);
    checked_row::<EdgeEventCandidate2, _>(3, 0, graph);
    checked_row::<Option<usize>, _>(3, 0, graph);
    growing::<EdgeEventCandidate2, _>(graph);
    #[cfg(feature = "dispatch-trace")]
    count_dispatch(36, 90, graph);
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
    cancelled_output(2, |policy| {
        source.straight_skeleton_local_arc_events_with_policy(policy)
    });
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
    checked_row::<(Real, Point2), _>(1, 0, run);
    checked_row::<ShapePreservingSupportRecord2, _>(count, 0, run);
    checked_row::<ShapePreservingSupportRecord2, _>(count, 1, run);
    checked_row::<StraightSkeletonNode2, _>(count, 0, run);
    checked_row::<StraightSkeletonNode2, _>(count, 1, run);
    checked_row::<usize, _>(count, 0, run);
    growing::<StraightSkeletonNode2, _>(run);
    growing::<ShapePreservingSupportRecord2, _>(run);
    growing::<usize, _>(run);
    growing::<StraightSkeletonArc2, _>(run);
    checked_row::<Junction, _>(count, 0, run);
    growing::<Junction, _>(run);
    growing::<StraightSkeletonSpliceEvent2, _>(run);
    #[cfg(feature = "dispatch-trace")]
    count_dispatch(8, 37, run);
}

/// Preserve the global contact when retrying after interruption of
/// the prediction state or the final finite-edge squeeze list.
pub(super) fn squeeze(source: &Contour2) {
    let count = source.segments().len();
    let run = || source.straight_skeleton_global_contact_events();
    checked_row::<(Real, Point2), _>(1, 0, run);
    checked_row::<ShapePreservingSupportRecord2, _>(count, 0, run);
    checked_row::<StraightSkeletonNode2, _>(count, 0, run);
    checked_row::<usize, _>(count, 0, run);
    growing::<StraightSkeletonGlobalContactEvent2, _>(run);
    #[cfg(feature = "dispatch-trace")]
    count_dispatch(96, 127, run);
    // The six-edge notch splits into two four-edge children. Interrupt
    // source, trial, contact selection and both children separately.
    let graph = || source.straight_skeleton();
    for skip in 0..2 {
        checked_row::<Junction, _>(count, skip, graph);
        checked_row::<Junction, _>(4, skip, graph);
    }
    checked_row::<RecordedTopologyEvent2, _>(1, 0, graph);
    growing::<RecordedSqueezeEvent2, _>(graph);
    #[cfg(feature = "dispatch-trace")]
    count_dispatch(268, 290, graph);
}

/// At time one the two moving axes meet at (1,1). Refusing the only
/// point must stop the branch selector before it can report no match.
#[test]
fn refused_line_point() {
    let line = |x, y| ShapePreservingSupport2::Line {
        normal_x: r(x),
        normal_y: r(y),
        constant: r(0),
    };
    let (vertical, horizontal) = (line(1, 0), line(0, 1));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || {
            tracked_support_pair_point_at_time(
                &vertical,
                &horizontal,
                &Point2::from_values(0, 0),
                &r(0),
                &r(1),
                RealSign::Positive,
                None,
                &policy,
            )
        };
        for skip in 0..1 {
            assert!(matches!(
                Point2::refuse_storage(skip, run),
                Err(crate::CurveError::StorageUnavailable)
            ));
        }
        assert!(matches!(
            refuse_matching_row::<Point2, _>(1, 0, run),
            Err(crate::CurveError::StorageUnavailable)
        ));
        assert_eq!(run().unwrap(), Ok(Some(Point2::from_values(1, 1))));
    }
}

/// Two circles shrink from six to five with their centers six apart.
/// Recover both signs of the 3–4–5 triangle after a failed reservation.
#[test]
fn refused_circle_points() {
    let circle = |x| ShapePreservingSupport2::Circle {
        center: Point2::from_values(x, 0),
        signed_radius: r(6),
    };
    let (left, right) = (circle(0), circle(6));
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || support_pair_points_at_time(&left, &right, RealSign::Positive, &r(1), &policy);
        for skip in 0..2 {
            assert!(matches!(
                Point2::refuse_storage(skip, run),
                Err(crate::CurveError::StorageUnavailable)
            ));
        }
        assert!(matches!(
            refuse_matching_row::<Point2, _>(2, 0, run),
            Err(crate::CurveError::StorageUnavailable)
        ));
        assert_eq!(
            run().unwrap().unwrap(),
            [Point2::from_values(3, 4), Point2::from_values(3, -4)]
        );
    }
}

/// The vertical lines coincide at x = 2 at time two. Both intersections
/// with the radius-three circle must survive projection to timed contacts.
#[test]
fn refused_parallel_contacts() {
    let supports = [
        ShapePreservingSupport2::Line {
            normal_x: r(1),
            normal_y: r(0),
            constant: r(0),
        },
        ShapePreservingSupport2::Line {
            normal_x: r(-1),
            normal_y: r(0),
            constant: r(-4),
        },
        ShapePreservingSupport2::Circle {
            center: Point2::from_values(2, 0),
            signed_radius: r(5),
        },
    ];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || three_support_events(&supports, RealSign::Positive, &r(0), &policy);
        for skip in 0..2 {
            assert!(matches!(
                Point2::refuse_storage(skip, run),
                Err(crate::CurveError::StorageUnavailable)
            ));
        }
        assert!(matches!(
            refuse_matching_row::<Point2, _>(2, 0, run),
            Err(crate::CurveError::StorageUnavailable)
        ));
        assert!(matches!(
            refuse_matching_row::<(Real, Point2), _>(2, 0, run),
            Err(crate::CurveError::StorageUnavailable)
        ));
        assert_eq!(
            run().unwrap().unwrap(),
            [
                (r(2), Point2::from_values(2, 3)),
                (r(2), Point2::from_values(2, -3))
            ]
        );
    }
}

/// The moving vertical line x = t first touches the shrinking circle
/// at x = 4 − t. Exactly one future contact remains on retry.
#[test]
fn refused_line_tangency() {
    let line = source_support(
        0,
        ShapePreservingSupport2::Line {
            normal_x: r(1),
            normal_y: r(0),
            constant: r(0),
        },
    );
    let circle = source_support(
        1,
        ShapePreservingSupport2::Circle {
            center: Point2::from_values(0, 0),
            signed_radius: r(4),
        },
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run =
            || support_pair_future_tangencies(&line, &circle, RealSign::Positive, &r(0), &policy);
        for skip in 0..1 {
            assert!(matches!(
                Point2::refuse_storage(skip, run),
                Err(crate::CurveError::StorageUnavailable)
            ));
        }
        assert!(matches!(
            refuse_matching_row::<(Real, Point2), _>(1, 0, run),
            Err(crate::CurveError::StorageUnavailable)
        ));
        assert_eq!(run().unwrap().unwrap(), [(r(2), Point2::from_values(2, 0))]);
    }
}

/// With radii 1 + t and 9 − t and center separation four, the two
/// internal tangencies have opposite directions. Return both in time order.
#[test]
fn refused_circle_tangencies() {
    let circle = |x, radius| ShapePreservingSupport2::Circle {
        center: Point2::from_values(x, 0),
        signed_radius: r(radius),
    };
    let (left, right) = (
        source_support(0, circle(0, -1)),
        source_support(1, circle(4, 9)),
    );
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run =
            || support_pair_future_tangencies(&left, &right, RealSign::Positive, &r(0), &policy);
        for skip in 0..2 {
            assert!(matches!(
                Point2::refuse_storage(skip, run),
                Err(crate::CurveError::StorageUnavailable)
            ));
        }
        assert!(matches!(
            interrupt_growth::<(Real, Point2), _>(0, None, run),
            Err(crate::CurveError::StorageUnavailable)
        ));
        assert_eq!(
            run().unwrap().unwrap(),
            [
                (r(2), Point2::from_values(-3, 0)),
                (r(6), Point2::from_values(7, 0))
            ]
        );
    }
}

/// For x = y = t on the shrinking unit circle the time polynomial
/// t² + 2t − 1 has two roots but only √2 − 1 is in the future.
#[test]
fn refused_triple_roots() {
    let supports = [
        ShapePreservingSupport2::Line {
            normal_x: r(1),
            normal_y: r(0),
            constant: r(0),
        },
        ShapePreservingSupport2::Line {
            normal_x: r(0),
            normal_y: r(1),
            constant: r(0),
        },
        ShapePreservingSupport2::Circle {
            center: Point2::from_values(0, 0),
            signed_radius: r(1),
        },
    ];
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run = || three_support_events(&supports, RealSign::Positive, &r(0), &policy);
        assert!(matches!(
            interrupt_workspace_for::<Real, _>(2, 0, None, run),
            Err(crate::CurveError::StorageUnavailable)
        ));
        assert!(matches!(
            interrupt_growth::<Real, _>(0, None, run),
            Err(crate::CurveError::StorageUnavailable)
        ));
        assert!(matches!(
            Point2::refuse_storage(0, run),
            Err(crate::CurveError::StorageUnavailable)
        ));
        let contacts = run().unwrap().unwrap();
        let [(t, point)] = contacts.as_slice() else {
            panic!("one positive root")
        };
        let time = r(2).sqrt().unwrap() - r(1);
        for value in [t, point.x(), point.y()] {
            assert_eq!(compare_reals(value, &time, &policy), Some(Ordering::Equal));
        }
    }
}

/// Refuse source, event and arc storage on the same convex input. A fresh
/// attempt must recover its single three-edge collapse and all bisectors.
#[test]
fn refused_line_graph() {
    let source = contour(&[(0, 0), (4, 0), (0, 4)]);
    let run = || source.straight_skeleton();
    row::<EdgeEventCandidate2, _>(3, run);
    growing::<EdgeEventCandidate2, _>(run);
    checked_row::<StraightSkeletonNode2, _>(3, 0, run);
    checked_row::<usize, _>(1, 0, run);
    growing::<StraightSkeletonNode2, _>(run);
    growing::<StraightSkeletonArc2, _>(run);
    growing::<usize, _>(run);
    #[cfg(feature = "dispatch-trace")]
    count_dispatch(24, 83, run);
    let graph = run().unwrap().into_skeleton().unwrap();
    assert_eq!(graph.nodes().len(), 4);
    assert_eq!(
        graph.nodes()[3].kind(),
        &StraightSkeletonNodeKind2::EdgeEvent {
            collapsed_source_edges: vec![0, 1, 2]
        }
    );
    assert_eq!(graph.arcs().len(), 3);
    for i in 0..3 {
        assert!(
            graph
                .arcs()
                .iter()
                .any(|a| a.start_node() == i && a.end_node() == 3)
        );
    }
}

/// The two split nodes at time one half are joined by a ridge. Refuse
/// both preallocated graph rows and a child cycle, then require the tree.
#[test]
fn refused_split_graph() {
    let source = contour(&[
        (0, 0),
        (6, 0),
        (6, 8),
        (4, 8),
        (4, 1),
        (2, 1),
        (2, 8),
        (0, 8),
    ]);
    let run = || source.straight_skeleton();
    // Populate the small rational pool before matching the queue layout.
    // A cold inverse can request the same 88 bytes on x86-64. The typed
    // workspace check in row also targets the queue independently.
    assert_eq!(run().unwrap().stage(), StraightSkeletonStage2::Complete);
    row::<GeneralLineEvent2, _>(1, run);
    row::<ActiveWavefrontCycle2, _>(1, run);
    growing::<GeneralLineEvent2, _>(run);
    growing::<(usize, StableSplitCandidate2), _>(run);
    #[cfg(feature = "dispatch-trace")]
    count_dispatch(185, 346, run);
    checked_row::<StraightSkeletonNode2, _>(16, 0, run);
    checked_row::<StraightSkeletonArc2, _>(16, 0, run);
    checked_row::<usize, _>(5, 0, run);
    let result = run().unwrap();
    assert_eq!(result.split_event_count(), 2);
    let graph = result.skeleton().unwrap();
    assert_eq!((graph.nodes().len(), graph.arcs().len()), (14, 13));
    assert_eq!(graph.maximum_time(), &r(1));
}

/// A failed bound is a storage error. In particular, it supplies no
/// evidence that a contour's self-contact is geometrically undecided.
#[test]
fn refused_validation_bounds() {
    let source = contour(&[(0, 0), (4, 0), (0, 4)]);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || source.straight_skeleton();
        let expected = evaluate_under(policy, run).certified().unwrap().unwrap();
        assert_eq!(expected.stage(), StraightSkeletonStage2::Complete);
        let refused = evaluate_under(policy, || Point2::refuse_storage(0, run))
            .certified()
            .unwrap();
        assert_storage_blocker(refused, CurveOperation2::StraightSkeleton);
        assert_eq!(
            evaluate_under(policy, run).certified().unwrap().unwrap(),
            expected
        );
    }
    for reason in [
        UncertaintyReason::StorageUnavailable,
        UncertaintyReason::BudgetExhausted,
    ] {
        let failure = self_contact_blocker(Classification::Uncertain(reason)).unwrap_err();
        assert_eq!(failure, storage::proof_error(reason));
    }
    assert_eq!(
        self_contact_blocker(Classification::Uncertain(UncertaintyReason::RealSign)).unwrap(),
        Some(StraightSkeletonBlocker2::UncertainSelfContact)
    );
}

/// The input and its self-contact checks have already succeeded when
/// the builders reserve their first event rows. Observe cancellation
/// inside the search before the public result wrapper can intervene.
#[test]
fn cancelled_line_search() {
    let triangle = contour(&[(0, 0), (4, 0), (0, 4)]);
    let lines = triangle
        .segments()
        .iter()
        .map(|segment| match segment {
            Segment2::Line(line) => line,
            _ => unreachable!(),
        })
        .collect::<Vec<_>>();
    let supports = moving_line_supports(&lines, RealSign::Positive).unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        for general in [false, true] {
            let token = CancellationToken::new();
            let run = || {
                if general {
                    build_general_line_straight_skeleton(
                        &supports,
                        &lines,
                        RealSign::Positive,
                        &policy,
                    )
                } else {
                    build_convex_straight_skeleton(&supports, &lines, &policy)
                }
            };
            let attempt = evaluate_with_cancellable_budget(
                policy.predicate_policy(),
                WorkBudget::UNLIMITED,
                &token,
                || {
                    let result = if general {
                        interrupt_workspace_for::<GeneralLineEvent2, _>(
                            1,
                            0,
                            Some(token.clone()),
                            run,
                        )
                    } else {
                        interrupt_workspace_for::<EdgeEventCandidate2, _>(
                            3,
                            0,
                            Some(token.clone()),
                            run,
                        )
                    };
                    assert!(matches!(
                        result,
                        Err(crate::CurveError::UncertainFiniteCurveProjection {
                            reason: UncertaintyReason::BudgetExhausted
                        })
                    ));
                },
            );
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
            let (graph, groups, ties) = evaluate_under(policy.predicate_policy(), run)
                .certified()
                .unwrap()
                .unwrap()
                .unwrap();
            assert_eq!(
                (graph.nodes().len(), graph.arcs().len(), groups, ties),
                (4, 3, 1, 1)
            );
        }
    }
}
