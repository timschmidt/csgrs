//! Refuse individual split and graph reservations, then retry the
//! original inputs. The thread-local allocator affects only this binary.

#[path = "support/routing_inputs.rs"]
pub mod routing_inputs;
use routing_inputs::{p, r, rq};

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    BezierContactFailure, CubicBezier, LineCubicBezierAlgebraicSupportRoot,
    LineCubicBezierArrangementError, LinePathSegment, arrange_line_segments_with_cubic_beziers,
};
use hypersolve::AlgebraicRootRepresentation;

thread_local! {
    /// Refuse the first matching allocation on the requesting thread.
    static ROW: Cell<Option<Layout>> = const { Cell::new(None) };
}

/// Inject one allocation failure in this integration binary.
struct ContactAllocator;

/// Use system allocation outside the targeted reservation.
#[global_allocator]
static ALLOCATOR: ContactAllocator = ContactAllocator;

// SAFETY: Only the refused request returns null. All successful allocations
// and their matching deallocations reach System with unchanged layouts.
unsafe impl GlobalAlloc for ContactAllocator {
    /// Disarm before returning null so diagnostics and retries can allocate.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if ROW
            .try_with(|row| row.get() == Some(layout) && row.take().is_some())
            .unwrap_or(false)
        {
            std::ptr::null_mut()
        } else {
            unsafe { System.alloc(layout) }
        }
    }

    /// Return each successful allocation to its original allocator.
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

/// Arm a single layout only for the operation. Require a matching
/// request before examining its outcome or allocating diagnostics.
fn refuse<T>(layout: Layout, run: impl FnOnce() -> T) -> T {
    ROW.set(Some(layout));
    let result = run();
    let remaining = ROW.take();
    assert!(remaining.is_none(), "no reservation for {layout:?}");
    result
}

/// Both policies must use certified topology even after a failed attempt.
const POLICIES: [PredicatePolicy; 2] = [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512];

/// The sole root of 2t³−1 in [0,1] requires one solver selection and
/// one retained visit. Neither refusal can remove the crossing.
#[test]
fn refused_contact_row_and_retry() {
    let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))];
    let lines = [LinePathSegment::new(p(0, 1), p(3, 1), PredicatePolicy::STRICT).unwrap()];
    for policy in POLICIES {
        let schedule = || arrange_line_segments_with_cubic_beziers(&lines, &curves, policy);
        for layout in [
            Layout::new::<AlgebraicRootRepresentation>(),
            Layout::new::<LineCubicBezierAlgebraicSupportRoot>(),
        ] {
            let result = refuse(layout, schedule);
            assert_eq!(
                result.unwrap_err(),
                LineCubicBezierArrangementError::ContactFailure(
                    BezierContactFailure::StorageUnavailable
                )
            );
            assert_eq!(schedule().unwrap().algebraic_breakpoints.len(), 1);
        }
    }
}

/// Close (3t, 2t³) with its chord. One midpoint cut makes three
/// edges and two walks with doubled areas ±3.
fn cap() -> [CubicBezier; 2] {
    [
        CubicBezier::new(p(0, 0), p(1, 0), p(2, 0), p(3, 2)),
        CubicBezier::new(
            p(3, 2),
            Point2::new(r(2), rq(4, 3)),
            Point2::new(r(1), rq(2, 3)),
            p(0, 0),
        ),
    ]
}

/// A failed required buffer must stop the entire subdivision. Retry
/// with equivalent fractions and keep the first representation.
#[test]
fn cubic_split_and_graph_storage() {
    use hyperpath::{
        BezierArrangementBreakpoint, BezierArrangementError, BezierParameter,
        CubicBezierArrangementFragment, CubicBezierRealFragment, CurveArrangementCellEdge,
        CurveArrangementCellFace, CurveArrangementCellVertex, CurveArrangementHalfEdge,
        CurveArrangementLoopRoleReport, arrange_cubic_beziers,
    };
    let curves = cap();
    let half = BezierParameter::new(2, 4).unwrap();
    let events = [vec![half, BezierParameter::new(1, 2).unwrap()], vec![]];
    for policy in POLICIES {
        let run = || arrange_cubic_beziers(&curves, &events, policy);
        for layout in [
            Layout::array::<Vec<BezierArrangementBreakpoint>>(2).unwrap(),
            Layout::array::<BezierArrangementBreakpoint>(4).unwrap(),
            Layout::array::<CubicBezierArrangementFragment>(3).unwrap(),
            Layout::array::<CubicBezierRealFragment>(3).unwrap(),
            Layout::array::<CurveArrangementCellVertex>(4).unwrap(),
            Layout::array::<CurveArrangementCellEdge>(4).unwrap(),
            Layout::array::<CurveArrangementHalfEdge>(6).unwrap(),
            Layout::array::<CurveArrangementCellFace>(4).unwrap(),
            Layout::array::<CurveArrangementLoopRoleReport>(2).unwrap(),
            Layout::array::<CubicBezier>(2).unwrap(),
        ] {
            assert_eq!(
                refuse(layout, run).unwrap_err(),
                BezierArrangementError::StorageUnavailable
            );
            let report = run().unwrap();
            assert_eq!(report.curves, curves);
            assert_eq!(report.breakpoints[0].len(), 3);
            assert_eq!(report.breakpoints[0][1].parameter, half);
            assert_eq!(report.fragments.len(), 3);
            assert_eq!(report.fragment_exact.len, 24);
            assert_eq!(report.cell_graph.edges.len(), 3);
            assert_eq!(report.cell_graph.half_edges.len(), 6);
            let faces = &report.cell_graph.faces;
            assert_eq!(faces.len(), 2);
            for area in [-3, 3] {
                assert!(faces.iter().any(|face| face.signed_area_twice == r(area)));
            }
        }
    }
}

/// Refuse the root list during the lone face's interior probe.
/// The graph and depth zero are independent of that optional proof.
#[test]
fn cubic_representative_storage() {
    use hyperpath::{
        BezierParameter, CurveArrangementLoopRoleBlocker as Blocker,
        CurveArrangementLoopRoleClass as Role, arrange_cubic_beziers,
    };
    let curves = cap();
    let events = [vec![BezierParameter::new(1, 2).unwrap()], vec![]];
    for policy in POLICIES {
        let run = || {
            arrange_cubic_beziers(&curves, &events, policy)
                .unwrap()
                .cell_graph
                .loop_roles
                .into_iter()
                .find(|r| r.class == Role::Material)
                .unwrap()
        };
        let role = refuse(Layout::new::<AlgebraicRootRepresentation>(), run);
        assert_eq!(role.containment_depth, Some(0));
        assert!(role.representative.is_none());
        assert_eq!(role.blocker, Some(Blocker::StorageUnavailable));
        let retry = run();
        assert_eq!(retry.containment_depth, Some(0));
        assert!(retry.representative.is_some());
        assert_eq!(retry.blocker, None);
    }
}

/// The endpoint row, the two affine restrictions and the two
/// homogeneous restrictions each require their own reservation.
#[test]
fn quadratic_split_storage() {
    use hyperpath::{
        BezierArrangementBreakpoint, BezierArrangementError, BezierParameter, QuadraticBezier,
        QuadraticBezierArrangementFragment, QuadraticBezierRealFragment, RationalQuadraticBezier,
        RationalQuadraticBezierArrangementFragment, arrange_quadratic_beziers,
        arrange_rational_quadratic_beziers,
    };
    let events = [vec![BezierParameter::new(1, 3).unwrap()]];
    let curves = [QuadraticBezier::new(p(0, 0), p(3, 3), p(6, 0))];
    for policy in POLICIES {
        let run = || arrange_quadratic_beziers(&curves, &events, policy);
        for layout in [
            Layout::array::<BezierArrangementBreakpoint>(2).unwrap(),
            Layout::array::<QuadraticBezierArrangementFragment>(2).unwrap(),
            Layout::array::<QuadraticBezierRealFragment>(2).unwrap(),
            Layout::new::<QuadraticBezier>(),
        ] {
            assert_eq!(
                refuse(layout, run).unwrap_err(),
                BezierArrangementError::StorageUnavailable
            );
            let report = run().unwrap();
            assert_eq!(report.fragment_exact.len, 12);
            assert_eq!(report.fragments.len(), 2);
            assert_eq!(
                report.fragments[0].curve.end(),
                &Point2::new(r(2), rq(4, 3))
            );
            assert_eq!(
                report.fragments[1].curve.start(),
                report.fragments[0].curve.end()
            );
        }
        let conics =
            [RationalQuadraticBezier::new(p(0, 0), p(3, 3), p(6, 0), r(2), policy).unwrap()];
        let run = || arrange_rational_quadratic_beziers(&conics, &events, policy);
        for layout in [
            Layout::array::<RationalQuadraticBezierArrangementFragment>(2).unwrap(),
            Layout::new::<RationalQuadraticBezier>(),
        ] {
            assert_eq!(
                refuse(layout, run).unwrap_err(),
                BezierArrangementError::StorageUnavailable
            );
            let report = run().unwrap();
            assert_eq!(report.fragment_exact.len, 18);
            assert_eq!(report.fragments.len(), 2);
            let cut = &report.fragments[0].end_control;
            assert_eq!(
                (&cut.x, &cut.y, &cut.w),
                (&rq(10, 3), &rq(8, 3), &rq(13, 9))
            );
            assert_eq!(cut, &report.fragments[1].start_control);
        }
    }
}

/// Two opposite caps share endpoints. Their source array has a
/// different layout from the first vertex buffer even when a single
/// rational quadratic happens to have exactly that buffer's size.
#[test]
fn retained_conic_sources() {
    use hyperpath::{
        BezierArrangementError, RationalQuadraticBezier, arrange_rational_quadratic_beziers,
    };
    for policy in POLICIES {
        let caps = [
            RationalQuadraticBezier::new(p(0, 0), p(3, 3), p(6, 0), r(1), policy).unwrap(),
            RationalQuadraticBezier::new(p(6, 0), p(3, -3), p(0, 0), r(1), policy).unwrap(),
        ];
        let run = || arrange_rational_quadratic_beziers(&caps, &[vec![], vec![]], policy);
        assert_eq!(
            refuse(Layout::array::<RationalQuadraticBezier>(2).unwrap(), run).unwrap_err(),
            BezierArrangementError::StorageUnavailable
        );
        let report = run().unwrap();
        assert_eq!(report.curves, caps);
        assert_eq!(report.fragments.len(), 2);
        assert_eq!(report.cell_graph.faces.len(), 2);
        for area in [-24, 24] {
            assert!(
                report
                    .cell_graph
                    .faces
                    .iter()
                    .any(|f| f.signed_area_twice == r(area))
            );
        }
    }
}

/// A full turn has two endpoint visits and one seam after ordering.
/// Both arc schedulers must preserve refusal and replay both walks.
#[test]
fn arc_split_storage() {
    use hyperpath::{
        ArcDirection, CurveArrangementHalfEdge, ExplicitArcArrangementError, ExplicitCircularArc,
        LineArrangementError, arrange_explicit_arcs, arrange_line_segments_with_explicit_arcs,
    };
    let twins = Layout::array::<CurveArrangementHalfEdge>(2).unwrap();
    for policy in POLICIES {
        let a = [ExplicitCircularArc::new(
            p(-7, 2),
            r(3),
            p(-4, 2),
            p(-4, 2),
            ArcDirection::Ccw,
            policy,
        )
        .unwrap()];
        let arcs = || arrange_explicit_arcs(&a, policy);
        let lines = || arrange_line_segments_with_explicit_arcs(&[], &a, policy);
        for layout in [
            Layout::new::<Vec<hyperpath::ExplicitArcArrangementBreakpoint>>(),
            Layout::array::<hyperpath::ExplicitArcArrangementBreakpoint>(2).unwrap(),
            Layout::new::<hyperpath::ExplicitArcArrangementFragment>(),
            Layout::new::<ExplicitCircularArc>(),
            twins,
        ] {
            assert_eq!(
                refuse(layout, arcs).unwrap_err(),
                ExplicitArcArrangementError::StorageUnavailable
            );
            assert_eq!(
                refuse(layout, lines).unwrap_err(),
                LineArrangementError::StorageUnavailable
            );
        }
        assert_eq!(arcs().unwrap().cell_graph.faces.len(), 2);
        assert_eq!(lines().unwrap().cell_graph.faces.len(), 2);
    }
}

/// Every family scheduler must carry a graph refusal to the caller.
/// Combining four disjoint spans needs eight twins
/// after each independent family schedule has succeeded.
#[test]
fn mixed_graph_storage() {
    use hyperpath::{
        CurveArrangementHalfEdge, LineMixedBezierArrangementError as Mixed,
        LineQuadraticBezierArrangementError as Quadratic,
        LineRationalQuadraticBezierArrangementError as Conic, QuadraticBezier,
        RationalQuadraticBezier, arrange_line_segments_with_mixed_beziers,
        arrange_line_segments_with_quadratic_beziers,
        arrange_line_segments_with_rational_quadratic_beziers,
    };
    let twins = Layout::array::<CurveArrangementHalfEdge>(2).unwrap();
    let q = [QuadraticBezier::new(p(0, 0), p(1, 2), p(2, 0))];
    let c = [CubicBezier::new(p(5, 0), p(6, 1), p(7, 2), p(8, 0))];
    for policy in POLICIES {
        let conics =
            [RationalQuadraticBezier::new(p(9, 0), p(10, 1), p(11, 0), r(1), policy).unwrap()];
        let quadratic = || arrange_line_segments_with_quadratic_beziers(&[], &q, policy);
        let cubic = || arrange_line_segments_with_cubic_beziers(&[], &c, policy);
        let conic = || arrange_line_segments_with_rational_quadratic_beziers(&[], &conics, policy);
        let mixed = || arrange_line_segments_with_mixed_beziers(&[], &q, &c, &conics, policy);
        assert_eq!(
            refuse(twins, quadratic).unwrap_err(),
            Quadratic::StorageUnavailable
        );
        assert_eq!(
            refuse(twins, cubic).unwrap_err(),
            LineCubicBezierArrangementError::StorageUnavailable
        );
        assert_eq!(refuse(twins, conic).unwrap_err(), Conic::StorageUnavailable);
        assert_eq!(
            refuse(twins, mixed).unwrap_err(),
            Mixed::Quadratic(Quadratic::StorageUnavailable)
        );
        assert_eq!(
            refuse(Layout::array::<CurveArrangementHalfEdge>(6).unwrap(), mixed).unwrap_err(),
            Mixed::StorageUnavailable
        );
        assert_eq!(
            refuse(
                Layout::array::<hyperpath::MixedCurveFragmentSeparation>(4).unwrap(),
                mixed
            )
            .unwrap_err(),
            Mixed::StorageUnavailable
        );
        let both = [
            q[0].clone(),
            QuadraticBezier::new(p(20, 0), p(21, 2), p(22, 0)),
        ];
        let four = || arrange_line_segments_with_mixed_beziers(&[], &both, &c, &conics, policy);
        assert_eq!(
            refuse(Layout::array::<CurveArrangementHalfEdge>(8).unwrap(), four).unwrap_err(),
            Mixed::StorageUnavailable
        );
        let combined = four().unwrap();
        assert_eq!(combined.cell_graph.half_edges.len(), 8);
        assert_eq!(combined.fragment_separations.len(), 6);
        assert_eq!(combined.quadratic_curves, both);
        assert_eq!(combined.cubic_curves, c);
        assert_eq!(combined.rational_quadratic_curves, conics);
        assert_eq!(quadratic().unwrap().cell_graph.edges.len(), 1);
        assert_eq!(cubic().unwrap().cell_graph.edges.len(), 1);
        assert_eq!(conic().unwrap().cell_graph.edges.len(), 1);
        assert_eq!(mixed().unwrap().cell_graph.edges.len(), 3);
    }
}

/// Changing the storage path must preserve every control occurrence
/// and the constructor counts for each completed restriction schedule.
#[cfg(feature = "dispatch-trace")]
#[test]
fn split_dispatch() {
    use hyperpath::{
        BezierParameter, QuadraticBezier, RationalQuadraticBezier, arrange_cubic_beziers,
        arrange_quadratic_beziers, arrange_rational_quadratic_beziers,
    };
    use hyperreal::dispatch_trace;

    /// Warm the same inputs before checking the measured parent counts.
    fn check<T: std::fmt::Debug + PartialEq>(
        run: impl Fn() -> T,
        zeros: u64,
        ones: u64,
        scans: u64,
    ) {
        let expected = run();
        dispatch_trace::reset();
        let actual = dispatch_trace::with_recording(run);
        let trace = dispatch_trace::take_trace();
        assert_eq!(actual, expected);
        assert_eq!(trace.path_count("real", "constructor", "zero"), zeros);
        assert_eq!(trace.path_count("real", "constructor", "one"), ones);
        assert_eq!(trace.path_count("real", "exact_set_facts", "scan"), scans);
        assert_eq!(trace.correlation_summary().approximation_events, 0);
    }

    let t = |n, d| BezierParameter::new(n, d).unwrap();
    let events = [vec![t(1, 3), t(2, 6), t(0, 1)], vec![t(3, 4), t(1, 1)]];
    let split = [vec![t(1, 2)]];
    let many = [(1..16).rev().map(|i| t(i, 16)).collect::<Vec<_>>()];
    let cubic = [CubicBezier::new(p(2, 4), p(3, 4), p(2, 5), p(2, 4))];
    let controls = [(p(1, 9), p(5, 17), p(9, 9)), (p(9, 9), p(5, 1), p(1, 9))];
    let quadratic = controls
        .clone()
        .map(|(a, b, c)| QuadraticBezier::new(a, b, c));
    for policy in POLICIES {
        let conics = controls
            .clone()
            .map(|(a, b, c)| RationalQuadraticBezier::new(a, b, c, r(1), policy).unwrap());
        check(
            || arrange_quadratic_beziers(&quadratic, &events, policy).unwrap(),
            47,
            25,
            5,
        );
        check(
            || arrange_cubic_beziers(&cubic, &split, policy).unwrap(),
            1149,
            64,
            3,
        );
        check(
            || arrange_rational_quadratic_beziers(&conics, &events, policy).unwrap(),
            156,
            29,
            1,
        );
        check(
            || arrange_cubic_beziers(&cubic, &many, policy).unwrap(),
            9960,
            512,
            17,
        );
        let circle = [hyperpath::ExplicitCircularArc::new(
            p(0, 0),
            r(3),
            p(3, 0),
            p(3, 0),
            hyperpath::ArcDirection::Ccw,
            policy,
        )
        .unwrap()];
        let line = [LinePathSegment::new(p(-4, 0), p(4, 0), policy).unwrap()];
        let remote = [CubicBezier::new(p(15, 0), p(16, 1), p(17, 2), p(18, 0))];
        check(
            || hyperpath::arrange_explicit_arcs(&circle, policy).unwrap(),
            26,
            1,
            1,
        );
        check(
            || hyperpath::arrange_line_segments_with_explicit_arcs(&line, &circle, policy).unwrap(),
            261,
            0,
            7,
        );
        check(
            || {
                hyperpath::arrange_line_segments_with_mixed_beziers(
                    &[],
                    &quadratic[..1],
                    &remote,
                    &[],
                    policy,
                )
                .unwrap()
            },
            46,
            18,
            12,
        );
    }
}
