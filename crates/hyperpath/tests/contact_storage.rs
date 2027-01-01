//! Refuse individual split and graph reservations, then retry the
//! original inputs. The thread-local allocator affects only this binary.

#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
#[path = "support/routing_inputs.rs"]
pub mod routing_inputs;
use fixture_order::real_order;

use routing_inputs::{p, r, rq};

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{
    BezierContactFailure, CubicBezier, LineArrangementBreakpoint, LineArrangementError,
    LineCubicBezierAlgebraicSupportRoot, LineCubicBezierArrangementError, LinePathSegment,
    arrange_line_segments, arrange_line_segments_with_cubic_beziers,
};
use hypersolve::AlgebraicRootRepresentation;

thread_local! {
    /// Requested layout and count of earlier matching rows to pass through.
    static ROW: Cell<Option<(Layout, usize)>> = const { Cell::new(None) };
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
            .try_with(|row| {
                let Some((target, skip)) = row.get() else {
                    return false;
                };
                if target != layout {
                    return false;
                }
                row.set(skip.checked_sub(1).map(|left| (target, left)));
                skip == 0
            })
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
    refuse_after(layout, 0, run)
}

/// Allow earlier tables of the same size to reach the system allocator.
/// The targeted request must still occur on this thread.
fn refuse_after<T>(layout: Layout, skip: usize, run: impl FnOnce() -> T) -> T {
    ROW.set(Some((layout, skip)));
    let result = run();
    let remaining = ROW.take();
    assert!(remaining.is_none(), "no reservation for {layout:?}");
    result
}

/// Both policies must use certified topology even after a failed attempt.
const POLICIES: [PredicatePolicy; 2] = [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512];

/// The sole root of 2t³−1 in `[0,1]` requires one solver selection and
/// one retained visit. Refusing the variable or constraint table,
/// the root list or the mapped visit must preserve the failure.
#[test]
fn refused_contact_row_and_retry() {
    let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))];
    let lines = [LinePathSegment::new(p(0, 1), p(3, 1), PredicatePolicy::STRICT).unwrap()];
    for policy in POLICIES {
        let schedule = || arrange_line_segments_with_cubic_beziers(&lines, &curves, policy);
        // A single solver variable and a single represented root can
        // have identical layouts. Refuse each in construction order.
        let rows = [
            Layout::new::<hypersolve::Variable>(),
            Layout::new::<hypersolve::Constraint>(),
            Layout::new::<AlgebraicRootRepresentation>(),
            Layout::new::<LineCubicBezierAlgebraicSupportRoot>(),
        ];
        for (i, &layout) in rows.iter().enumerate() {
            let skip = rows[..i]
                .iter()
                .filter(|&&earlier| earlier == layout)
                .count();
            let result = refuse_after(layout, skip, schedule);
            assert_eq!(
                result.unwrap_err(),
                LineCubicBezierArrangementError::ContactFailure(
                    BezierContactFailure::StorageUnavailable
                )
            );
            assert_eq!(schedule().unwrap().algebraic_breakpoints.len(), 1);
        }
        #[cfg(feature = "dispatch-trace")]
        check(
            || schedule().unwrap(),
            if cfg!(debug_assertions) { 381 } else { 377 },
            35,
            4,
        );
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

/// Warm the same inputs before checking the measured parent counts.
#[cfg(feature = "dispatch-trace")]
fn check<T: std::fmt::Debug + PartialEq>(run: impl Fn() -> T, zeros: u64, ones: u64, scans: u64) {
    use hyperreal::dispatch_trace;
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

/// Changing the storage path must preserve every control occurrence
/// and the constructor counts for each completed restriction schedule.
#[cfg(feature = "dispatch-trace")]
#[test]
fn split_dispatch() {
    use hyperpath::{
        BezierParameter, QuadraticBezier, RationalQuadraticBezier, arrange_cubic_beziers,
        arrange_quadratic_beziers, arrange_rational_quadratic_beziers,
    };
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

/// Build integer lines before arming the allocator or counting decisions.
fn line(policy: PredicatePolicy) -> impl Fn(i64, i64, i64, i64) -> LinePathSegment {
    move |x, y, u, v| LinePathSegment::new(p(x, y), p(u, v), policy).unwrap()
}

/// The first four inputs close a square. The last two cross at its center.
fn divided_square(policy: PredicatePolicy) -> [LinePathSegment; 6] {
    let l = line(policy);
    [
        l(0, 0, 6, 0),
        l(6, 0, 6, 6),
        l(6, 6, 0, 6),
        l(0, 6, 0, 0),
        l(0, 0, 6, 6),
        l(6, 0, 0, 6),
    ]
}

/// A partial overlap followed by the reverse of the first source.
fn reversed_overlap(policy: PredicatePolicy) -> [LinePathSegment; 3] {
    let l = line(policy);
    [l(6, 0, 0, 0), l(2, 0, 8, 0), l(0, 0, 6, 0)]
}

/// Refuse split, incidence and walk storage. On retry each diagonal
/// reaches the center and each directed edge belongs to one of five walks.
#[test]
fn line_split_and_graph_storage() {
    use hyperpath::{
        LineArrangementCellEdge, LineArrangementCellFace, LineArrangementCellFaceClass,
        LineArrangementCellVertex, LineArrangementEvent, LineArrangementFragment,
        LineArrangementHalfEdge,
    };
    for policy in POLICIES {
        let square = divided_square(policy);
        let run = || arrange_line_segments(&square, policy);
        for layout in [
            Layout::array::<Vec<LineArrangementBreakpoint>>(6).unwrap(),
            Layout::array::<LineArrangementBreakpoint>(2).unwrap(),
            Layout::array::<LineArrangementBreakpoint>(4).unwrap(),
            Layout::array::<LineArrangementEvent>(4).unwrap(),
            Layout::array::<LineArrangementFragment>(8).unwrap(),
            Layout::array::<LineArrangementCellVertex>(4).unwrap(),
            Layout::array::<LineArrangementCellEdge>(4).unwrap(),
            Layout::array::<LineArrangementHalfEdge>(16).unwrap(),
            Layout::array::<bool>(16).unwrap(),
            Layout::array::<LinePathSegment>(6).unwrap(),
        ] {
            assert_eq!(
                refuse(layout, run).unwrap_err(),
                LineArrangementError::StorageUnavailable
            );
            let report = run().unwrap();
            assert_eq!(report.segments, square);
            assert_eq!(report.events.len(), 15);
            assert_eq!(report.events[14].point, Some(p(3, 3)));
            assert_eq!(report.fragments.len(), 8);
            assert_eq!(report.facts.endpoint_exact.len, 24);
            assert_eq!(report.facts.fragment_exact.len, 32);
            for row in &report.breakpoints[4..] {
                assert_eq!(row.len(), 3);
                assert_eq!(row[1].point, p(3, 3));
                assert_eq!(row[1].parameter_numerator, r(36));
                assert_eq!(row[1].parameter_denominator, r(72));
            }
            let graph = report.cell_graph;
            assert_eq!(graph.vertices.len(), 5);
            assert_eq!(graph.edges.len(), 8);
            assert_eq!(graph.half_edges.len(), 16);
            assert_eq!(graph.faces.len(), 5);
            let mut used = [false; 16];
            let mut exterior = 0;
            for face in &graph.faces {
                let (len, area) = match face.class {
                    LineArrangementCellFaceClass::Exterior => {
                        exterior += 1;
                        (4, -72)
                    }
                    LineArrangementCellFaceClass::Bounded => (3, 18),
                };
                assert_eq!(face.half_edges.len(), len);
                assert_eq!(face.signed_area_twice, r(area));
                for (i, &id) in face.half_edges.iter().enumerate() {
                    assert!(!std::mem::replace(&mut used[id], true));
                    let edge = &graph.half_edges[id];
                    let next = face.half_edges[(i + 1) % len];
                    assert_eq!(edge.next, Some(next));
                    assert_eq!(edge.to, graph.half_edges[next].from);
                    assert_eq!(graph.half_edges[edge.twin].twin, id);
                }
            }
            assert_eq!(exterior, 1);
            assert_eq!(used, [true; 16]);
        }
        // Leave out the diagonals so an earlier edge growth cannot
        // consume the face layout on a 64-bit host.
        let run = || arrange_line_segments(&square[..4], policy);
        let faces = Layout::array::<LineArrangementCellFace>(4).unwrap();
        assert_eq!(
            refuse(faces, run).unwrap_err(),
            LineArrangementError::StorageUnavailable
        );
        let graph = run().unwrap().cell_graph;
        assert_eq!(graph.faces.len(), 2);
        for area in [-72, 72] {
            assert!(graph.faces.iter().any(|f| f.signed_area_twice == r(area)));
        }
    }
}

/// The common interval follows the first source. All three visits
/// survive on one edge and the two leaves backtrack without a face.
#[test]
fn line_overlap_storage() {
    for policy in POLICIES {
        let lines = reversed_overlap(policy);
        let run = || arrange_line_segments(&lines, policy);
        for layout in [
            Layout::array::<Point2>(4).unwrap(),
            Layout::array::<LineArrangementBreakpoint>(4).unwrap(),
        ] {
            assert_eq!(
                refuse(layout, run).unwrap_err(),
                LineArrangementError::StorageUnavailable
            );
            let report = run().unwrap();
            for (event, end) in report.events.iter().zip([2, 0]) {
                let overlap = event.overlap.as_ref().unwrap();
                assert_eq!(overlap.start(), &p(6, 0));
                assert_eq!(overlap.end(), &p(end, 0));
            }
            assert_eq!(report.fragments.len(), 6);
            let graph = report.cell_graph;
            assert_eq!(graph.edges.len(), 3);
            assert_eq!(graph.edges[0].fragments, [0, 2, 5]);
            assert_eq!(graph.edges[1].fragments, [1, 4]);
            assert_eq!(graph.edges[2].fragments, [3]);
            assert!(graph.faces.is_empty());
            assert_eq!(
                graph
                    .half_edges
                    .iter()
                    .filter(|edge| edge.next == Some(edge.twin))
                    .count(),
                2
            );
        }
    }
}

/// The mixed scheduler runs its line/arc pass even with no arcs.
#[test]
fn line_storage_in_mixed_schedule() {
    use hyperpath::{LineMixedBezierArrangementError, arrange_line_segments_with_mixed_beziers};
    for policy in POLICIES {
        let square = divided_square(policy);
        let run = || arrange_line_segments_with_mixed_beziers(&square[4..], &[], &[], &[], policy);
        let layout = Layout::array::<LineArrangementBreakpoint>(4).unwrap();
        assert_eq!(
            refuse(layout, run).unwrap_err(),
            LineMixedBezierArrangementError::Arc(LineArrangementError::StorageUnavailable)
        );
        let report = run().unwrap();
        assert_eq!(report.line_pair_events[0].point, Some(p(3, 3)));
        assert_eq!(report.line_fragments.len(), 4);
    }
}

/// Preserve the measured line and line/arc schedules, including
/// multiway crossings, overlap deduplication and zero-area walks.
#[cfg(feature = "dispatch-trace")]
#[test]
fn line_dispatch() {
    use hyperpath::{ArcDirection, ExplicitCircularArc, arrange_line_segments_with_explicit_arcs};
    for policy in POLICIES {
        let l = line(policy);
        let square = divided_square(policy);
        let overlap = reversed_overlap(policy);
        let fan = [
            l(-3, -3, 3, 3),
            l(3, -3, -3, 3),
            l(0, -3, 0, 3),
            l(-3, 0, 3, 0),
        ];
        let grid = [
            l(0, 0, 6, 0),
            l(0, 3, 6, 3),
            l(0, 6, 6, 6),
            l(0, 0, 0, 6),
            l(3, 0, 3, 6),
            l(6, 0, 6, 6),
        ];
        let circle =
            [
                ExplicitCircularArc::new(
                    p(0, 0),
                    r(3),
                    p(3, 0),
                    p(3, 0),
                    ArcDirection::Ccw,
                    policy,
                )
                .unwrap(),
            ];
        for (lines, zeros, scans) in [
            (&square[4..5], 5, 3),
            (&square[4..], 50, 6),
            (&square[..], 283, 10),
            (&overlap[..], 145, 11),
            (&fan[..], 297, 10),
            (&grid[..], 388, 14),
        ] {
            check(
                || arrange_line_segments(lines, policy).unwrap(),
                zeros,
                0,
                scans,
            );
        }
        check(
            || arrange_line_segments_with_explicit_arcs(&overlap, &circle, policy).unwrap(),
            239,
            1,
            14,
        );
    }
}

/// A failed walk reservation publishes no faces. An empty request
/// remains valid and a retry keeps both orientations of each component.
#[test]
fn line_nested_walk_storage() {
    use hyperpath::LineArrangementHalfEdge;
    for policy in POLICIES {
        let l = line(policy);
        let mut lines = divided_square(policy)[..4].to_vec();
        lines.extend([l(2, 2, 4, 2), l(4, 2, 4, 4), l(4, 4, 2, 4), l(2, 4, 2, 2)]);
        let run = || arrange_line_segments(&lines, policy);
        let layout = Layout::array::<LineArrangementHalfEdge>(16).unwrap();
        assert_eq!(
            refuse(layout, run).unwrap_err(),
            LineArrangementError::StorageUnavailable
        );
        let empty = arrange_line_segments(&[], policy).unwrap();
        assert_eq!(empty.facts.endpoint_exact.len, 0);
        assert!(!empty.facts.fragment_exact.all_exact_rational);
        assert!(empty.cell_graph.half_edges.is_empty());
        assert!(empty.cell_graph.faces.is_empty());
        let graph = run().unwrap().cell_graph;
        assert_eq!(graph.faces.len(), 4);
        for (edges, area) in [(0..4, 72), (4..8, 8)] {
            for signed in [area, -area] {
                let walk = graph
                    .faces
                    .iter()
                    .find(|face| face.signed_area_twice == r(signed))
                    .unwrap();
                let mut ids = walk
                    .half_edges
                    .iter()
                    .map(|&i| graph.half_edges[i].edge)
                    .collect::<Vec<_>>();
                ids.sort_unstable();
                assert!(ids.into_iter().eq(edges.clone()));
            }
        }
    }
}

/// One input of each kind, with a single transverse crossing. Seed two
/// visits on each side, then grow both rows and emit two fragments each.
fn family_layouts<L, C, E, F, G>() -> [Layout; 8] {
    [
        Layout::array::<L>(2).unwrap(),
        Layout::array::<C>(2).unwrap(),
        Layout::array::<L>(4).unwrap(),
        Layout::array::<C>(4).unwrap(),
        Layout::array::<E>(4).unwrap(),
        Layout::array::<F>(2).unwrap(),
        Layout::array::<G>(2).unwrap(),
        Layout::new::<LinePathSegment>(),
    ]
}

/// The vertical line cuts each curve at one half. Retries must retain
/// both restrictions in the original chart, including the conic weight.
#[test]
fn family_split_storage() {
    use hyperpath::{
        CubicBezierRealBreakpoint, CubicBezierRealFragment, LineCubicBezierArrangementEvent,
        LineQuadraticBezierArrangementError, LineQuadraticBezierArrangementEvent,
        LineRationalQuadraticBezierArrangementError, LineRationalQuadraticBezierArrangementEvent,
        MixedConicLineArrangementBreakpoint, MixedConicLineArrangementFragment,
        MixedCubicLineArrangementBreakpoint, MixedCubicLineArrangementFragment,
        MixedLineArrangementBreakpoint, MixedLineArrangementFragment, QuadraticBezier,
        QuadraticBezierRealBreakpoint, QuadraticBezierRealFragment, RationalQuadraticBezier,
        RationalQuadraticBezierRealBreakpoint, RationalQuadraticBezierRealFragment,
        arrange_line_segments_with_quadratic_beziers,
        arrange_line_segments_with_rational_quadratic_beziers,
    };
    for policy in POLICIES {
        let lines = [line(policy)(3, -1, 3, 5)];
        let q = [QuadraticBezier::new(p(0, 0), p(3, 8), p(6, 0))];
        let c = [CubicBezier::new(p(0, 0), p(2, 4), p(4, 4), p(6, 0))];
        let conic =
            [RationalQuadraticBezier::new(p(0, 0), p(3, 3), p(6, 0), r(2), policy).unwrap()];
        let quadratic = || arrange_line_segments_with_quadratic_beziers(&lines, &q, policy);
        for layout in family_layouts::<
            MixedLineArrangementBreakpoint,
            QuadraticBezierRealBreakpoint,
            LineQuadraticBezierArrangementEvent,
            MixedLineArrangementFragment,
            QuadraticBezierRealFragment,
        >()
        .into_iter()
        .chain([Layout::new::<QuadraticBezier>()])
        {
            assert_eq!(
                refuse(layout, quadratic).unwrap_err(),
                LineQuadraticBezierArrangementError::StorageUnavailable
            );
            let report = quadratic().unwrap();
            assert_eq!(report.lines, lines);
            assert_eq!(report.curves, q);
            assert_eq!(report.facts.input_exact.len, 10);
            assert_eq!(report.facts.fragment_exact.len, 20);
            assert_eq!(report.line_fragments.len(), 2);
            assert_eq!(report.line_fragments[0].segment.end(), &p(3, 4));
            assert_eq!(report.bezier_breakpoints[0][1].parameter, rq(1, 2));
            let [left, right] = report.bezier_fragments.as_slice() else {
                panic!("missing quadratic cut")
            };
            assert_eq!(left.end, right.start);
            assert_eq!(left.curve.end(), &p(3, 4));
            assert_eq!(left.curve.control(), &Point2::new(rq(3, 2), r(4)));
            assert_eq!(right.curve.control(), &Point2::new(rq(9, 2), r(4)));
            assert_eq!(report.cell_graph.edges.len(), 4);
        }
        let cubic = || arrange_line_segments_with_cubic_beziers(&lines, &c, policy);
        for layout in family_layouts::<
            MixedCubicLineArrangementBreakpoint,
            CubicBezierRealBreakpoint,
            LineCubicBezierArrangementEvent,
            MixedCubicLineArrangementFragment,
            CubicBezierRealFragment,
        >()
        .into_iter()
        .chain([Layout::new::<CubicBezier>()])
        {
            assert_eq!(
                refuse(layout, cubic).unwrap_err(),
                LineCubicBezierArrangementError::StorageUnavailable
            );
            let report = cubic().unwrap();
            assert_eq!(report.lines, lines);
            assert_eq!(report.curves, c);
            assert_eq!(report.facts.input_exact.len, 12);
            assert_eq!(report.facts.fragment_exact.len, 24);
            assert_eq!(report.line_fragments.len(), 2);
            assert_eq!(report.line_fragments[0].segment.end(), &p(3, 3));
            assert_eq!(report.cubic_breakpoints[0][1].parameter, rq(1, 2));
            let [left, right] = report.cubic_fragments.as_slice() else {
                panic!("missing cubic cut")
            };
            assert_eq!(left.end, right.start);
            assert_eq!(left.curve.end(), &p(3, 3));
            assert_eq!(left.curve.control1(), &p(2, 3));
            assert_eq!(right.curve.control0(), &p(4, 3));
            assert_eq!(report.cell_graph.edges.len(), 4);
        }
        let rational =
            || arrange_line_segments_with_rational_quadratic_beziers(&lines, &conic, policy);
        for layout in family_layouts::<
            MixedConicLineArrangementBreakpoint,
            RationalQuadraticBezierRealBreakpoint,
            LineRationalQuadraticBezierArrangementEvent,
            MixedConicLineArrangementFragment,
            RationalQuadraticBezierRealFragment,
        >() {
            assert_eq!(
                refuse(layout, rational).unwrap_err(),
                LineRationalQuadraticBezierArrangementError::StorageUnavailable
            );
            let report = rational().unwrap();
            assert_eq!(report.lines, lines);
            assert_eq!(report.curves, conic);
            assert_eq!(report.facts.input_exact.len, 11);
            assert_eq!(report.facts.fragment_exact.len, 26);
            assert_eq!(report.line_fragments.len(), 2);
            assert_eq!(report.line_fragments[0].segment.end(), &p(3, 2));
            assert_eq!(report.conic_breakpoints[0][1].parameter, rq(1, 2));
            let [left, right] = report.conic_fragments.as_slice() else {
                panic!("missing conic cut")
            };
            assert_eq!(left.end, right.start);
            let cut = &left.end_control;
            assert_eq!(cut, &right.start_control);
            assert_eq!((&cut.x, &cut.y, &cut.w), (&rq(9, 2), &r(3), &rq(3, 2)));
            assert_eq!(report.cell_graph.edges.len(), 4);
        }
        #[cfg(feature = "dispatch-trace")]
        {
            check(|| quadratic().unwrap(), 81, 9, 6);
            check(|| cubic().unwrap(), 98, 11, 6);
            check(|| rational().unwrap(), 90, 15, 4);
            let remote = [10, 11, 12].map(|y| line(policy)(0, y, 6, y));
            let chord = [line(policy)(-1, 3, 7, 3)];
            check(
                || arrange_line_segments_with_quadratic_beziers(&remote, &q, policy).unwrap(),
                46,
                4,
                6,
            );
            check(
                || arrange_line_segments_with_quadratic_beziers(&chord, &q, policy).unwrap(),
                125,
                21,
                8,
            );
        }
    }
}

/// A refused overlap visit must not become an unknown pair with a
/// successful empty graph. The straight quadratic is B(t) = (6t, 0).
#[test]
fn family_overlap_storage() {
    use hyperpath::{
        LineQuadraticBezierArrangementError, LineQuadraticBezierIntersectionClass, QuadraticBezier,
        QuadraticBezierRealBreakpoint, arrange_line_segments_with_quadratic_beziers,
    };
    for policy in POLICIES {
        let lines = [line(policy)(1, 0, 5, 0)];
        let q = [QuadraticBezier::new(p(0, 0), p(3, 0), p(6, 0))];
        let run = || arrange_line_segments_with_quadratic_beziers(&lines, &q, policy);
        let layout = Layout::array::<QuadraticBezierRealBreakpoint>(4).unwrap();
        assert_eq!(
            refuse(layout, run).unwrap_err(),
            LineQuadraticBezierArrangementError::StorageUnavailable
        );
        let report = run().unwrap();
        assert_eq!(
            report.events[0].class,
            LineQuadraticBezierIntersectionClass::Overlap
        );
        assert_eq!(report.line_fragments.len(), 1);
        assert_eq!(report.bezier_fragments.len(), 3);
        let common = &report.bezier_fragments[1];
        assert_eq!(common.start.parameter, rq(1, 6));
        assert_eq!(common.end.parameter, rq(5, 6));
        assert_eq!(common.curve.start(), lines[0].start());
        assert_eq!(common.curve.end(), lines[0].end());
        assert!(!report.cell_graph.edges.is_empty());
        #[cfg(feature = "dispatch-trace")]
        check(|| run().unwrap(), 191, 24, 6);
    }
}

/// Three distinct contacts along one line appear in its traversal
/// order. Each family must identify its own refusal before merging.
#[test]
fn family_mixed_storage() {
    use hyperpath::{
        CubicBezierRealFragment, LineMixedBezierArrangementError as Mixed,
        LineQuadraticBezierArrangementError, LineRationalQuadraticBezierArrangementError,
        QuadraticBezier, QuadraticBezierRealFragment, RationalQuadraticBezier,
        RationalQuadraticBezierRealFragment, arrange_line_segments_with_mixed_beziers,
    };
    for policy in POLICIES {
        let lines = [line(policy)(3, -12, 3, 16)];
        let q = [QuadraticBezier::new(p(0, 0), p(3, 8), p(6, 0))];
        let high = [CubicBezier::new(p(0, 10), p(2, 14), p(4, 14), p(6, 10))];
        let low =
            [RationalQuadraticBezier::new(p(0, -10), p(3, -7), p(6, -10), r(2), policy).unwrap()];
        let run = || arrange_line_segments_with_mixed_beziers(&lines, &q, &high, &low, policy);
        for (layout, error) in [
            (
                Layout::array::<QuadraticBezierRealFragment>(2).unwrap(),
                Mixed::Quadratic(LineQuadraticBezierArrangementError::StorageUnavailable),
            ),
            (
                Layout::array::<CubicBezierRealFragment>(2).unwrap(),
                Mixed::Cubic(LineCubicBezierArrangementError::StorageUnavailable),
            ),
            (
                Layout::array::<RationalQuadraticBezierRealFragment>(2).unwrap(),
                Mixed::RationalQuadratic(
                    LineRationalQuadraticBezierArrangementError::StorageUnavailable,
                ),
            ),
        ] {
            assert_eq!(refuse(layout, run).unwrap_err(), error);
            let report = run().unwrap();
            assert!(
                report.line_breakpoints[0]
                    .iter()
                    .map(|v| &v.point)
                    .eq([-12, -8, 4, 13, 16].map(|y| p(3, y)).iter())
            );
            assert_eq!(report.line_fragments.len(), 4);
            let pieces = report
                .line_fragments
                .into_iter()
                .map(|f| f.segment)
                .collect::<Vec<_>>();
            let replay = arrange_line_segments(&pieces, policy).unwrap();
            assert_eq!(replay.cell_graph.vertices.len(), 5);
            assert_eq!(replay.cell_graph.edges.len(), 4);
        }
        #[cfg(feature = "dispatch-trace")]
        check(|| run().unwrap(), 548, 55, 25);
    }
}

/// The second pair must stage all three existing quadratic visits.
/// Retry with reversed line discovery order relative to curve traversal.
#[test]
fn family_candidate_storage() {
    use hyperpath::{
        LineQuadraticBezierArrangementError, QuadraticBezier, QuadraticBezierRealBreakpoint,
        arrange_line_segments_with_quadratic_beziers,
    };
    for policy in POLICIES {
        let l = line(policy);
        let lines = [l(3, -1, 3, 5), l(1, -1, 1, 5)];
        let curves = [QuadraticBezier::new(p(0, 0), p(3, 8), p(6, 0))];
        let run = || arrange_line_segments_with_quadratic_beziers(&lines, &curves, policy);
        let layout = Layout::array::<QuadraticBezierRealBreakpoint>(3).unwrap();
        assert_eq!(
            refuse(layout, run).unwrap_err(),
            LineQuadraticBezierArrangementError::StorageUnavailable
        );
        let report = run().unwrap();
        assert!(
            report.bezier_breakpoints[0]
                .iter()
                .map(|v| &v.parameter)
                .eq([r(0), rq(1, 6), rq(1, 2), r(1)].iter())
        );
        assert_eq!(report.events[0].line, 0);
        assert_eq!(report.events[1].line, 1);
        assert_eq!(
            report.line_fragments[2].segment.end(),
            &Point2::new(r(1), rq(20, 9))
        );
    }
}

/// Retain the support record even when an inverse equation has
/// no in-domain visit. A refusal must reach the caller before publication.
#[test]
fn family_support_storage() {
    use hyperpath::{
        LineCubicBezierSupportOverlapCandidate, LineRationalQuadraticBezierArrangementError,
        LineRationalQuadraticBezierSupportOverlapCandidate, RationalQuadraticBezier,
        arrange_line_segments_with_rational_quadratic_beziers,
    };
    for policy in POLICIES {
        let l = line(policy);
        let lines = [l(2, 0, 6, 0)];
        let curves = [CubicBezier::new(p(0, 0), p(1, 0), p(7, 0), p(8, 0))];
        let run = || arrange_line_segments_with_cubic_beziers(&lines, &curves, policy);
        for layout in [
            Layout::array::<hyperpath::LineCubicBezierInverseBoundaryRoots>(2).unwrap(),
            Layout::new::<hypersolve::Variable>(),
            Layout::new::<hypersolve::Constraint>(),
        ] {
            assert_eq!(
                refuse(layout, run).unwrap_err(),
                LineCubicBezierArrangementError::ContactFailure(
                    BezierContactFailure::StorageUnavailable
                )
            );
            assert_eq!(run().unwrap().support_overlaps.len(), 1);
        }
        let layout = Layout::array::<LineCubicBezierSupportOverlapCandidate>(4).unwrap();
        assert_eq!(
            refuse(layout, run).unwrap_err(),
            LineCubicBezierArrangementError::StorageUnavailable
        );
        #[cfg(feature = "dispatch-trace")]
        check(|| run().unwrap(), 998, 62, 4);
        let report = run().unwrap();
        assert_eq!(report.support_overlaps.len(), 1);
        assert_eq!(report.algebraic_overlap_breakpoints.len(), 6);
        let support = &report.support_overlaps[0].overlap;
        assert_eq!(
            Some(support),
            report.events[0].intersection.support_overlap.as_ref()
        );
        assert_eq!(support.inverse_boundary_roots[0].value, r(2));
        assert_eq!(support.inverse_boundary_roots[1].value, r(6));

        let lines = [l(5, 0, 6, 0)];
        let curves =
            [RationalQuadraticBezier::new(p(0, 0), p(8, 0), p(0, 0), r(1), policy).unwrap()];
        let run = || arrange_line_segments_with_rational_quadratic_beziers(&lines, &curves, policy);
        for layout in [
            Layout::array::<hyperpath::LineRationalQuadraticBezierInverseBoundaryRoots>(2).unwrap(),
            Layout::new::<hypersolve::Variable>(),
            Layout::new::<hypersolve::Constraint>(),
        ] {
            assert_eq!(
                refuse(layout, run).unwrap_err(),
                LineRationalQuadraticBezierArrangementError::ContactFailure(
                    BezierContactFailure::StorageUnavailable
                )
            );
            assert_eq!(run().unwrap().support_overlaps.len(), 1);
        }
        let layout =
            Layout::array::<LineRationalQuadraticBezierSupportOverlapCandidate>(4).unwrap();
        assert_eq!(
            refuse(layout, run).unwrap_err(),
            LineRationalQuadraticBezierArrangementError::StorageUnavailable
        );
        #[cfg(feature = "dispatch-trace")]
        check(|| run().unwrap(), 177, 44, 7);
        let report = run().unwrap();
        assert_eq!(report.support_overlaps.len(), 1);
        let rows = &report.support_overlaps[0].overlap.inverse_boundary_roots;
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[0].value, r(5));
        assert_eq!(rows[1].value, r(6));
        assert!(rows.iter().all(|row| row.roots.is_empty()));
        assert!(report.algebraic_breakpoints.is_empty());
    }
}

/// Count matching requests within the direct predicate. On 32-bit
/// targets the support table can have the layout of solver scratch.
/// The scheduler makes its independent copy after that predicate.
fn contact_requests<T>(layout: Layout, contact: impl FnOnce() -> T) -> usize {
    ROW.set(Some((layout, usize::MAX)));
    let _report = contact();
    let (_, remaining) = ROW.take().unwrap();
    usize::MAX - remaining
}

/// A single represented crossing needs a visit, four spans and four
/// boxes even though the nonrational parameter cannot split the cubic.
#[test]
fn algebraic_support_storage() {
    use hyperpath::{
        LineCubicBezierAlgebraicBreakpoint as Visit, LineCubicBezierAlgebraicEndpointEnvelope,
        LineCubicBezierAlgebraicSourceSpan,
    };
    let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))];
    for policy in POLICIES {
        let lines = [line(policy)(0, 1, 3, 1)];
        let run = || arrange_line_segments_with_cubic_beziers(&lines, &curves, policy);
        // Vec starts with one entry for elements larger than 1 KiB.
        let first = if size_of::<Visit>() > 1024 { 1 } else { 4 };
        for layout in [
            Layout::array::<Visit>(first).unwrap(),
            Layout::array::<LineCubicBezierAlgebraicSourceSpan>(4).unwrap(),
            Layout::array::<LineCubicBezierAlgebraicEndpointEnvelope>(4).unwrap(),
        ] {
            assert_eq!(
                refuse(layout, run).unwrap_err(),
                LineCubicBezierArrangementError::StorageUnavailable
            );
            let report = run().unwrap();
            assert_eq!(report.algebraic_breakpoints.len(), 1);
            assert!(report.exact_algebraic_breakpoint_promotions.is_empty());
            assert_eq!(report.algebraic_source_spans.len(), 4);
            assert!(
                report
                    .algebraic_endpoint_envelopes
                    .iter()
                    .map(|e| e.span)
                    .eq(0..4)
            );
        }
    }
}

/// Two inverse cubics have three real roots each. Only the middle
/// root of each equation lies on the source. Preserve the original
/// indices through filtering, including on retry after a late failure.
#[test]
fn algebraic_inverse_storage() {
    use hyperpath::{
        LineCubicBezierAlgebraicOverlapBreakpoint,
        LineCubicBezierAlgebraicOverlapBreakpointSequence,
        LineCubicBezierAlgebraicOverlapEndpointEnvelope, LineCubicBezierAlgebraicOverlapSourceSpan,
        LineCubicBezierInverseBoundaryRoots,
    };
    let curves = [CubicBezier::new(p(0, 0), p(1, 0), p(7, 0), p(8, 0))];
    for policy in POLICIES {
        let lines = [line(policy)(2, 0, 6, 0)];
        let run = || arrange_line_segments_with_cubic_beziers(&lines, &curves, policy);
        let boundaries = Layout::array::<LineCubicBezierInverseBoundaryRoots>(2).unwrap();
        let skip = contact_requests(boundaries, || {
            hyperpath::intersect_line_cubic_bezier(&lines[0], &curves[0], policy)
        });
        assert!(skip > 0);
        for (layout, skip) in [
            (
                Layout::array::<LineCubicBezierAlgebraicOverlapBreakpoint>(6).unwrap(),
                0,
            ),
            // Pass the contact proof, then refuse its independent support copy.
            (boundaries, skip),
            (
                Layout::array::<LineCubicBezierAlgebraicOverlapBreakpointSequence>(4).unwrap(),
                0,
            ),
            (
                Layout::array::<LineCubicBezierAlgebraicOverlapSourceSpan>(6).unwrap(),
                0,
            ),
            (
                Layout::array::<LineCubicBezierAlgebraicOverlapEndpointEnvelope>(6).unwrap(),
                0,
            ),
        ] {
            assert_eq!(
                refuse_after(layout, skip, run).unwrap_err(),
                LineCubicBezierArrangementError::StorageUnavailable
            );
            let report = run().unwrap();
            assert_eq!(report.algebraic_overlap_breakpoints.len(), 6);
            assert_eq!(report.algebraic_overlap_breakpoint_sequences.len(), 2);
            for sequence in &report.algebraic_overlap_breakpoint_sequences {
                assert_eq!(sequence.breakpoints, [1, 4]);
                assert!(sequence.blockers.is_empty());
            }
            assert_eq!(report.algebraic_overlap_source_spans.len(), 6);
            assert!(
                report
                    .algebraic_overlap_endpoint_envelopes
                    .iter()
                    .map(|e| e.span)
                    .eq(0..6)
            );
        }
    }
}

/// For x = 16t(1−t) the four visits are strictly ordered on the
/// conic but tie in pairs on the segment. Retain both blockers, both
/// singleton end spans and the interior maximum x = 4 after retry.
#[test]
fn algebraic_retrace_storage() {
    use hyperpath::{
        LineRationalQuadraticBezierAlgebraicBreakpoint,
        LineRationalQuadraticBezierAlgebraicBreakpointSequence,
        LineRationalQuadraticBezierAlgebraicBreakpointSequenceBlocker::EqualOrder,
        LineRationalQuadraticBezierAlgebraicEndpointEnvelope,
        LineRationalQuadraticBezierAlgebraicSourceSpan,
        LineRationalQuadraticBezierArrangementError,
        LineRationalQuadraticBezierInverseBoundaryRoots, RationalQuadraticBezier,
        arrange_line_segments_with_rational_quadratic_beziers,
    };
    for policy in POLICIES {
        let lines = [line(policy)(0, 0, 3, 0)];
        let curves =
            [RationalQuadraticBezier::new(p(0, 0), p(8, 0), p(0, 0), r(1), policy).unwrap()];
        let run = || arrange_line_segments_with_rational_quadratic_beziers(&lines, &curves, policy);
        let boundaries =
            Layout::array::<LineRationalQuadraticBezierInverseBoundaryRoots>(2).unwrap();
        let skip = contact_requests(boundaries, || {
            hyperpath::intersect_line_rational_quadratic_bezier(&lines[0], &curves[0], policy)
        });
        assert!(skip > 0);
        for (layout, skip) in [
            (
                Layout::array::<LineRationalQuadraticBezierAlgebraicBreakpoint>(4).unwrap(),
                0,
            ),
            (boundaries, skip),
            (
                Layout::array::<LineRationalQuadraticBezierAlgebraicBreakpointSequence>(4).unwrap(),
                0,
            ),
            (
                Layout::array::<LineRationalQuadraticBezierAlgebraicSourceSpan>(5).unwrap(),
                0,
            ),
            (
                Layout::array::<LineRationalQuadraticBezierAlgebraicEndpointEnvelope>(5).unwrap(),
                0,
            ),
        ] {
            assert_eq!(
                refuse_after(layout, skip, run).unwrap_err(),
                LineRationalQuadraticBezierArrangementError::StorageUnavailable
            );
            let report = run().unwrap();
            let sequences = &report.algebraic_breakpoint_sequences;
            assert_eq!(sequences.len(), 2);
            assert_eq!(sequences[0].breakpoints, [0, 2, 3, 1]);
            assert_eq!(sequences[1].breakpoints, [0, 1, 2, 3]);
            assert_eq!(
                sequences[1].blockers,
                [
                    EqualOrder { left: 0, right: 1 },
                    EqualOrder { left: 2, right: 3 }
                ]
            );
            let visits = [r(0), r(1), rq(1, 4), rq(3, 4)];
            assert!(
                report
                    .exact_algebraic_breakpoint_promotions
                    .iter()
                    .map(|p| &p.parameter)
                    .eq(&visits)
            );
            let spans = &report.algebraic_source_spans;
            assert_eq!(spans.len(), 5);
            assert_eq!(spans[0].parameter_upper, r(0));
            assert_eq!(spans[4].parameter_lower, r(1));
            assert!(
                report
                    .algebraic_endpoint_envelopes
                    .iter()
                    .map(|e| e.span)
                    .eq(0..5)
            );
            assert_eq!(report.algebraic_endpoint_envelopes[2].x_upper, r(4));
        }
        #[cfg(feature = "dispatch-trace")]
        check(|| run().unwrap(), 627, 129, 7);
    }
}

/// A shuffled set of horizontal cuts orders 8t³ by height. Of the
/// three roots, only the middle line in discovery order supplies an
/// exact dyadic promotion. Source traversal follows increasing t.
#[test]
fn algebraic_shuffled_visits() {
    let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 8))];
    for policy in POLICIES {
        let lines = [7, 1, 3].map(|h| line(policy)(0, h, 3, h));
        let run = || arrange_line_segments_with_cubic_beziers(&lines, &curves, policy).unwrap();
        let report = run();
        assert_eq!(
            report.algebraic_breakpoint_sequences[0].breakpoints,
            [1, 2, 0]
        );
        assert!(
            report
                .algebraic_breakpoint_orders
                .iter()
                .map(|o| (o.left, o.right))
                .eq([(0, 1), (0, 2), (1, 2)])
        );
        let promotions = &report.exact_algebraic_breakpoint_promotions;
        assert_eq!(promotions.len(), 1);
        assert_eq!(promotions[0].algebraic_breakpoint, 1);
        assert_eq!(promotions[0].cubic_parameter, rq(1, 2));
        #[cfg(feature = "dispatch-trace")]
        check(run, if cfg!(debug_assertions) { 1033 } else { 1021 }, 93, 8);
    }
}

/// Reject the 3×3 integer multiplication matrix for x = 3t² on
/// 2t³ = 1. The refusal must reach the line scheduler. Retry must
/// isolate the positive solution of 4x³ = 27 on the same branch.
#[test]
fn contact_solver_matrix() {
    let curves = [CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))];
    let one = r(1).exact_rational_ref().unwrap().to_big_integer().unwrap();
    let matrix = Layout::for_value(&[(); 9].map(|_| one.clone()));
    for policy in POLICIES {
        let lines = [line(policy)(0, 1, 3, 1)];
        let run = || arrange_line_segments_with_cubic_beziers(&lines, &curves, policy);
        assert_eq!(
            refuse(matrix, run).unwrap_err(),
            LineCubicBezierArrangementError::ContactFailure(
                BezierContactFailure::StorageUnavailable
            )
        );
        let retry = run().unwrap();
        assert_eq!(retry.algebraic_breakpoints.len(), 1);
        let visit = &retry.algebraic_breakpoints[0];
        let x = &visit
            .point_image
            .x
            .representation
            .as_ref()
            .unwrap()
            .interval;
        let residual = |z: &hyperreal::Real| r(4) * z * z * z - r(27);
        assert_eq!(x.distinct_root_count, 1);
        assert!(real_order(&r(0), &x.lower).is_lt() && real_order(&x.upper, &r(3)).is_lt());
        assert!(
            real_order(&residual(&x.lower), &r(0)).is_lt()
                && real_order(&residual(&x.upper), &r(0)).is_gt()
        );
    }
}

/// The support clip has two inverse equations. Refusing analysis
/// of the first must leave neither a partial overlap nor a spurious
/// disjoint report. Both middle roots must still split the retry's spans.
#[test]
fn contact_solver_analysis() {
    let curves = [CubicBezier::new(p(0, 0), p(1, 0), p(7, 0), p(8, 0))];
    for policy in POLICIES {
        let lines = [line(policy)(2, 0, 6, 0)];
        let run = || arrange_line_segments_with_cubic_beziers(&lines, &curves, policy);
        assert_eq!(
            refuse(Layout::new::<hypersolve::ConstraintFacts>(), run).unwrap_err(),
            LineCubicBezierArrangementError::ContactFailure(
                BezierContactFailure::StorageUnavailable
            )
        );
        let retry = run().unwrap();
        let boundaries = &retry.support_overlaps[0].overlap.inverse_boundary_roots;
        assert_eq!(boundaries.len(), 2);
        for (boundary, value) in boundaries.iter().zip([2, 6]) {
            assert_eq!(boundary.value, r(value));
            assert_eq!(boundary.roots.len(), 3);
            let bracket = &boundary.roots[1].parameter.interval;
            assert!(
                real_order(&r(0), &bracket.lower).is_lt()
                    && real_order(&bracket.upper, &r(1)).is_lt()
            );
        }
        assert_eq!(
            retry.algebraic_overlap_breakpoint_sequences[0].breakpoints,
            [1, 4]
        );
        assert_eq!(retry.algebraic_overlap_source_spans.len(), 6);
    }
}

/// Both diagonal overlaps have positive derivative controls.
/// Certifying all three signs must need no three-entry allocation.
/// The conic has nonunit weight and a nonlinear traversal.
#[test]
fn inline_hodograph_signs() {
    use hyperpath::{
        LineCubicBezierIntersectionClass, LineRationalQuadraticBezierIntersectionClass,
        RationalQuadraticBezier, intersect_line_cubic_bezier,
        intersect_line_rational_quadratic_bezier,
    };
    let signs = Layout::new::<[std::cmp::Ordering; 3]>();
    let cubic = CubicBezier::new(p(0, 0), p(1, 1), p(2, 2), p(3, 3));
    for policy in POLICIES {
        let diagonal = line(policy)(0, 0, 3, 3);
        let conic = RationalQuadraticBezier::new(p(0, 0), p(1, 1), p(3, 3), r(2), policy).unwrap();
        let polynomial = || intersect_line_cubic_bezier(&diagonal, &cubic, policy);
        let weighted = || intersect_line_rational_quadratic_bezier(&diagonal, &conic, policy);
        assert_eq!(
            polynomial().class,
            LineCubicBezierIntersectionClass::Overlap
        );
        assert_eq!(
            weighted().class,
            LineRationalQuadraticBezierIntersectionClass::Overlap
        );
        assert_eq!(
            [
                contact_requests(signs, polynomial),
                contact_requests(signs, weighted)
            ],
            [0, 0]
        );
        #[cfg(feature = "dispatch-trace")]
        {
            check(polynomial, 37, 2, 0);
            check(weighted, 50, 13, 0);
        }
    }
}
