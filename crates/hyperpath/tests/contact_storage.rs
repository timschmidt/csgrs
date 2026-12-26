//! Refuse individual split and graph reservations, then retry the
//! original inputs. The thread-local allocator affects only this binary.

#[path = "support/routing_inputs.rs"]
pub mod routing_inputs;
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
