//! Exact split and ridge witnesses for the resource atlas and benchmark.
//! All coordinates and times used by the independent oracle are half-integers.

#[path = "support/skeleton_comb.rs"]
mod skeleton_comb;
#[macro_use]
#[path = "../src/test_macros.rs"]
mod test_macros;

use hypercurve::{
    Contour2, Curve2, CurvePath2, LineSeg2, Point2, PredicatePolicy, Real, Segment2,
    StraightSkeleton2, StraightSkeletonArcKind2, StraightSkeletonNodeKind2, StraightSkeletonStage2,
    evaluate_under,
};

/// At time one each width-two column leaves a vertical ridge down to
/// the higher adjacent moving notch floor. For floor j at height j − t
/// the bottom y = t catches up at j/2. The previous gap and the outer
/// right wall can pinch off the interval sooner, at 2(n − j) + 3.
/// A tie leaves one point. Use doubled coordinates throughout.
fn expected_ridges(n: i32) -> (Real, Vec<(Real, Point2, Point2)>) {
    let half = |v| (Real::from(v) / r!(2)).unwrap();
    let mut ridges = Vec::new();
    let mut add = |t, x, y, u, v| {
        if (x, y) != (u, v) {
            ridges.push((half(t), pt!(half(x), half(y)), pt!(half(u), half(v))));
        }
    };
    add(1, 3, 1, 9, 1);
    for column in 0..=n {
        let x = 8 * column + 2;
        let base = 1.max((column + 1).min(n) - 1);
        add(2, x, 2 * base, x, 8 * n + 6);
    }
    let mut last = 2;
    for j in 2..=n {
        let pinch = 4 * (n - j) + 6;
        let t = j.min(pinch);
        last = last.max(t);
        let left = 8 * j - 8 + t;
        if j <= pinch {
            let right = (8 * j + t).min(8 * n + 4 - t);
            add(t, left, t, right, t);
        } else {
            add(t, left, t.max(2 * j - 2 - t), left, 2 * j - t);
        }
    }
    (half(last), ridges)
}

/// Verify every ridge in either direction and each moving vertex against
/// both its original inward unit-normal equations at both endpoint times.
fn check_graph(points: &[Point2], reverse: bool, n: i32, graph: &StraightSkeleton2) {
    let (last, mut ridges) = expected_ridges(n);
    assert_eq!(graph.maximum_time(), &last);
    let nodes = graph.nodes();
    assert_eq!(nodes.len(), graph.arcs().len() + 1);
    let mut adjacent = vec![Vec::new(); nodes.len()];
    for arc in graph.arcs() {
        let (a, b) = (arc.start_node(), arc.end_node());
        assert_ne!(a, b);
        adjacent[a].push(b);
        adjacent[b].push(a);
        let (start, end) = (&nodes[a], &nodes[b]);
        match arc.kind() {
            StraightSkeletonArcKind2::TerminalRidge => {
                assert_eq!(start.time(), end.time());
                let index = ridges
                    .iter()
                    .position(|(time, p, q)| {
                        time == start.time()
                            && ((p == start.point() && q == end.point())
                                || (q == start.point() && p == end.point()))
                    })
                    .unwrap_or_else(|| {
                        panic!("unexpected ridge for {n} gaps: {start:?} to {end:?}")
                    });
                ridges.swap_remove(index);
            }
            StraightSkeletonArcKind2::VertexBisector {
                left_source_edge,
                right_source_edge,
            } => {
                for edge in [*left_source_edge, *right_source_edge] {
                    let (p, q) = (&points[edge], &points[(edge + 1) % points.len()]);
                    let (p, q) = if reverse { (q, p) } else { (p, q) };
                    let dx = q.x() - p.x();
                    let dy = q.y() - p.y();
                    let length = (&dx * &dx + &dy * &dy).sqrt().unwrap();
                    for node in [start, end] {
                        let cross =
                            &dx * (node.point().y() - p.y()) - &dy * (node.point().x() - p.x());
                        assert_eq!(cross, &length * node.time());
                    }
                }
            }
            other => panic!("unexpected bisector {other:?}"),
        }
    }
    assert!(ridges.is_empty(), "missing ridges for {n} gaps: {ridges:?}");
    let mut seen = vec![false; nodes.len()];
    let mut stack = vec![0];
    while let Some(i) = stack.pop() {
        if !std::mem::replace(&mut seen[i], true) {
            stack.extend(&adjacent[i]);
        }
    }
    assert!(seen.into_iter().all(|connected| connected));
    for (i, p) in points.iter().enumerate() {
        assert_eq!(
            nodes[i].kind(),
            &StraightSkeletonNodeKind2::SourceVertex { source_vertex: i }
        );
        assert_eq!(nodes[i].point(), p);
        assert_eq!(nodes[i].time(), &r!(0));
        assert_eq!(adjacent[i].len(), 1);
    }
}

/// Build the exact ring and require the complete tree before any
/// downstream query. Return its original lines for native path dispatch.
fn checked_ring(
    n: i32,
    reverse: bool,
    policy: PredicatePolicy,
) -> (Vec<LineSeg2>, Contour2, hypercurve::StraightSkeletonResult2) {
    let mut points = skeleton_comb::comb_vertices(n)
        .into_iter()
        .map(|(x, y)| pt!(x, y))
        .collect::<Vec<_>>();
    if reverse {
        points.reverse();
    }
    let lines = points
        .iter()
        .zip(points.iter().cycle().skip(1))
        .map(|(a, b)| LineSeg2::try_new(a.clone(), b.clone()).unwrap())
        .collect::<Vec<_>>();
    let contour = Contour2::try_new(lines.iter().cloned().map(Segment2::Line).collect()).unwrap();
    let result = evaluate_under(policy, || contour.straight_skeleton())
        .certified()
        .unwrap()
        .unwrap();
    assert_eq!(result.blocker(), None, "{n} gaps, reverse {reverse}");
    assert_eq!(result.stage(), StraightSkeletonStage2::Complete);
    assert_eq!(result.source_edge_count(), points.len());
    let graph = result.skeleton().unwrap();
    check_graph(&points, reverse, n, graph);
    (lines, contour, result)
}

/// The first two splits strike the same bottom edge at distinct points.
/// Check dispatch from a path and extraction of the two contacts.
fn check_comb(n: i32, reverse: bool, policy: PredicatePolicy) {
    let (lines, contour, result) = checked_ring(n, reverse, policy);
    let path = CurvePath2::try_new(
        lines
            .into_iter()
            .map(|l| Curve2::try_from(l).unwrap())
            .collect(),
    )
    .unwrap();
    assert_eq!(
        evaluate_under(policy, || path.straight_skeleton())
            .certified()
            .unwrap()
            .unwrap(),
        result
    );
    let contacts = evaluate_under(policy, || contour.straight_skeleton_global_contact_events())
        .certified()
        .unwrap()
        .unwrap();
    assert_eq!(contacts.len(), result.split_event_count());
    let first = contacts
        .iter()
        .filter(|c| c.time() == &r!(1 / 2))
        .collect::<Vec<_>>();
    assert_eq!(first.len(), 2);
    for x in [r!(3 / 2), r!(9 / 2)] {
        assert!(
            first
                .iter()
                .any(|c| c.point() == &pt!(x.clone(), r!(1 / 2)))
        );
    }
}

/// Exercise both policies and windings through the first vertical pinch,
/// including the benchmark cases with 8, 12 and 20 source edges.
#[test]
fn comb_contacts() {
    for n in [1, 2, 3, 4, 5, 6, 7, 8] {
        for reverse in [false, true] {
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                check_comb(n, reverse, policy);
            }
        }
    }
}

/// Complete the larger atlas sizes through the original 512-edge ring.
/// Each size doubles the number of edges, including the two outside walls.
#[test]
fn atlas_combs() {
    for n in [15, 31, 63, 127] {
        checked_ring(n, false, PredicatePolicy::STRICT);
    }
}
