//! Topological checks for a single cyclic group. Edge positions and
//! point labels are synthetic. Geometric scheduling has separate fixtures.
use super::*;
use crate::storage::interrupt_workspace_for;
use crate::test_support::scalar as r;

/// Label a collapsed edge by walking backward to its run's first position.
/// Use zero when the whole ring disappears. This oracle deliberately
/// follows the predecessors separately for each edge.
fn run_start(n: usize, mask: usize, i: usize) -> usize {
    let mut start = i;
    for _ in 0..n {
        let previous = (start + n - 1) % n;
        if mask & (1 << previous) == 0 {
            return start;
        }
        start = previous;
    }
    0
}

/// Check every nonempty collapse subset through eight positions. Verify
/// each run's membership, each oriented bisector and each surviving start
/// including adjacent runs wrapping past the first source edge.
#[test]
fn cyclic_collapse_subsets() {
    for n in 3..=8 {
        let points = (0..n)
            .map(|i| Point2::from_values(i as i32, 0))
            .collect::<Vec<_>>();
        for mask in 1..(1 << n) {
            let collapsed = |i: usize| mask & (1usize << i) != 0;
            let first = |i| run_start(n, mask, i);
            let candidates = (0..n)
                .filter(|&i| collapsed(i))
                .map(|i| EdgeEventCandidate2 {
                    active_index: i,
                    time: r(1),
                    point: Point2::from_values(first(i) as i32, 1),
                })
                .collect::<Vec<_>>();
            let mut cycle = ActiveWavefrontCycle2::from_source(n).unwrap();
            let mut nodes = source_nodes(points.iter()).unwrap();
            let mut arcs = Vec::new();
            let group = cycle
                .collapse_edges(
                    candidates.iter(),
                    &mut nodes,
                    &mut arcs,
                    &r(1),
                    &CurveContext::STRICT,
                )
                .unwrap()
                .unwrap();
            let mut runs = Vec::new();
            for i in (0..n).filter(|&i| collapsed(i)) {
                if !runs.contains(&first(i)) {
                    runs.push(first(i));
                }
            }
            assert_eq!(nodes.len(), n + runs.len());
            assert_eq!(group, (n..nodes.len()).collect::<Vec<_>>());
            for (&run, &node) in runs.iter().zip(&group) {
                let members = (0..n)
                    .filter(|&i| collapsed(i) && first(i) == run)
                    .collect();
                assert_eq!(
                    nodes[node].kind(),
                    &StraightSkeletonNodeKind2::EdgeEvent {
                        collapsed_source_edges: members
                    }
                );
                assert_eq!(nodes[node].point(), &Point2::from_values(run as i32, 1));
                assert_eq!(nodes[node].time(), &r(1));
            }
            let junction = |i| n + runs.iter().position(|&k| k == first(i)).unwrap();
            let mut survivors = Vec::new();
            let mut starts = Vec::new();
            let mut count = 0;
            for i in 0..n {
                let prev = (i + n - 1) % n;
                if !collapsed(i) {
                    survivors.push(i);
                    starts.push(if collapsed(prev) { junction(prev) } else { i });
                }
                if collapsed(prev) || collapsed(i) {
                    count += 1;
                    let end = junction(if collapsed(i) { i } else { prev });
                    assert!(arcs.iter().any(|arc| arc.start_node() == i
                        && arc.end_node() == end
                        && arc.kind()
                            == &StraightSkeletonArcKind2::VertexBisector {
                                left_source_edge: prev,
                                right_source_edge: i
                            }));
                }
            }
            assert_eq!(arcs.len(), count);
            assert_eq!(cycle.source_edges, survivors);
            assert_eq!(cycle.vertex_start_nodes, starts);
        }
    }
}

/// Refusing the position table must happen before graph or cycle mutation.
#[test]
fn refused_collapse_state() {
    let mut cycle = ActiveWavefrontCycle2::from_source(3).unwrap();
    let mut nodes = Vec::new();
    let mut arcs = Vec::new();
    let hit = EdgeEventCandidate2 {
        active_index: 0,
        time: r(1),
        point: Point2::from_values(1, 1),
    };
    let result = interrupt_workspace_for::<EdgeState, _>(3, 0, None, || {
        cycle.collapse_edges(
            std::iter::once(&hit),
            &mut nodes,
            &mut arcs,
            &r(1),
            &CurveContext::STRICT,
        )
    });
    assert!(matches!(result, Err(crate::CurveError::StorageUnavailable)));
    assert!(nodes.is_empty() && arcs.is_empty());
    assert_eq!(cycle.source_edges, [0, 1, 2]);
    assert_eq!(cycle.vertex_start_nodes, [0, 1, 2]);
}
