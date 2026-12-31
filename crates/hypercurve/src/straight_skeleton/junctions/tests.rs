//! Synthetic cyclic incidence isolates graph identity from the equations
//! used to discover a collapse, split or squeeze.

use super::*;
use crate::bezier_offset::refuse_matching_row;

/// Exercise every subset through eight edges. A surviving predecessor
/// gives the original start and branch. Otherwise use the collapsed run's
/// node, labelled here by the first surviving position after that run.
#[test]
fn compact_keeps_only_unbroken_branch_selections() {
    for n in 3..=8 {
        for mask in 0..1usize << n {
            let mut cycle = source_cycle(n).unwrap();
            for j in &mut cycle.junctions {
                j.branch = Some(RealSign::Negative);
            }
            let live = |i: usize| mask & (1 << i) == 0;
            let survivors = (0..n).filter(|&i| live(i)).collect::<Vec<_>>();
            let events = (0..n)
                .map(|i| {
                    (!live(i)).then(|| {
                        n + survivors
                            .iter()
                            .copied()
                            .find(|&j| j > i)
                            .or_else(|| survivors.first().copied())
                            .unwrap_or(0)
                    })
                })
                .collect::<Vec<_>>();
            cycle.compact(&events).unwrap();
            assert_eq!(cycle.supports, survivors);
            if survivors.len() < 2 {
                assert!(cycle.junctions.is_empty());
                continue;
            }
            assert_eq!(cycle.junctions.len(), survivors.len());
            for (position, &right) in survivors.iter().enumerate() {
                let left = survivors[(position + survivors.len() - 1) % survivors.len()];
                let expected = if live((right + n - 1) % n) {
                    Junction {
                        start: right,
                        branch: Some(RealSign::Negative),
                    }
                } else {
                    Junction::at(n + right)
                };
                assert_eq!(cycle.junction((left, right)), Some(expected));
            }
        }
    }
}

/// Closing the interval 3,0,1 at node seven replaces only the incoming
/// junction at three. Refusing either row leaves the parent reusable.
#[test]
fn wrapped_child_retains_selected_incidence_after_refusal() {
    let mut cycle = source_cycle(4).unwrap();
    cycle.junctions[0].branch = Some(RealSign::Negative);
    let closing = Junction {
        start: 7,
        branch: Some(RealSign::Positive),
    };
    let run = || cycle.child(3, 1, closing);
    for result in [
        refuse_matching_row::<usize, _>(3, 0, run),
        refuse_matching_row::<Junction, _>(3, 0, run),
    ] {
        assert!(matches!(result, Err(crate::CurveError::StorageUnavailable)));
    }
    let child = run().unwrap().unwrap();
    assert_eq!(child.supports, [3, 0, 1]);
    assert_eq!(
        child.junctions,
        [
            closing,
            Junction {
                start: 0,
                branch: Some(RealSign::Negative)
            },
            Junction::at(1)
        ]
    );
    assert_eq!(cycle.junction((2, 3)), Some(Junction::at(3)));
    assert_eq!(cycle.junction((1, 3)), None);
    for (first, last) in [(3, 3), (4, 1), (2, 4)] {
        assert!(matches!(
            cycle.child(first, last, closing).unwrap(),
            Err(StraightSkeletonBlocker2::InvalidSplitTopology)
        ));
    }
    cycle.junctions.pop();
    assert!(matches!(
        cycle.child(3, 1, closing).unwrap(),
        Err(StraightSkeletonBlocker2::InvalidSplitTopology)
    ));
}

/// A speculative advance has its own copy of the selected branch.
#[test]
fn refused_source_and_trial_are_retryable() {
    assert!(matches!(
        refuse_matching_row::<Junction, _>(5, 0, || source_cycle(5)),
        Err(crate::CurveError::StorageUnavailable)
    ));
    let mut source = source_cycle(5).unwrap();
    source.junctions[0].branch = Some(RealSign::Positive);
    assert!(matches!(
        refuse_matching_row::<Junction, _>(5, 0, || source.trial_copy()),
        Err(crate::CurveError::StorageUnavailable)
    ));
    let mut trial = source.trial_copy().unwrap();
    assert_eq!(trial.junctions, source.junctions);
    trial.junctions[0] = Junction::at(12);
    assert_eq!(
        source.junction((4, 0)),
        Some(Junction {
            start: 0,
            branch: Some(RealSign::Positive)
        })
    );
}

/// A removed suffix and prefix are one run across position zero.
/// Two different nodes cannot both start the incoming trajectory.
#[test]
fn conflicting_nodes_across_the_seam_block_compaction() {
    let mut cycle = source_cycle(4).unwrap();
    assert_eq!(
        cycle.compact(&[Some(5), None, None, Some(4)]),
        Err(StraightSkeletonBlocker2::DegenerateSimultaneousEvents)
    );
}
