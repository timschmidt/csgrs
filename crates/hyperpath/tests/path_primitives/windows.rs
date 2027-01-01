//! Check caller-supplied windows with independent bases and amplitudes.

use super::*;

/// Two separated windows keep their own widths and amplitudes. Only the higher detour
/// meets the rectangular obstacle.
#[test]
fn meander_candidate_slots_accept_arbitrary_windows_and_amplitudes() {
    let first = MeanderPlacementCandidate {
        base: strict_segment!(p(0, 0), p(3, 0)),
        amplitude: r(1),
    };
    let second = MeanderPlacementCandidate {
        base: strict_segment!(p(5, 0), p(11, 0)),
        amplitude: r(3),
    };
    let obstacle = MeanderObstacle {
        min: p(4, 2),
        max: p(12, 4),
    };
    let report = classify_meander_candidate_slots(
        vec![first.clone(), second.clone()],
        OffsetSide::Left,
        vec![obstacle.clone()],
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.obstacles, vec![obstacle]);
    assert_eq!(report.slots.len(), 2);
    assert_eq!(report.slots[0].base, first.base);
    assert_eq!(report.slots[0].amplitude, r(1));
    assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Left));
    assert_eq!(report.slots[1].base, second.base);
    assert_eq!(report.slots[1].amplitude, r(3));
    assert!(report.slots[1].preferred_blocked);
    assert!(!report.slots[1].opposite_blocked);
    assert_eq!(report.slots[1].selected_side, Some(OffsetSide::Right));
}

/// Keep both the distant rectangle and the disk. The disk blocks the second preferred
/// run at height three.
#[test]
fn meander_candidate_slots_accept_mixed_keepout_shapes() {
    let first = MeanderPlacementCandidate {
        base: strict_segment!(p(0, 0), p(3, 0)),
        amplitude: r(1),
    };
    let second = MeanderPlacementCandidate {
        base: strict_segment!(p(5, 0), p(11, 0)),
        amplitude: r(3),
    };
    let keepouts = vec![
        MeanderKeepout::Rectangular(MeanderObstacle {
            min: p(20, 20),
            max: p(30, 30),
        }),
        MeanderKeepout::Circular {
            center: p(8, 3),
            radius: r(1),
        },
    ];
    let report = classify_meander_candidate_slots_with_keepouts(
        vec![first.clone(), second.clone()],
        OffsetSide::Left,
        keepouts.clone(),
        PredicatePolicy::STRICT,
    )
    .unwrap();

    assert_eq!(report.keepouts, keepouts);
    assert_eq!(report.slots[0].base, first.base);
    assert_eq!(report.slots[1].base, second.base);
    assert_eq!(report.slots[0].amplitude, first.amplitude);
    assert_eq!(report.slots[1].amplitude, second.amplitude);
    assert!(!report.slots[0].preferred_blocked);
    assert!(!report.slots[0].opposite_blocked);
    assert_eq!(report.slots.len(), 2);
    assert_eq!(report.slots[0].selected_side, Some(OffsetSide::Left));
    assert!(report.slots[1].preferred_blocked);
    assert!(!report.slots[1].opposite_blocked);
    assert_eq!(report.slots[1].selected_side, Some(OffsetSide::Right));
}

/// Check separate diagnoses for a diagonal base, a negative amplitude and an empty
/// candidate list.
#[test]
fn meander_candidate_slots_reject_invalid_candidate_geometry() {
    let diagonal = MeanderPlacementCandidate {
        base: strict_segment!(p(0, 0), p(3, 2)),
        amplitude: r(1),
    };
    let negative = MeanderPlacementCandidate {
        base: strict_segment!(p(0, 0), p(3, 0)),
        amplitude: r(-1),
    };

    assert_eq!(
        classify_meander_candidate_slots(
            vec![diagonal],
            OffsetSide::Left,
            Vec::new(),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        MeanderError::UnsupportedSourceGeometry
    );
    assert_eq!(
        classify_meander_candidate_slots(
            vec![negative],
            OffsetSide::Left,
            Vec::new(),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        MeanderError::NegativeAmplitude
    );
    assert_eq!(
        classify_meander_candidate_slots(
            Vec::new(),
            OffsetSide::Left,
            Vec::new(),
            PredicatePolicy::STRICT,
        )
        .unwrap_err(),
        MeanderError::ZeroBumps
    );
}
