//! Regression fixtures for cuboid search limits, replay and unresolved decisions.

use super::*;

/// Zero accepted-step budget may replay the initial order but cannot establish a local optimum.
#[test]
fn order_search_zero_steps_is_a_limit() {
    let bin = Bin3 { size: cube() };
    let items = [Item3 {
        id: id("a"),
        size: cube(),
    }];
    let report = local_search_order_3d(
        &bin,
        &items,
        LocalSearchConfig3 {
            max_steps: 0,
            max_neighbors_per_step: 1,
        },
    )
    .unwrap();
    assert_eq!(report.steps, 0);
    assert_eq!(report.evaluated_moves, 0);
    assert_eq!(report.best.replay.objective.placed_items, 1);
    assert_eq!(report.status, LocalSearchStatus3::StepLimit);
}

/// A first-pass improvement on the first move cannot increase the following pass's neighbor budget.
#[test]
fn local_search_resets_the_neighbor_budget_each_pass() {
    let bin = Bin3 {
        size: AxisBox3::new(4.into(), 3.into(), 1.into()).unwrap(),
    };
    let items = [(4, 3), (2, 3), (1, 3), (2, 1), (2, 2)]
        .into_iter()
        .enumerate()
        .map(|(i, (x, y))| Item3 {
            id: id(&i.to_string()),
            size: AxisBox3::new(x.into(), y.into(), 1.into()).unwrap(),
        })
        .collect::<Vec<_>>();
    let report = local_search_order_3d(
        &bin,
        &items,
        LocalSearchConfig3 {
            max_steps: 2,
            max_neighbors_per_step: 2,
        },
    )
    .unwrap();
    assert_eq!(report.initial.replay.objective.placed_items, 1);
    assert_eq!(report.status, LocalSearchStatus3::NeighborLimit);
    assert_eq!(report.evaluated_moves, 3);
    assert_eq!(report.steps, 1);
    assert_eq!(report.best.replay.objective.placed_items, 2);
    assert_eq!(
        report.accepted_moves,
        [OrderMove3::Swap { left: 0, right: 1 }]
    );
}

/// A neighbor limit keeps a witnessed improvement even though the incomplete step commits no move.
#[test]
fn truncated_tabu_scan_keeps_its_best_observation() {
    let bin = Bin3 {
        size: AxisBox3::new(4.into(), 3.into(), 1.into()).unwrap(),
    };
    let items = [(4, 3), (2, 3), (1, 3)]
        .into_iter()
        .enumerate()
        .map(|(i, (x, y))| Item3 {
            id: id(&i.to_string()),
            size: AxisBox3::new(x.into(), y.into(), 1.into()).unwrap(),
        })
        .collect::<Vec<_>>();
    let r = tabu_search_order_3d(
        &bin,
        &items,
        TabuSearchConfig3 {
            max_steps: 1,
            max_neighbors_per_step: 1,
            tabu_tenure: 2,
        },
    )
    .unwrap();
    assert_eq!(r.status, TabuSearchStatus3::NeighborLimit);
    assert_eq!(r.evaluated_moves, 1);
    assert!(r.accepted_moves.is_empty());
    assert!(r.tabu_memory.is_empty());
    assert_eq!(r.initial.replay.objective.placed_items, 1);
    assert_eq!(r.best.replay.objective.placed_items, 2);
    assert_eq!(r.best.replay.objective.used_volume, Real::from(9));
}

/// Local, tabu, seeded and repair searches retain the uncertain face separately from a proved overrun.
#[test]
fn order_search_retains_undecided_omissions() {
    let bin = Bin3 {
        size: AxisBox3::new(Real::one() + unresolved_zero(), 1.into(), 1.into()).unwrap(),
    };
    let items = [
        Item3 {
            id: id("face"),
            size: cube(),
        },
        Item3 {
            id: id("tall"),
            size: AxisBox3::new(1.into(), 2.into(), 1.into()).unwrap(),
        },
    ];
    let local = local_search_order_3d(
        &bin,
        &items,
        LocalSearchConfig3 {
            max_steps: 1,
            max_neighbors_per_step: 8,
        },
    )
    .unwrap();
    assert_eq!(local.status, LocalSearchStatus3::Undecided);
    assert_eq!(local.uncertainty.candidate_fits, 5);
    assert_eq!(local.uncertainty.objective_comparisons, 0);
    let tabu = tabu_search_order_3d(
        &bin,
        &items[..1],
        TabuSearchConfig3 {
            max_steps: 1,
            max_neighbors_per_step: 8,
            tabu_tenure: 1,
        },
    )
    .unwrap();
    assert_eq!(tabu.status, TabuSearchStatus3::Undecided);
    let seeded =
        multistart_order_3d(&bin, &items, MultistartConfig3 { seed: 1, starts: 2 }).unwrap();
    assert_eq!(seeded.uncertainty.candidate_fits, 2);
    let repair = reinsert_unplaced_order_3d(
        &bin,
        &items,
        ReinsertUnplacedConfig3 {
            max_passes: 1,
            max_trials_per_pass: 8,
        },
    )
    .unwrap();
    assert_eq!(repair.status, ReinsertUnplacedStatus3::Undecided);
    for e in [
        &local.best,
        &tabu.best,
        &repair.best,
        &seeded.evaluations[0].evaluation,
        &seeded.evaluations[1].evaluation,
    ] {
        assert_eq!(e.undecided_fit_items, [id("face")]);
        assert!(e.placements.is_empty());
        assert_eq!(e.replay.feasibility.status, FeasibilityStatus::Feasible);
    }
}

/// Equal mathematical volumes with an unresolved scalar comparison cannot certify an improving swap.
#[test]
fn uncertain_objective_keeps_the_replayed_incumbent() {
    let bin = Bin3 {
        size: AxisBox3::new(3.into(), 1.into(), 1.into()).unwrap(),
    };
    let items = [Real::from(2), Real::from(2) + unresolved_zero()]
        .into_iter()
        .enumerate()
        .map(|(i, x)| Item3 {
            id: id(&i.to_string()),
            size: AxisBox3::new(x, 1.into(), 1.into()).unwrap(),
        })
        .collect::<Vec<_>>();
    let r = local_search_order_3d(
        &bin,
        &items,
        LocalSearchConfig3 {
            max_steps: 1,
            max_neighbors_per_step: 4,
        },
    )
    .unwrap();
    assert_eq!(r.status, LocalSearchStatus3::Undecided);
    assert_eq!(r.uncertainty.candidate_fits, 0);
    assert_eq!(r.uncertainty.objective_comparisons, 4);
    assert!(r.accepted_moves.is_empty());
    assert_eq!(r.best.placements[0].item, id("0"));
    assert_eq!(r.best.replay.objective.used_volume, Real::from(2));
}

/// Construct a one-unit-high bin and an assignment at its origin for relocation trials.
fn bin_and_assignment(name: &str, width: Real, item: &str) -> (BinInstance3, MultiBinPlacement3) {
    let bin = BinInstance3::new(
        BinId::new(name).unwrap(),
        Bin3 {
            size: AxisBox3::new(width, 1.into(), 1.into()).unwrap(),
        },
        1.into(),
    )
    .unwrap();
    let p = MultiBinPlacement3 {
        bin: bin.id.clone(),
        item: id(item),
        x: 0.into(),
        y: 0.into(),
        z: 0.into(),
    };
    (bin, p)
}

/// Two proved feasible initial assignments have one undecided relocation site in either direction.
#[test]
fn uncertain_bin_emptying_does_not_claim_a_local_optimum() {
    let (bins, ps): (Vec<_>, Vec<_>) = ["a", "b"]
        .map(|n| bin_and_assignment(n, Real::from(2) + unresolved_zero(), n))
        .into_iter()
        .unzip();
    let items = ["a", "b"].map(|n| Item3 {
        id: id(n),
        size: cube(),
    });
    let r = empty_bins_3d(
        &bins,
        &items,
        &ps,
        BinEmptyingConfig3 {
            max_passes: 1,
            max_bins_per_pass: 2,
        },
    )
    .unwrap();
    assert_eq!(r.status, BinEmptyingStatus3::Undecided);
    assert_eq!(r.uncertainty.candidate_fits, 2);
    assert_eq!(r.best.replay.status, FeasibilityStatus::Feasible);
    assert_eq!(r.best.placements, ps);
    assert!(r.accepted_moves.is_empty());
}

/// A smaller bin count cannot validate a repeated quantity-one assignment.
#[test]
fn bin_emptying_requires_feasible_candidate_replay() {
    let (bins, ps): (Vec<_>, Vec<_>) = ["a", "b"]
        .map(|n| bin_and_assignment(n, 2.into(), "same"))
        .into_iter()
        .unzip();
    let items = [Item3 {
        id: id("same"),
        size: cube(),
    }];
    let r = empty_bins_3d(
        &bins,
        &items,
        &ps,
        BinEmptyingConfig3 {
            max_passes: 1,
            max_bins_per_pass: 2,
        },
    )
    .unwrap();
    assert_eq!(r.best.replay.status, FeasibilityStatus::Infeasible);
    assert_eq!(r.best.replay.objective.used_bins, 2);
    assert_eq!(r.best.placements, ps);
    assert!(r.accepted_moves.is_empty());
}

/// A witnessed move cannot be accepted if replay of a retained third bin is undecided.
#[test]
fn unknown_relocation_replay_survives_a_bin_limit() {
    let (bins, ps): (Vec<_>, Vec<_>) = [
        bin_and_assignment("a", 2.into(), "a"),
        bin_and_assignment("b", 2.into(), "b"),
        bin_and_assignment("c", Real::one() + unresolved_zero(), "c"),
    ]
    .into_iter()
    .unzip();
    let items = ["a", "b", "c"].map(|n| Item3 {
        id: id(n),
        size: cube(),
    });
    let r = empty_bins_3d(
        &bins,
        &items,
        &ps,
        BinEmptyingConfig3 {
            max_passes: 1,
            max_bins_per_pass: 1,
        },
    )
    .unwrap();
    assert_eq!(r.status, BinEmptyingStatus3::BinLimit);
    assert_eq!(r.uncertainty.candidate_fits, 0);
    assert_eq!(r.uncertainty.relocation_replays, 1);
    assert!(r.accepted_moves.is_empty());
    assert_eq!(r.best.replay.status, FeasibilityStatus::Unknown);
    assert_eq!(r.best.placements, ps);
}

/// Seeded order uses the full 64-bit draw before range reduction, including on narrow pointer targets.
#[test]
fn seeded_order_uses_full_width_remainders() {
    let bin = Bin3 { size: cube() };
    let items = (0..6)
        .map(|i| Item3 {
            id: id(&i.to_string()),
            size: cube(),
        })
        .collect::<Vec<_>>();
    let report = multistart_order_3d(
        &bin,
        &items,
        MultistartConfig3 {
            seed: 0xa192895db972a7e1,
            starts: 1,
        },
    )
    .unwrap();
    assert_eq!(
        report.evaluations[0].evaluation.order,
        [0, 5, 1, 4, 3, 2].map(|i| id(&i.to_string()))
    );
}

/// An invalid bin fails at the first start even when the requested number of starts is huge.
#[test]
fn multistart_checks_first_replay_before_allocating_for_more() {
    let mut bin = Bin3 { size: cube() };
    bin.size.z = Real::zero();
    assert_eq!(
        multistart_order_3d(
            &bin,
            &[],
            MultistartConfig3 {
                seed: 0,
                starts: usize::MAX
            }
        ),
        Err(PackError::NonPositiveDimension)
    );
}

/// Searching past an unresolved x-face can place the second cube on the certified y-face.
#[test]
fn later_certified_site_places_an_item_after_a_refusal() {
    let bin = Bin3 {
        size: AxisBox3::new(Real::from(2) + unresolved_zero(), 2.into(), 1.into()).unwrap(),
    };
    let items = ["a", "b"].map(|n| Item3 {
        id: id(n),
        size: cube(),
    });
    let r = local_search_order_3d(
        &bin,
        &items,
        LocalSearchConfig3 {
            max_steps: 0,
            max_neighbors_per_step: 0,
        },
    )
    .unwrap();
    assert_eq!(r.uncertainty.candidate_fits, 1);
    assert!(r.initial.undecided_fit_items.is_empty());
    assert_eq!(r.initial.placements[1].x, Real::zero());
    assert_eq!(r.initial.placements[1].y, Real::one());
    assert_eq!(r.initial.replay.objective.used_volume, Real::from(2));
    assert_eq!(
        r.initial.replay.feasibility.status,
        FeasibilityStatus::Feasible
    );
}

/// Replacing an occupied bin with an unused bin of unorderable cost cannot certify an improvement.
#[test]
fn uncertain_bin_cost_preserves_the_current_assignment() {
    let (mut bins, ps): (Vec<_>, Vec<_>) = ["a", "b"]
        .map(|n| bin_and_assignment(n, 1.into(), n))
        .into_iter()
        .unzip();
    let (mut spare, _) = bin_and_assignment("spare", 1.into(), "unused");
    spare.cost = Real::one() + unresolved_zero();
    bins.push(spare);
    let items = ["a", "b"].map(|n| Item3 {
        id: id(n),
        size: cube(),
    });
    let r = empty_bins_3d(
        &bins,
        &items,
        &ps,
        BinEmptyingConfig3 {
            max_passes: 1,
            max_bins_per_pass: 2,
        },
    )
    .unwrap();
    assert_eq!(r.status, BinEmptyingStatus3::Undecided);
    assert_eq!(r.uncertainty.candidate_fits, 0);
    assert_eq!(r.uncertainty.objective_comparisons, 2);
    assert!(r.accepted_moves.is_empty());
    assert_eq!(r.best.placements, ps);
    assert_eq!(r.best.replay.objective.total_cost, Real::from(2));
}
