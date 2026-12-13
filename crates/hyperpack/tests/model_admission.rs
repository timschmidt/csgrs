//! Admission of caller-editable packing models before a geometric or accounting result is published.
use hyperpack::*;

#[path = "model_admission/search.rs"]
mod search;

/// Make a stable fixture key shared by the inventory and its placements.
fn id(value: &str) -> ItemId {
    ItemId::new(value).unwrap()
}

/// A valid unit cuboid for constructing fixtures before a public extent is changed.
fn cube() -> AxisBox3 {
    AxisBox3::new(1.into(), 1.into(), 1.into()).unwrap()
}

/// Addition-formula residual whose sign strict replay cannot currently certify.
fn unresolved_zero() -> Real {
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}

/// Stock replay must validate negative and zero item lengths even for an unplaced item.
#[test]
fn stock_extents_are_checked_before_accounting() {
    let bin = StockBin1::new(2.into()).unwrap();
    for length in [-1, 0] {
        let item = StockItem1 {
            id: id("a"),
            length: length.into(),
        };
        assert_eq!(
            verify_packing_1d(&bin, &[item], &[]),
            Err(PackError::NonPositiveDimension)
        );
        let bad_bin = StockBin1 {
            length: length.into(),
        };
        assert_eq!(
            verify_packing_1d(&bad_bin, &[], &[]),
            Err(PackError::NonPositiveDimension)
        );
    }
}

/// A rectangle with a mutated negative height cannot generate feasible area or clearance evidence.
#[test]
fn rectangle_extents_are_checked_before_geometry() {
    let valid = Rect2::new(2.into(), 3.into()).unwrap();
    let mut invalid = valid.clone();
    invalid.y = (-1).into();
    let bin = SheetBin2::new(valid);
    let item = SheetItem2::new(id("a"), invalid.clone());
    let p = SheetPlacement2 {
        item: id("a"),
        x: 0.into(),
        y: 0.into(),
    };
    assert_eq!(
        verify_packing_2d(&bin, std::slice::from_ref(&item), &[p]),
        Err(PackError::NonPositiveDimension)
    );
    assert_eq!(
        verify_clearance_2d(&[item], &[], 0.into()),
        Err(PackError::NonPositiveDimension)
    );
    let invalid_bin = SheetBin2::new(invalid);
    assert_eq!(
        verify_packing_2d(&invalid_bin, &[], &[]),
        Err(PackError::NonPositiveDimension)
    );
    let irregular = IrregularPacking2::new(&[]).unwrap();
    assert!(matches!(
        irregular.verify(&invalid_bin, &[]),
        Err(IrregularPackError2::Pack(PackError::NonPositiveDimension))
    ));
}

/// Standalone cuboid clearance must reject a collapsed dimension even with zero pairs.
#[test]
fn clearance_rejects_invalid_cuboids() {
    let mut size = cube();
    size.z = 0.into();
    assert_eq!(
        verify_clearance_3d(&[Item3 { id: id("a"), size }], &[], 0.into()),
        Err(PackError::NonPositiveDimension)
    );
}

/// Even when the first item is outside, accounting requires every placement to name an inventory item.
#[test]
fn early_containment_failure_preserves_missing_reference_error() {
    let keys = [id("a"), id("missing")];
    let stock = StockBin1::new(1.into()).unwrap();
    let segments = keys.clone().map(|item| StockPlacement1 {
        item,
        start: 2.into(),
    });
    assert_eq!(
        verify_packing_1d(
            &stock,
            &[StockItem1::new(id("a"), 1.into()).unwrap()],
            &segments
        ),
        Err(PackError::MissingItem)
    );
    let sheet = SheetBin2::new(Rect2::new(1.into(), 1.into()).unwrap());
    let rectangles = keys.clone().map(|item| SheetPlacement2 {
        item,
        x: 2.into(),
        y: 0.into(),
    });
    assert_eq!(
        verify_packing_2d(
            &sheet,
            &[SheetItem2::new(id("a"), sheet.size.clone())],
            &rectangles
        ),
        Err(PackError::MissingItem)
    );
    let bin = Bin3 { size: cube() };
    let boxes = keys.map(|item| Placement3 {
        item,
        x: 2.into(),
        y: 0.into(),
        z: 0.into(),
    });
    assert_eq!(
        verify_packing_3d(
            &bin,
            &[Item3 {
                id: id("a"),
                size: cube()
            }],
            &boxes
        ),
        Err(PackError::MissingItem)
    );
}

/// The public irregular geometry error must expose its packing-model cause to a generic reporter.
#[test]
fn irregular_error_retains_packing_cause() {
    use std::error::Error;
    let error = IrregularPackError2::from(PackError::DuplicateItem);
    assert_eq!(
        error
            .source()
            .and_then(|cause| cause.downcast_ref::<PackError>()),
        Some(&PackError::DuplicateItem)
    );
}

/// Requiring positive extents on the domain fact constructor also covers mutated size carriers.
#[test]
fn domain_fact_revalidates_public_extents() {
    let mut invalid = cube();
    invalid.x = 0.into();
    assert_eq!(
        DomainBoxFact3::new(
            DomainCrate::Hyperparts,
            "a",
            invalid,
            "drawing:42",
            DomainFactStatus::Exact
        ),
        Err(PackError::NonPositiveDimension)
    );
}

/// Repeating a placement within a named bin is a quantity violation with two charges to used volume.
#[test]
fn repeated_assignment_is_reported_by_both_replays() {
    let bin = BinInstance3::new(
        BinId::new("bin").unwrap(),
        Bin3 {
            size: AxisBox3::new(2.into(), 1.into(), 1.into()).unwrap(),
        },
        3.into(),
    )
    .unwrap();
    let placements = [0, 1].map(|x| MultiBinPlacement3 {
        bin: bin.id.clone(),
        item: id("a"),
        x: x.into(),
        y: 0.into(),
        z: 0.into(),
    });
    let report = verify_multi_bin_packing_3d(
        &[bin],
        &[Item3 {
            id: id("a"),
            size: cube(),
        }],
        &placements,
    )
    .unwrap();
    assert_eq!(report.status, FeasibilityStatus::Infeasible);
    assert_eq!(report.duplicates, [id("a")]);
    assert_eq!(report.objective.duplicate_assignments, 1);
    assert_eq!(report.objective.used_volume, Real::from(2));
    assert_eq!(report.objective.total_cost, Real::from(3));
    assert_eq!(report.bins[0].replay.duplicates, report.duplicates);
    assert_eq!(
        report.bins[0].replay.objective.used_volume,
        report.objective.used_volume
    );
}

/// Unused inventory still belongs to the replay, including edited bin costs and dimensions.
#[test]
fn multi_bin_validates_unused_input() {
    let mut bin =
        BinInstance3::new(BinId::new("bin").unwrap(), Bin3 { size: cube() }, 1.into()).unwrap();
    bin.cost = (-1).into();
    assert_eq!(
        verify_multi_bin_packing_3d(&[bin], &[], &[]),
        Err(PackError::NegativeLoadValue)
    );
    let mut size = cube();
    size.y = 0.into();
    assert_eq!(
        verify_multi_bin_packing_3d(&[], &[Item3 { id: id("a"), size }], &[]),
        Err(PackError::NonPositiveDimension)
    );
}

/// Support and load cannot certify a collapsed footprint or consume an edited negative load claim.
#[test]
fn support_validates_extents_and_load_claims() {
    let mut size = cube();
    size.x = 0.into();
    let item = Item3 { id: id("a"), size };
    assert_eq!(
        verify_support_3d(std::slice::from_ref(&item), &[], SupportPolicy3::FullBase),
        Err(PackError::NonPositiveDimension)
    );
    assert_eq!(
        verify_direct_stack_load_3d(&[item], &[], &[], &[]),
        Err(PackError::NonPositiveDimension)
    );
    let item = Item3 {
        id: id("a"),
        size: cube(),
    };
    let mut weight = ItemWeight3::new(id("a"), 0.into()).unwrap();
    weight.weight = (-1).into();
    assert_eq!(
        verify_direct_stack_load_3d(std::slice::from_ref(&item), &[], &[weight], &[]),
        Err(PackError::NegativeLoadValue)
    );
    let mut limit = LoadLimit3::new(id("a"), 0.into()).unwrap();
    limit.max_supported_weight = (-1).into();
    assert_eq!(
        verify_direct_stack_load_3d(&[item], &[], &[], &[limit]),
        Err(PackError::NegativeLoadValue)
    );
}

/// An unresolved symbolic identity must preserve the strict predicate receipt across input domains.
#[test]
fn undecided_sign_is_distinct_from_a_negative_input() {
    use hyperlimit::{PredicateOutcome, PredicatePolicy, classify_real_sign};
    let v = unresolved_zero();
    let PredicateOutcome::Unknown { needed, stage } =
        classify_real_sign(&v, PredicatePolicy::STRICT)
    else {
        panic!("fixture requires an unresolved sign")
    };
    let expected = PackError::UndecidedSign { needed, stage };
    assert_eq!(
        AxisBox3::new(1.into(), v.clone(), 1.into()).unwrap_err(),
        expected
    );
    assert_eq!(StockBin1::new(v.clone()).unwrap_err(), expected);
    assert_eq!(Rect2::new(v.clone(), 1.into()).unwrap_err(), expected);
    assert_eq!(ItemWeight3::new(id("a"), v.clone()).unwrap_err(), expected);
    assert_eq!(LoadLimit3::new(id("a"), v.clone()).unwrap_err(), expected);
    assert_eq!(
        BinInstance3::new(BinId::new("bin").unwrap(), Bin3 { size: cube() }, v.clone())
            .unwrap_err(),
        expected
    );
    assert_eq!(
        verify_clearance_2d(&[], &[], v.clone()).unwrap_err(),
        expected
    );
    assert_eq!(verify_clearance_3d(&[], &[], v).unwrap_err(), expected);
}

/// Exact and skipped records from different domains retain their original labels and selectors.
#[test]
fn mixed_domain_imports_retain_the_full_source_records() {
    let mut facts = Vec::new();
    for (domain, status, name, provenance) in [
        (
            DomainCrate::Hyperparts,
            DomainFactStatus::Exact,
            "a",
            "drawing:3",
        ),
        (
            DomainCrate::Hypervoxel,
            DomainFactStatus::Conservative,
            "a",
            "grid:7",
        ),
        (
            DomainCrate::Hypermesh,
            DomainFactStatus::Lossy,
            "b",
            "mesh:8",
        ),
        (
            DomainCrate::Hypercurve,
            DomainFactStatus::Unknown,
            "c",
            "curve:5",
        ),
    ] {
        facts.push(DomainBoxFact3::new(domain, name, cube(), provenance, status).unwrap());
    }
    let report = import_domain_items_3d(DomainCrate::Csgrs, &facts).unwrap();
    assert_eq!(report.input_facts, facts);
    assert_eq!(report.source, DomainCrate::Csgrs);
    assert_eq!(report.items.len(), 1);
    assert_eq!(report.items[0].id, id("a"));
    assert_eq!(
        (
            report.exact_facts,
            report.conservative_facts,
            report.lossy_facts,
            report.unknown_facts
        ),
        (1, 1, 1, 1)
    );
    for fact in &facts {
        let bin = import_domain_bin_3d(fact).unwrap();
        assert_eq!(bin.input_facts, std::slice::from_ref(fact));
        assert_eq!(bin.bin.is_some(), fact.status == DomainFactStatus::Exact);
    }
    let mut exact = facts.remove(0);
    exact.id.clear();
    assert_eq!(
        import_domain_bin_3d(&exact),
        Err(PackError::EmptyIdentifier)
    );
}

/// A complete supporting face proves full base and center support even with another undecided contact.
#[test]
fn known_support_survives_an_unresolved_additional_contact() {
    let items = ["base", "top", "other"].map(|name| Item3 {
        id: id(name),
        size: cube(),
    });
    let unresolved = unresolved_zero();
    let placements =
        [("base", 0.into()), ("top", 1.into()), ("other", unresolved)].map(|(name, z)| {
            Placement3 {
                item: id(name),
                x: 0.into(),
                y: 0.into(),
                z,
            }
        });
    for policy in [
        SupportPolicy3::FullBase,
        SupportPolicy3::AreaRatio {
            numerator: 1,
            denominator: 1,
        },
        SupportPolicy3::CenterOfMassProjection,
    ] {
        let report = verify_support_3d(&items, &placements, policy).unwrap();
        assert!(report.evidence[0].on_floor);
        assert!(report.evidence[0].area_complete);
        if report.policy == SupportPolicy3::FullBase {
            assert!(report.evidence[1].area_complete);
        }
        assert_eq!(report.evidence[1].center_projected, Some(true));
        assert_eq!(report.evidence[1].supporters, [id("base")]);
        assert_eq!(report.evidence[1].supported_area, Real::one());
        assert_eq!(report.evidence[1].supported, Some(true));
    }
}

/// An undecided floor leaves zero as a lower bound even when the policy imposes no threshold.
#[test]
fn unresolved_floor_qualifies_the_area() {
    let items = [Item3 {
        id: id("a"),
        size: cube(),
    }];
    let placements = [Placement3 {
        item: id("a"),
        x: 0.into(),
        y: 0.into(),
        z: unresolved_zero(),
    }];
    let report = verify_support_3d(&items, &placements, SupportPolicy3::None).unwrap();
    let evidence = &report.evidence[0];
    assert_eq!(evidence.supported, Some(true));
    assert!(!evidence.area_complete);
    assert_eq!(evidence.supported_area, Real::zero());
    assert_eq!(evidence.center_projected, None);
    let report = verify_support_3d(&items, &placements, SupportPolicy3::FullBase).unwrap();
    assert_eq!(report.evidence[0].supported, None);
}

/// Uncertain load from one contact must not erase the provenance of another item's supplied weight.
#[test]
fn unresolved_contact_preserves_known_weight_evidence() {
    let items = ["base", "uncertain", "known"].map(|name| Item3 {
        id: id(name),
        size: cube(),
    });
    let placements = [
        ("base", 0.into()),
        ("uncertain", Real::one() + unresolved_zero()),
        ("known", 1.into()),
    ]
    .map(|(name, z)| Placement3 {
        item: id(name),
        x: 0.into(),
        y: 0.into(),
        z,
    });
    let weights = items
        .each_ref()
        .map(|item| ItemWeight3::new(item.id.clone(), 1.into()).unwrap());
    let limits = items
        .each_ref()
        .map(|item| LoadLimit3::new(item.id.clone(), 4.into()).unwrap());
    let report = verify_direct_stack_load_3d(&items, &placements, &weights, &limits).unwrap();
    assert_eq!(report.status, SupportStatus3::Unknown);
    assert_eq!(report.evidence[0].direct_supported_weight, None);
    assert_eq!(report.evidence[0].supported_items, [id("known")]);
    assert!(
        !report
            .facts
            .iter()
            .any(|fact| fact.contains("has no weight evidence"))
    );
}

/// Every public sheet preflight must refuse the same invalid inventory before making geometric claims.
fn expect_sheet_error(bin: &SheetBin2, items: &[SheetItem2], error: PackError) {
    assert_eq!(capacity_bounds_2d(bin, items).unwrap_err(), error);
    assert_eq!(pair_incompatibilities_2d(bin, items).unwrap_err(), error);
    assert_eq!(export_no_overlap_model_2d(bin, items).unwrap_err(), error);
}

/// Analysis, pruning, export and bounded search share cuboid inventory admission.
fn expect_cuboid_error(bin: &Bin3, items: &[Item3], error: PackError) {
    assert_eq!(capacity_bounds_3d(bin, items).unwrap_err(), error);
    assert_eq!(pair_incompatibilities_3d(bin, items).unwrap_err(), error);
    assert_eq!(export_no_overlap_model_3d(bin, items).unwrap_err(), error);
    assert_eq!(analyze_packing_3d(bin, items).unwrap_err(), error);
    assert_eq!(height_objective_3d(bin, items, &[]).unwrap_err(), error);
    assert_eq!(
        branch_and_bound_one_bin_3d(
            bin,
            items,
            ExactSearchLimit3 {
                max_items: 0,
                max_nodes: 0
            }
        )
        .unwrap_err(),
        error
    );
}

/// A collapsed bin or negative item cannot yield a satisfied bound, even when there are no pairs.
#[test]
fn preflight_rechecks_public_extents() {
    let unit = Rect2::new(1.into(), 1.into()).unwrap();
    let sheet = SheetBin2::new(unit.clone());
    let mut invalid = unit;
    invalid.x = (-2).into();
    expect_sheet_error(
        &sheet,
        &[SheetItem2::new(id("a"), invalid)],
        PackError::NonPositiveDimension,
    );
    let mut collapsed = sheet;
    collapsed.size.y = Real::zero();
    expect_sheet_error(&collapsed, &[], PackError::NonPositiveDimension);
    let bin = Bin3 { size: cube() };
    let mut item = Item3 {
        id: id("a"),
        size: cube(),
    };
    item.size.z = (-2).into();
    expect_cuboid_error(&bin, &[item], PackError::NonPositiveDimension);
    let mut collapsed = bin;
    collapsed.size.x = Real::zero();
    expect_cuboid_error(&collapsed, &[], PackError::NonPositiveDimension);
}

/// Equal item names cannot define two independent solver variables or demand records.
#[test]
fn preflight_rejects_ambiguous_item_ids() {
    let sheet = SheetBin2::new(Rect2::new(8.into(), 8.into()).unwrap());
    let items =
        [1, 2].map(|width| SheetItem2::new(id("a"), Rect2::new(width.into(), 1.into()).unwrap()));
    expect_sheet_error(&sheet, &items, PackError::DuplicateItem);
    let bin = Bin3 {
        size: AxisBox3::new(8.into(), 8.into(), 8.into()).unwrap(),
    };
    let items = [1, 2].map(|width| Item3 {
        id: id("a"),
        size: AxisBox3::new(width.into(), 1.into(), 1.into()).unwrap(),
    });
    expect_cuboid_error(&bin, &items, PackError::DuplicateItem);
}

/// An unresolved input sign retains its admission receipt, while unresolved fit of positive inputs is a report.
#[test]
fn preflight_distinguishes_unknown_extent_from_unknown_fit() {
    let zero = unresolved_zero();
    let error = StockBin1::new(zero.clone()).unwrap_err();
    assert!(matches!(error, PackError::UndecidedSign { .. }));
    let sheet = SheetBin2::new(Rect2::new(1.into(), 1.into()).unwrap());
    let item = SheetItem2::new(
        id("a"),
        Rect2 {
            x: zero.clone(),
            y: 1.into(),
        },
    );
    expect_sheet_error(&sheet, &[item], error.clone());
    let bin = Bin3 { size: cube() };
    let mut size = cube();
    size.z = zero.clone();
    expect_cuboid_error(&bin, &[Item3 { id: id("a"), size }], error);
    let near_one = Real::one() + zero;
    let items = [SheetItem2::new(
        id("a"),
        Rect2::new(near_one.clone(), 1.into()).unwrap(),
    )];
    assert_eq!(
        capacity_bounds_2d(&sheet, &items).unwrap().status,
        CapacityBoundStatus::Unknown
    );
    assert_eq!(
        export_no_overlap_model_2d(&sheet, &items).unwrap().status,
        ModelExportStatus2::Unknown
    );
    let items = [Item3 {
        id: id("a"),
        size: AxisBox3::new(1.into(), 1.into(), near_one).unwrap(),
    }];
    let analysis = analyze_packing_3d(&bin, &items).unwrap();
    assert_eq!(analysis.capacity_bound.status, CapacityBoundStatus::Unknown);
    assert!(!analysis.grid.scalar_facts.all_exact_rational);
    assert!(
        analysis
            .facts
            .iter()
            .any(|fact| fact.contains("rational representation"))
    );
    assert!(
        analysis
            .grid
            .facts
            .iter()
            .any(|fact| fact.contains("rational representation"))
    );
    assert_eq!(
        export_no_overlap_model_3d(&bin, &items).unwrap().status,
        ModelExportStatus3::Unknown
    );
}

/// Equal origin ranges and axis labels can encode different inequalities. Exercise the exported coefficients.
#[test]
fn ready_exports_retain_separation_coefficients() {
    for extent in [1, 2] {
        let sheet = SheetBin2::new(Rect2::new((extent + 3).into(), 1.into()).unwrap());
        let items = ["a", "b"]
            .map(|name| SheetItem2::new(id(name), Rect2::new(extent.into(), 1.into()).unwrap()));
        let report = export_no_overlap_model_2d(&sheet, &items).unwrap();
        assert_eq!(report.status, ModelExportStatus2::Ready);
        assert_eq!(report.domains[0].x_max, Real::from(3));
        assert_eq!(
            report.disjunctions[0].disjuncts,
            [
                NoOverlapDisjunct2::LeftBeforeRightX,
                NoOverlapDisjunct2::RightBeforeLeftX
            ]
        );
        for domain in &report.domains {
            assert_eq!(domain.size.x, Real::from(extent));
            assert_eq!(domain.size.y, Real::one());
        }
        let bin = Bin3 {
            size: AxisBox3::new(1.into(), 1.into(), (extent + 3).into()).unwrap(),
        };
        let items = ["a", "b"].map(|name| Item3 {
            id: id(name),
            size: AxisBox3::new(1.into(), 1.into(), extent.into()).unwrap(),
        });
        let report = export_no_overlap_model_3d(&bin, &items).unwrap();
        assert_eq!(report.status, ModelExportStatus3::Ready);
        assert_eq!(
            report.disjunctions[0].disjuncts,
            [
                NoOverlapDisjunct3::LeftBeforeRightZ,
                NoOverlapDisjunct3::RightBeforeLeftZ
            ]
        );
        assert_eq!(report.domains[0].z_max, Real::from(3));
        for domain in &report.domains {
            assert_eq!(domain.size.x, Real::one());
            assert_eq!(domain.size.y, Real::one());
            assert_eq!(domain.size.z, Real::from(extent));
        }
    }
}

/// Count unordered pairs up to the target word limit, including cases with an overflowing doubled count.
#[test]
fn replay_pair_count_saturates_only_the_final_value() {
    let mut report = analyze_packing_3d(&Bin3 { size: cube() }, &[]).unwrap();
    for n in [0, 1, 2, (1usize << (usize::BITS / 2)) + 1, usize::MAX] {
        report.dimensions.item_count = n;
        let pairs = (n as u128) * (n.saturating_sub(1) as u128) / 2;
        assert_eq!(
            report.expected_replay_pair_checks(),
            usize::try_from(pairs).unwrap_or(usize::MAX)
        );
    }
}

/// An undecided height prevents a repeated item's lower or higher origins from crossing it during ordering.
#[test]
fn uncertified_coordinate_order_preserves_the_barrier() {
    let unresolved = unresolved_zero();
    for len in [16, 32, 63] {
        let barrier = len / 2;
        let placements = (0..len)
            .map(|i| Placement3 {
                item: id("a"),
                x: Real::from(i),
                y: Real::from((i * 13 + 5) % len),
                z: if i == barrier {
                    unresolved.clone()
                } else {
                    0.into()
                },
            })
            .collect::<Vec<_>>();
        let report = order_placements_3d(&placements);
        assert!(report.unknown_orderings > 0);
        assert_eq!(
            report.placements[barrier as usize],
            placements[barrier as usize]
        );
        for placement in &report.placements[..barrier as usize] {
            assert!(placements[..barrier as usize].contains(placement));
        }
    }
}

/// Sort repeated rational origins by z, y and x independently of the input's interleaved IDs.
#[test]
fn certified_placement_order_uses_all_three_coordinates() {
    let placement = |name: &str, x, y, z| Placement3 {
        item: id(name),
        x: Real::from(x),
        y: Real::from(y),
        z: Real::from(z),
    };
    let placements = [
        placement("b", 0, 0, 0),
        placement("a", 0, 0, 1),
        placement("a", 0, 1, 0),
        placement("a", 2, 0, 0),
        placement("a", 1, 0, 0),
    ];
    let order = order_placements_3d(&placements);
    assert_eq!(order.unknown_orderings, 0);
    assert_eq!(
        order.placements,
        [4, 3, 2, 1, 0].map(|i| placements[i].clone())
    );
}

/// Every cuboid engine separates an undecided face from a width refusal and a later decisive height refusal.
#[test]
fn cuboid_proposals_report_undecided_fits_separately() {
    let bin = Bin3 {
        size: AxisBox3::new(Real::one() + unresolved_zero(), 1.into(), 1.into()).unwrap(),
    };
    let items = [("face", 1, 1), ("wide", 2, 1), ("tall", 1, 2)].map(|(name, x, z)| Item3 {
        id: id(name),
        size: AxisBox3::new(x.into(), 1.into(), z.into()).unwrap(),
    });
    let portfolio =
        auto_cuboid_portfolio_3d(&bin, &items, CuboidPortfolioBudget3 { max_algorithms: 10 })
            .unwrap();
    assert_eq!(portfolio.reports.len(), 10);
    for report in portfolio.reports {
        assert!(report.candidates.is_empty());
        assert_eq!(report.rejected.len(), 3);
        assert_eq!(report.undecided_fit_items, [id("face")]);
        assert_eq!(report.trace.undecided_candidate_fits, 1);
        assert_eq!(report.trace.candidate_points, 3);
        assert_eq!(report.trace.undecided_orderings, 0);
        assert_eq!(report.trace.undecided_free_boxes, 0);
        assert_eq!(report.replay.objective.unplaced_items, 3);
        assert_eq!(
            report.replay.feasibility.status,
            FeasibilityStatus::Feasible
        );
    }
    let p = Placement3 {
        item: id("face"),
        x: 0.into(),
        y: 0.into(),
        z: 0.into(),
    };
    assert_eq!(
        verify_packing_3d(&bin, &items, &[p])
            .unwrap()
            .feasibility
            .status,
        FeasibilityStatus::Unknown
    );
}

/// An unresolved earlier score retains the first fitting free box and the selected placement still replays.
#[test]
fn free_box_score_refusal_preserves_the_incumbent() {
    let bin = Bin3 {
        size: AxisBox3::new(Real::from(3) + unresolved_zero(), 4.into(), 1.into()).unwrap(),
    };
    let half = Real::new(hyperreal::Rational::fraction(1, 2).unwrap());
    let items = [
        Item3 {
            id: id("large"),
            size: AxisBox3::new(2.into(), 2.into(), 1.into()).unwrap(),
        },
        Item3 {
            id: id("small"),
            size: AxisBox3::new(half.clone(), half, 1.into()).unwrap(),
        },
    ];
    for engine in [
        cuboid_maximal_space_decreasing_volume_3d,
        cuboid_guillotine_best_volume_fit_3d,
    ] {
        let report = engine(&bin, &items).unwrap();
        assert_eq!(report.trace.undecided_score_comparisons, 2);
        assert_eq!(report.trace.undecided_candidate_fits, 0);
        assert!(report.undecided_fit_items.is_empty());
        assert_eq!(report.candidates[1].placement.x, Real::from(2));
        assert_eq!(report.candidates[1].placement.y, Real::zero());
        assert_eq!(
            report.replay.feasibility.status,
            FeasibilityStatus::Feasible
        );
        assert_eq!(report.replay.objective.placed_items, 2);
    }
}

/// A single opaque key tied in value with its neighbors stays in source order across all ordering families.
#[test]
fn cuboid_ordering_keeps_an_unresolved_equal_key_in_place() {
    let bin = Bin3 {
        size: AxisBox3::new(1.into(), 1.into(), 1.into()).unwrap(),
    };
    let widths = [
        Real::from(2),
        Real::from(2) + unresolved_zero(),
        Real::from(2),
    ];
    let items = ["a", "b", "c"]
        .into_iter()
        .zip(widths)
        .map(|(name, x)| Item3 {
            id: id(name),
            size: AxisBox3::new(x, 1.into(), 1.into()).unwrap(),
        })
        .collect::<Vec<_>>();
    for report in
        auto_cuboid_portfolio_3d(&bin, &items, CuboidPortfolioBudget3 { max_algorithms: 10 })
            .unwrap()
            .reports
    {
        assert_eq!(report.trace.undecided_orderings, 2);
        assert_eq!(report.rejected, [id("a"), id("b"), id("c")]);
        assert!(report.undecided_fit_items.is_empty());
    }
}

/// A later certified site can place an item after a refused fit. Only omitted IDs enter the rejection lists.
#[test]
fn cuboid_placement_can_follow_an_undecided_site() {
    let bin = Bin3 {
        size: AxisBox3::new(Real::from(2) + unresolved_zero(), 2.into(), 1.into()).unwrap(),
    };
    let items = ["a", "b"].map(|name| Item3 {
        id: id(name),
        size: cube(),
    });
    for report in
        auto_cuboid_portfolio_3d(&bin, &items, CuboidPortfolioBudget3 { max_algorithms: 10 })
            .unwrap()
            .reports
    {
        assert_eq!(report.trace.undecided_candidate_fits, 1);
        assert!(report.rejected.is_empty());
        assert!(report.undecided_fit_items.is_empty());
        assert_eq!(report.candidates[1].placement.x, Real::zero());
        assert_eq!(report.candidates[1].placement.y, Real::one());
        assert_eq!(
            report.replay.feasibility.status,
            FeasibilityStatus::Feasible
        );
        assert_eq!(report.replay.objective.used_volume, Real::from(2));
    }
}

/// Distinct rational keys on each side of an undecidable comparison sort locally within that side.
#[test]
fn cuboid_symbolic_sort_does_not_cross_an_undecided_key() {
    let tiny = hyperreal::Rational::new(2).powi((-4096).into()).unwrap();
    let barrier = 16;
    let items = (0..33)
        .map(|i| {
            let width = if i == barrier {
                Real::from(2) + unresolved_zero()
            } else {
                Real::from(2) + Real::new(hyperreal::Rational::new(i) * tiny.clone())
            };
            Item3 {
                id: id(&i.to_string()),
                size: AxisBox3::new(width, 1.into(), 1.into()).unwrap(),
            }
        })
        .collect::<Vec<_>>();
    let expected: Vec<_> = (0..barrier)
        .rev()
        .chain([barrier])
        .chain((barrier + 1..33).rev())
        .map(|i| id(&i.to_string()))
        .collect();
    let bin = Bin3 { size: cube() };
    for engine in [
        cuboid_first_fit_decreasing_volume_3d,
        cuboid_maximal_space_decreasing_volume_3d,
    ] {
        let report = engine(&bin, &items).unwrap();
        assert_eq!(report.rejected, expected);
        assert!(report.trace.undecided_orderings > 0);
        assert_eq!(report.trace.undecided_candidate_fits, 0);
    }
}

#[path = "model_admission/sheet.rs"]
mod sheet;

#[path = "model_admission/portfolio.rs"]
mod portfolio;
