//! Admission of caller-editable packing models before a geometric or accounting result is published.
use hyperpack::*;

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
