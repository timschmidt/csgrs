//! Independent v1 wire fields, scalar admission and replay of reconstructed packing inputs.

use hyperpack::*;
use hyperreal::{Problem, Rational};

/// Construct an exact rational independently of the snapshot's scalar text.
fn q(num: i64, den: u64) -> Real {
    Real::from(Rational::fraction(num, den).unwrap())
}

/// Construct an HPB1 frame from independently specified UTF-8 fields.
fn frame(fields: &[&str]) -> Vec<u8> {
    let mut bytes = b"HPB1".to_vec();
    bytes.extend_from_slice(&u32::try_from(fields.len()).unwrap().to_le_bytes());
    for text in fields {
        bytes.extend_from_slice(&u32::try_from(text.len()).unwrap().to_le_bytes());
        bytes.extend_from_slice(text.as_bytes());
    }
    bytes
}

/// Stock records retain the sign of mixed fractions and distinguish escaped control characters from literal escapes.
#[test]
fn stock_mixed_fraction_and_id_replay() {
    let id = ItemId::new("α\t\\n\r\n").unwrap();
    let bin = StockBin1::new(q(14, 3)).unwrap();
    let item = StockItem1::new(id.clone(), q(7, 3)).unwrap();
    let placement = StockPlacement1 {
        item: id.clone(),
        start: q(-7, 3),
    };
    let text = "hyperpack-snapshot-v1\nkind\tstock-1d\nbin\t4 2/3\nitem\tα\\t\\\\n\\r\\n\t2 1/3\nplacement\tα\\t\\\\n\\r\\n\t-2 1/3";
    let binary = frame(&[
        "hyperpack-snapshot-bin-v1",
        "stock-1d",
        "4 2/3",
        "1",
        id.as_str(),
        "2 1/3",
        "1",
        id.as_str(),
        "-2 1/3",
    ]);
    assert_eq!(
        snapshot_stock_1d_text(
            &bin,
            std::slice::from_ref(&item),
            std::slice::from_ref(&placement)
        ),
        text
    );
    assert_eq!(
        snapshot_stock_1d_binary(
            &bin,
            std::slice::from_ref(&item),
            std::slice::from_ref(&placement)
        )
        .unwrap(),
        binary
    );
    for result in [
        PackingSnapshot::from_text(text),
        PackingSnapshot::from_text(&text.replace('\n', "\r\n")),
        PackingSnapshot::from_binary(&binary),
    ] {
        let PackingSnapshot::Stock {
            bin: stored,
            items,
            placements,
        } = result.unwrap()
        else {
            panic!("expected stock")
        };
        assert_eq!(stored, bin);
        assert_eq!(items, std::slice::from_ref(&item));
        assert_eq!(placements, std::slice::from_ref(&placement));
        let report = verify_packing_1d(&stored, &items, &placements).unwrap();
        assert_eq!(report.status, FeasibilityStatus::Infeasible);
        assert_eq!(report.objective.used_length, q(7, 3));
    }
}

/// Two rectangles exactly fill an asymmetric sheet, so changing either axis or placement affects replay.
#[test]
fn sheet_replay_preserves_axes_and_inventory_order() {
    let bin = SheetBin2::new(Rect2::new(5.into(), 3.into()).unwrap());
    let items = [("z", 2), ("a", 3)].map(|(name, width)| {
        SheetItem2::new(
            ItemId::new(name).unwrap(),
            Rect2::new(width.into(), 3.into()).unwrap(),
        )
    });
    let placements = [("a", 2), ("z", 0)].map(|(name, x)| SheetPlacement2 {
        item: ItemId::new(name).unwrap(),
        x: x.into(),
        y: 0.into(),
    });
    let text = snapshot_sheet_2d_text(&bin, &items, &placements);
    let binary = snapshot_sheet_2d_binary(&bin, &items, &placements).unwrap();
    for parsed in [
        PackingSnapshot::from_text(&text),
        PackingSnapshot::from_binary(&binary),
    ] {
        let PackingSnapshot::Sheet {
            bin: stored,
            items: i,
            placements: p,
        } = parsed.unwrap()
        else {
            panic!("expected sheet")
        };
        assert_eq!(stored, bin);
        assert_eq!(i, items);
        assert_eq!(p, placements);
        let replay = verify_packing_2d(&stored, &i, &p).unwrap();
        assert_eq!(replay.status, FeasibilityStatus::Feasible);
        assert_eq!(replay.objective.waste_area, Real::zero());
    }
}

/// Verify the retained symbolic height, exact boundary placement and classified layout.
fn check_symbolic_cuboid(snapshot: PackingSnapshot) {
    let PackingSnapshot::Cuboid {
        bin,
        items,
        placements,
    } = snapshot
    else {
        panic!("expected cuboid")
    };
    assert_eq!(items.len(), 1);
    assert_eq!(placements.len(), 1);
    assert_eq!(items[0].size.z, Real::pi());
    assert_eq!(bin.size.z, Real::pi());
    assert_eq!(placements[0].x, q(5, 2));
    assert_eq!(placements[0].y, q(1, 3));
    let replay = verify_packing_3d(&bin, &items, &placements).unwrap();
    assert_eq!(replay.feasibility.status, FeasibilityStatus::Feasible);
    assert_eq!(replay.objective.used_volume, Real::pi() * Real::from(2));
}

/// Decode structural scalar definitions without depending on the writer's process-local caches.
#[test]
fn fresh_process_symbolic_cuboid_replay() {
    /// Carry the parent fixture across the process boundary.
    const INPUT: &str = "HYPERPACK_TEST_CUBOID_V1";
    if let Ok(text) = std::env::var(INPUT) {
        check_symbolic_cuboid(PackingSnapshot::from_text(&text).unwrap());
        return;
    }
    let bin = Bin3 {
        size: AxisBox3::new(q(7, 2), q(7, 3), Real::pi()).unwrap(),
    };
    let id = ItemId::new("p").unwrap();
    let items = [Item3 {
        id: id.clone(),
        size: AxisBox3::new(1.into(), 2.into(), Real::pi()).unwrap(),
    }];
    let placements = [Placement3 {
        item: id,
        x: q(5, 2),
        y: q(1, 3),
        z: 0.into(),
    }];
    let text = snapshot_packing_3d_text(&bin, &items, &placements);
    check_symbolic_cuboid(
        PackingSnapshot::from_binary(
            &snapshot_packing_3d_binary(&bin, &items, &placements).unwrap(),
        )
        .unwrap(),
    );
    check_symbolic_cuboid(PackingSnapshot::from_text(&text).unwrap());
    #[cfg(not(target_family = "wasm"))]
    assert!(
        std::process::Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "fresh_process_symbolic_cuboid_replay"])
            .env(INPUT, text)
            .status()
            .unwrap()
            .success()
    );
}

/// A snapshot can retain invalid public extents and missing IDs for negative replay fixtures.
#[test]
fn rejected_model_inputs_survive_decoding() {
    let text = "hyperpack-snapshot-v1\nkind\tpacking-3d\nbin\t2\t2\t2\nitem\ti\t1\t0\t1\nplacement\tmissing\t0\t0\t0";
    let PackingSnapshot::Cuboid {
        bin,
        mut items,
        placements,
    } = PackingSnapshot::from_text(text).unwrap()
    else {
        panic!("expected cuboid")
    };
    assert_eq!(
        verify_packing_3d(&bin, &items, &placements),
        Err(PackError::NonPositiveDimension)
    );
    items[0].size.y = Real::one();
    assert_eq!(
        verify_packing_3d(&bin, &items, &placements),
        Err(PackError::MissingItem)
    );
}

/// Truncation, count mismatches, invalid UTF-8 and extra bytes all fail before publishing geometry.
#[test]
fn binary_reader_validates_the_complete_frame() {
    let valid = frame(&["hyperpack-snapshot-bin-v1", "stock-1d", "1", "0", "0"]);
    for end in 0..valid.len() {
        assert!(matches!(
            PackingSnapshot::from_binary(&valid[..end]),
            Err(PackError::InvalidSnapshot(_))
        ));
    }
    for count in [0, 4, 6, u32::MAX] {
        let mut bad = valid.clone();
        bad[4..8].copy_from_slice(&count.to_le_bytes());
        assert!(matches!(
            PackingSnapshot::from_binary(&bad),
            Err(PackError::InvalidSnapshot(_))
        ));
    }
    let mut extra = valid.clone();
    extra.push(0);
    let mut bad_utf8 = valid;
    *bad_utf8.last_mut().unwrap() = 0xff;
    for bad in [
        extra,
        bad_utf8,
        frame(&[
            "hyperpack-snapshot-bin-v1",
            "stock-1d",
            "1",
            "4294967295",
            "0",
        ]),
    ] {
        assert!(matches!(
            PackingSnapshot::from_binary(&bad),
            Err(PackError::InvalidSnapshot(_))
        ));
    }
}

/// A scalar admission error remains distinguishable from a malformed or out-of-order text record.
#[test]
fn text_reader_preserves_structure_and_scalar_diagnostics() {
    let prefix = "hyperpack-snapshot-v1\nkind\tstock-1d\n";
    for rows in [
        "bin\t1\t2",
        "bin\t1\nitem\ti",
        "bin\t1\nitem\ta\\q\t1",
        "bin\t1\nplacement\ti\t0\nitem\ti\t2",
    ] {
        assert!(matches!(
            PackingSnapshot::from_text(&format!("{prefix}{rows}")),
            Err(PackError::InvalidSnapshot(_))
        ));
    }
    for (value, cause) in [
        ("1/0", Problem::DivideByZero),
        ("-2 2/6", Problem::ParseError),
        ("{broken", Problem::ParseError),
    ] {
        let error = PackingSnapshot::from_text(&format!("{prefix}bin\t{value}")).unwrap_err();
        assert_eq!(error, PackError::SnapshotScalar(cause));
        assert_eq!(
            std::error::Error::source(&error)
                .unwrap()
                .downcast_ref::<Problem>(),
            Some(&cause)
        );
    }
}

/// Missing opaque data and an unproved reciprocal domain retain distinct scalar errors on import.
#[test]
fn structural_certificate_diagnostics_survive_both_frames() {
    let scale = r#"{"sign":1,"numerator":[1],"denominator":[1]}"#;
    let missing = format!(r#"{{"rational":{scale},"class":"Irrational"}}"#);
    let graph =
        r#"{"internal":{"Inverse":{"internal":{"PrescaledSin":{"internal":{"Constant":"Pi"}}}}}}"#;
    let unproved = format!(r#"{{"rational":{scale},"class":"Irrational","computable":{graph}}}"#);
    for (value, expected) in [
        (missing, Problem::ParseError),
        (unproved, Problem::UnknownCertificate),
    ] {
        let text = format!("hyperpack-snapshot-v1\nkind\tstock-1d\nbin\t{value}");
        let binary = frame(&["hyperpack-snapshot-bin-v1", "stock-1d", &value, "0", "0"]);
        for result in [
            PackingSnapshot::from_text(&text),
            PackingSnapshot::from_binary(&binary),
        ] {
            assert_eq!(result.unwrap_err(), PackError::SnapshotScalar(expected));
        }
    }
}
