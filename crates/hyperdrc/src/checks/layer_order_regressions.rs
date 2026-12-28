//! Verify layer ordering, source selection and deterministic duplicate findings.

use super::layer::duplicate_layer_geometry_readiness;
use crate::geometry::{polygons_to_profile, rect_polygon};
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::{LayerMetadata, PcbRegion, Scalar};

/// Supply one centered square with native area four.
fn whole() -> PcbRegion {
    polygons_to_profile(vec![rect_polygon([0.0, 0.0], [2.0, 2.0], 0.0)], None)
}
/// Partition the same square into two adjacent source profiles.
fn split() -> PcbRegion {
    polygons_to_profile(
        vec![
            rect_polygon([-0.5, 0.0], [1.0, 2.0], 0.0),
            rect_polygon([0.5, 0.0], [1.0, 2.0], 0.0),
        ],
        None,
    )
}
/// Serialize complete duplicate findings so order, evidence and markers participate.
fn findings(layers: &[(String, &PcbRegion)]) -> Vec<u8> {
    serde_json::to_vec(&duplicate_layer_geometry_readiness(layers, &Scalar::zero())).unwrap()
}
/// Create twenty layers in reverse lexical order with identical copper.
fn board() -> BoardModel {
    BoardModel {
        source: "layer-order fixture".into(),
        copper: (0..20)
            .rev()
            .map(|index| CopperFeature {
                layer: format!("L{index:02}"),
                net: None,
                kind: CopperKind::Pad,
                region: whole(),
                location: [Scalar::zero(), Scalar::zero()],
            })
            .collect(),
        drills: vec![],
        board_outline: None,
        panel_features: None,
    }
}

/// Verify equal material before checking order independence across different decompositions.
#[test]
fn duplicate_pair_order_preserves_complete_serialized_finding() {
    let whole = whole();
    let split = split();
    assert!(
        super::xor_for_check(&whole, &split, "layer-sanity", vec!["A".into(), "B".into()])
            .unwrap()
            .try_is_empty()
            .unwrap()
    );
    let forward = [("A".into(), &split), ("B".into(), &whole)];
    let reversed = [("B".into(), &whole), ("A".into(), &split)];
    assert_eq!(findings(&forward), findings(&reversed));
}

/// Compare all six input permutations with the same ordered three-pair report.
#[test]
fn all_three_layer_permutations_preserve_pair_rows_and_ids() {
    let whole = whole();
    let split = split();
    let layers = [
        ("A".to_string(), &split),
        ("B".to_string(), &whole),
        ("C".to_string(), &split),
    ];
    let expected = findings(&layers);
    for order in [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ] {
        let actual = order.map(|index| layers[index].clone());
        assert_eq!(findings(&actual), expected);
    }
}

/// Reversing two failed sources must preserve the complete uncertainty report.
#[test]
fn source_failure_choice_and_layer_labels_are_order_independent() {
    let failed = |name: &str| {
        polygons_to_profile(
            vec![
                rect_polygon([0.0, 0.0], [2.0, 2.0], 0.0)
                    .with_exact_construction_error(format!("failed {name}")),
            ],
            Some(LayerMetadata { name: name.into() }),
        )
    };
    let a = failed("A");
    let z = failed("Z");
    assert_eq!(
        findings(&[("A".into(), &a), ("Z".into(), &z)]),
        findings(&[("Z".into(), &z), ("A".into(), &a)])
    );
}

/// Reversing source features cannot change lexical copper order or filled area.
#[test]
fn copper_layer_names_repeat_in_lexical_order() {
    let mut board = board();
    let expected = (0..20)
        .map(|index| format!("L{index:02}"))
        .collect::<Vec<_>>();
    for _ in 0..16 {
        let layers = board.copper_layers(&[]).unwrap();
        assert_eq!(
            layers.iter().map(|(name, _)| name).collect::<Vec<_>>(),
            expected.iter().collect::<Vec<_>>()
        );
        for (_, region) in layers {
            assert_eq!(region.try_area().unwrap(), Scalar::from(4));
        }
        board.copper.reverse();
    }
}

/// Ignore repeated and missing selections while preserving canonical output order.
#[test]
fn layer_filter_order_and_duplicates_do_not_change_ordered_projection() {
    let board = board();
    for selection in [
        vec!["L19".into(), "L01".into(), "L10".into()],
        vec![
            "L10".into(),
            "L01".into(),
            "L19".into(),
            "L10".into(),
            "missing".into(),
        ],
    ] {
        for _ in 0..16 {
            let layers = board.copper_layers(&selection).unwrap();
            assert_eq!(
                layers
                    .iter()
                    .map(|(name, _)| name.as_str())
                    .collect::<Vec<_>>(),
                ["L01", "L10", "L19"]
            );
        }
    }
}

/// Keep both source centers from the lexically first layer despite material equivalence.
#[test]
fn canonical_first_layer_keeps_its_authored_optional_markers() {
    let whole = whole();
    let split = split();
    let rows = duplicate_layer_geometry_readiness(
        &[("A".into(), &split), ("B".into(), &whole)],
        &Scalar::zero(),
    );
    assert_eq!(rows.len(), 1);
    assert_eq!(rows[0].locations(), [[-0.5, 0.0], [0.5, 0.0]]);
    assert_eq!(rows[0].total_area(), 4.0);
}

/// Equal areas on separated supports must remain clear in either lexical position.
#[test]
fn canonical_order_does_not_create_duplicate_geometry() {
    let whole = whole();
    let other = polygons_to_profile(vec![rect_polygon([10.0, 0.0], [2.0, 2.0], 0.0)], None);
    assert_eq!(
        findings(&[("B".into(), &whole), ("A".into(), &other)]),
        b"[]"
    );
}
