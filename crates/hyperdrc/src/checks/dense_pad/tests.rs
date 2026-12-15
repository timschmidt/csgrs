//! Exercise dense pad qualification, support, clearance and spatial filtering.

use super::{
    DENSE_PAD_CLUSTER_MIN_PADS, dense_pad_escape_readiness, dense_pad_mask_bridge_readiness,
    dense_pad_via_spacing_readiness, dense_pad_via_spacing_readiness_with_stats,
    local_fiducial_readiness,
};
use crate::LayerMetadata;
use crate::geometry::{circle_polygon, polygons_to_profile, rect_polygon};
use crate::kicad::{BoardModel, CopperFeature, CopperKind};

/// Lift the exact binary value of a finite fixture threshold.
fn s(value: f64) -> crate::Scalar {
    crate::geometry::exact_real(value)
}

#[test]
/// Report a missing pair of local registration targets for sixteen pads.
fn local_fiducial_readiness_reports_dense_clusters_without_nearby_fiducials() {
    let board = board_with_copper(dense_pad_cluster());

    let violations = local_fiducial_readiness(&board, &[], &s(0.8), &s(5.0));

    assert_eq!(violations.len(), 1);
    assert_eq!(violations[0].check, "local-fiducial-readiness");
}

#[test]
/// Accept two nearby targets and skip the same count of widely spaced pads.
fn local_fiducial_readiness_accepts_nearby_local_fiducials_or_sparse_pads() {
    let mut copper = dense_pad_cluster();
    copper.push(fiducial("F.Cu", [-1.0, -1.0], 0.8));
    copper.push(fiducial("F.Cu", [2.5, -1.0], 0.8));
    assert!(local_fiducial_readiness(&board_with_copper(copper), &[], &s(0.8), &s(5.0)).is_empty());

    let mut sparse = Vec::new();
    for index in 0..DENSE_PAD_CLUSTER_MIN_PADS {
        sparse.push(copper_pad(
            &format!("P{index}"),
            [index as f64 * 1.0, 0.0],
            0.20,
            0.20,
        ));
    }
    assert!(local_fiducial_readiness(&board_with_copper(sparse), &[], &s(0.8), &s(5.0)).is_empty());
}

#[test]
/// Find both local targets among two thousand remote pads within two seconds.
fn local_fiducial_readiness_culls_sparse_fiducial_fields() {
    let mut copper = dense_pad_cluster();
    copper.extend((0..2_000).map(|index| {
        fiducial(
            "F.Cu",
            [100.0 + index as f64 * 4.0, 100.0 + index as f64 * 0.01],
            0.8,
        )
    }));
    copper.push(fiducial("F.Cu", [-1.0, -1.0], 0.8));
    copper.push(fiducial("F.Cu", [2.5, -1.0], 0.8));

    let started = std::time::Instant::now();
    let violations = local_fiducial_readiness(&board_with_copper(copper), &[], &s(0.8), &s(5.0));

    assert!(violations.is_empty());
    assert!(
        started.elapsed() < std::time::Duration::from_secs(2),
        "local fiducial review should spatially cull distant fiducials"
    );
}

#[test]
/// A qualified front group without a via needs an escape review.
fn dense_pad_escape_readiness_reports_missing_escape_via() {
    let board = board_with_copper(dense_pad_cluster());

    let violations = dense_pad_escape_readiness(&board, &[], &s(0.8), &s(2.0));

    assert_eq!(violations.len(), 1);
    assert_eq!(violations[0].check, "dense-pad-escape-readiness");
}

#[test]
/// Find one central via despite two thousand distant candidates.
fn dense_pad_escape_readiness_culls_sparse_via_fields() {
    let mut copper = dense_pad_cluster();
    copper.extend(
        (0..2_000).map(|index| copper_via("ESC", [100.0 + index as f64 * 4.0, 100.0], 0.20)),
    );
    copper.push(copper_via("ESC", [0.75, 0.75], 0.20));

    let started = std::time::Instant::now();
    let violations = dense_pad_escape_readiness(&board_with_copper(copper), &[], &s(0.8), &s(2.0));

    assert!(violations.is_empty());
    assert!(
        started.elapsed() < std::time::Duration::from_secs(2),
        "dense-pad escape review should spatially cull distant vias"
    );
}

#[test]
/// Report the sublimit boundary gap near a corner pad.
fn dense_pad_via_spacing_readiness_reports_close_escape_via() {
    let mut copper = dense_pad_cluster();
    copper.push(copper_via("ESC", [0.32, 0.0], 0.20));
    let board = board_with_copper(copper);

    let violations = dense_pad_via_spacing_readiness(
        &board,
        &[],
        &s(0.8),
        &s(2.0),
        &s(0.15),
        &crate::scalar::scalar("1.0e-9"),
    );

    assert_eq!(violations.len(), 1);
    assert_eq!(violations[0].check, "dense-pad-via-spacing-readiness");
    assert!(
        violations[0]
            .message
            .as_deref()
            .is_some_and(|message| message.contains("pad/via clearance"))
    );
}

#[test]
/// Exclude sparse groups, remote anchors and vias on unselected layers.
fn dense_pad_via_spacing_readiness_allows_sparse_far_or_selected_out_vias() {
    let mut sparse = Vec::new();
    for index in 0..DENSE_PAD_CLUSTER_MIN_PADS {
        sparse.push(copper_pad(
            &format!("P{index}"),
            [index as f64 * 1.0, 0.0],
            0.20,
            0.20,
        ));
    }
    sparse.push(copper_via("ESC", [0.32, 0.0], 0.20));
    assert!(
        dense_pad_via_spacing_readiness(
            &board_with_copper(sparse),
            &[],
            &s(0.8),
            &s(2.0),
            &s(0.15),
            &crate::scalar::scalar("1.0e-9")
        )
        .is_empty()
    );

    let mut far = dense_pad_cluster();
    far.push(copper_via("ESC", [10.0, 10.0], 0.20));
    assert!(
        dense_pad_via_spacing_readiness(
            &board_with_copper(far),
            &[],
            &s(0.8),
            &s(2.0),
            &s(0.15),
            &crate::scalar::scalar("1.0e-9")
        )
        .is_empty()
    );

    let mut selected_out = dense_pad_cluster();
    selected_out.push(copper_via_on_layer("B.Cu", "ESC", [0.32, 0.0], 0.20));
    assert!(
        dense_pad_via_spacing_readiness(
            &board_with_copper(selected_out),
            &["F.Cu".to_string()],
            &s(0.8),
            &s(2.0),
            &s(0.15),
            &crate::scalar::scalar("1.0e-9")
        )
        .is_empty()
    );
}

#[test]
/// Limit the exact search to four vias and at most sixteen pad boundaries.
fn dense_pad_via_spacing_readiness_culls_sparse_via_fields() {
    let mut copper = dense_pad_cluster();
    copper.extend(
        (0..2_000).map(|index| copper_via("ESC", [100.0 + index as f64 * 4.0, 100.0], 0.20)),
    );
    copper.push(copper_via("ESC_NEAR", [0.32, 0.0], 0.20));

    let (violations, stats) = dense_pad_via_spacing_readiness_with_stats(
        &board_with_copper(copper),
        &[],
        &s(0.8),
        &s(2.0),
        &s(0.15),
        &crate::scalar::scalar("1.0e-9"),
    );

    assert_eq!(violations.len(), 1);
    assert!(
        stats.via_candidates <= 4,
        "spatial index admitted {} of 2001 vias",
        stats.via_candidates
    );
    assert_eq!(stats.exact_via_distances, stats.via_candidates);
    assert!(stats.pad_candidates <= DENSE_PAD_CLUSTER_MIN_PADS);
    assert_eq!(stats.exact_pad_clearances, stats.pad_candidates);
}

#[test]
/// Find one bad via among two thousand pads within two seconds.
fn dense_pad_via_spacing_readiness_culls_large_pad_clusters_per_via() {
    let mut copper = (0..2_000)
        .map(|index| {
            copper_pad(
                &format!("P{index}"),
                [(index % 50) as f64 * 0.5, (index / 50) as f64 * 0.5],
                0.20,
                0.20,
            )
        })
        .collect::<Vec<_>>();
    copper.push(copper_via("ESC_NEAR", [0.32, 0.0], 0.20));

    let started = std::time::Instant::now();
    let violations = dense_pad_via_spacing_readiness(
        &board_with_copper(copper),
        &[],
        &s(0.8),
        &s(25.0),
        &s(0.15),
        &crate::scalar::scalar("1.0e-9"),
    );

    assert_eq!(violations.len(), 1);
    assert!(
        started.elapsed() < std::time::Duration::from_secs(2),
        "dense-pad via spacing should index large pad clusters before exact pad/via review"
    );
}

#[test]
/// A narrow gap between large pads triggers the mask proxy.
fn dense_pad_mask_bridge_readiness_reports_tight_dense_pad_web() {
    let board = board_with_copper(dense_pad_cluster_with_size(0.45));

    let violations = dense_pad_mask_bridge_readiness(&board, &[], &s(0.8), &s(0.10));

    assert_eq!(violations.len(), 1);
    assert_eq!(violations[0].check, "dense-pad-mask-bridge-readiness");
    assert!(
        violations[0]
            .message
            .as_deref()
            .is_some_and(|message| message.contains("mask web"))
    );
}

#[test]
/// Skip wide gaps, excessive pitch and unselected layers independently.
fn dense_pad_mask_bridge_readiness_allows_wider_web_sparse_or_selected_out_pads() {
    assert!(
        dense_pad_mask_bridge_readiness(
            &board_with_copper(dense_pad_cluster_with_size(0.25)),
            &[],
            &s(0.8),
            &s(0.10)
        )
        .is_empty()
    );

    let mut sparse = Vec::new();
    for index in 0..DENSE_PAD_CLUSTER_MIN_PADS {
        sparse.push(copper_pad(
            &format!("P{index}"),
            [index as f64 * 1.0, 0.0],
            0.45,
            0.45,
        ));
    }
    assert!(
        dense_pad_mask_bridge_readiness(&board_with_copper(sparse), &[], &s(0.8), &s(0.10))
            .is_empty()
    );

    let selected_out = dense_pad_cluster_with_size(0.45)
        .into_iter()
        .map(|mut pad| {
            pad.layer = "B.Cu".to_string();
            pad
        })
        .collect::<Vec<_>>();
    assert!(
        dense_pad_mask_bridge_readiness(
            &board_with_copper(selected_out),
            &["F.Cu".to_string()],
            &s(0.8),
            &s(0.10)
        )
        .is_empty()
    );
}

#[test]
/// Detect the dense group among two thousand remote pads within two seconds.
fn dense_pad_mask_bridge_readiness_culls_sparse_pad_fields() {
    let mut copper = (0..2_000)
        .map(|index| {
            copper_pad(
                &format!("P{index}"),
                [
                    100.0 + (index % 50) as f64 * 1.0,
                    100.0 + (index / 50) as f64 * 1.0,
                ],
                0.25,
                0.25,
            )
        })
        .collect::<Vec<_>>();
    copper.extend(dense_pad_cluster_with_size(0.45));

    let started = std::time::Instant::now();
    let violations =
        dense_pad_mask_bridge_readiness(&board_with_copper(copper), &[], &s(0.8), &s(0.10));

    assert_eq!(violations.len(), 1);
    assert!(
        started.elapsed() < std::time::Duration::from_secs(2),
        "dense-pad mask bridge should spatially cull distant pad fields before exact boundary distance"
    );
}

#[test]
/// Reject a sparse thirty by thirty grid within two seconds.
fn dense_pad_escape_readiness_culls_large_sparse_pad_fields() {
    let mut copper = Vec::new();
    for index in 0..900 {
        copper.push(copper_pad(
            &format!("P{index}"),
            [(index % 30) as f64 * 2.0, (index / 30) as f64 * 2.0],
            0.20,
            0.20,
        ));
    }
    let board = board_with_copper(copper);

    let start = std::time::Instant::now();
    let violations = dense_pad_escape_readiness(&board, &[], &s(0.8), &s(2.0));

    assert!(violations.is_empty());
    assert!(
        start.elapsed() < std::time::Duration::from_secs(2),
        "large sparse dense-pad fields should not require all-pairs pitch checks"
    );
}

/// Isolate the supplied copper from outlines, panel features and drills.
fn board_with_copper(copper: Vec<CopperFeature>) -> BoardModel {
    BoardModel {
        source: "test".to_string(),
        copper,
        drills: Vec::new(),
        board_outline: None,
        panel_features: None,
    }
}

/// Place quarter-unit squares at half-unit pitch.
fn dense_pad_cluster() -> Vec<CopperFeature> {
    dense_pad_cluster_with_size(0.25)
}

/// Assign a distinct net to each square in a four by four grid.
fn dense_pad_cluster_with_size(size: f64) -> Vec<CopperFeature> {
    let mut copper = Vec::new();
    for x in 0..4 {
        for y in 0..4 {
            copper.push(copper_pad(
                &format!("BGA_{x}_{y}"),
                [x as f64 * 0.5, y as f64 * 0.5],
                size,
                size,
            ));
        }
    }
    copper
}

/// Create front copper from a rectangle and retain its finite center.
fn copper_pad(net: &str, location: [f64; 2], width: f64, height: f64) -> CopperFeature {
    CopperFeature {
        layer: "F.Cu".to_string(),
        net: Some(net.to_string()),
        kind: CopperKind::Pad,
        location: [
            crate::geometry::exact_real(location[0]),
            crate::geometry::exact_real(location[1]),
        ],
        region: polygons_to_profile(
            vec![rect_polygon(location, [width, height], 0.0)],
            Some(LayerMetadata {
                name: "pad".to_string(),
            }),
        ),
    }
}

/// Model an unnamed registration target with a square footprint.
fn fiducial(layer: &str, location: [f64; 2], diameter: f64) -> CopperFeature {
    CopperFeature {
        layer: layer.to_string(),
        net: None,
        kind: CopperKind::Pad,
        location: [
            crate::geometry::exact_real(location[0]),
            crate::geometry::exact_real(location[1]),
        ],
        region: polygons_to_profile(
            vec![rect_polygon(location, [diameter, diameter], 0.0)],
            Some(LayerMetadata {
                name: "fiducial".to_string(),
            }),
        ),
    }
}

/// Use front copper for the ordinary escape via.
fn copper_via(net: &str, location: [f64; 2], diameter: f64) -> CopperFeature {
    copper_via_on_layer("F.Cu", net, location, diameter)
}

/// Approximate the fixture disk with a 32-sided polygon on the requested layer.
fn copper_via_on_layer(layer: &str, net: &str, location: [f64; 2], diameter: f64) -> CopperFeature {
    CopperFeature {
        layer: layer.to_string(),
        net: Some(net.to_string()),
        kind: CopperKind::Via,
        location: [
            crate::geometry::exact_real(location[0]),
            crate::geometry::exact_real(location[1]),
        ],
        region: polygons_to_profile(
            vec![circle_polygon(location, diameter / 2.0, 32)],
            Some(LayerMetadata {
                name: "via".to_string(),
            }),
        ),
    }
}
