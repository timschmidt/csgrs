//! Ordinary paste metrics, layer selection and sparse stencil workloads.

use super::{
    paste_aperture_aspect_ratio_readiness, paste_via_exposure_readiness,
    stencil_area_ratio_readiness, thermal_pad_paste_windowpane_readiness,
    tombstone_paste_imbalance_readiness,
};
use crate::geometry::{Coord, LineString, Polygon};
use crate::geometry::{circle_polygon, polygons_to_profile};
use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
use crate::scalar::scalar;
use crate::{LayerMetadata, PcbRegion};

/// Require windowpane guidance for a single aperture covering 81% of a large pad.
#[test]
fn thermal_pad_paste_windowpane_readiness_reports_single_large_aperture() {
    let copper = region("top", vec![square(0.0, 0.0, 4.0, 4.0)]);
    let paste = region("paste", vec![square(0.2, 0.2, 3.8, 3.8)]);

    let violations = thermal_pad_paste_windowpane_readiness(
        "paste",
        &paste,
        "top",
        &copper,
        &crate::scalar::scalar("4.0"),
        &crate::scalar::scalar("0.65"),
        &crate::scalar::scalar("1.0e-9"),
    );

    assert_eq!(violations.len(), 1);
    assert_eq!(
        violations[0].check,
        "thermal-pad-paste-windowpane-readiness"
    );
    assert!(
        violations[0]
            .message
            .as_deref()
            .is_some_and(|message| message.contains("windowpane"))
    );
}

/// Accept four separate openings or one opening below the coverage limit.
#[test]
fn thermal_pad_paste_windowpane_readiness_accepts_split_or_small_apertures() {
    let copper = region("top", vec![square(0.0, 0.0, 4.0, 4.0)]);
    let split_paste = region(
        "paste",
        vec![
            square(0.2, 0.2, 1.6, 1.6),
            square(2.4, 0.2, 3.8, 1.6),
            square(0.2, 2.4, 1.6, 3.8),
            square(2.4, 2.4, 3.8, 3.8),
        ],
    );
    let reduced_paste = region("paste", vec![square(0.2, 0.2, 2.0, 2.0)]);

    assert!(
        thermal_pad_paste_windowpane_readiness(
            "paste",
            &split_paste,
            "top",
            &copper,
            &crate::scalar::scalar("4.0"),
            &crate::scalar::scalar("0.65"),
            &crate::scalar::scalar("1.0e-9")
        )
        .is_empty()
    );
    assert!(
        thermal_pad_paste_windowpane_readiness(
            "paste",
            &reduced_paste,
            "top",
            &copper,
            &crate::scalar::scalar("4.0"),
            &crate::scalar::scalar("0.65"),
            &crate::scalar::scalar("1.0e-9")
        )
        .is_empty()
    );
}

/// Keep the one covering aperture among 2,000 distant candidates within the debug time limit.
#[test]
fn thermal_pad_paste_windowpane_readiness_culls_sparse_paste_fields() {
    let copper = region("top", vec![square(0.0, 0.0, 4.0, 4.0)]);
    let paste = region(
        "paste",
        (0..2_000)
            .map(|index| {
                let x = 100.0 + index as f64 * 5.0;
                square(x, 0.0, x + 1.0, 1.0)
            })
            .chain([square(0.2, 0.2, 3.8, 3.8)])
            .collect(),
    );

    let started = std::time::Instant::now();
    let violations = thermal_pad_paste_windowpane_readiness(
        "paste",
        &paste,
        "top",
        &copper,
        &crate::scalar::scalar("4.0"),
        &crate::scalar::scalar("0.65"),
        &crate::scalar::scalar("1.0e-9"),
    );

    assert_eq!(violations.len(), 1);
    assert!(
        started.elapsed() < std::time::Duration::from_secs(2),
        "thermal-pad paste windowpane should index sparse paste fields"
    );
}

/// Check the release warning for a rectangular aperture with a ten-to-one span ratio.
#[test]
fn paste_aperture_aspect_ratio_readiness_reports_long_sliver_apertures() {
    let paste = region("paste", vec![square(0.0, 0.0, 5.0, 0.5)]);

    let violations = paste_aperture_aspect_ratio_readiness(
        "paste",
        &paste,
        &crate::scalar::scalar("4.0"),
        &crate::scalar::scalar("1.0e-9"),
    );

    assert_eq!(violations.len(), 1);
    assert_eq!(violations[0].check, "paste-aperture-aspect-ratio-readiness");
    assert!(
        violations[0]
            .message
            .as_deref()
            .is_some_and(|message| message.contains("stencil release"))
    );
}

/// Require an area ratio warning for a small square on a thick stencil.
#[test]
fn stencil_area_ratio_readiness_reports_low_area_ratio_apertures() {
    let paste = region("paste", vec![square(0.0, 0.0, 0.18, 0.18)]);

    let violations = stencil_area_ratio_readiness(
        "paste",
        &paste,
        &crate::scalar::scalar("0.15"),
        &crate::scalar::scalar("0.66"),
        &crate::scalar::scalar("1.0e-9"),
    );

    assert_eq!(violations.len(), 1);
    assert_eq!(violations[0].check, "stencil-area-ratio-readiness");
    assert!(
        violations[0]
            .message
            .as_deref()
            .is_some_and(|message| message.contains("area ratio"))
    );
}

/// Accept a printable square, exclude a small aperture and respect disabled thickness.
#[test]
fn stencil_area_ratio_readiness_allows_printable_or_unconfigured_apertures() {
    let paste = region(
        "paste",
        vec![square(0.0, 0.0, 0.5, 0.5), square(1.0, 0.0, 1.05, 0.05)],
    );

    assert!(
        stencil_area_ratio_readiness(
            "paste",
            &paste,
            &crate::scalar::scalar("0.15"),
            &crate::scalar::scalar("0.66"),
            &crate::scalar::scalar("0.01"),
        )
        .is_empty()
    );
    assert!(
        stencil_area_ratio_readiness(
            "paste",
            &paste,
            &crate::scalar::scalar("0"),
            &crate::scalar::scalar("0.66"),
            &crate::scalar::scalar("1.0e-9"),
        )
        .is_empty()
    );
}

/// Accept a three-to-one aperture under a four-to-one limit.
#[test]
fn paste_aperture_aspect_ratio_readiness_allows_compact_apertures() {
    let paste = region("paste", vec![square(0.0, 0.0, 1.5, 0.5)]);

    assert!(
        paste_aperture_aspect_ratio_readiness(
            "paste",
            &paste,
            &crate::scalar::scalar("4.0"),
            &crate::scalar::scalar("1.0e-9"),
        )
        .is_empty()
    );
}

/// Compare full and half paste coverage on two neighboring equal pads.
#[test]
fn tombstone_paste_imbalance_readiness_reports_neighboring_pad_imbalance() {
    let copper = region(
        "top",
        vec![square(0.0, 0.0, 1.0, 1.0), square(1.4, 0.0, 2.4, 1.0)],
    );
    let paste = region(
        "paste",
        vec![square(0.0, 0.0, 1.0, 1.0), square(1.4, 0.0, 1.9, 1.0)],
    );

    let violations = tombstone_paste_imbalance_readiness(
        "paste",
        &paste,
        "top",
        &copper,
        &scalar("2.0"),
        &scalar("0.30"),
        &crate::scalar::scalar("1.0e-9"),
    );

    assert_eq!(violations.len(), 1);
    assert_eq!(violations[0].check, "tombstone-paste-imbalance-readiness");
    assert!(
        violations[0]
            .message
            .as_deref()
            .is_some_and(|message| message.contains("tombstoning"))
    );
}

/// Exclude balanced neighbors and well-separated imbalanced pads.
#[test]
fn tombstone_paste_imbalance_readiness_allows_balanced_or_distant_pads() {
    let balanced_copper = region(
        "top",
        vec![square(0.0, 0.0, 1.0, 1.0), square(1.4, 0.0, 2.4, 1.0)],
    );
    let balanced_paste = region(
        "paste",
        vec![square(0.1, 0.0, 0.9, 1.0), square(1.5, 0.0, 2.3, 1.0)],
    );
    let distant_copper = region(
        "top",
        vec![square(0.0, 0.0, 1.0, 1.0), square(5.0, 0.0, 6.0, 1.0)],
    );
    let distant_paste = region(
        "paste",
        vec![square(0.0, 0.0, 1.0, 1.0), square(5.0, 0.0, 5.5, 1.0)],
    );

    assert!(
        tombstone_paste_imbalance_readiness(
            "paste",
            &balanced_paste,
            "top",
            &balanced_copper,
            &scalar("2.0"),
            &scalar("0.30"),
            &crate::scalar::scalar("1.0e-9")
        )
        .is_empty()
    );
    assert!(
        tombstone_paste_imbalance_readiness(
            "paste",
            &distant_paste,
            "top",
            &distant_copper,
            &scalar("2.0"),
            &scalar("0.30"),
            &crate::scalar::scalar("1.0e-9")
        )
        .is_empty()
    );
}

/// Find the one eligible imbalanced pair among 2,000 remote pads within two seconds.
#[test]
fn tombstone_paste_imbalance_readiness_culls_sparse_pad_fields() {
    let mut copper_polygons = (0..2_000)
        .map(|index| {
            let x = 100.0 + index as f64 * 5.0;
            square(x, 0.0, x + 1.0, 1.0)
        })
        .collect::<Vec<_>>();
    copper_polygons.push(square(0.0, 0.0, 1.0, 1.0));
    copper_polygons.push(square(1.4, 0.0, 2.4, 1.0));
    let copper = region("top", copper_polygons);
    let paste = region(
        "paste",
        vec![square(0.0, 0.0, 1.0, 1.0), square(1.4, 0.0, 1.9, 1.0)],
    );

    let started = std::time::Instant::now();
    let violations = tombstone_paste_imbalance_readiness(
        "paste",
        &paste,
        "top",
        &copper,
        &scalar("2.0"),
        &scalar("0.30"),
        &crate::scalar::scalar("1.0e-9"),
    );

    assert_eq!(violations.len(), 1);
    assert!(
        started.elapsed() < std::time::Duration::from_secs(2),
        "tombstone paste imbalance should index sparse pad fields before pair review"
    );
}

/// Keep the two relevant paste profiles among 2,000 distant openings within two seconds.
#[test]
fn tombstone_paste_imbalance_readiness_culls_sparse_paste_fields() {
    let copper = region(
        "top",
        vec![square(0.0, 0.0, 1.0, 1.0), square(1.4, 0.0, 2.4, 1.0)],
    );
    let paste = region(
        "paste",
        (0..2_000)
            .map(|index| {
                let x = 100.0 + index as f64 * 5.0;
                square(x, 0.0, x + 1.0, 1.0)
            })
            .chain([square(0.0, 0.0, 1.0, 1.0), square(1.4, 0.0, 1.9, 1.0)])
            .collect(),
    );

    let started = std::time::Instant::now();
    let violations = tombstone_paste_imbalance_readiness(
        "paste",
        &paste,
        "top",
        &copper,
        &scalar("2.0"),
        &scalar("0.30"),
        &crate::scalar::scalar("1.0e-9"),
    );

    assert_eq!(violations.len(), 1);
    assert!(
        started.elapsed() < std::time::Duration::from_secs(2),
        "tombstone paste imbalance should index sparse paste fields before paste-ratio review"
    );
}

/// Report the plated opening under a central paste square and retain assembly guidance.
#[test]
fn paste_via_exposure_readiness_reports_paste_over_via_drill() {
    let board = BoardModel {
        source: "test".to_string(),
        copper: vec![copper_disc("GND", CopperKind::Via, [0.0, 0.0], 0.16)],
        drills: vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.20"),
            net: Some("GND".to_string()),
            plated: true,
        }],
        board_outline: None,
        panel_features: None,
    };
    let paste = region("paste", vec![square(-0.2, -0.2, 0.2, 0.2)]);

    let violations = paste_via_exposure_readiness(
        "F.Paste",
        &paste,
        &board,
        &[],
        &crate::scalar::scalar("1.0e-9"),
    );

    assert_eq!(violations.len(), 1);
    assert_eq!(violations[0].check, "paste-via-exposure-readiness");
    assert!(
        violations[0]
            .message
            .as_deref()
            .is_some_and(|message| message.contains("solder wicking"))
    );
}

/// Exclude a remote opening and a via on an unselected copper layer.
#[test]
fn paste_via_exposure_readiness_allows_distant_or_unselected_vias() {
    let board = BoardModel {
        source: "test".to_string(),
        copper: vec![copper_disc_on_layer(
            "GND",
            CopperKind::Via,
            "B.Cu",
            [0.0, 0.0],
            0.16,
        )],
        drills: vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.20"),
            net: Some("GND".to_string()),
            plated: true,
        }],
        board_outline: None,
        panel_features: None,
    };
    let distant_paste = region("paste", vec![square(1.0, 1.0, 1.4, 1.4)]);
    let overlapping_paste = region("paste", vec![square(-0.2, -0.2, 0.2, 0.2)]);

    assert!(
        paste_via_exposure_readiness(
            "B.Paste",
            &distant_paste,
            &board,
            &[],
            &crate::scalar::scalar("1.0e-9")
        )
        .is_empty()
    );
    assert!(
        paste_via_exposure_readiness(
            "F.Paste",
            &overlapping_paste,
            &board,
            &["F.Cu".to_string()],
            &crate::scalar::scalar("1.0e-9")
        )
        .is_empty()
    );
}

/// Find one plated opening among 2,000 distant paste profiles within two seconds.
#[test]
fn paste_via_exposure_readiness_culls_sparse_paste_fields() {
    let board = BoardModel {
        source: "test".to_string(),
        copper: vec![copper_disc("GND", CopperKind::Via, [0.0, 0.0], 0.16)],
        drills: vec![DrillFeature {
            location: [
                crate::geometry::exact_real(0.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.20"),
            net: Some("GND".to_string()),
            plated: true,
        }],
        board_outline: None,
        panel_features: None,
    };
    let paste = region(
        "paste",
        (0..2_000)
            .map(|index| {
                let x = 100.0 + index as f64 * 5.0;
                square(x, 0.0, x + 1.0, 1.0)
            })
            .chain([square(-0.2, -0.2, 0.2, 0.2)])
            .collect(),
    );

    let started = std::time::Instant::now();
    let violations = paste_via_exposure_readiness(
        "F.Paste",
        &paste,
        &board,
        &[],
        &crate::scalar::scalar("1.0e-9"),
    );

    assert_eq!(violations.len(), 1);
    assert!(
        started.elapsed() < std::time::Duration::from_secs(2),
        "paste-via exposure should index sparse paste fields before via-opening review"
    );
}

/// Attach the supplied layer name while preserving the native union and authored profiles.
fn region(name: &str, polygons: Vec<Polygon<f64>>) -> PcbRegion {
    polygons_to_profile(
        polygons,
        Some(LayerMetadata {
            name: name.to_string(),
        }),
    )
}

/// Close an axis-aligned rectangular ring around the supplied extrema without holes.
fn square(min_x: f64, min_y: f64, max_x: f64, max_y: f64) -> Polygon<f64> {
    Polygon::new(
        LineString::from(vec![
            Coord { x: min_x, y: min_y },
            Coord { x: max_x, y: min_y },
            Coord { x: max_x, y: max_y },
            Coord { x: min_x, y: max_y },
            Coord { x: min_x, y: min_y },
        ]),
        Vec::new(),
    )
}

/// Place a circular copper feature on the front copper layer.
fn copper_disc(net: &str, kind: CopperKind, location: [f64; 2], radius: f64) -> CopperFeature {
    copper_disc_on_layer(net, kind, "F.Cu", location, radius)
}

/// Lift the finite center to native coordinates and retain a 32-segment circle report.
fn copper_disc_on_layer(
    net: &str,
    kind: CopperKind,
    layer: &str,
    location: [f64; 2],
    radius: f64,
) -> CopperFeature {
    CopperFeature {
        layer: layer.to_string(),
        net: Some(net.to_string()),
        kind,
        location: [
            crate::geometry::exact_real(location[0]),
            crate::geometry::exact_real(location[1]),
        ],
        region: polygons_to_profile(
            vec![circle_polygon(location, radius, 32)],
            Some(LayerMetadata {
                name: "feature".to_string(),
            }),
        ),
    }
}
