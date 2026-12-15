//! Shared board, line and disc fixtures for signal, RF and safety reviews.

use crate::LayerMetadata;
use crate::geometry::{circle_polygon, line_polygon, polygons_to_profile};
use crate::kicad::{BoardModel, CopperFeature, CopperKind};

/// Keep the supplied copper in order on a board without drills or outline.
pub(super) fn board_with_copper(copper: Vec<CopperFeature>) -> BoardModel {
    BoardModel {
        source: "test".to_string(),
        copper,
        drills: Vec::new(),
        board_outline: None,
        panel_features: None,
    }
}

/// Place a straight feature on front copper with a midpoint anchor.
pub(super) fn copper_line(
    net: &str,
    kind: CopperKind,
    start: [f64; 2],
    end: [f64; 2],
    width: f64,
) -> CopperFeature {
    copper_line_on_layer(net, kind, "F.Cu", start, end, width)
}

/// Use the endpoint midpoint and the polygonal trace at the requested width.
pub(super) fn copper_line_on_layer(
    net: &str,
    kind: CopperKind,
    layer: &str,
    start: [f64; 2],
    end: [f64; 2],
    width: f64,
) -> CopperFeature {
    CopperFeature {
        layer: layer.to_string(),
        net: Some(net.to_string()),
        kind,
        location: [
            crate::geometry::exact_real((start[0] + end[0]) / 2.0),
            crate::geometry::exact_real((start[1] + end[1]) / 2.0),
        ],
        region: polygons_to_profile(
            vec![line_polygon(start, end, width).expect("test line should be valid")],
            Some(LayerMetadata {
                name: "test line".to_string(),
            }),
        ),
    }
}

/// Place a front test disc using the specified full diameter.
pub(super) fn copper_disc(
    net: &str,
    kind: CopperKind,
    location: [f64; 2],
    diameter: f64,
) -> CopperFeature {
    copper_disc_on_layer(net, kind, "F.Cu", location, diameter)
}

/// Build a 32-sided test disc with its center as the authored anchor.
pub(super) fn copper_disc_on_layer(
    net: &str,
    kind: CopperKind,
    layer: &str,
    location: [f64; 2],
    diameter: f64,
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
            vec![circle_polygon(location, diameter / 2.0, 32)],
            Some(LayerMetadata {
                name: "test disc".to_string(),
            }),
        ),
    }
}
