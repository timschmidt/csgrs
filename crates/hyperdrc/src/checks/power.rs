//! Power-converter and switching-node readiness checks.
//!
//! These checks focus on the geometry that tends to dominate switch-mode power
//! converter release review: high-dV/dt nodes, inductor keepouts, and nearby
//! copper that can increase coupling or unintended loop area.
//!
//! Reliability note: switching-node and inductor checks are name/geometry
//! heuristics, not loop-area extraction or EMI simulation. Suspect findings need
//! review against the schematic, regulator layout guide, and measured layout.

use super::copper_pairs::PairRule;
use crate::Scalar;
use crate::kicad::BoardModel;
use crate::report::Violation;

/// Review switching and motor-drive names against other same-layer nets,
/// including unnamed copper and excluding ground. Empty selection includes
/// every layer. Each source uses a signed round offset. Report components
/// strictly above `min_area` or a boundary gap at most `keepout` if none
/// survive. Every hit requires both finite anchors. A failed expansion
/// blocks that source, a failed report blocks the pair, and shared work
/// denial invalidates the review. This is a coupling heuristic.
pub fn switch_node_keepout_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    keepout: Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    PairRule::Switch.review(board, selected_layers, &keepout, min_area)
}

/// Check each inductor or switch-node name against other same-layer copper,
/// including ground and unnamed neighbors. Empty selection includes all layers.
/// A nonpositive keepout disables the check. When an eligible pair needs a
/// decision, an unresolved sign remains uncertain. Report offset intersections
/// strictly above `min_area` or a closed boundary-gap hit if none survive.
/// Both anchors must project. Local failures retain independent findings
/// unless shared work is denied. Shielding and EMI require separate review.
pub fn inductor_copper_keepout_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    keepout: Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    PairRule::Inductor.review(board, selected_layers, &keepout, min_area)
}

/// Match switching, gate drive, motor and inductor hints as ASCII substrings.
pub(super) fn looks_switching_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "SW", "PHASE", "LX", "BOOT", "BST", "GATE", "HGATE", "LGATE", "DRV", "DRIVE", "MOTOR",
        "PWM", "IND", "INDUCTOR",
    ];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Select coil and inductor hints and the narrower family of switch-node labels.
pub(super) fn looks_inductor_or_switch_node(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = ["SW", "PHASE", "LX", "IND", "INDUCTOR", "COIL"];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Exercise name selection, ground exemptions and sparse power layouts.
#[cfg(test)]
mod tests {
    use crate::LayerMetadata;
    use crate::checks::copper_fixtures::board_with_copper;
    use crate::geometry::{polygons_to_profile, rect_polygon};
    use crate::kicad::{CopperFeature, CopperKind};

    use super::{inductor_copper_keepout_readiness, switch_node_keepout_readiness};

    #[test]
    /// Flag a close analog input and preserve the EMI guidance.
    fn switch_node_keepout_readiness_reports_nearby_non_ground_copper() {
        let board = board_with_copper(vec![
            copper_rect("BUCK_SW", CopperKind::Segment, "F.Cu", 0.0, 0.0, 1.0, 0.5),
            copper_rect("ADC_IN", CopperKind::Segment, "F.Cu", 1.2, 0.0, 2.0, 0.5),
            copper_rect("GND", CopperKind::Zone, "F.Cu", 0.0, 2.0, 2.0, 3.0),
        ]);

        let violations = switch_node_keepout_readiness(
            &board,
            &[],
            crate::scalar::scalar("0.3"),
            &crate::scalar::scalar("1e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "switch-node-keepout-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("EMI"))
        );
    }

    #[test]
    /// Exclude same-net, ground and remote neighbors from switching review.
    fn switch_node_keepout_readiness_allows_same_net_ground_and_distant_copper() {
        let board = board_with_copper(vec![
            copper_rect("BUCK_SW", CopperKind::Segment, "F.Cu", 0.0, 0.0, 1.0, 0.5),
            copper_rect("BUCK_SW", CopperKind::Pad, "F.Cu", 1.1, 0.0, 1.5, 0.5),
            copper_rect("GND", CopperKind::Zone, "F.Cu", 1.2, 0.0, 2.0, 0.5),
            copper_rect("ADC_IN", CopperKind::Segment, "F.Cu", 4.0, 0.0, 5.0, 0.5),
        ]);

        assert!(
            switch_node_keepout_readiness(
                &board,
                &[],
                crate::scalar::scalar("0.3"),
                &crate::scalar::scalar("1e-9"),
            )
            .is_empty()
        );
    }

    #[test]
    /// Keep the front aggressor among remote and back-side candidates.
    fn switch_node_keepout_readiness_handles_sparse_neighbor_fields() {
        let mut copper = sparse_signal_rects("GPIO", 2_000, 100.0);
        copper.push(copper_rect(
            "BUCK_SW",
            CopperKind::Segment,
            "F.Cu",
            0.0,
            0.0,
            1.0,
            0.5,
        ));
        copper.push(copper_rect(
            "ADC_NEAR",
            CopperKind::Segment,
            "F.Cu",
            1.2,
            0.0,
            2.0,
            0.5,
        ));
        copper.push(copper_rect(
            "ADC_OTHER_LAYER",
            CopperKind::Segment,
            "B.Cu",
            1.2,
            0.0,
            2.0,
            0.5,
        ));
        let board = board_with_copper(copper);

        let violations = switch_node_keepout_readiness(
            &board,
            &[],
            crate::scalar::scalar("0.3"),
            &crate::scalar::scalar("1e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(violations[0].message.as_ref().is_some_and(|message| {
            message.contains("ADC_NEAR") && !message.contains("ADC_OTHER_LAYER")
        }));
    }

    #[test]
    /// Require review of power ground inside an inductor keepout.
    fn inductor_copper_keepout_readiness_reports_ground_under_inductor_region() {
        let board = board_with_copper(vec![
            copper_rect("BUCK_LX", CopperKind::Pad, "F.Cu", 0.0, 0.0, 1.0, 0.8),
            copper_rect("PGND", CopperKind::Zone, "F.Cu", 1.2, 0.0, 2.0, 0.8),
        ]);

        let violations = inductor_copper_keepout_readiness(
            &board,
            &[],
            crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("1e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "inductor-copper-keepout-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("copper-free"))
        );
    }

    #[test]
    /// Ignore same-net material and ground on another layer.
    fn inductor_copper_keepout_readiness_respects_layer_and_same_net() {
        let board = board_with_copper(vec![
            copper_rect("COIL_SW", CopperKind::Pad, "B.Cu", 0.0, 0.0, 1.0, 0.8),
            copper_rect("COIL_SW", CopperKind::Zone, "B.Cu", 1.2, 0.0, 2.0, 0.8),
            copper_rect("GND", CopperKind::Zone, "F.Cu", 1.2, 0.0, 2.0, 0.8),
        ]);

        assert!(
            inductor_copper_keepout_readiness(
                &board,
                &[],
                crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1e-9"),
            )
            .is_empty()
        );
        assert!(
            inductor_copper_keepout_readiness(
                &board,
                &["F.Cu".to_string()],
                crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("1e-9"),
            )
            .is_empty()
        );
    }

    #[test]
    /// Retain the near ground zone among two thousand distant signal traces.
    fn inductor_copper_keepout_readiness_handles_sparse_copper_fields() {
        let mut copper = sparse_signal_rects("SIG", 2_000, 100.0);
        copper.push(copper_rect(
            "COIL_SW",
            CopperKind::Pad,
            "F.Cu",
            0.0,
            0.0,
            1.0,
            0.8,
        ));
        copper.push(copper_rect(
            "PGND",
            CopperKind::Zone,
            "F.Cu",
            1.2,
            0.0,
            2.0,
            0.8,
        ));
        let board = board_with_copper(copper);

        let violations = inductor_copper_keepout_readiness(
            &board,
            &[],
            crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("1e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "inductor-copper-keepout-readiness");
    }

    /// Place rectangular copper with the native midpoint as its report anchor.
    fn copper_rect(
        net: &str,
        kind: CopperKind,
        layer: &str,
        min_x: f64,
        min_y: f64,
        max_x: f64,
        max_y: f64,
    ) -> CopperFeature {
        CopperFeature {
            layer: layer.to_string(),
            net: Some(net.to_string()),
            kind,
            location: [
                crate::geometry::exact_real((min_x + max_x) / 2.0),
                crate::geometry::exact_real((min_y + max_y) / 2.0),
            ],
            region: polygons_to_profile(
                vec![rect_polygon(
                    [(min_x + max_x) / 2.0, (min_y + max_y) / 2.0],
                    [max_x - min_x, max_y - min_y],
                    0.0,
                )],
                Some(LayerMetadata {
                    name: "test rect".to_string(),
                }),
            ),
        }
    }

    /// Distribute labeled front traces on a three-unit grid away from the source.
    fn sparse_signal_rects(prefix: &str, count: usize, offset_x: f64) -> Vec<CopperFeature> {
        (0..count)
            .map(|index| {
                let x = offset_x + (index % 100) as f64 * 3.0;
                let y = (index / 100) as f64 * 3.0;
                copper_rect(
                    &format!("{prefix}{index}"),
                    CopperKind::Segment,
                    "F.Cu",
                    x,
                    y,
                    x + 0.8,
                    y + 0.4,
                )
            })
            .collect()
    }
}
