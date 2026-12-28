//! RF launch, via-fence, and antenna keepout readiness checks.
//!
//! These checks operate on parsed KiCad copper and use net-name heuristics to
//! find likely RF feeds and antenna regions. They intentionally stay separate
//! from broad board checks because RF review is driven by different geometry:
//! same-layer coupling, nearby copper-free regions, and parsed ground-stitching
//! evidence around launches and feedlines.
//!
//! Reliability note: RF intent inferred from names like `RF` or `ANT` is
//! suspect for custom naming schemes, shields, and intentional copper near
//! radiators. Verify findings against the RF layout plan or measured constraints.

use super::copper_pairs::PairRule;
use crate::Scalar;
use crate::kicad::BoardModel;
use crate::report::Violation;

mod fence;
/// Review same-layer ground via anchors around RF launches and feedlines.
pub use fence::rf_via_fence_readiness;

/// RF or antenna copper against non-ground neighbors, once per RF pair.
/// Empty selection includes every layer. Name hints select same-layer pairs
/// with unequal net labels. Expand the source by `clearance` and report overlap
/// components strictly above `min_area`. If none survive, a boundary gap at
/// most `clearance` requires two finite markers. Failed geometry blocks only
/// dependent findings unless the shared budget is exhausted.
pub fn rf_keepout_readiness(
    board: &BoardModel,
    clearance: &Scalar,
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    PairRule::Rf.review(board, selected_layers, clearance, min_area)
}

/// Antenna copper against all other nets, including ground, in each direction.
/// Plain RF feeds do not select a source. Nonpositive keepout disables review.
/// Empty selection includes every layer. Name hints select same-layer pairs
/// with unequal net labels. Expand the source by `keepout` and report overlap
/// components strictly above `min_area`. If none survive, a boundary gap at
/// most `keepout` requires two finite markers. Failed geometry blocks only
/// dependent findings unless the shared budget is exhausted.
pub fn antenna_copper_keepout_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    keepout: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    PairRule::Antenna.review(board, selected_layers, keepout, min_area)
}

/// Recognize radiator and radio hints without treating a plain RF feed as a radiator.
pub(super) fn looks_antenna_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = ["ANT", "ANTENNA", "GNSS", "GPS", "WIFI", "BT_", "BLE", "LTE"];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Check name selection, geometry and layer isolation on parsed-style boards.
#[cfg(test)]
mod tests {
    use crate::checks::copper_fixtures::{
        board_with_copper, copper_disc, copper_line, copper_line_on_layer,
    };
    use crate::kicad::CopperKind;

    use super::{antenna_copper_keepout_readiness, rf_keepout_readiness, rf_via_fence_readiness};

    #[test]
    /// Require one RF warning for close non-ground copper.
    fn rf_keepout_readiness_reports_antenna_near_non_ground_copper() {
        let board = board_with_copper(vec![
            copper_line("RF_ANT", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line("GPIO1", CopperKind::Segment, [0.0, 0.50], [1.0, 0.50], 0.10),
        ]);

        let violations = rf_keepout_readiness(
            &board,
            &crate::scalar::scalar("0.60"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "rf-keepout-readiness");
    }

    #[test]
    /// Exclude adjacent ground and remote signal copper from feed spacing.
    fn rf_keepout_readiness_allows_ground_or_distant_copper() {
        let board = board_with_copper(vec![
            copper_line("RF_ANT", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line("GND", CopperKind::Segment, [0.0, 0.20], [1.0, 0.20], 0.10),
            copper_line("GPIO1", CopperKind::Segment, [0.0, 2.0], [1.0, 2.0], 0.10),
        ]);

        assert!(
            rf_keepout_readiness(
                &board,
                &crate::scalar::scalar("0.60"),
                &[],
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    #[test]
    /// Keep only the near front GPIO among remote and opposite-layer alternatives.
    fn rf_keepout_readiness_culls_sparse_neighbor_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_line(
                    &format!("GPIO{index}"),
                    CopperKind::Segment,
                    [
                        100.0 + (index % 100) as f64 * 3.0,
                        (index / 100) as f64 * 3.0,
                    ],
                    [
                        101.0 + (index % 100) as f64 * 3.0,
                        (index / 100) as f64 * 3.0,
                    ],
                    0.10,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_line(
            "RF_ANT",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        ));
        copper.push(copper_line(
            "GPIO_NEAR",
            CopperKind::Segment,
            [0.0, 0.45],
            [1.0, 0.45],
            0.10,
        ));
        copper.push(copper_line_on_layer(
            "GPIO_OTHER_LAYER",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.45],
            [1.0, 0.45],
            0.10,
        ));
        let board = board_with_copper(copper);

        let violations = rf_keepout_readiness(
            &board,
            &crate::scalar::scalar("0.60"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(violations[0].message().is_some_and(|message| {
            message.contains("GPIO_NEAR") && !message.contains("GPIO_OTHER_LAYER")
        }));
    }

    #[test]
    /// Require antenna clearance even against a ground conductor.
    fn antenna_copper_keepout_readiness_reports_ground_copper() {
        let board = board_with_copper(vec![
            copper_line(
                "WIFI_ANT",
                CopperKind::Segment,
                [0.0, 0.0],
                [1.0, 0.0],
                0.10,
            ),
            copper_line("GND", CopperKind::Segment, [0.0, 0.35], [1.0, 0.35], 0.10),
        ]);

        let violations = antenna_copper_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.50"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "antenna-copper-keepout-readiness");
    }

    #[test]
    /// Retain the near ground warning amid distant ground traces.
    fn antenna_copper_keepout_readiness_culls_sparse_ground_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_line(
                    &format!("SIG{index}"),
                    CopperKind::Segment,
                    [
                        100.0 + (index % 100) as f64 * 3.0,
                        (index / 100) as f64 * 3.0,
                    ],
                    [
                        101.0 + (index % 100) as f64 * 3.0,
                        (index / 100) as f64 * 3.0,
                    ],
                    0.10,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_line(
            "WIFI_ANT",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        ));
        copper.push(copper_line(
            "GND",
            CopperKind::Segment,
            [0.0, 0.35],
            [1.0, 0.35],
            0.10,
        ));
        let board = board_with_copper(copper);

        let violations = antenna_copper_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.50"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "antenna-copper-keepout-readiness");
    }

    #[test]
    /// Restrict antenna review to the requested copper side.
    fn antenna_copper_keepout_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![
            copper_line_on_layer(
                "WIFI_ANT",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.0],
                [1.0, 0.0],
                0.10,
            ),
            copper_line_on_layer(
                "GND",
                CopperKind::Segment,
                "B.Cu",
                [0.0, 0.35],
                [1.0, 0.35],
                0.10,
            ),
        ]);

        assert!(
            antenna_copper_keepout_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert_eq!(
            antenna_copper_keepout_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("1.0e-9")
            )
            .len(),
            1
        );
    }

    #[test]
    /// Keep a feed-only label out of the stricter radiator rule.
    fn antenna_copper_keepout_readiness_ignores_plain_rf_feed_name() {
        let board = board_with_copper(vec![
            copper_line("RF_FEED", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line("GND", CopperKind::Segment, [0.0, 0.35], [1.0, 0.35], 0.10),
        ]);

        assert!(
            antenna_copper_keepout_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.50"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    #[test]
    /// Warn on a launch lacking a same-layer ground via.
    fn rf_via_fence_readiness_reports_rf_copper_without_nearby_ground_via() {
        let board = board_with_copper(vec![copper_line(
            "RF_ANT",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        )]);

        let violations = rf_via_fence_readiness(&board, &[], &crate::scalar::scalar("0.60"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "rf-via-fence-readiness");
    }

    #[test]
    /// Accept one close ground via and ignore ordinary GPIO.
    fn rf_via_fence_readiness_allows_nearby_ground_via_or_non_rf_copper() {
        let board = board_with_copper(vec![
            copper_line("RF_ANT", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_disc("GND", CopperKind::Via, [0.2, 0.2], 0.12),
            copper_line("GPIO1", CopperKind::Segment, [3.0, 0.0], [4.0, 0.0], 0.10),
        ]);

        assert!(rf_via_fence_readiness(&board, &[], &crate::scalar::scalar("0.60")).is_empty());
    }

    #[test]
    /// Find the near via among two thousand distant anchors.
    fn rf_via_fence_readiness_culls_sparse_ground_vias() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_disc(
                    "GND",
                    CopperKind::Via,
                    [
                        100.0 + (index % 100) as f64 * 3.0,
                        (index / 100) as f64 * 3.0,
                    ],
                    0.12,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_line(
            "RF_ANT",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        ));
        copper.push(copper_disc("GND", CopperKind::Via, [0.2, 0.2], 0.12));
        let board = board_with_copper(copper);

        assert!(rf_via_fence_readiness(&board, &[], &crate::scalar::scalar("0.60")).is_empty());
    }

    #[test]
    /// Exclude a feed outside the requested layer.
    fn rf_via_fence_readiness_respects_selected_layers() {
        let board = board_with_copper(vec![copper_line_on_layer(
            "RF_FEED",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        )]);

        assert!(
            rf_via_fence_readiness(
                &board,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.60")
            )
            .is_empty()
        );
        assert_eq!(
            rf_via_fence_readiness(
                &board,
                &["B.Cu".to_string()],
                &crate::scalar::scalar("0.60")
            )
            .len(),
            1
        );
    }
}
