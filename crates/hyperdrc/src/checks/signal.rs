//! Signal-integrity and mixed-signal partition readiness checks.
//!
//! These checks use KiCad net names and same-layer copper proximity to find
//! places where analog, RF, sensor, and other quiet nets need explicit
//! separation, guard, or return-path review.
//!
//! Reliability note: these checks do not solve fields or reconstruct complete
//! return-current paths. Results are suspect around split planes, unusual net
//! names, and intentional guard structures that are not parsed as copper.

use super::assembly::looks_sensitive_net;
use super::board::{looks_high_speed_net, selected_copper_features};
use super::copper_pairs::{GuardCounts, NearbyCopper, PairRule};
use super::{record_result, review_board, review_finding};
use crate::Scalar;
use crate::kicad::BoardModel;
use crate::report::{Severity, Violation};

/// Sensitive analog and RF copper against power, switching or high-speed nets.
/// Empty selection includes every layer. Name hints select same-layer pairs
/// with unequal net labels. Expand the source by `clearance` and report overlap
/// components strictly above `min_area`. If none survive, a boundary gap at
/// most `clearance` requires two finite markers. Failed geometry blocks only
/// dependent findings unless the shared budget is exhausted.
pub fn sensitive_net_spacing_readiness(
    board: &BoardModel,
    clearance: &Scalar,
    selected_layers: &[String],
    min_area: &Scalar,
) -> Vec<Violation> {
    PairRule::Sensitive.review(board, selected_layers, clearance, min_area)
}

/// Review sensitive names for same-layer ground on selected layers (empty selects all).
/// Ground qualifies by filled overlap or a boundary gap at most `guard_distance`.
/// A certified match suffices. Otherwise an unresolved contact or unreportable
/// marker blocks only that feature, subject to shared exhaustion. This heuristic
/// measures neither impedance nor guard continuity.
pub fn sensitive_return_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    guard_distance: &Scalar,
) -> Vec<Violation> {
    /// Identify missing same-layer ground for sensitive nets and failed contact
    /// queries involving the candidate guard copper.
    const CHECK: &str = "sensitive-return-readiness";
    review_board(board, CHECK, |findings| {
        let features = selected_copper_features(board, selected_layers);
        let guards = NearbyCopper::guards(&features, guard_distance)?;
        let mut counts = GuardCounts::default();
        for feature in features {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let Some(net) = feature
                .net
                .as_deref()
                .filter(|net| looks_sensitive_net(net))
            else {
                continue;
            };
            if record_result(findings, guards.guards_source(feature, CHECK, &mut counts))
                != Some(false)
            {
                continue;
            }
            review_finding(board, CHECK, findings, || {
                Ok(Some(Violation::new(
                    CHECK,
                    Severity::Warning,
                    vec![feature.layer.clone()],
                    None,
                    Vec::new(),
                    vec![feature.try_location_f64()?],
                    Some(format!(
                        "likely sensitive net {net} has no parsed same-layer ground copper within {:.6}; review guard, return, and shielding intent",
                        guard_distance
                    )),
                )))
            });
        }
        log::trace!(
            "{CHECK}: source={} guard_distance={:#.6} guards={counts:?} violations={}",
            board.source,
            guard_distance.diagnostic_decimal(-256),
            findings.len()
        );
        Ok(())
    })
}

/// Sensitive copper against digital controls unless same-layer ground guards it.
/// Ground qualifies by filled overlap or a boundary gap at most `guard_distance`.
/// Empty selection includes every layer. Name hints select same-layer pairs
/// with unequal net labels. Expand the source by `separation` and report overlap
/// components strictly above `min_area`. If none survive, a boundary gap at
/// most `separation` requires two finite markers. Failed geometry blocks only
/// dependent findings unless the shared budget is exhausted.
pub fn mixed_signal_partition_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    separation: &Scalar,
    guard_distance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    PairRule::Mixed(guard_distance).review(board, selected_layers, separation, min_area)
}

/// Include fast signals, load supplies and switching hints as potential aggressors.
pub(super) fn looks_noisy_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = ["SW", "PHASE", "MOTOR", "PWM", "GATE", "BOOT", "DRIVE"];

    looks_high_current_net(net)
        || looks_high_speed_net(net)
        || tokens.iter().any(|token| normalized.contains(token))
}

/// Match processor, bus, debug and control substrings after ASCII case folding.
pub(super) fn looks_digital_control_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "GPIO", "MCU", "CPU", "FPGA", "SPI", "MOSI", "MISO", "SCK", "CS", "I2C", "SCL", "SDA",
        "UART", "TX", "RX", "JTAG", "SWD", "TCK", "TMS", "TDI", "TDO", "RESET", "IRQ", "INT",
        "ENABLE", "EN",
    ];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Use signal-specific supply and load hints including LEDs and heaters.
fn looks_high_current_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "VBUS", "VIN", "VCC", "VDD", "VOUT", "PWR", "POWER", "BATT", "BAT", "MOTOR", "LED",
        "HEATER", "LOAD",
    ];

    tokens.iter().any(|token| normalized.contains(token))
}

/// Check name selection, geometry and layer isolation on parsed-style boards.
#[cfg(test)]
mod tests {
    use crate::checks::copper_fixtures::{board_with_copper, copper_line, copper_line_on_layer};
    use crate::kicad::{CopperFeature, CopperKind};

    use super::{
        mixed_signal_partition_readiness, sensitive_net_spacing_readiness,
        sensitive_return_readiness,
    };

    #[test]
    /// Flag an unguarded digital neighbor of a sensitive trace.
    fn mixed_signal_partition_readiness_reports_unguarded_nearby_digital_control() {
        let board = board_with_copper(vec![
            copper_line("ADC_IN", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line(
                "MCU_GPIO1",
                CopperKind::Segment,
                [0.0, 0.25],
                [1.0, 0.25],
                0.10,
            ),
        ]);

        let violations = mixed_signal_partition_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("0.20"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "mixed-signal-partition-readiness");
    }

    #[test]
    /// Exercise the guard exemption, separation and layer selection independently.
    fn mixed_signal_partition_readiness_allows_guarded_distant_or_selected_out() {
        let guarded = board_with_copper(vec![
            copper_line("ADC_IN", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line("AGND", CopperKind::Segment, [0.0, 0.16], [1.0, 0.16], 0.10),
            copper_line(
                "MCU_GPIO1",
                CopperKind::Segment,
                [0.0, 0.28],
                [1.0, 0.28],
                0.10,
            ),
        ]);
        let distant = board_with_copper(vec![
            copper_line("ADC_IN", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.10),
            copper_line(
                "MCU_GPIO1",
                CopperKind::Segment,
                [0.0, 1.0],
                [1.0, 1.0],
                0.10,
            ),
        ]);
        let selected_out = board_with_copper(vec![copper_line_on_layer(
            "ADC_IN",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        )]);

        assert!(
            mixed_signal_partition_readiness(
                &guarded,
                &[],
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("0.20"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert!(
            mixed_signal_partition_readiness(
                &distant,
                &[],
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("0.20"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert!(
            mixed_signal_partition_readiness(
                &selected_out,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.30"),
                &crate::scalar::scalar("0.20"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    #[test]
    /// Keep the near selected control among distant and opposite-side candidates.
    fn mixed_signal_partition_readiness_culls_sparse_digital_fields() {
        let mut copper = sparse_lines("MCU_GPIO", 2_000, 100.0);
        copper.push(copper_line(
            "ADC_IN",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        ));
        copper.push(copper_line(
            "MCU_GPIO_NEAR",
            CopperKind::Segment,
            [0.0, 0.25],
            [1.0, 0.25],
            0.10,
        ));
        copper.push(copper_line_on_layer(
            "MCU_GPIO_OTHER_LAYER",
            CopperKind::Segment,
            "B.Cu",
            [0.0, 0.25],
            [1.0, 0.25],
            0.10,
        ));
        let board = board_with_copper(copper);

        let violations = mixed_signal_partition_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.30"),
            &crate::scalar::scalar("0.20"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(violations[0].message().is_some_and(|message| {
            message.contains("MCU_GPIO_NEAR") && !message.contains("MCU_GPIO_OTHER_LAYER")
        }));
    }

    #[test]
    /// Report close coupling from a noisy net to a sensitive signal.
    fn sensitive_net_spacing_readiness_reports_sensitive_near_noisy_net() {
        let board = board_with_copper(vec![
            copper_line("RF_ANT", CopperKind::Segment, [0.0, 0.0], [1.0, 0.0], 0.1),
            copper_line(
                "MOTOR_PWM",
                CopperKind::Segment,
                [0.0, 0.35],
                [1.0, 0.35],
                0.1,
            ),
        ]);

        let violations = sensitive_net_spacing_readiness(
            &board,
            &crate::scalar::scalar("0.30"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "sensitive-net-spacing-readiness");
    }

    #[test]
    /// Retain the nearby aggressor among remote switching traces.
    fn sensitive_net_spacing_readiness_culls_sparse_noisy_fields() {
        let mut copper = sparse_lines("MOTOR_PWM", 2_000, 100.0);
        copper.push(copper_line(
            "RF_ANT",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        ));
        copper.push(copper_line(
            "MOTOR_PWM_NEAR",
            CopperKind::Segment,
            [0.0, 0.35],
            [1.0, 0.35],
            0.10,
        ));
        let board = board_with_copper(copper);

        let violations = sensitive_net_spacing_readiness(
            &board,
            &crate::scalar::scalar("0.30"),
            &[],
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "sensitive-net-spacing-readiness");
    }

    #[test]
    /// Require local ground evidence for a sensitive source.
    fn sensitive_return_readiness_reports_missing_same_layer_ground_guard() {
        let board = board_with_copper(vec![copper_line(
            "ADC_IN",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        )]);

        let violations = sensitive_return_readiness(&board, &[], &crate::scalar::scalar("0.30"));

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "sensitive-return-readiness");
    }

    #[test]
    /// Find the qualifying return among distant ground traces.
    fn sensitive_return_readiness_culls_sparse_ground_fields() {
        let mut copper = sparse_lines("GND", 2_000, 100.0);
        copper.push(copper_line(
            "ADC_IN",
            CopperKind::Segment,
            [0.0, 0.0],
            [1.0, 0.0],
            0.10,
        ));
        copper.push(copper_line(
            "AGND",
            CopperKind::Segment,
            [0.0, 0.18],
            [1.0, 0.18],
            0.10,
        ));
        let board = board_with_copper(copper);

        assert!(sensitive_return_readiness(&board, &[], &crate::scalar::scalar("0.30")).is_empty());
    }

    /// Build a regular field of labeled horizontal test traces away from the origin.
    fn sparse_lines(prefix: &str, count: usize, offset_x: f64) -> Vec<CopperFeature> {
        (0..count)
            .map(|index| {
                let x = offset_x + (index % 100) as f64 * 3.0;
                let y = (index / 100) as f64 * 3.0;
                copper_line(
                    &format!("{prefix}{index}"),
                    CopperKind::Segment,
                    [x, y],
                    [x + 1.0, y],
                    0.10,
                )
            })
            .collect()
    }
}
