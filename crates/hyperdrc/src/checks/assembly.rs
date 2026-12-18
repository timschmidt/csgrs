//! Assembly and fixture review of selected KiCad copper, drills,
//! outlines and sidecars. Pad envelopes and net-name hints cannot
//! establish package intent. Native predicates use STRICT. Required
//! failures remain explicit and a shared denial blocks the review.
//! An empty layer selection includes all layers. Spatial filters can
//! still admit all pairs when bounds overlap or are unavailable.

use super::board::{
    looks_chassis_net, looks_connector_net, looks_gold_finger_net, looks_ground_net,
    looks_high_current_net, looks_high_speed_net, looks_high_voltage_net, selected_copper_features,
};
use super::drill::keepout::{DiskReview, mechanical_drills};
use super::outline::{axis_aligned_outline_rect, feature_bounds_inside_rect_margin};
use super::spatial::native_radius_upper;
use super::{geometry_result_for_check, measurements, review_board};
use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};
use crate::report::{Severity, Violation};
use crate::{PcbRegion, Scalar};

mod keepout;
mod mouse_bite;
mod pairs;
mod registration;
mod testpoint;

/// Review optical and conformal-coating clearance with separate contact rules.
pub use keepout::{conformal_coating_keepout_readiness, fiducial_keepout_readiness};
/// Inspect rows of small non-plated holes using their native centers.
pub use mouse_bite::mouse_bite_readiness;
/// Review component pad gaps, connector access and small-pad balance.
pub use pairs::{
    component_spacing_readiness, connector_rework_clearance_readiness, pad_pair_asymmetry_readiness,
};
/// Count global targets and tooling holes and check boundary distances.
pub use registration::{fiducial_readiness, tooling_hole_readiness};
/// Review test net coverage, probe placement and copper clearance.
pub use testpoint::{
    testpoint_accessibility_readiness, testpoint_copper_clearance_readiness,
    testpoint_coverage_readiness,
};

/// Screen selected non-fiducial pads except likely edge contacts and
/// chassis nets. Warn for a boundary gap strictly below `clearance`.
/// Missing outlines skip the screen. A certified rectangular margin
/// can exclude interior pads. The gap cannot prove containment and
/// the pad cannot establish the component courtyard. A failed decision
/// or marker leaves other pad findings intact.
pub fn component_edge_clearance_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    clearance: &Scalar,
) -> Vec<Violation> {
    /// Attribute pad-to-edge clearance warnings and failed boundary queries to the
    /// component review, which excludes likely fiducials.
    const CHECK: &str = "component-edge-clearance-readiness";
    review_board(board, CHECK, |findings| {
        let Some(outline) = &board.board_outline else {
            return Ok(());
        };
        let rect = axis_aligned_outline_rect(outline);
        let margin = native_radius_upper(clearance);
        let mut rejected = 0;
        let mut measured = 0;
        for feature in component_pads(board, selected_layers, CHECK, findings) {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            if feature.net.as_deref().is_some_and(looks_edge_intent_net) {
                continue;
            }
            if rect
                .as_ref()
                .is_some_and(|r| feature_bounds_inside_rect_margin(feature, r, margin))
            {
                rejected += 1;
                continue;
            }
            measured += 1;
            let Some(edge_gap) = short_gap(
                &feature.region,
                outline,
                clearance,
                CHECK,
                &feature.layer,
                findings,
            ) else {
                continue;
            };
            let Some(marker) = geometry_result_for_check(
                feature.try_location_f64(),
                CHECK,
                &[&feature.layer],
                findings,
            ) else {
                continue;
            };
            findings.push(Violation::new(
                CHECK,
                Severity::Warning,
                vec![feature.layer.clone()],
                None,
                Vec::new(),
                vec![marker],
                Some(format!(
                    "component pad is {edge_gap:#.6} from board edge, below assembly edge clearance {clearance:#.6}; review pick-and-place, depanelization, clamp, and rework access",
                    edge_gap = edge_gap.diagnostic_decimal(-256),
                    clearance = clearance.diagnostic_decimal(-256),
                )),
            ));
        }
        log::trace!(
            "{CHECK} source={} pads={} rect_rejections={rejected} exact_checks={measured} clearance={:#.6} violations={}",
            board.source,
            rejected + measured,
            clearance.diagnostic_decimal(-256),
            findings.len()
        );
        Ok(())
    })
}

/// Return a gap only on strict shortfall. Empty boundaries provide
/// no distance. Record a failed distance or order at the point of use.
fn short_gap(
    left: &PcbRegion,
    right: &PcbRegion,
    limit: &Scalar,
    check: &str,
    layer: &str,
    findings: &mut Vec<Violation>,
) -> Option<Scalar> {
    let gap = super::boundary_distance_for_check(left, right, check, &[layer], findings)?;
    super::metric_cmp_for_check(&gap, limit, check, &[layer], findings)?
        .is_lt()
        .then_some(gap)
}

/// Warn on selected non-fiducial pad proxies near board or sidecar
/// non-plated holes. Expand the native hole radius by the signed clearance.
/// Report overlap components strictly above `min_area` or, if none qualify,
/// exact boundary contact. Pads stand in for component bodies. Invalid
/// radii and failed geometry or marker conversions produce uncertainty.
pub fn component_hole_clearance_readiness(
    board: &BoardModel,
    extra_drills: &[DrillFeature],
    selected_layers: &[String],
    clearance: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    let drills = mechanical_drills(board, extra_drills);
    pad_keepouts(
        board,
        selected_layers,
        &drills,
        clearance,
        min_area,
        DiskReview::Component,
    )
}

/// Review plated holes on solder-process or connector-like nets.
/// Check selected non-fiducial pads outside the drill net against the
/// expanded disk. Include exact boundary contact when no overlap component
/// exceeds `min_area`. Failed geometry and marker queries stay uncertain.
/// This screen cannot establish pallet or masking intent.
pub fn selective_wave_solder_keepout_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    keepout: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    process_keepouts(
        board,
        selected_layers,
        keepout,
        min_area,
        DiskReview::Solder,
        looks_solder_process_net,
    )
}

/// Review plated holes on insertion or connector-like nets. Warn only
/// for overlap components strictly above `min_area` on selected non-fiducial
/// pads outside the drill net. Pure tangency is allowed. Failed geometry
/// and marker conversions stay uncertain. Insertion tools are unmodeled.
pub fn press_fit_keepout_readiness(
    board: &BoardModel,
    selected_layers: &[String],
    keepout: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    process_keepouts(
        board,
        selected_layers,
        keepout,
        min_area,
        DiskReview::PressFit,
        looks_press_fit_net,
    )
}

/// Keep board order and require a certified exclusion from registration
/// before treating an unnamed pad as a component.
fn component_pads<'a>(
    board: &'a BoardModel,
    layers: &[String],
    check: &str,
    findings: &mut Vec<Violation>,
) -> Vec<&'a CopperFeature> {
    selected_copper_features(board, layers)
        .into_iter()
        .take_while(|_| hypersolve::work_budget::exhaustion().is_none())
        .filter(|pad| {
            pad.kind == CopperKind::Pad
                && geometry_result_for_check(
                    measurements::likely_fiducial(pad),
                    check,
                    &[&pad.layer],
                    findings,
                ) == Some(false)
        })
        .collect()
}

/// Without qualifying drills no pad role is required. Otherwise keep
/// failed classifications alongside the independent disk review.
fn pad_keepouts(
    board: &BoardModel,
    layers: &[String],
    drills: &[&DrillFeature],
    clearance: &Scalar,
    min_area: &Scalar,
    rule: DiskReview,
) -> Vec<Violation> {
    let (check, _) = rule.labels();
    review_board(board, check, |findings| {
        if !drills.is_empty() {
            let pads = component_pads(board, layers, check, findings);
            findings.extend(rule.review(board, drills, &pads, clearance, min_area));
        }
        Ok(())
    })
}

/// Select plated process holes by net name before any radius or
/// location conversion. Preserve the rule's own contact convention.
fn process_keepouts(
    board: &BoardModel,
    layers: &[String],
    keepout: &Scalar,
    min_area: &Scalar,
    rule: DiskReview,
    matches_net: fn(&str) -> bool,
) -> Vec<Violation> {
    let drills = board
        .drills
        .iter()
        .filter(|hole| hole.plated && hole.net.as_deref().is_some_and(matches_net))
        .collect::<Vec<_>>();
    pad_keepouts(board, layers, &drills, keepout, min_area, rule)
}

/// Treat gold-contact and chassis labels as potential intentional edge features.
fn looks_edge_intent_net(net: &str) -> bool {
    looks_gold_finger_net(net) || looks_chassis_net(net)
}

/// Match through-hole or wave-solder fragments as well as connector names.
fn looks_solder_process_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    looks_connector_net(net)
        || [
            "THT",
            "THROUGH",
            "PTH",
            "WAVE",
            "SELECTIVE",
            "HEADER",
            "PIN",
        ]
        .iter()
        .any(|token| normalized.contains(token))
}

/// Include connector hints, pins, backplanes and explicit press-fit labels.
fn looks_press_fit_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    looks_connector_net(net)
        || ["PRESS", "PRESSFIT", "PRESS_FIT", "PIN", "BACKPLANE"]
            .iter()
            .any(|token| normalized.contains(token))
}

/// Request fixture or coating review on critical net names and common
/// reset, debugging and programming signals. Matching is ASCII case insensitive.
fn looks_testpoint_required_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    let tokens = [
        "RESET", "RST", "BOOT", "JTAG", "SWD", "SWCLK", "SWDIO", "TCK", "TMS", "TDI", "TDO",
        "UART", "TXD", "RXD", "DEBUG", "PROG", "TEST",
    ];

    looks_ground_net(net)
        || looks_high_current_net(net)
        || looks_high_speed_net(net)
        || looks_high_voltage_net(net)
        || looks_sensitive_net(net)
        || looks_chassis_net(net)
        || tokens.iter().any(|token| normalized.contains(token))
}

/// Include RF, audio, analog, sensing and oscillator name fragments.
pub(super) fn looks_sensitive_net(net: &str) -> bool {
    let normalized = net.to_ascii_uppercase();
    [
        "RF", "ANT", "AUDIO", "MIC", "ADC", "DAC", "AIN", "AOUT", "ANALOG", "SENSE", "SNS", "XTAL",
        "CRYSTAL", "OSC",
    ]
    .iter()
    .any(|token| normalized.contains(token))
}

/// Trim surrounding whitespace and fold ASCII case for IPC name matching.
fn normalize_net(net: &str) -> String {
    net.trim().to_ascii_uppercase()
}

/// Check assembly and fixture rules on named and unnamed front and back copper.
#[cfg(test)]
mod tests {
    use super::{
        component_hole_clearance_readiness, component_spacing_readiness,
        conformal_coating_keepout_readiness, connector_rework_clearance_readiness,
        fiducial_keepout_readiness, mouse_bite_readiness, pad_pair_asymmetry_readiness,
        press_fit_keepout_readiness, selective_wave_solder_keepout_readiness,
        testpoint_accessibility_readiness, testpoint_copper_clearance_readiness,
    };
    use crate::LayerMetadata;
    use crate::geometry::{polygons_to_profile, rect_polygon};
    use crate::ipc356::{Ipc356AccessSide, Ipc356FeatureType, Ipc356Point, Ipc356Soldermask};
    use crate::kicad::{BoardModel, CopperFeature, CopperKind, DrillFeature};

    /// Flag a 2.2 area ratio between overlapping small pads and describe the solder risk.
    #[test]
    fn pad_pair_asymmetry_readiness_reports_mismatched_neighbor_pads() {
        let board = board_with_copper(vec![
            copper_pad("A", [0.0, 0.0], 0.5, 0.5),
            copper_pad("B", [0.7, 0.0], 1.1, 0.5),
        ]);

        let violations = pad_pair_asymmetry_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.3"),
            &crate::scalar::scalar("1.5"),
            &crate::scalar::scalar("2.0"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "pad-pair-asymmetry-readiness");
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("tombstoning"))
        );
    }

    /// Exclude balanced areas, excessive boundary distance and an oversized pad.
    #[test]
    fn pad_pair_asymmetry_readiness_allows_balanced_distant_or_large_pads() {
        let balanced = board_with_copper(vec![
            copper_pad("A", [0.0, 0.0], 0.5, 0.5),
            copper_pad("B", [0.7, 0.0], 0.55, 0.5),
        ]);
        let distant = board_with_copper(vec![
            copper_pad("A", [0.0, 0.0], 0.5, 0.5),
            copper_pad("B", [2.0, 0.0], 1.1, 0.5),
        ]);
        let large_connector = board_with_copper(vec![
            copper_pad("A", [0.0, 0.0], 2.5, 0.5),
            copper_pad("B", [0.8, 0.0], 0.5, 0.5),
        ]);

        for board in [&balanced, &distant, &large_connector] {
            assert!(
                pad_pair_asymmetry_readiness(
                    board,
                    &[],
                    &crate::scalar::scalar("0.3"),
                    &crate::scalar::scalar("1.5"),
                    &crate::scalar::scalar("2.0")
                )
                .is_empty()
            );
        }
    }

    /// Find the single unbalanced pair among two thousand remote pads.
    #[test]
    fn pad_pair_asymmetry_readiness_culls_sparse_pad_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_pad(
                    &format!("R{index}"),
                    [(index % 50) as f64 * 5.0, (index / 50) as f64 * 5.0],
                    0.5,
                    0.5,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_pad("NEAR_A", [-10.0, -10.0], 0.5, 0.5));
        copper.push(copper_pad("NEAR_B", [-9.35, -10.0], 1.1, 0.5));
        let board = board_with_copper(copper);

        let start = std::time::Instant::now();
        let violations = pad_pair_asymmetry_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.3"),
            &crate::scalar::scalar("1.5"),
            &crate::scalar::scalar("2.0"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "pad-pair asymmetry should cull distant sparse fields by grid bucket"
        );
    }

    /// Recognize a pin name and report neighboring signal copper inside its solder band.
    #[test]
    fn selective_wave_solder_keepout_reports_neighboring_pad() {
        let board = board_with_copper_and_drills(
            vec![copper_pad("SIG", [0.35, 0.0], 0.25, 0.25)],
            vec![plated_drill("J1_PIN1", [0.0, 0.0], 0.6)],
        );

        let violations = selective_wave_solder_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(
            violations[0].check,
            "selective-wave-solder-keepout-readiness"
        );
    }

    /// Recognize a press-fit connector and report its neighboring signal pad.
    #[test]
    fn press_fit_keepout_reports_neighboring_pad() {
        let board = board_with_copper_and_drills(
            vec![copper_pad("SIG", [0.45, 0.0], 0.25, 0.25)],
            vec![plated_drill("PRESS_FIT_CONN", [0.0, 0.0], 0.6)],
        );

        let violations = press_fit_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.35"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "press-fit-keepout-readiness");
    }

    /// Find signal copper within the offset USB data pad.
    #[test]
    fn conformal_coating_keepout_reports_contact_neighbor() {
        let board = board_with_copper(vec![
            copper_pad("USB_DP", [0.0, 0.0], 0.4, 0.4),
            copper_pad("SIG", [0.55, 0.0], 0.3, 0.3),
        ]);

        let violations = conformal_coating_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.3"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "conformal-coating-keepout-readiness");
    }

    /// Keep the local coating intrusion while culling two thousand distant pads.
    #[test]
    fn conformal_coating_keepout_culls_large_sparse_pad_fields() {
        let mut copper = vec![copper_pad("USB_DP", [0.0, 0.0], 0.4, 0.4)];
        for index in 0..2_000 {
            copper.push(copper_pad(
                &format!("SIG{index}"),
                [
                    10.0 + (index % 50) as f64 * 3.0,
                    10.0 + (index / 50) as f64 * 3.0,
                ],
                0.3,
                0.3,
            ));
        }
        copper.push(copper_pad("SIG_NEAR", [0.55, 0.0], 0.3, 0.3));
        let board = board_with_copper(copper);

        let start = std::time::Instant::now();
        let violations = conformal_coating_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.3"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "conformal-coating keepout should cull distant pads by spatial index"
        );
    }

    /// Exclude a generic drill net and a ground pad far from its neighbor.
    #[test]
    fn process_keepouts_allow_distant_or_unmatched_features() {
        let board = board_with_copper_and_drills(
            vec![
                copper_pad("SIG", [3.0, 0.0], 0.25, 0.25),
                copper_pad("GND", [4.0, 0.0], 0.25, 0.25),
            ],
            vec![plated_drill("NET1", [0.0, 0.0], 0.6)],
        );

        assert!(
            selective_wave_solder_keepout_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.25"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert!(
            press_fit_keepout_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.35"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
        assert!(
            conformal_coating_keepout_readiness(
                &board,
                &[],
                &crate::scalar::scalar("0.3"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Find one isolated drill among a thousand well-spaced mouse-bite pairs.
    #[test]
    fn mouse_bite_readiness_culls_sparse_drill_rows() {
        let mut drills = (0..1_000)
            .flat_map(|index| {
                let x = index as f64 * 10.0;
                [
                    DrillFeature {
                        location: [
                            crate::geometry::exact_real(x),
                            crate::geometry::exact_real(0.0),
                        ],
                        diameter: crate::scalar::scalar("0.30"),
                        net: None,
                        plated: false,
                    },
                    DrillFeature {
                        location: [
                            crate::geometry::exact_real(x + 0.70),
                            crate::geometry::exact_real(0.0),
                        ],
                        diameter: crate::scalar::scalar("0.30"),
                        net: None,
                        plated: false,
                    },
                ]
            })
            .collect::<Vec<_>>();
        drills.push(DrillFeature {
            location: [
                crate::geometry::exact_real(50_000.0),
                crate::geometry::exact_real(0.0),
            ],
            diameter: crate::scalar::scalar("0.30"),
            net: None,
            plated: false,
        });

        let start = std::time::Instant::now();
        let violations = mouse_bite_readiness(
            &board_with_copper(Vec::new()),
            &drills,
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("0.50"),
            &crate::scalar::scalar("0.40"),
            &crate::scalar::scalar("1.20"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            violations[0]
                .message
                .as_deref()
                .is_some_and(|message| message.contains("no neighboring mouse-bite center"))
        );
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "mouse-bite spacing should use point buckets instead of all-candidate nearest scans"
        );
    }

    /// Distinguish two solder hits from one press-fit hit in a sparse field.
    #[test]
    fn process_drill_keepouts_cull_sparse_pad_fields() {
        let copper = (0..2_000)
            .map(|index| {
                copper_pad(
                    &format!("SIG{index}"),
                    [(index % 50) as f64 * 5.0, (index / 50) as f64 * 5.0],
                    0.25,
                    0.25,
                )
            })
            .chain([
                copper_pad("SIG_SELECTIVE", [-9.62, -10.0], 0.25, 0.25),
                copper_pad("SIG_PRESS", [-9.55, -8.0], 0.25, 0.25),
            ])
            .collect::<Vec<_>>();
        let mut drills = (0..400)
            .map(|index| {
                plated_drill(
                    "PIN_REMOTE",
                    [500.0 + (index % 40) as f64 * 5.0, (index / 40) as f64 * 5.0],
                    0.5,
                )
            })
            .collect::<Vec<_>>();
        drills.push(plated_drill("WAVE_SOLDER", [-10.0, -10.0], 0.5));
        drills.push(plated_drill("PRESS_FIT_CONN", [-10.0, -8.0], 0.5));
        let board = board_with_copper_and_drills(copper, drills);

        let start = std::time::Instant::now();
        let selective = selective_wave_solder_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );
        let press = press_fit_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.35"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(selective.len(), 2);
        assert_eq!(press.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "process drill keepouts should cull distant sparse pad fields by grid bucket"
        );
    }

    /// Order the non-plated drill marker before the affected pad marker.
    #[test]
    fn component_hole_clearance_readiness_reports_pad_near_npth() {
        let board = board_with_copper_and_drills(
            vec![copper_pad("SIG", [0.45, 0.0], 0.25, 0.25)],
            vec![npth_drill([0.0, 0.0], 0.5)],
        );

        let violations = component_hole_clearance_readiness(
            &board,
            &[],
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "component-hole-clearance-readiness");
        assert_eq!(violations[0].locations, vec![[0.0, 0.0], [0.45, 0.0]]);
    }

    /// Cull distant drill and pad arrays while keeping one near pair.
    #[test]
    fn component_hole_clearance_readiness_culls_sparse_pad_and_hole_fields() {
        let copper = (0..2_000)
            .map(|index| {
                copper_pad(
                    &format!("SIG{index}"),
                    [(index % 50) as f64 * 5.0, (index / 50) as f64 * 5.0],
                    0.4,
                    0.4,
                )
            })
            .collect::<Vec<_>>();
        let mut drills = (0..400)
            .map(|index| {
                npth_drill(
                    [500.0 + (index % 40) as f64 * 5.0, (index / 40) as f64 * 5.0],
                    0.5,
                )
            })
            .collect::<Vec<_>>();
        drills.push(npth_drill([0.18, 0.0], 0.5));
        let board = board_with_copper_and_drills(copper, drills);

        let start = std::time::Instant::now();
        let violations = component_hole_clearance_readiness(
            &board,
            &[],
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "component-hole clearance should cull distant pads by grid bucket"
        );
    }

    /// Keep the two close large pads in board order in the spacing report.
    #[test]
    fn component_spacing_readiness_reports_close_large_pad_proxies() {
        let board = board_with_copper(vec![
            copper_pad("J1", [0.0, 0.0], 1.0, 0.8),
            copper_pad("J2", [1.15, 0.0], 1.0, 0.8),
        ]);

        let violations = component_spacing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("0.5"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "component-spacing-readiness");
        assert_eq!(violations[0].locations, vec![[0.0, 0.0], [1.15, 0.0]]);
    }

    /// Exclude large gaps, undersized pads, opposite sides and unselected layers.
    #[test]
    fn component_spacing_readiness_accepts_distant_small_other_layer_or_selected_out_pads() {
        let distant = board_with_copper(vec![
            copper_pad("J1", [0.0, 0.0], 1.0, 0.8),
            copper_pad("J2", [2.0, 0.0], 1.0, 0.8),
        ]);
        assert!(
            component_spacing_readiness(
                &distant,
                &[],
                &crate::scalar::scalar("0.25"),
                &crate::scalar::scalar("0.5")
            )
            .is_empty()
        );

        let small = board_with_copper(vec![
            copper_pad("R1", [0.0, 0.0], 0.3, 0.3),
            copper_pad("R2", [0.4, 0.0], 0.3, 0.3),
        ]);
        assert!(
            component_spacing_readiness(
                &small,
                &[],
                &crate::scalar::scalar("0.25"),
                &crate::scalar::scalar("0.5")
            )
            .is_empty()
        );

        let other_layer = board_with_copper(vec![
            copper_pad("J1", [0.0, 0.0], 1.0, 0.8),
            copper_pad_on_layer("B.Cu", "J2", [1.15, 0.0], 1.0, 0.8),
        ]);
        assert!(
            component_spacing_readiness(
                &other_layer,
                &[],
                &crate::scalar::scalar("0.25"),
                &crate::scalar::scalar("0.5")
            )
            .is_empty()
        );

        let selected_out = board_with_copper(vec![
            copper_pad_on_layer("B.Cu", "J1", [0.0, 0.0], 1.0, 0.8),
            copper_pad_on_layer("B.Cu", "J2", [1.15, 0.0], 1.0, 0.8),
        ]);
        assert!(
            component_spacing_readiness(
                &selected_out,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.25"),
                &crate::scalar::scalar("0.5")
            )
            .is_empty()
        );
    }

    /// Report the nearby signal pad after the USB connector and skip the connector pair.
    #[test]
    fn connector_rework_clearance_readiness_reports_tight_neighboring_pad() {
        let board = board_with_copper(vec![
            copper_pad("USB_DP", [0.0, 0.0], 1.0, 0.8),
            copper_pad("SIG", [0.82, 0.0], 0.25, 0.25),
            copper_pad("USB_DM", [0.0, 1.0], 1.0, 0.8),
        ]);

        let violations = connector_rework_clearance_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("0.5"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "connector-rework-clearance-readiness");
        assert_eq!(violations[0].locations, vec![[0.0, 0.0], [0.82, 0.0]]);
    }

    /// Isolate the close USB and signal pair among distant connector and signal pads.
    #[test]
    fn connector_rework_clearance_readiness_culls_sparse_pad_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_pad(
                    &format!("SIG{index}"),
                    [(index % 50) as f64 * 5.0, (index / 50) as f64 * 5.0],
                    0.5,
                    0.5,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_pad("USB_DP", [-10.0, -10.0], 1.0, 0.8));
        copper.push(copper_pad("SIG_NEAR", [-9.18, -10.0], 0.25, 0.25));
        copper.push(copper_pad("USB_DM", [250.0, 250.0], 1.0, 0.8));
        let board = board_with_copper(copper);

        let start = std::time::Instant::now();
        let violations = connector_rework_clearance_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("0.5"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "connector rework clearance should cull distant sparse pads by grid bucket"
        );
    }

    /// Find one spacing shortfall among two thousand remote component proxies.
    #[test]
    fn component_spacing_readiness_culls_sparse_component_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_pad(
                    &format!("J{index}"),
                    [(index % 50) as f64 * 5.0, (index / 50) as f64 * 5.0],
                    1.0,
                    0.8,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_pad("NEAR_A", [-10.0, -10.0], 1.0, 0.8));
        copper.push(copper_pad("NEAR_B", [-8.85, -10.0], 1.0, 0.8));
        let board = board_with_copper(copper);

        let start = std::time::Instant::now();
        let violations = component_spacing_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("0.5"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "component spacing should cull distant sparse fields by grid bucket"
        );
    }

    /// Keep the optical target first in the same-layer intrusion markers.
    #[test]
    fn fiducial_keepout_readiness_reports_same_layer_copper_intrusion() {
        let board = board_with_copper(vec![
            fiducial("F.Cu", [0.0, 0.0], 0.8),
            copper_pad("SIG", [0.75, 0.0], 0.25, 0.25),
        ]);

        let violations = fiducial_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "fiducial-keepout-readiness");
        assert_eq!(violations[0].locations, vec![[0.0, 0.0], [0.75, 0.0]]);
    }

    /// Exclude distant, other-layer and unselected optical candidates.
    #[test]
    fn fiducial_keepout_readiness_accepts_clear_other_layer_or_selected_out_copper() {
        let clear = board_with_copper(vec![
            fiducial("F.Cu", [0.0, 0.0], 0.8),
            copper_pad("SIG", [2.0, 0.0], 0.25, 0.25),
        ]);
        assert!(
            fiducial_keepout_readiness(
                &clear,
                &[],
                &crate::scalar::scalar("0.25"),
                &crate::scalar::scalar("1.0e-9"),
            )
            .is_empty()
        );

        let other_layer = board_with_copper(vec![
            fiducial("F.Cu", [0.0, 0.0], 0.8),
            copper_pad_on_layer("B.Cu", "SIG", [0.75, 0.0], 0.25, 0.25),
        ]);
        assert!(
            fiducial_keepout_readiness(
                &other_layer,
                &[],
                &crate::scalar::scalar("0.25"),
                &crate::scalar::scalar("1.0e-9"),
            )
            .is_empty()
        );

        let selected_out = board_with_copper(vec![fiducial("B.Cu", [0.0, 0.0], 0.8)]);
        assert!(
            fiducial_keepout_readiness(
                &selected_out,
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.25"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Retain one local optical blocker among two thousand remote records.
    #[test]
    fn fiducial_keepout_readiness_culls_sparse_blocker_fields() {
        let mut copper = vec![fiducial("F.Cu", [-10.0, -10.0], 0.8)];
        copper.extend((0..2_000).map(|index| {
            copper_pad(
                &format!("SIG{index}"),
                [(index % 50) as f64 * 5.0, (index / 50) as f64 * 5.0],
                0.25,
                0.25,
            )
        }));
        copper.push(copper_pad("SIG_NEAR", [-9.35, -10.0], 0.25, 0.25));
        let board = board_with_copper(copper);

        let start = std::time::Instant::now();
        let violations = fiducial_keepout_readiness(
            &board,
            &[],
            &crate::scalar::scalar("0.25"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "fiducial keepout should cull distant blockers by grid bucket"
        );
    }

    /// Report the probe before the nearby unrelated copper marker.
    #[test]
    fn testpoint_copper_clearance_readiness_reports_unrelated_nearby_copper() {
        let board = board_with_copper(vec![
            copper_pad("TP_NET", [0.0, 0.0], 0.4, 0.4),
            copper_pad("OTHER", [0.4, 0.0], 0.25, 0.25),
        ]);
        let point = ipc_point("TP_NET", [0.0, 0.0], Some(0.4));

        let violations = testpoint_copper_clearance_readiness(
            &board,
            &[point],
            &[],
            &crate::scalar::scalar("0.4"),
            &crate::scalar::scalar("0.1"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "testpoint-copper-clearance-readiness");
        assert_eq!(violations[0].locations, vec![[0.0, 0.0], [0.4, 0.0]]);
    }

    /// Exempt same-net copper and exclude distant and unselected pads.
    #[test]
    fn testpoint_copper_clearance_readiness_accepts_same_net_far_or_selected_out_copper() {
        let same_net = board_with_copper(vec![
            copper_pad("TP_NET", [0.0, 0.0], 0.4, 0.4),
            copper_pad("TP_NET", [0.55, 0.0], 0.25, 0.25),
        ]);
        let point = ipc_point("TP_NET", [0.0, 0.0], Some(0.4));
        assert!(
            testpoint_copper_clearance_readiness(
                &same_net,
                &[point],
                &[],
                &crate::scalar::scalar("0.4"),
                &crate::scalar::scalar("0.1"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );

        let far = board_with_copper(vec![
            copper_pad("TP_NET", [0.0, 0.0], 0.4, 0.4),
            copper_pad("OTHER", [2.0, 0.0], 0.25, 0.25),
        ]);
        let point = ipc_point("TP_NET", [0.0, 0.0], Some(0.4));
        assert!(
            testpoint_copper_clearance_readiness(
                &far,
                &[point],
                &[],
                &crate::scalar::scalar("0.4"),
                &crate::scalar::scalar("0.1"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );

        let selected_out = board_with_copper(vec![copper_pad_on_layer(
            "B.Cu",
            "OTHER",
            [0.55, 0.0],
            0.25,
            0.25,
        )]);
        let point = ipc_point("TP_NET", [0.0, 0.0], Some(0.4));
        assert!(
            testpoint_copper_clearance_readiness(
                &selected_out,
                &[point],
                &["F.Cu".to_string()],
                &crate::scalar::scalar("0.4"),
                &crate::scalar::scalar("0.1"),
                &crate::scalar::scalar("1.0e-9")
            )
            .is_empty()
        );
    }

    /// Retain the local unrelated pad while culling distant probe neighbors.
    #[test]
    fn testpoint_copper_clearance_readiness_culls_sparse_copper_fields() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_pad(
                    &format!("SIG{index}"),
                    [100.0 + (index % 50) as f64 * 5.0, (index / 50) as f64 * 5.0],
                    0.25,
                    0.25,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_pad("TP_NET", [-10.0, -10.0], 0.4, 0.4));
        copper.push(copper_pad("OTHER_NEAR", [-9.62, -10.0], 0.25, 0.25));
        let board = board_with_copper(copper);
        let point = ipc_point("TP_NET", [-10.0, -10.0], Some(0.4));

        let start = std::time::Instant::now();
        let violations = testpoint_copper_clearance_readiness(
            &board,
            &[point],
            &[],
            &crate::scalar::scalar("0.4"),
            &crate::scalar::scalar("0.1"),
            &crate::scalar::scalar("1.0e-9"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "testpoint copper clearance should cull distant copper by grid bucket"
        );
    }

    /// Name both nets of the close probe pair and exclude the distant third probe.
    #[test]
    fn testpoint_accessibility_readiness_reports_close_probe_spacing() {
        let board = board_with_copper(Vec::new());
        let points = vec![
            accessible_ipc_point("TP1", [0.0, 0.0], 0.5),
            accessible_ipc_point("TP2", [0.8, 0.0], 0.5),
            accessible_ipc_point("TP3", [3.0, 0.0], 0.5),
        ];

        let violations = testpoint_accessibility_readiness(
            &board,
            &points,
            &crate::scalar::scalar("0.4"),
            &crate::scalar::scalar("0.35"),
            &crate::scalar::scalar("0.5"),
        );

        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check, "testpoint-accessibility-readiness");
        assert_eq!(violations[0].layers, vec!["net:TP1", "net:TP2"]);
    }

    /// Find one tight pair among two thousand isolated probe sites.
    #[test]
    fn testpoint_accessibility_readiness_culls_sparse_probe_fields() {
        let board = board_with_copper(Vec::new());
        let mut points = (0..2_000)
            .map(|index| {
                accessible_ipc_point(
                    &format!("TP{index}"),
                    [(index % 50) as f64 * 5.0, (index / 50) as f64 * 5.0],
                    0.5,
                )
            })
            .collect::<Vec<_>>();
        points.push(accessible_ipc_point("NEAR_A", [-10.0, -10.0], 0.5));
        points.push(accessible_ipc_point("NEAR_B", [-9.22, -10.0], 0.5));

        let start = std::time::Instant::now();
        let violations = testpoint_accessibility_readiness(
            &board,
            &points,
            &crate::scalar::scalar("0.4"),
            &crate::scalar::scalar("0.35"),
            &crate::scalar::scalar("0.5"),
        );

        assert_eq!(violations.len(), 1);
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "testpoint accessibility should cull distant probe pairs by grid bucket"
        );
    }

    /// Find the lone bottom match for a top probe despite distant front copper.
    #[test]
    fn testpoint_accessibility_readiness_culls_sparse_side_parity_copper() {
        let mut copper = (0..2_000)
            .map(|index| {
                copper_pad_on_layer(
                    "F.Cu",
                    "TP_NET",
                    [100.0 + (index % 50) as f64 * 5.0, (index / 50) as f64 * 5.0],
                    0.25,
                    0.25,
                )
            })
            .collect::<Vec<_>>();
        copper.push(copper_pad_on_layer(
            "B.Cu",
            "TP_NET",
            [-10.0, -10.0],
            0.35,
            0.35,
        ));
        let board = board_with_copper(copper);
        let point = accessible_ipc_point("TP_NET", [-10.0, -10.0], 0.4);

        let start = std::time::Instant::now();
        let violations = testpoint_accessibility_readiness(
            &board,
            &[point],
            &crate::scalar::scalar("0.4"),
            &crate::scalar::scalar("0.35"),
            &crate::scalar::scalar("0.5"),
        );

        assert_eq!(violations.len(), 1);
        assert!(violations[0].message.as_deref().is_some_and(|message| {
            message.contains("access side is top") && message.contains("only on bottom")
        }));
        assert!(
            start.elapsed() < std::time::Duration::from_secs(2),
            "testpoint side parity should cull distant KiCad pads by grid bucket"
        );
    }

    /// Build a copper-only fixture with no drill records.
    fn board_with_copper(copper: Vec<CopperFeature>) -> BoardModel {
        board_with_copper_and_drills(copper, Vec::new())
    }

    /// Keep the given copper and drills in order without outline or panel constraints.
    fn board_with_copper_and_drills(
        copper: Vec<CopperFeature>,
        drills: Vec<DrillFeature>,
    ) -> BoardModel {
        BoardModel {
            source: "test".to_string(),
            copper,
            drills,
            board_outline: None,
            panel_features: None,
        }
    }

    /// Place an axis-aligned named rectangular pad on the front layer.
    fn copper_pad(net: &str, location: [f64; 2], width: f64, height: f64) -> CopperFeature {
        copper_pad_on_layer("F.Cu", net, location, width, height)
    }

    /// Build a centered rectangular pad proxy on a specified layer.
    fn copper_pad_on_layer(
        layer: &str,
        net: &str,
        location: [f64; 2],
        width: f64,
        height: f64,
    ) -> CopperFeature {
        CopperFeature {
            layer: layer.to_string(),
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

    /// Use an unnamed square of the specified side as a registration target.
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

    /// Associate an exact binary diameter with a plated drill and its process net.
    fn plated_drill(net: &str, location: [f64; 2], diameter: f64) -> DrillFeature {
        DrillFeature {
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            diameter: crate::geometry::exact_real(diameter),
            net: Some(net.to_string()),
            plated: true,
        }
    }

    /// Build a non-plated drill with no net for component keepout review.
    fn npth_drill(location: [f64; 2], diameter: f64) -> DrillFeature {
        DrillFeature {
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            diameter: crate::geometry::exact_real(diameter),
            net: None,
            plated: false,
        }
    }

    /// Attach optional diameter data to an IPC point with no side or mask evidence.
    fn ipc_point(net: &str, location: [f64; 2], diameter: Option<f64>) -> Ipc356Point {
        Ipc356Point {
            net: net.to_string(),
            reference: Some("TP1".to_string()),
            pin: Some("1".to_string()),
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            diameter: diameter.map(crate::geometry::exact_real),
            access_side: None,
            feature_type: None,
            soldermask: None,
        }
    }

    /// Model an open top-side surface probe with known diameter and pin identity.
    fn accessible_ipc_point(net: &str, location: [f64; 2], diameter: f64) -> Ipc356Point {
        Ipc356Point {
            net: net.to_string(),
            reference: Some(net.to_string()),
            pin: Some("1".to_string()),
            location: [
                crate::geometry::exact_real(location[0]),
                crate::geometry::exact_real(location[1]),
            ],
            diameter: Some(crate::geometry::exact_real(diameter)),
            access_side: Some(Ipc356AccessSide::Top),
            feature_type: Some(Ipc356FeatureType::Smd),
            soldermask: Some(Ipc356Soldermask::Open),
        }
    }
}
