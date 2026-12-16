//! Layer, via and zone inventory for inferred high-speed and power nets.
//!
//! These checks group by exact net name after case-insensitive ASCII
//! substring selection. Only selected layers participate. An empty filter
//! includes all layers. Failures remain local to the affected net unless
//! shared work is exhausted or the board-wide ground test is unresolved.

use super::{
    looks_ground_net, looks_high_current_net, looks_high_speed_net, report_feature_group,
    selected_copper_features,
};
use crate::checks::{measurements::any_match, review_board};
use crate::kicad::{BoardModel, CopperFeature, CopperKind};
use crate::report::Violation;
use std::collections::{BTreeMap, BTreeSet};

/// Flag a likely high-speed net on multiple selected layers without a
/// same-net via entry. Any such via suffices, regardless of connectivity.
/// The check estimates neither impedance nor reference-plane quality.
/// Invalid sources and failed warning markers block the affected net.
/// An empty selection includes all layers. Shared denial blocks the batch.
pub fn controlled_impedance_readiness(
    board: &BoardModel,
    selected_layers: &[String],
) -> Vec<Violation> {
    review_nets(board, selected_layers, Screen::Transition)
}

/// Warn for each likely high-speed net if no selected layer has a valid
/// ground-zone entry. A single zone anywhere in the selection suffices,
/// regardless of area or proximity. This cannot establish plane continuity.
/// A failed ground source needs another valid witness or blocks the review.
/// An empty selection includes all layers. Marker failures affect one net,
/// and shared denial blocks the batch.
pub fn reference_plane_readiness(board: &BoardModel, selected_layers: &[String]) -> Vec<Violation> {
    review_nets(board, selected_layers, Screen::Reference)
}

/// Warn when a likely power net spans several selected layers with fewer
/// than two parsed via entries. Repeated centers count separately. The
/// check cannot prove current sharing or the number of physical holes.
/// Invalid sources and failed warning markers block the affected net.
/// An empty selection includes all layers. Shared denial blocks the batch.
pub fn high_current_readiness(board: &BoardModel, selected_layers: &[String]) -> Vec<Violation> {
    review_nets(board, selected_layers, Screen::Redundancy)
}

/// Warn for each likely power net with no same-net zone on the selected
/// layers. Zone presence alone suffices, irrespective of size or coverage.
/// Invalid sources and failed warning markers block the affected net.
/// An empty selection includes all layers. Shared denial blocks the batch.
pub fn power_plane_readiness(board: &BoardModel, selected_layers: &[String]) -> Vec<Violation> {
    review_nets(board, selected_layers, Screen::Pour)
}

/// Inventory condition to test after grouping the selected copper.
#[derive(Clone, Copy)]
enum Screen {
    /// A multilayer signal needs at least one parsed via.
    Transition,
    /// All signal nets share one ground-zone presence test.
    Reference,
    /// A multilayer power net needs at least two parsed vias.
    Redundancy,
    /// Each power net needs its own zone.
    Pour,
}

/// Preserve feature order within each net and emit results in net-name
/// order. Request markers only after the inventory establishes a warning.
fn review_nets(board: &BoardModel, selected_layers: &[String], screen: Screen) -> Vec<Violation> {
    let check = match screen {
        Screen::Transition => "controlled-impedance-readiness",
        Screen::Reference => "reference-plane-readiness",
        Screen::Redundancy => "high-current-readiness",
        Screen::Pour => "power-plane-readiness",
    };
    let relevant = match screen {
        Screen::Transition | Screen::Reference => looks_high_speed_net,
        Screen::Redundancy | Screen::Pour => looks_high_current_net,
    };
    review_board(board, check, |findings| {
        let features = selected_copper_features(board, selected_layers);
        let mut nets = BTreeMap::<&str, Vec<&CopperFeature>>::new();
        let mut selected = 0;
        for &feature in &features {
            if let Some(name) = feature.net.as_deref().filter(|name| relevant(name)) {
                nets.entry(name).or_default().push(feature);
                selected += 1;
            }
        }
        let net_count = nets.len();
        if matches!(screen, Screen::Reference)
            && !nets.is_empty()
            && any_match(features, |feature| {
                if feature.kind != CopperKind::Zone
                    || !feature.net.as_deref().is_some_and(looks_ground_net)
                {
                    return Ok(false);
                }
                feature.region.ensure_exact_geometry(check)?;
                Ok(true)
            })?
        {
            log::trace!(
                "{check}: source={} features={selected} nets={net_count} selected_layers={} has_ground_zone=true violations=0",
                board.source,
                selected_layers.len()
            );
            return Ok(());
        }
        for (net, entries) in nets {
            if hypersolve::work_budget::exhaustion().is_some() {
                break;
            }
            let layers = entries
                .iter()
                .map(|f| f.layer.as_str())
                .collect::<BTreeSet<_>>();
            let count = layers.len();
            let vias = || entries.iter().filter(|f| f.kind == CopperKind::Via).count();
            let message = match screen {
                Screen::Transition if count > 1 && vias() == 0 => Some(format!(
                    "likely high-speed net {net} appears on {count} copper layers without a parsed same-net via; confirm layer-change and return-path intent"
                )),
                Screen::Reference => Some(format!(
                    "likely high-speed net {net} has no parsed ground zone on selected copper layers; review reference-plane and return-path continuity"
                )),
                Screen::Redundancy if count > 1 => {
                    let via_count = vias();
                    (via_count < 2).then(|| format!(
                        "likely high-current net {net} changes across {count} copper layers with only {via_count} parsed same-net via(s); review via array and current-sharing intent"
                    ))
                }
                Screen::Pour if !entries.iter().any(|f| f.kind == CopperKind::Zone) => {
                    Some(format!(
                        "likely high-current net {net} has no parsed same-net copper zone on selected layers; review pour, plane, and current-spreading intent"
                    ))
                }
                _ => None,
            };
            report_feature_group(entries, layers, check, message, findings);
        }
        log::trace!(
            "{check}: source={} features={selected} nets={net_count} selected_layers={} violations={}",
            board.source,
            selected_layers.len(),
            findings.len()
        );
        Ok(())
    })
}
