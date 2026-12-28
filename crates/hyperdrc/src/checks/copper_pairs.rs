//! Native same-layer spacing, guard evidence and overlap reporting.

use super::assembly::looks_sensitive_net;
use super::board::{
    copper_contact, looks_ground_net, looks_high_voltage_net, looks_rf_or_antenna_net,
    selected_copper_features,
};
use super::boundaries_within_for_check;
use super::measurements::any_match;
use super::power::{looks_inductor_or_switch_node, looks_switching_net};
use super::rf::looks_antenna_net;
use super::safety::{
    allowed_surge_neighbor_net, looks_protective_earth_net, looks_surge_protection_net,
};
use super::signal::{looks_digital_control_net, looks_noisy_net};
use super::spatial::NativeRegionSpatialIndex;
use super::{
    geometry_result_for_check, intersection_shapes, offset_for_check, record_result, review_board,
};
use crate::kicad::{BoardModel, CopperFeature};
use crate::report::{Severity, Violation};
use crate::{Check, PcbGeometryUncertainty, Scalar};

/// Index selected copper by native shape, independently of report markers.
pub(super) struct NearbyCopper<'a> {
    /// Retain board order and the original index for symmetric pair rules.
    entries: Vec<(usize, &'a CopperFeature)>,
    /// Outward enclosures retain candidates with unavailable bounds.
    index: NativeRegionSpatialIndex,
    /// Signed query distance, also used to size the grid.
    radius: &'a Scalar,
}

impl<'a> NearbyCopper<'a> {
    /// Keep only features with the required role before building the grid.
    pub(super) fn new(
        features: &[&'a CopperFeature],
        radius: &'a Scalar,
        accept: impl Fn(&CopperFeature) -> bool,
    ) -> Result<Self, PcbGeometryUncertainty> {
        let entries = features
            .iter()
            .copied()
            .enumerate()
            .filter(|(_, f)| accept(f))
            .collect::<Vec<_>>();
        let index = NativeRegionSpatialIndex::new(entries.iter().map(|(_, f)| &f.region), radius)?;
        Ok(Self {
            entries,
            index,
            radius,
        })
    }

    /// Reject only proved axis separation or a different layer.
    pub(super) fn near(
        &self,
        source: &CopperFeature,
    ) -> Result<impl ExactSizeIterator<Item = (usize, &'a CopperFeature)>, PcbGeometryUncertainty>
    {
        let mut hits = self
            .index
            .candidates_near_by_axis(&source.region, self.radius)?;
        hits.retain(|&i| self.entries[i].1.layer == source.layer);
        Ok(hits.into_iter().map(|i| self.entries[i]))
    }

    /// Ground selected by the board naming convention for signal guards.
    pub(super) fn guards(
        features: &[&'a CopperFeature],
        radius: &'a Scalar,
    ) -> Result<Self, PcbGeometryUncertainty> {
        Self::new(features, radius, |f| {
            f.net.as_deref().is_some_and(looks_ground_net)
        })
    }

    /// Count scheduled same-layer guards and attempted contacts separately.
    /// A certified contact settles guard presence even after a failed candidate.
    pub(super) fn guards_source(
        &self,
        source: &CopperFeature,
        check: &str,
        counts: &mut GuardCounts,
    ) -> Result<bool, Box<Violation>> {
        let candidates = self.near(source).map_err(|error| {
            Box::new(crate::checks::geometry_uncertainty_violation(
                check,
                vec![source.layer.clone()],
                error,
            ))
        })?;
        counts.candidates += candidates.len();
        any_match(candidates, |(_, f)| {
            counts.contacts += 1;
            copper_contact(&source.region, &f.region, &source.layer, self.radius, check)
        })
    }
}

/// Distinguish all scheduled guards from the prefix needed for a decision.
#[derive(Default, Debug)]
pub(super) struct GuardCounts {
    /// Same-layer candidates retained by the grid.
    candidates: usize,
    /// Contact queries including unresolved attempts.
    contacts: usize,
}

/// The spacing reviews share geometry but differ in direction, roles and exemptions.
#[derive(Clone, Copy)]
pub(super) enum PairRule<'a> {
    /// RF or antenna copper against non-ground neighbors, once per RF pair.
    Rf,
    /// Antenna copper against all other nets, including ground, in each direction.
    Antenna,
    /// Sensitive analog and RF copper against power, switching or high-speed nets.
    Sensitive,
    /// Sensitive copper against digital controls unless same-layer ground guards it.
    Mixed(
        /// Closed ground guard distance.
        &'a Scalar,
    ),
    /// High-voltage copper against other nets, once per high-voltage pair.
    Voltage,
    /// High-voltage copper against protective earth, shield or chassis nets.
    Earth,
    /// Surge and fuse copper against unrelated nets outside the protection group.
    Surge,
    /// Directed switch-node pairs excluding ground, with two mandatory anchors.
    Switch,
    /// Directed inductor pairs including ground, with two mandatory anchors.
    Inductor,
}

impl PairRule<'_> {
    /// Use the public identifier for diagnostics and report identity.
    fn check(self) -> Check {
        match self {
            Self::Switch => Check::SwitchNodeKeepoutReadiness,
            Self::Inductor => Check::InductorCopperKeepoutReadiness,
            Self::Rf => Check::RfKeepoutReadiness,
            Self::Antenna => Check::AntennaCopperKeepoutReadiness,
            Self::Sensitive => Check::SensitiveNetSpacingReadiness,
            Self::Mixed(_) => Check::MixedSignalPartitionReadiness,
            Self::Voltage => Check::VoltageClearanceReadiness,
            Self::Earth => Check::ProtectiveEarthSpacingReadiness,
            Self::Surge => Check::SurgeProtectionKeepoutReadiness,
        }
    }

    /// Plain RF labels select feeds but do not imply antenna clearance.
    fn source(self, net: &str) -> bool {
        match self {
            Self::Switch => looks_switching_net(net),
            Self::Inductor => looks_inductor_or_switch_node(net),
            Self::Rf => looks_rf_or_antenna_net(net),
            Self::Antenna => looks_antenna_net(net),
            Self::Voltage | Self::Earth => looks_high_voltage_net(net),
            Self::Surge => looks_surge_protection_net(net),
            Self::Sensitive | Self::Mixed(_) => looks_sensitive_net(net),
        }
    }

    /// Unnamed copper participates unless the role requires a positive name match.
    fn neighbor(self, net: Option<&str>) -> bool {
        match self {
            Self::Switch | Self::Rf => !net.is_some_and(looks_ground_net),
            Self::Antenna | Self::Voltage | Self::Inductor => true,
            Self::Earth => net.is_some_and(looks_protective_earth_net),
            Self::Surge => !net.is_some_and(allowed_surge_neighbor_net),
            Self::Sensitive => net.is_some_and(looks_noisy_net),
            Self::Mixed(_) => net.is_some_and(looks_digital_control_net),
        }
    }

    /// Keep original net labels and render thresholds only after a proved hit.
    fn message(self, left: &CopperFeature, right: &CopperFeature, limit: &Scalar) -> String {
        match self {
            Self::Switch => format!(
                "likely switching node {:?} is within keepout {keepout:#.6} of neighboring net {:?}; review regulator/motor loop area, EMI, and copper keepout",
                left.net,
                right.net,
                keepout = limit.diagnostic_decimal(-256),
            ),
            Self::Inductor => format!(
                "likely inductor or switch-node net {:?} has copper from net {:?} inside keepout {keepout:#.6}; review inductor copper-free region, EMI coupling, and regulator layout",
                left.net,
                right.net,
                keepout = limit.diagnostic_decimal(-256),
            ),
            Self::Rf => format!(
                "likely RF or antenna net {:?} is within {limit:.6} of non-ground net {:?}; review antenna keepout, guard, and coupling intent",
                left.net, right.net
            ),
            Self::Antenna => format!(
                "likely antenna net {:?} has copper from net {:?} inside keepout {limit:.6}; review antenna copper-free region, ground clearance, and matching-network layout",
                left.net, right.net
            ),
            Self::Sensitive => format!(
                "likely sensitive net {:?} is within {limit:.6} of likely noisy net {:?}; review analog/RF segregation and guard intent",
                left.net, right.net
            ),
            Self::Mixed(guard) => format!(
                "likely sensitive net {:?} is within {limit:.6} of likely digital/control net {:?} without parsed same-layer ground guard within {guard:.6}; review mixed-signal partitioning and return-current path",
                left.net, right.net
            ),
            Self::Voltage => format!(
                "likely high-voltage net {:?} is within {limit:.6} of net {:?}; review voltage-class creepage and clearance",
                left.net, right.net
            ),
            Self::Earth => format!(
                "likely high-voltage net {:?} is within {limit:.6} of protective/chassis net {:?}; review protective-earth clearance, creepage, slots, coating, and safety documentation",
                left.net, right.net
            ),
            Self::Surge => format!(
                "likely surge/fuse protection net {:?} has unrelated copper from net {:?} inside keepout {limit:.6}; review MOV, GDT, spark-gap, fuse, and surge-current isolation geometry",
                left.net, right.net
            ),
        }
    }

    /// Resolve guard and expansion once per source with eligible neighbors.
    /// A failed overlap or marker is local to the pair. A failed expansion
    /// blocks the remaining neighbors of that source.
    pub(super) fn review(
        self,
        board: &BoardModel,
        layers: &[String],
        limit: &Scalar,
        min_area: &Scalar,
    ) -> Vec<Violation> {
        let slug = self.check().slug();
        let check = slug.as_str();
        review_board(board, check, |findings| {
            if matches!(self, Self::Antenna)
                && crate::scalar::try_compare(limit, &Scalar::zero())?.is_le()
            {
                return Ok(());
            }
            let features = selected_copper_features(board, layers);
            let neighbors =
                NearbyCopper::new(&features, limit, |f| self.neighbor(f.net.as_deref()))?;
            let guards = match self {
                Self::Mixed(radius) => Some(NearbyCopper::guards(&features, radius)?),
                _ => None,
            };
            let mut require_positive = matches!(self, Self::Inductor);
            let mut guard_counts = GuardCounts::default();
            let mut scheduled = 0;
            let mut expansions = 0;
            let mut pairs = 0;
            for (i, &left) in features.iter().enumerate() {
                if hypersolve::work_budget::exhaustion().is_some() {
                    break;
                }
                if !left.net.as_deref().is_some_and(|net| self.source(net)) {
                    continue;
                }
                let mut candidates = neighbors
                    .near(left)?
                    .inspect(|_| scheduled += 1)
                    .filter(|&(j, right)| {
                        left.net != right.net
                            && !(j < i
                                && matches!(self, Self::Rf | Self::Voltage)
                                && right.net.as_deref().is_some_and(|net| self.source(net)))
                    })
                    .peekable();
                if candidates.peek().is_none() {
                    continue;
                }
                if require_positive {
                    if crate::scalar::try_compare(limit, &Scalar::zero())?.is_le() {
                        return Ok(());
                    }
                    require_positive = false;
                }
                if let Some(guards) = &guards
                    && record_result(
                        findings,
                        guards.guards_source(left, check, &mut guard_counts),
                    ) != Some(false)
                {
                    continue;
                }
                expansions += 1;
                let Some(expanded) = record_result(
                    findings,
                    offset_for_check(&left.region, limit.clone(), check, vec![left.layer.clone()]),
                ) else {
                    continue;
                };
                for (_, right) in candidates {
                    if hypersolve::work_budget::exhaustion().is_some() {
                        break;
                    }
                    pairs += 1;
                    let Some(shapes) = geometry_result_for_check(
                        intersection_shapes(&expanded, &right.region, min_area),
                        check,
                        &[&left.layer],
                        findings,
                    ) else {
                        continue;
                    };
                    if shapes.is_empty()
                        && boundaries_within_for_check(
                            &left.region,
                            &right.region,
                            limit,
                            check,
                            &[&left.layer],
                            findings,
                        ) != Some(true)
                    {
                        continue;
                    }
                    let locations =
                        if shapes.is_empty() || matches!(self, Self::Switch | Self::Inductor) {
                            let Some(points) = geometry_result_for_check(
                                left.try_location_f64()
                                    .and_then(|a| right.try_location_f64().map(|b| vec![a, b])),
                                check,
                                &[&left.layer],
                                findings,
                            ) else {
                                continue;
                            };
                            points
                        } else {
                            Vec::new()
                        };
                    findings.push(Violation::new(
                        check,
                        Severity::Warning,
                        vec![left.layer.clone()],
                        None,
                        shapes,
                        locations,
                        Some(self.message(left, right, limit)),
                    ));
                }
            }
            log::trace!(
                "{check}: source={} features={} buckets={} distance={:#.6} guards={guard_counts:?} visited={scheduled} expansions={expansions} exact_pairs={pairs} violations={}",
                board.source,
                features.len(),
                neighbors.index.bucket_count(),
                limit.diagnostic_decimal(-256),
                findings.len()
            );
            Ok(())
        })
    }
}
