//! Native circular drill reviews against selected copper. The caller selects
//! layers, feature kinds and applicable holes. Each rule supplies its own
//! contact, net exemption and report conventions. A failed local query
//! retains independent findings. Shared work exhaustion rejects the review.

use crate::checks::spatial::NativeRegionSpatialIndex;
use crate::checks::{geometry_result_for_check, intersection_for_check, run_geometry_check};
use crate::geometry::multipolygon_to_shapes_scalar;
use crate::kicad::{BoardModel, CopperFeature, DrillFeature};
use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, PcbRegion, PcbRegionExt, Scalar};

use super::{drill_keepout_region, drill_radius_with_clearance};

/// Readiness checks that share disk construction and exact intersection.
#[derive(Clone, Copy)]
pub(in crate::checks) enum DiskReview {
    /// Non-plated holes against zone material, with both sources on each finding.
    Plane,
    /// Non-plated disks cutting named routing copper. Area only filters reported shapes.
    Continuity,
    /// Component pad proxies against non-plated mechanical holes, including contact.
    Component,
    /// Hot copper against non-plated mechanical holes, including contact.
    Thermal,
    /// Plated process holes against other pads, including contact.
    Solder,
    /// Plated insertion holes against other pads, requiring positive area above the gate.
    PressFit,
    /// Hardware holes against non-ground copper, with a second boundary search band.
    Mounting,
}

impl DiskReview {
    /// Preserve the requested check name and diagnostic disk metadata.
    pub(in crate::checks) fn labels(self) -> (&'static str, &'static str) {
        match self {
            Self::Continuity => (
                "same-net-drill-break-readiness",
                "non-plated drill continuity keepout",
            ),
            Self::Plane => ("plane-clearance-readiness", "mechanical hole"),
            Self::Component => (
                "component-hole-clearance-readiness",
                "mechanical hole keepout",
            ),
            Self::Thermal => (
                "thermal-mechanical-keepout-readiness",
                "thermal mechanical keepout",
            ),
            Self::Solder => (
                "selective-wave-solder-keepout-readiness",
                "selective/wave solder keepout",
            ),
            Self::PressFit => ("press-fit-keepout-readiness", "press-fit insertion keepout"),
            Self::Mounting => (
                "mounting-hole-copper-keepout-readiness",
                "mounting-hole keepout",
            ),
        }
    }

    /// Keep markers and formatted process guidance out of geometric decisions.
    fn message(self, drill: &DrillFeature, feature: &CopperFeature, clearance: &Scalar) -> String {
        let distance = clearance.diagnostic_decimal(-256);
        match self {
            Self::Continuity=>format!(
                "non-plated drill/slot intersects routed copper for net {:?}; review same-net continuity, zone refill, and bare-board electrical test",
                feature.net
            ),
            Self::Plane => "non-plated mechanical hole intersects copper zone; review plane antipad or pour clearance intent".into(),
            Self::Component => format!(
                "component pad is within mechanical hole clearance {distance:#.6}; review screw, standoff, slot, chassis, or connector keepout"
            ),
            Self::Thermal => format!(
                "likely hot feature {:?} is inside mechanical thermal keepout {distance:#.6}; review heatsink, standoff, screw, chassis, and airflow clearance",
                feature.net
            ),
            Self::Solder => format!(
                "likely through-hole solder feature on net {:?} is within solder-process keepout {distance:#.6} of neighboring pad {:?}; review selective/wave solder pallet, solder thief, and masking clearance",
                drill.net, feature.net
            ),
            Self::PressFit => format!(
                "likely press-fit insertion feature on net {:?} is within keepout {distance:#.6} of neighboring pad {:?}; review insertion tooling, component keepout, and assembly drawing notes",
                drill.net, feature.net
            ),
            Self::Mounting => format!(
                "non-ground {:?} copper is inside likely mounting-hole keepout {distance:#.6}; review screw, standoff, washer, or chassis clearance",
                feature.kind
            ),
        }
    }

    /// Schedule every eligible pair in drill and copper order. Only solder
    /// and press-fit rules exempt known same-net pairs. Build a disk once
    /// per drill with candidates. An unavailable bound retains the pair.
    pub(in crate::checks) fn review(
        self,
        board: &BoardModel,
        drills: &[&DrillFeature],
        copper: &[&CopperFeature],
        clearance: &Scalar,
        min_area: &Scalar,
    ) -> Vec<Violation> {
        let (check, label) = self.labels();
        let sources = [board.source.as_str()];
        run_geometry_check(check, &sources, || {
            crate::operations::evaluate(check, Some(&board.source), || {
                let index =
                    NativeRegionSpatialIndex::new(copper.iter().map(|f| &f.region), clearance)?;
                let mut findings = Vec::new();
                let mut candidates = 0;
                let mut intersections = 0usize;
                for &drill in drills {
                    if hypersolve::work_budget::exhaustion().is_some() {
                        break;
                    }
                    if matches!(self, Self::Mounting)
                        && geometry_result_for_check(
                            crate::checks::mechanical::bonding::mounting_hole_eligible(
                                drill, clearance,
                            ),
                            check,
                            &sources,
                            &mut findings,
                        ) != Some(true)
                    {
                        continue;
                    }
                    let Some(radius) = geometry_result_for_check(
                        drill_radius_with_clearance(drill, clearance),
                        check,
                        &sources,
                        &mut findings,
                    ) else {
                        continue;
                    };
                    let search = match self {
                        // A signed shrink affects the disk once. The boundary
                        // search may widen its envelope but must never shrink it.
                        Self::Mounting => &radius + clearance.abs(),
                        _ => radius.clone(),
                    };
                    let nearby = index.candidates_near_point(&drill.location, &search)?;
                    candidates += nearby.len();
                    let mut selected = nearby
                        .into_iter()
                        .map(|i| copper[i])
                        .filter(|feature| {
                            !matches!(self, Self::Solder | Self::PressFit)
                                || drill.net.is_none()
                                || feature.net != drill.net
                        })
                        .peekable();
                    if selected.peek().is_none() {
                        continue;
                    }
                    let Some(disk) = geometry_result_for_check(
                        drill_keepout_region(drill, radius, label),
                        check,
                        &sources,
                        &mut findings,
                    ) else {
                        continue;
                    };
                    for feature in selected {
                        if hypersolve::work_budget::exhaustion().is_some() {
                            break;
                        }
                        intersections += 1;
                        let mut layers = vec![feature.layer.clone()];
                        if matches!(self, Self::Plane) {
                            layers.push("KiCad NPTH drills".into());
                        }
                        let overlap = match intersection_for_check(
                            &disk,
                            &feature.region,
                            check,
                            layers.clone(),
                        ) {
                            Ok(overlap) => overlap,
                            Err(failure) => {
                                findings.push(*failure);
                                continue;
                            }
                        };
                        match self.finding(&disk, &overlap, drill, feature, clearance, min_area) {
                            Ok(Some((shapes, locations))) => findings.push(Violation::new(
                                check,
                                if matches!(self, Self::Continuity) {
                                    Severity::Error
                                } else {
                                    Severity::Warning
                                },
                                layers,
                                None,
                                shapes,
                                locations,
                                Some(self.message(drill, feature, clearance)),
                            )),
                            Ok(None) => {}
                            Err(error) => findings.push(
                                crate::checks::geometry_uncertainty_violation(check, layers, error),
                            ),
                        }
                    }
                }
                log::trace!(
                    "{check} source={} drills={} copper={} buckets={} candidate_pairs={candidates} exact_pairs={intersections} violations={}",
                    board.source,
                    drills.len(),
                    copper.len(),
                    index.bucket_count(),
                    findings.len()
                );
                Ok(findings)
            })
        })
    }

    /// Filter exact overlap components by strict area. If none qualify,
    /// continuity still reports any nonempty cut. Other rules may
    /// consult the requested boundary predicate. An area-bearing
    /// mounting warning uses the polygons alone. All other hits require
    /// two finite report locations. Propagate failed predicates and markers.
    fn finding(
        self,
        disk: &PcbRegion,
        overlap: &PcbRegion,
        drill: &DrillFeature,
        feature: &CopperFeature,
        clearance: &Scalar,
        min_area: &Scalar,
    ) -> Result<Option<FindingGeometry>, PcbGeometryUncertainty> {
        let shapes = multipolygon_to_shapes_scalar(&overlap.try_to_multipolygon()?, min_area)?;
        if shapes.is_empty() {
            let hit = match self {
                Self::Continuity => !overlap.try_is_empty()?,
                Self::Plane | Self::PressFit => false,
                Self::Mounting => crate::checks::distance::region_boundaries_within(
                    disk,
                    &feature.region,
                    clearance,
                )?,
                Self::Component | Self::Thermal | Self::Solder => {
                    crate::checks::distance::region_boundaries_within(
                        disk,
                        &feature.region,
                        &Scalar::zero(),
                    )?
                }
            };
            if !hit {
                return Ok(None);
            }
        } else if matches!(self, Self::Mounting) {
            return Ok(Some((shapes, Vec::new())));
        }
        Ok(Some((
            shapes,
            vec![drill.try_location_f64()?, feature.try_location_f64()?],
        )))
    }
}

/// Report polygons for qualifying components and any required anchor pair.
type FindingGeometry = (Vec<crate::report::ViolationPolygon>, Vec<[f64; 2]>);

/// Preserve the conventional X, Y, diameter order for mechanical reviews.
/// The ordering is cosmetic. If a comparison is unavailable, retain board
/// then sidecar order and let each geometric query stand on its own.
pub(in crate::checks) fn mechanical_drills<'a>(
    board: &'a BoardModel,
    extra: &'a [DrillFeature],
) -> Vec<&'a DrillFeature> {
    let collect = || {
        board
            .drills
            .iter()
            .chain(extra)
            .filter(|hole| !hole.plated)
            .collect::<Vec<_>>()
    };
    let mut drills = collect();
    let sorted = crate::checks::measurements::try_sort_by(&mut drills, |x, y| {
        let mut order = crate::scalar::compare(&x.location[0], &y.location[0])?;
        if order.is_eq() {
            order = crate::scalar::compare(&x.location[1], &y.location[1])?;
        }
        if order.is_eq() {
            order = crate::scalar::compare(&x.diameter, &y.diameter)?;
        }
        Some(order)
    });
    if sorted.is_some() { drills } else { collect() }
}
