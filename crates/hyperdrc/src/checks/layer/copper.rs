//! Copper overlap on filled layers, with optional local net evidence.
//!
//! Both paths use the same regularized intersection. Any operation-wide
//! refusal blocks the check. A failed component measurement, projection
//! or point classification leaves independent findings intact.

use std::collections::{BTreeMap, BTreeSet};

use super::LayerPair;
use crate::checks::{
    geometry_result_for_check, intersection_for_check, record_result, review_layers,
    spatial::NativeRegionSpatialIndex,
};
use crate::ipc356::Ipc356Point;
use crate::projection::NativeProfile;
use crate::report::{Severity, Violation, ViolationPolygon};
use crate::{PcbRegion, Scalar};

/// Net evidence affects severity but leaves the public rule identifier intact.
const CHECK: &str = "copper-overlap";

/// Report one error for common copper on the two supplied layers.
///
/// Each connected material component must have native area strictly
/// above `min_area`. Boundary contact alone is clear. Failed required
/// measurements or reports yield geometry uncertainty. Shared work
/// denial invalidates the whole review.
pub fn copper_overlap(
    left_name: &str,
    left: &PcbRegion,
    right_name: &str,
    right: &PcbRegion,
    min_area: &Scalar,
) -> Vec<Violation> {
    let rule = LayerPair {
        check: CHECK,
        layers: [left_name, right_name],
        severity: Severity::Error,
        message: "copper regions overlap across layers".into(),
    };
    review_layers(CHECK, &[left_name, right_name], |findings| {
        let Some(overlap) = record_result(
            findings,
            intersection_for_check(left, right, CHECK, rule.names()),
        ) else {
            return Ok(());
        };
        let mut shapes = Vec::new();
        super::append_material_shapes(
            &overlap,
            left_name,
            min_area,
            CHECK,
            &rule.layers,
            findings,
            &mut shapes,
        )?;
        rule.report(shapes, findings);
        Ok(())
    })
}

/// Apply the area rule of [`copper_overlap`] and classify evidence separately
/// for each qualifying component. Count distinct trimmed, nonempty net
/// names on strictly interior points. Ignore side, diameter and pin data.
///
/// A single name warrants a review warning, without proving electrical
/// connectivity. Missing or mixed names leave an error. Group components
/// with identical net sets. An unresolved point test blocks its component.
/// Shared work denial rejects the batch.
pub fn copper_overlap_with_ipc356(
    left_name: &str,
    left: &PcbRegion,
    right_name: &str,
    right: &PcbRegion,
    ipc356_points: &[Ipc356Point],
    min_area: &Scalar,
) -> Vec<Violation> {
    let layers = [left_name, right_name];
    review_layers(CHECK, &layers, |findings| {
        let Some(overlap) = record_result(
            findings,
            intersection_for_check(left, right, CHECK, layers.map(str::to_owned).into()),
        ) else {
            return Ok(());
        };
        let mut parts = Vec::new();
        for component in overlap.exact_component_regions()? {
            let profile = NativeProfile::Component(component);
            let Some(shapes) = geometry_result_for_check(
                profile.shapes_above(left_name, min_area),
                CHECK,
                &layers,
                findings,
            ) else {
                continue;
            };
            if !shapes.is_empty() {
                parts.push(Evidence {
                    owner: profile.region(left_name),
                    shapes,
                    nets: Some(BTreeSet::new()),
                });
            }
        }
        if parts.is_empty() {
            return Ok(());
        }
        classify_nets(&mut parts, ipc356_points, &layers, findings)?;
        let mut groups = BTreeMap::<_, Vec<_>>::new();
        for part in parts {
            if let Some(nets) = part.nets {
                groups.entry(nets).or_default().extend(part.shapes);
            }
        }
        for (nets, shapes) in groups {
            let nets = nets.into_iter().collect::<Vec<_>>();
            let (severity, message) = match nets.as_slice() {
                [net] => (
                    Severity::Warning,
                    format!(
                        "copper regions overlap across layers with IPC-D-356 same-net evidence for {net}; review whether the overlap is intentional"
                    ),
                ),
                [] => (
                    Severity::Error,
                    "copper regions overlap across layers without IPC-D-356 same-net evidence"
                        .to_string(),
                ),
                _ => (
                    Severity::Error,
                    format!(
                        "copper regions overlap across layers with mixed IPC-D-356 net evidence: {}",
                        nets.join(", ")
                    ),
                ),
            };
            LayerPair {
                check: CHECK,
                layers,
                severity,
                message,
            }
            .report(shapes, findings);
        }
        Ok(())
    })
}

/// A reportable overlap component awaiting classification of the netlist.
struct Evidence<'a> {
    /// Exact common copper, including holes, used for all point tests.
    owner: PcbRegion,
    /// Display geometry retained solely for output.
    shapes: Vec<ViolationPolygon>,
    /// An empty set means missing evidence. `None` records a failed query.
    nets: Option<BTreeSet<&'a str>>,
}

/// Schedule points by outward boxes. A point in a hole or on a material
/// boundary supplies no interior evidence. Retain one failure per component.
fn classify_nets<'a>(
    parts: &mut [Evidence<'a>],
    points: &'a [Ipc356Point],
    layers: &[&str],
    findings: &mut Vec<Violation>,
) -> Result<(), crate::PcbGeometryUncertainty> {
    use hypercurve::RegionPointLocation::Inside;
    let zero = Scalar::zero();
    let index = NativeRegionSpatialIndex::new(parts.iter().map(|p| &p.owner), &zero)?;
    for point in points {
        let net = point.net.trim();
        if net.is_empty() {
            continue;
        }
        for i in index.candidates_near_point(&point.location, &zero)? {
            let part = &mut parts[i];
            let Some(names) = &mut part.nets else {
                continue;
            };
            let [x, y] = &point.location;
            match geometry_result_for_check(
                part.owner.classify_xy(x.clone(), y.clone()),
                CHECK,
                layers,
                findings,
            ) {
                Some(Inside) => {
                    names.insert(net);
                }
                Some(_) => {}
                None => part.nets = None,
            }
        }
    }
    Ok(())
}
