//! Design-readiness checks grouped by the data model they operate on.
//!
//! `layer` checks use native regions and retain individual features where
//! the rule needs them. Finite projections supply report geometry and
//! explicit display checks. `drill` checks focus on holes, slots, and cross-source drill
//! tables. `board` checks use richer board context such as KiCad nets, vias,
//! component features, and panel intent.
//! `safety` checks focus on voltage, board-edge, and ESD protective-interface
//! readiness that benefits from board context but has a distinct review owner.
//! `signal` checks focus on mixed-signal partitioning and quiet-net guard or
//! return-path proximity.
//! `continuity` checks focus on same-net geometry that may be electrically
//! severed even when source net names still match.
//! `differential` checks focus on differential-pair coupling and spacing review
//! that benefits from net-name intent plus exact copper geometry.
//! `return_path` checks focus on split-plane and reference-island hazards for
//! high-speed copper.
//! `power_integrity` checks focus on high-current pad-entry and copper-spreading
//! readiness.
//! `mechanical` checks focus on chassis, mounting, and keepout intent that uses
//! board context but is primarily mechanical production readiness.

mod artifact_handoff;
pub(crate) mod artifact_table;
mod artifacts;
pub mod assembly;
#[cfg(test)]
mod authored_center_regressions;
pub mod board;
mod constraints;
pub mod continuity;
#[cfg(test)]
mod copper_fixtures;
mod copper_pairs;
#[cfg(test)]
mod dense_cluster_regressions;
pub mod dense_pad;
pub mod differential;
mod distance;
pub mod drill;
#[cfg(test)]
mod drill_native_regressions;
mod excellon;
#[cfg(test)]
mod fixture_access_regressions;
mod impedance;
#[cfg(test)]
mod ipc_native_regressions;
pub mod layer;
#[cfg(test)]
mod layer_order_regressions;
pub mod manifest;
mod measurements;
pub mod mechanical;
#[cfg(test)]
mod point_consumer_regressions;
use measurements::minimum_bounding_dimension;
mod net_class;
mod net_scope;
mod outline;
pub mod power;
pub mod power_integrity;
pub mod return_path;
pub mod rf;
pub mod safety;
pub mod signal;
mod spatial;
mod spread;
pub mod stencil;
mod surface_finish;
pub mod thermal;

/// Read a package filename without its final extension. Ignore either
/// style of parent separator, even when reviewing a foreign path.
fn artifact_stem(path: &str) -> &str {
    let name = crate::io::artwork_name(path);
    std::path::Path::new(name)
        .file_stem()
        .and_then(|stem| stem.to_str())
        .unwrap_or(name)
}

/// Exclude common lowercase words beginning with rev from revision hints.
fn is_revision_prose(token: &str) -> bool {
    matches!(
        token,
        "review" | "reviews" | "revise" | "revised" | "reverse" | "revert"
    )
}

/// Match a whole ASCII alphanumeric token at the caller's chosen case.
/// Punctuation separates layer-side abbreviations and package process codes.
fn has_ascii_token(text: &str, tokens: &[&str]) -> bool {
    text.split(|ch: char| !ch.is_ascii_alphanumeric())
        .filter(|token| !token.is_empty())
        .any(|token| tokens.contains(&token))
}

/// Supply the drawing path and byte count for package review without parsing its contents.
///
pub use artifacts::FileArtifact;
/// Pair sidecar text with the source path used in package findings.
///
pub use artifacts::TextArtifact;
/// Choose the table schema and diagnostic prefix for a sidecar.
///
pub use artifacts::TextArtifactParserKind;
/// Cross-check parts, placements, net tables, release notes and drawing metadata for package
/// conflicts.
///
pub use artifacts::production_artifact_readiness;
/// Locate structural and numeric issues in a table while retaining physical line numbers.
///
pub use artifacts::text_artifact_parser_diagnostics;
/// Review assembly and fixture access using the available board and sidecar evidence.
///
pub use assembly::*;
/// Check copper and drill placement against board boundaries, nets and manufacturing intent.
///
pub use board::*;
/// Identify target, applicability and mismatch findings from the impedance screen.
///
pub use constraints::NET_IMPEDANCE_TARGET_READINESS_CHECK;
/// Apply scoped routing limits to selected copper, retaining uncertainty in the measurements.
///
pub use constraints::net_constraint_readiness;
/// Compare a supplied stackup with board layers and process limits, skipping absent
/// specifications.
///
pub use constraints::stackup_readiness;
/// Look for different-net shorts and interruptions of same-net copper near drilled holes.
///
pub use continuity::*;
/// Screen fine-pitch clusters for mask separation, via clearance, registration and escape
/// geometry.
///
pub use dense_pad::*;
/// Inspect inferred differential pairs for spacing, width, skew and via risks.
///
pub use differential::*;
/// Compare drill and slot records with copper, plating intent and board edges.
///
pub use drill::*;
/// Compare declared units and hit multisets across reports and check conflicting plating
/// intent.
///
pub use excellon::excellon_batch_readiness;
/// Map parser issues to warnings independently of drill coverage.
///
pub use excellon::excellon_issue_severity;
/// Report parser issues, empty reports and unusual diameters among recovered round hits.
///
pub use excellon::excellon_readiness;
/// Check material, contours and spacing on individual layers and between selected layer pairs.
///
pub use layer::*;
/// Check whether the discovered files satisfy the supplied package requirements.
///
pub use manifest::*;
/// Inspect mounting features, keepouts and panel geometry for mechanical conflicts.
///
pub use mechanical::*;
/// Flag switching-node and inductor keepout risks inferred from copper and net names.
///
pub use power::*;
/// Inspect copper supporting power pads and the return paths near power vias.
///
pub use power_integrity::*;
/// Look for split references and distant return copper near selected signal routes.
///
pub use return_path::*;
/// Review likely RF and antenna regions for keepout intrusions and via-fence gaps.
///
pub use rf::*;
/// Screen board spacing and protective paths for high-voltage, surge and ESD concerns.
///
pub use safety::*;
/// Check sensitive copper for nearby interference and missing return or guard support.
///
pub use signal::*;
/// Screen paste openings and pad pairs for printing and assembly risks.
///
pub use stencil::*;
/// Inspect copper, vias and relief geometry for possible heat-spreading problems.
///
pub use thermal::*;

use crate::report::{Severity, Violation};
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};

/// Accumulate independent warnings and failed queries in encounter
/// order. A global error or shared budget denial invalidates the batch.
fn review_board(
    board: &crate::kicad::BoardModel,
    check: &str,
    body: impl FnOnce(&mut Vec<Violation>) -> Result<(), PcbGeometryUncertainty>,
) -> Vec<Violation> {
    review_layers(check, &[&board.source], body)
}

/// Collect local results under STRICT, using the first source for the
/// enclosing scope. A shared failure rejects the complete batch, including
/// any earlier findings. Attribute that failure to all requested layers.
fn review_layers(
    check: &str,
    layers: &[&str],
    body: impl FnOnce(&mut Vec<Violation>) -> Result<(), PcbGeometryUncertainty>,
) -> Vec<Violation> {
    run_geometry_check(check, layers, || {
        crate::operations::evaluate(check, layers.first().copied(), || {
            let mut findings = Vec::new();
            body(&mut findings)?;
            Ok(findings)
        })
    })
}

/// Record one independent warning or its board-attributed failure.
/// A clear result emits nothing. The enclosing [`review_board`] checks
/// shared exhaustion again before publishing the batch.
fn review_finding(
    board: &crate::kicad::BoardModel,
    check: &str,
    findings: &mut Vec<Violation>,
    query: impl FnOnce() -> Result<Option<Violation>, PcbGeometryUncertainty>,
) {
    if let Some(Some(warning)) =
        geometry_result_for_check(query(), check, &[&board.source], findings)
    {
        findings.push(warning);
    }
}

/// Keep a failed Boolean or checked query at its position in the report.
fn record_result<T>(findings: &mut Vec<Violation>, result: Result<T, Box<Violation>>) -> Option<T> {
    match result {
        Ok(value) => Some(value),
        Err(failure) => {
            findings.push(*failure);
            None
        }
    }
}

/// Run a check whose report geometry can fail, retaining the operation and
/// source in the same explicit finding path as native metric failures.
pub(crate) fn run_geometry_check(
    requested_check: &str,
    layers: &[&str],
    check: impl FnOnce() -> Result<Vec<Violation>, PcbGeometryUncertainty>,
) -> Vec<Violation> {
    check().unwrap_or_else(|uncertainty| {
        let layers = if layers.is_empty() {
            uncertainty.source.iter().cloned().collect()
        } else {
            layers.iter().map(|name| (*name).to_owned()).collect()
        };
        vec![geometry_uncertainty_violation(
            requested_check,
            layers,
            uncertainty,
        )]
    })
}

/// Check native emptiness without turning a source or budget failure into a
/// successful early exit from a readiness check.
pub(crate) fn is_empty_for_check(
    region: &PcbRegion,
    requested_check: &str,
    layers: Vec<String>,
) -> Result<bool, Box<Violation>> {
    region.try_is_empty().map_err(|uncertainty| {
        Box::new(geometry_uncertainty_violation(
            requested_check,
            layers,
            uncertainty,
        ))
    })
}

/// Retain a failed geometry query in the check's findings before allowing its
/// candidate walk to continue. `None` must never silently erase uncertainty.
pub(crate) fn geometry_result_for_check<T>(
    result: Result<T, PcbGeometryUncertainty>,
    requested_check: &str,
    layers: &[&str],
    violations: &mut Vec<Violation>,
) -> Option<T> {
    match result {
        Ok(value) => Some(value),
        Err(uncertainty) => {
            violations.push(geometry_uncertainty_violation(
                requested_check,
                layers.iter().map(|layer| (*layer).to_owned()).collect(),
                uncertainty,
            ));
            None
        }
    }
}

/// Attribute a required query to its selected check before propagating failure.
pub(crate) fn required_geometry_for_check<T>(
    result: Result<T, PcbGeometryUncertainty>,
    requested_check: &str,
    layers: Vec<String>,
) -> Result<T, Box<Violation>> {
    result.map_err(|uncertainty| {
        Box::new(geometry_uncertainty_violation(
            requested_check,
            layers,
            uncertainty,
        ))
    })
}

/// Require positive material contact even with a negative area cutoff.
/// Tangencies and empty regularized intersections never select an opening.
fn overlap_above(overlap: &PcbRegion, minimum: &Scalar) -> Result<bool, PcbGeometryUncertainty> {
    Ok(
        crate::scalar::try_compare(&overlap.try_area()?, minimum)?.is_gt()
            && !overlap.try_is_empty()?,
    )
}

/// Regularize a collection before measuring covered material. Authored pieces
/// may repeat or overlap; their individual areas and counts are not additive.
pub(crate) fn combine_regions(
    mut regions: Vec<PcbRegion>,
) -> Result<PcbRegion, PcbGeometryUncertainty> {
    crate::operations::evaluate("coverage-union", None, || {
        for region in &regions {
            region.ensure_exact_geometry("coverage-union")?;
        }
        if regions.is_empty() {
            return Ok(crate::geometry::empty_profile(None));
        }
        while regions.len() > 1 {
            let mut next = Vec::with_capacity(regions.len().div_ceil(2));
            let mut pairs = regions.into_iter();
            while let Some(left) = pairs.next() {
                next.push(match pairs.next() {
                    Some(right) => left.try_union(&right)?,
                    None => left,
                });
            }
            regions = next;
        }
        Ok(regions
            .pop()
            .expect("nonempty union reduction retains one region"))
    })
}

/// Measure native boundary separation. An empty boundary has no distance.
/// A required query failure also returns `None` and appends an error.
pub(crate) fn boundary_distance_for_check(
    left: &PcbRegion,
    right: &PcbRegion,
    requested_check: &str,
    layers: &[&str],
    violations: &mut Vec<Violation>,
) -> Option<Scalar> {
    geometry_result_for_check(
        distance::region_boundary_distance(left, right),
        requested_check,
        layers,
        violations,
    )
    .flatten()
}

/// Compare metrics under STRICT. Retain a refused order in the report
/// so callers cannot mistake uncertainty for a tie.
pub(crate) fn metric_cmp_for_check(
    left: &Scalar,
    right: &Scalar,
    requested_check: &str,
    layers: &[&str],
    violations: &mut Vec<Violation>,
) -> Option<std::cmp::Ordering> {
    geometry_result_for_check(
        distance::compare_metrics(left, right),
        requested_check,
        layers,
        violations,
    )
}

/// Test the inclusive native boundary gap. A negative threshold cannot
/// match. Return `None` and append an error on a required refusal.
pub(crate) fn boundaries_within_for_check(
    left: &PcbRegion,
    right: &PcbRegion,
    threshold: &Scalar,
    requested_check: &str,
    layers: &[&str],
    violations: &mut Vec<Violation>,
) -> Option<bool> {
    geometry_result_for_check(
        distance::region_boundaries_within(left, right, threshold),
        requested_check,
        layers,
        violations,
    )
}

/// Test closed contact with the native boundary. Record an unresolved
/// query and return `None` so only `Some(true)` can justify a hit.
pub(crate) fn point_boundary_within_for_check(
    point: &[Scalar; 2],
    region: &PcbRegion,
    threshold: &Scalar,
    requested_check: &str,
    layers: &[&str],
    violations: &mut Vec<Violation>,
) -> Option<bool> {
    geometry_result_for_check(
        distance::point_region_boundary_within(point, region, threshold),
        requested_check,
        layers,
        violations,
    )
}

/// Apply a signed round offset or reuse a certified unchanged source
/// at zero distance. Both paths check construction, inherited certainty
/// and shared denial before returning geometry. Attribute failure to
/// the requested check and supplied layer names.
pub(crate) fn offset_for_check(
    region: &PcbRegion,
    distance: Scalar,
    requested_check: &str,
    layers: Vec<String>,
) -> Result<PcbRegion, Box<Violation>> {
    let result = if crate::scalar::sign(&distance) == Some(hyperlimit::Sign::Zero) {
        region.evaluate_native("profile-offset", |_| Ok(region.clone()))
    } else {
        region.offset(distance)
    };
    required_geometry_for_check(result, requested_check, layers)
}

/// Intersect native copper before projecting just the overlap for reporting.
/// The caller must record construction, projection and area failures together.
fn intersection_shapes(
    left: &PcbRegion,
    right: &PcbRegion,
    min_area: &Scalar,
) -> Result<Vec<crate::report::ViolationPolygon>, PcbGeometryUncertainty> {
    use crate::PcbRegionExt;
    let overlap = left.try_intersection(right)?;
    crate::geometry::multipolygon_to_shapes_scalar(&overlap.try_to_multipolygon()?, min_area)
}

/// Compute a strict intersection, attributing failure to the requested
/// check and layers so independent pairs can still be reviewed.
pub(crate) fn intersection_for_check(
    left: &PcbRegion,
    right: &PcbRegion,
    requested_check: &str,
    layers: Vec<String>,
) -> Result<PcbRegion, Box<Violation>> {
    left.try_intersection(right).map_err(|uncertainty| {
        Box::new(geometry_uncertainty_violation(
            requested_check,
            layers,
            uncertainty,
        ))
    })
}

/// Subtract under STRICT inside a review that already owns error attribution.
/// Keep the uncertainty intact until the caller records the affected inputs.
fn difference_for_review(
    left: &PcbRegion,
    right: &PcbRegion,
) -> Result<PcbRegion, PcbGeometryUncertainty> {
    left.try_difference(right)
}

/// Subtract the right region from the left under STRICT. Preserve left
/// metadata on success and identify the requesting layers on failure.
pub(crate) fn difference_for_check(
    left: &PcbRegion,
    right: &PcbRegion,
    requested_check: &str,
    layers: Vec<String>,
) -> Result<PcbRegion, Box<Violation>> {
    difference_for_review(left, right).map_err(|uncertainty| {
        Box::new(geometry_uncertainty_violation(
            requested_check,
            layers,
            uncertainty,
        ))
    })
}

/// Combine filled regions under STRICT. Validate both operands even for
/// empty identities and attribute uncertainty to the supplied layers.
pub(crate) fn union_for_check(
    left: &PcbRegion,
    right: &PcbRegion,
    requested_check: &str,
    layers: Vec<String>,
) -> Result<PcbRegion, Box<Violation>> {
    left.try_union(right).map_err(|uncertainty| {
        Box::new(geometry_uncertainty_violation(
            requested_check,
            layers,
            uncertainty,
        ))
    })
}

/// Compute the regularized symmetric difference with both operands
/// validated. Preserve a typed finding if the Boolean cannot complete.
#[allow(dead_code)] // Kept with the complete Boolean gateway set for future XOR-based checks.
pub(crate) fn xor_for_check(
    left: &PcbRegion,
    right: &PcbRegion,
    requested_check: &str,
    layers: Vec<String>,
) -> Result<PcbRegion, Box<Violation>> {
    left.try_xor(right).map_err(|uncertainty| {
        Box::new(geometry_uncertainty_violation(
            requested_check,
            layers,
            uncertainty,
        ))
    })
}

/// Attach a blocking geometry error to the supplied layers. Include the
/// requested rule and native diagnostic in the message. No shape or
/// marker is inferred from the failed query.
pub(crate) fn geometry_uncertainty_violation(
    requested_check: &str,
    layers: Vec<String>,
    uncertainty: PcbGeometryUncertainty,
) -> Violation {
    Violation::new(
        "geometry-uncertainty",
        Severity::Error,
        layers,
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "{requested_check} could not certify required geometry: {uncertainty}"
        )),
    )
}

/// Exercise the check gateways and guard against unreported Boolean failures.
#[cfg(test)]
mod exact_math_audit_tests {
    use std::fs;
    use std::path::Path;

    use hypercurve::CurveRegion2;

    use super::intersection_for_check;
    use crate::PcbRegion;

    /// The identity offset still consumes its source. A failed empty
    /// placeholder must yield a blocking error attributed to the caller.
    #[test]
    fn zero_offset_gateway_rejects_failed_geometry() {
        let failed = PcbRegion::new(CurveRegion2::empty(), None)
            .with_exact_construction_error("failed registration source");
        let error = super::offset_for_check(
            &failed,
            crate::Scalar::zero(),
            "registration",
            vec!["B.Cu".into()],
        )
        .unwrap_err();
        assert_eq!(error.check, "geometry-uncertainty");
        assert_eq!(error.layers, ["B.Cu"]);
        let message = error.message.unwrap();
        assert!(message.contains("registration could not certify"));
        assert!(message.contains("failed registration source"));
    }

    /// Neither warm identity results nor empty regions escape shared
    /// denial. A fresh retry preserves both the set and its source.
    #[test]
    fn zero_offset_gateway_checks_budget_and_recovers() {
        use crate::geometry::{polygons_to_profile, rect_polygon};
        let square = polygons_to_profile(
            vec![rect_polygon([1.0, 2.0], [2.0, 2.0], 0.0)],
            Some(crate::LayerMetadata {
                name: "F.Cu".into(),
            }),
        );
        let empty = PcbRegion::new(CurveRegion2::empty(), None);
        let offset = |region: &PcbRegion| {
            super::offset_for_check(
                region,
                crate::Scalar::zero(),
                "clearance",
                vec!["F.Cu".into()],
            )
        };
        assert!(offset(&square).is_ok());
        let denied = hypercurve::evaluate_with_budget(
            crate::PREDICATE_POLICY,
            hypercurve::WorkBudget::ZERO,
            || {
                crate::test_support::deny_refinement();
                for region in [&square, &empty] {
                    let error = offset(region).unwrap_err();
                    assert_eq!(error.check, "geometry-uncertainty");
                    assert!(error.message.unwrap().contains("work budget exhausted"));
                }
            },
        );
        assert!(denied.result.is_err());
        assert!(offset(&empty).unwrap().try_is_empty().unwrap());
        let restored = offset(&square).unwrap();
        assert_eq!(restored.metadata.as_ref().unwrap().name, "F.Cu");
        assert_eq!(restored.try_area().unwrap(), crate::Scalar::from(4));
        assert!(restored.try_xor(&square).unwrap().try_is_empty().unwrap());
    }

    /// Reject a failed left operand even when both stored regions are empty.
    #[test]
    fn construction_failure_is_reported_instead_of_intersecting_as_empty() {
        let failed = PcbRegion::new(CurveRegion2::empty(), None)
            .with_exact_construction_error("regression sentinel");
        let valid = PcbRegion::new(CurveRegion2::empty(), None);

        let violation = intersection_for_check(
            &failed,
            &valid,
            "construction-failure-regression",
            vec!["F.Cu".to_string()],
        )
        .expect_err("failed exact construction must block Boolean evaluation");

        assert_eq!(violation.check, "geometry-uncertainty");
        assert!(
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("regression sentinel"))
        );
    }

    /// Allow only reviewed set operations in the files that own them.
    /// Ignore whitespace so wrapping a method call cannot evade the scan.
    fn direct_boolean(path: &Path, source: &str) -> bool {
        let mut code = source.split_whitespace().collect::<String>();
        let sets: &[&str] = if path == Path::new("artifacts.rs") {
            &[
                "for reference in bom_refs.difference(&centroid_refs) {",
                "for reference in centroid_refs.difference(&bom_refs) {",
                "for reference in bom_not_populated_refs.intersection(&centroid_refs) {",
                "for reference in netlist_refs.difference(&bom_refs) {",
                "for reference in bom_refs.difference(&netlist_refs) {",
                "for reference in centroid_refs.difference(&netlist_refs) {",
            ]
        } else if path == Path::new("constraints.rs") {
            &["pair_use.positive.layers.union(&pair_use.negative.layers)"]
        } else if path == Path::new("differential/vias.rs") {
            &["self.positive.layers.union(&self.negative.layers)"]
        } else {
            &[]
        };
        for set in sets {
            code = code.replacen(&set.replace(' ', ""), "", 1);
        }
        ["union", "intersection", "difference", "xor"]
            .iter()
            .any(|op| code.contains(&format!(".{op}(")) || code.contains(&format!(".try_{op}(")))
    }

    /// Visit Rust sources recursively without following directory symlinks.
    fn scan_checks(root: &Path, dir: &Path) {
        for entry in fs::read_dir(dir).unwrap() {
            let entry = entry.unwrap();
            let path = entry.path();
            if entry.file_type().unwrap().is_dir() {
                scan_checks(root, &path);
            } else if path.extension().is_some_and(|ext| ext == "rs") {
                let relative = path.strip_prefix(root).unwrap();
                if relative != Path::new("mod.rs") {
                    assert!(
                        !direct_boolean(relative, &fs::read_to_string(&path).unwrap()),
                        "{} bypasses a Boolean gateway",
                        path.display()
                    );
                }
            }
        }
    }

    /// Each reviewed table loop consumes one exception. A bare operation, a duplicate,
    /// an obsolete operand or the same loop in another file still requires review.
    #[test]
    fn artifact_set_exceptions_match_the_reviewed_loops_once() {
        let path = Path::new("artifacts.rs");
        let current = "for reference in centroid_refs.difference(&bom_refs) {}";
        assert!(!direct_boolean(path, current));
        assert!(direct_boolean(path, &current.repeat(2)));
        assert!(direct_boolean(path, "centroid_refs.difference(&bom_refs)"));
        assert!(direct_boolean(
            path,
            "for reference in centroid_refs.difference(&bom_known_refs) {}"
        ));
        assert!(direct_boolean(Path::new("nested/artifacts.rs"), current));
    }

    /// Nested modules cannot inherit a root file's exceptions by basename.
    #[test]
    fn nested_boolean_exceptions_are_path_specific() {
        for path in [
            "nested/mod.rs",
            "nested/constraints.rs",
            "nested/artifacts.rs",
        ] {
            for call in [
                "a.try_intersection (b)",
                "a. union(b)",
                "bom_refs.difference(&centroid_refs)",
            ] {
                assert!(direct_boolean(Path::new(path), call));
            }
        }
        assert!(direct_boolean(
            Path::new("artifacts.rs"),
            "region.difference(&other)"
        ));
    }

    /// Guard direct method syntax outside the root gateways. This lexical
    /// check cannot establish type identity or propagation of the result.
    #[test]
    fn production_geometry_uses_fallible_boolean_gateways() {
        let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
        let root = src.join("checks");
        scan_checks(&root, &root);
        let path = Path::new("authoring_intent.rs");
        assert!(!direct_boolean(
            path,
            &fs::read_to_string(src.join(path)).unwrap()
        ));
    }
}

#[cfg(test)]
mod bounds_regressions;
