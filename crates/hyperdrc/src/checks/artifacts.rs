//! Production package review for tabular sidecars, release notes and drawings.
//!
//! These checks validate lightweight BOM and centroid structure before a package
//! reaches assembly quoting or programming/test fixture review. The parser is
//! limited to common delimited headers and one physical line per record.
//! Coordinates and rotations retain exact rational identities. Rotations are
//! compared modulo 360 degrees. Values exceeding exact parsing resources emit
//! an explicit unavailable-number warning and never participate as rounded keys.
//!
//! Reliability note: package findings are suspect when projects use custom
//! column names, vendor shorthand, or free-form README language. Treat them as
//! prompts for release-package verification, not as authoritative ERP or MES
//! validation.

mod bom;
mod placement;
mod readme;
mod release;
#[cfg(test)]
mod tests;

use bom::analyze_bom;
use placement::{analyze_centroid, analyze_netlist};
use readme::*;
use release::*;

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use hyperreal::{Problem, Rational};

use super::artifact_handoff::{
    TALL_COMPONENT_HEIGHT_MM, has_any, mentions_fabrication_marking_zone_handoff,
    mentions_height_handoff, mentions_low_standoff_cleanliness_handoff, mentions_press_fit_handoff,
    mentions_reflow_profile_handoff, mentions_thermal_validation_handoff,
    mentions_wire_bond_handoff,
};
use super::artifact_stem;
use super::artifact_table::{cell, find_column, parse_table};
use super::surface_finish::readme_surface_finish_compatibility;
use crate::Scalar;
use crate::report::{Diagnostic, Severity, Violation};

#[derive(Clone, Debug)]
/// Named text supplied to package checks, including tables converted from other formats.
pub struct TextArtifact {
    /// Source label for diagnostics, extension checks and filename heuristics.
    pub path: String,
    /// Sidecar content. Diagnostic line numbers refer to this text, starting at one.
    pub text: String,
}

#[derive(Clone, Debug)]
/// Drawing metadata used for package naming and size checks without decoding the drawing.
pub struct FileArtifact {
    /// Source label for diagnostics, extension checks and filename heuristics.
    pub path: String,
    /// Reported size in bytes for detecting empty or unusually small files.
    pub byte_len: u64,
}

#[derive(Copy, Clone, Debug)]
/// Select the expected columns and diagnostic code prefix for a sidecar table.
pub enum TextArtifactParserKind {
    /// BOM or component list sidecar.
    Bom,
    /// Pick-and-place or centroid sidecar.
    Centroid,
    /// Netlist table sidecar.
    Netlist,
}

/// Report header, row-width and centroid numeric issues without rejecting
/// the package. Line numbers count physical lines in [`TextArtifact::text`],
/// including comments and empty records. Table-wide warnings omit the line.
/// Empty numeric cells are left to [`production_artifact_readiness`].
///
/// Hash comments and blank lines retain their positions. Quoted separators
/// are accepted within a line. The reader does not check quote balance.
/// A coordinate may end in `mm` and an angle in `deg`, once, in either case.
/// An unrepresentable exponent produces `number-unavailable`. Invalid syntax
/// or a zero denominator produces `invalid-number`.
///
/// ```
/// use hyperdrc::checks::{TextArtifact, TextArtifactParserKind, text_artifact_parser_diagnostics};
///
/// let table = TextArtifact {
///     path: "centroid.csv".into(),
///     text: "# export\nRef,X,Y,Rotation,Side\nR1,2deg,0,90deg,Top\n".into(),
/// };
/// let issues = text_artifact_parser_diagnostics(&table, TextArtifactParserKind::Centroid);
/// assert_eq!(issues.len(), 1);
/// assert_eq!(issues[0].line, Some(3));
/// assert_eq!(issues[0].code, "artifact-table::centroid::invalid-number");
/// ```
pub fn text_artifact_parser_diagnostics(
    artifact: &TextArtifact,
    kind: TextArtifactParserKind,
) -> Vec<Diagnostic> {
    let mut diagnostics = Vec::new();
    let Some(table) = parse_table(&artifact.text) else {
        diagnostics.push(text_artifact_diagnostic(
            artifact,
            None,
            kind,
            "unparseable",
            format!("{} sidecar has no parseable table rows", kind.label()),
        ));
        return diagnostics;
    };

    if table.rows.is_empty() {
        diagnostics.push(text_artifact_diagnostic(
            artifact,
            None,
            kind,
            "empty",
            format!("{} sidecar has headers but no data rows", kind.label()),
        ));
    }

    let mut seen_headers = BTreeSet::new();
    for column in &table.headers {
        let header = &column.key;
        if !header.is_empty() && !seen_headers.insert(header) {
            diagnostics.push(text_artifact_diagnostic(
                artifact,
                None,
                kind,
                "duplicate-header",
                format!(
                    "{} sidecar has duplicate normalized header {header}",
                    kind.label()
                ),
            ));
        }
    }

    for required in kind.required_columns() {
        if find_column(&table.headers, required.candidates).is_none() {
            diagnostics.push(text_artifact_diagnostic(
                artifact,
                None,
                kind,
                "missing-column",
                format!(
                    "{} sidecar header has no {} column",
                    kind.label(),
                    required.label
                ),
            ));
        }
    }

    for (line, row) in &table.rows {
        if row.len() != table.headers.len() {
            diagnostics.push(text_artifact_diagnostic(
                artifact,
                Some(*line),
                kind,
                "ragged-row",
                format!(
                    "{} sidecar row has {} cell(s), expected {} from the header",
                    kind.label(),
                    row.len(),
                    table.headers.len()
                ),
            ));
        }
    }

    if let TextArtifactParserKind::Centroid = kind {
        diagnostics.extend(centroid_numeric_diagnostics(artifact, &table, kind));
    }

    diagnostics
}

/// Review the supplied part, placement and net tables together with README
/// notes and drawing metadata. Returns package warnings, including mismatched
/// references and conflicts between exact numeric placement keys. Missing or
/// unparseable numbers cannot establish equality. See [`text_artifact_parser_diagnostics`]
/// for structural and numeric diagnostics tied to individual source lines.
/// Package completeness under a chosen profile is checked by the manifest.
///
/// A recognized reference header participates in comparisons even with zero
/// rows. An omitted table makes no reference claim. Unfitted BOM references
/// may have netlist records but should have no placements. Reference matching
/// alone checks neither pin completeness nor whether a placement is usable.
///
/// Within a placement file, duplicate locations require exact X and Y equality
/// and the same normalized side. Bare coordinates use the file convention.
/// The checker does not convert between unit systems, origins or rotation
/// conventions. Exact angles compare modulo 360 degrees. Excessive exponent
/// expansion excludes a numeric key and generates a warning.
///
/// Findings are advisory. File sizes and names cannot establish drawing
/// contents. Keyword matches cannot establish compliance. Supplying no files
/// yields no warnings here. The checks build ordered maps in memory and impose
/// no total input or work budget.
pub fn production_artifact_readiness(
    bom_files: &[TextArtifact],
    centroid_files: &[TextArtifact],
    netlist_files: &[TextArtifact],
    readme_files: &[TextArtifact],
    fab_drawing_files: &[FileArtifact],
    assembly_drawing_files: &[FileArtifact],
    rout_drawing_files: &[FileArtifact],
) -> Vec<Violation> {
    let mut violations = Vec::new();
    let mut has_bom_references = false;
    let mut bom_refs = BTreeSet::new();
    let mut bom_not_populated_refs = BTreeSet::new();
    let mut bom_sides = BTreeMap::<String, BTreeSet<String>>::new();
    let mut bom_values = BTreeMap::<String, BTreeSet<String>>::new();
    let mut bom_packages = BTreeMap::<String, BTreeSet<String>>::new();
    let mut bom_rotations = BTreeMap::<String, BTreeSet<ArtifactNumber>>::new();
    let mut has_centroid_references = false;
    let mut centroid_refs = BTreeSet::new();
    let mut centroid_sides = BTreeMap::<String, BTreeSet<String>>::new();
    let mut centroid_values = BTreeMap::<String, BTreeSet<String>>::new();
    let mut centroid_packages = BTreeMap::<String, BTreeSet<String>>::new();
    let mut centroid_rotations = BTreeMap::<String, BTreeSet<ArtifactNumber>>::new();
    let mut has_netlist_references = false;
    let mut netlist_refs = BTreeSet::new();
    let mut release_notes = String::new();
    let mut release_markers = Vec::<(String, String)>::new();
    let mut through_hole_refs = BTreeSet::new();
    let mut inspection_sensitive_refs = BTreeSet::new();
    let mut programmable_refs = BTreeSet::new();
    let mut polarized_refs = BTreeSet::new();
    let mut moisture_sensitive_refs = BTreeSet::new();
    let mut reflow_sensitive_refs = BTreeSet::new();
    let mut tall_component_refs = BTreeSet::new();
    let mut thermal_validation_refs = BTreeSet::new();
    let mut low_standoff_refs = BTreeSet::new();
    let mut press_fit_refs = BTreeSet::new();
    let mut wire_bond_refs = BTreeSet::new();
    let mut assembly_variants = BTreeMap::<String, BTreeSet<String>>::new();

    for artifact in bom_files {
        release_markers.push(("BOM".to_string(), artifact_stem(&artifact.path).to_owned()));
        violations.extend(analyze_text_artifact_path(artifact, TextArtifactKind::Bom));
        let report = analyze_bom(artifact);
        has_bom_references |= report.has_reference_column;
        bom_refs.extend(report.refs);
        bom_not_populated_refs.extend(report.not_populated_refs);
        through_hole_refs.extend(report.through_hole_refs);
        inspection_sensitive_refs.extend(report.inspection_sensitive_refs);
        programmable_refs.extend(report.programmable_refs);
        polarized_refs.extend(report.polarized_refs);
        moisture_sensitive_refs.extend(report.moisture_sensitive_refs);
        reflow_sensitive_refs.extend(report.reflow_sensitive_refs);
        tall_component_refs.extend(report.tall_component_refs);
        thermal_validation_refs.extend(report.thermal_validation_refs);
        low_standoff_refs.extend(report.low_standoff_refs);
        press_fit_refs.extend(report.press_fit_refs);
        wire_bond_refs.extend(report.wire_bond_refs);
        merge_groups(&mut assembly_variants, report.assembly_variants);
        merge_groups(&mut bom_sides, report.sides);
        merge_groups(&mut bom_values, report.values);
        merge_groups(&mut bom_packages, report.packages);
        merge_groups(&mut bom_rotations, report.rotations);
        violations.extend(report.violations);
    }

    for artifact in centroid_files {
        release_markers.push((
            "centroid".to_string(),
            artifact_stem(&artifact.path).to_owned(),
        ));
        violations.extend(analyze_text_artifact_path(
            artifact,
            TextArtifactKind::Centroid,
        ));
        let report = analyze_centroid(artifact);
        has_centroid_references |= report.has_reference_column;
        centroid_refs.extend(report.refs);
        merge_groups(&mut centroid_sides, report.sides);
        merge_groups(&mut centroid_values, report.values);
        merge_groups(&mut centroid_packages, report.packages);
        merge_groups(&mut centroid_rotations, report.rotations);
        violations.extend(report.violations);
    }

    for artifact in netlist_files {
        release_markers.push((
            "netlist".to_string(),
            artifact_stem(&artifact.path).to_owned(),
        ));
        violations.extend(analyze_text_artifact_path(
            artifact,
            TextArtifactKind::Netlist,
        ));
        let report = analyze_netlist(artifact);
        has_netlist_references |= report.has_reference_column;
        netlist_refs.extend(report.refs);
        violations.extend(report.violations);
    }

    for artifact in readme_files {
        release_markers.push((
            "README path".to_string(),
            artifact_stem(&artifact.path).to_owned(),
        ));
        release_markers.push(("README content".to_string(), artifact.text.clone()));
        violations.extend(analyze_text_artifact_path(
            artifact,
            TextArtifactKind::Readme,
        ));
        release_notes.push_str(&artifact.text.to_ascii_lowercase());
        release_notes.push('\n');
        violations.extend(analyze_readme(artifact));
    }
    violations.extend(analyze_file_artifacts(
        fab_drawing_files,
        DrawingKind::Fabrication,
    ));
    for artifact in fab_drawing_files {
        release_markers.push((
            "fabrication drawing".to_string(),
            artifact_stem(&artifact.path).to_owned(),
        ));
    }
    violations.extend(analyze_file_artifacts(
        assembly_drawing_files,
        DrawingKind::Assembly,
    ));
    for artifact in assembly_drawing_files {
        release_markers.push((
            "assembly drawing".to_string(),
            artifact_stem(&artifact.path).to_owned(),
        ));
    }
    violations.extend(analyze_file_artifacts(
        rout_drawing_files,
        DrawingKind::Rout,
    ));
    for artifact in rout_drawing_files {
        release_markers.push((
            "rout drawing".to_string(),
            artifact_stem(&artifact.path).to_owned(),
        ));
    }
    violations.extend(analyze_release_marker_consistency(&release_markers));
    let polarized_orientation_groups = polarized_orientation_mismatch_groups(
        &polarized_refs,
        &bom_values,
        &bom_packages,
        &centroid_rotations,
    );
    let release_mentions_fabrication_marking = readme_mentions_fabrication_marking(&release_notes);
    let release_mentions_marking_zone_handoff =
        mentions_fabrication_marking_zone_handoff(&release_notes);
    let release_mentions_review_packet = readme_mentions_engineering_review_packet(&release_notes);

    log::trace!(
        "production artifact readiness: bom_refs={} centroid_refs={} netlist_refs={} polarized_refs={} polarized_orientation_mismatch_groups={} msl_sensitive_refs={} reflow_sensitive_refs={} tall_component_refs={} thermal_validation_refs={} low_standoff_refs={} press_fit_refs={} wire_bond_refs={} through_hole_refs={} inspection_sensitive_refs={} programmable_refs={} marking_request={} marking_zone_handoff={} review_packet_request={} readme_files={} fab_drawings={} assembly_drawings={} rout_drawings={}",
        bom_refs.len(),
        centroid_refs.len(),
        netlist_refs.len(),
        polarized_refs.len(),
        polarized_orientation_groups.len(),
        moisture_sensitive_refs.len(),
        reflow_sensitive_refs.len(),
        tall_component_refs.len(),
        thermal_validation_refs.len(),
        low_standoff_refs.len(),
        press_fit_refs.len(),
        wire_bond_refs.len(),
        through_hole_refs.len(),
        inspection_sensitive_refs.len(),
        programmable_refs.len(),
        release_mentions_fabrication_marking,
        release_mentions_marking_zone_handoff,
        release_mentions_review_packet,
        readme_files.len(),
        fab_drawing_files.len(),
        assembly_drawing_files.len(),
        rout_drawing_files.len()
    );

    if has_bom_references && has_centroid_references {
        for reference in bom_refs.difference(&centroid_refs) {
            violations.push(artifact_violation(
                "bom-centroid-parity",
                Some(format!(
                    "BOM reference {reference} has no matching centroid placement"
                )),
            ));
        }
        for reference in centroid_refs.difference(&bom_refs) {
            if bom_not_populated_refs.contains(reference) {
                continue;
            }
            violations.push(artifact_violation(
                "centroid-bom-parity",
                Some(format!(
                    "centroid reference {reference} has no matching BOM row"
                )),
            ));
        }
    }

    if !bom_not_populated_refs.is_empty() && !centroid_refs.is_empty() {
        for reference in bom_not_populated_refs.intersection(&centroid_refs) {
            violations.push(artifact_violation(
                "bom-centroid-population-parity",
                Some(format!(
                    "BOM marks reference {reference} as DNP/DNI, but the centroid file still places it"
                )),
            ));
        }
    }

    if has_bom_references && has_netlist_references {
        for reference in netlist_refs.difference(&bom_refs) {
            if bom_not_populated_refs.contains(reference) {
                continue;
            }
            violations.push(artifact_violation(
                "netlist-bom-parity",
                Some(format!(
                    "netlist reference {reference} has no matching BOM row"
                )),
            ));
        }
        for reference in bom_refs.difference(&netlist_refs) {
            violations.push(artifact_violation(
                "bom-netlist-parity",
                Some(format!(
                    "BOM reference {reference} has no matching netlist pin record"
                )),
            ));
        }
    }

    if has_centroid_references && has_netlist_references {
        for reference in centroid_refs.difference(&netlist_refs) {
            violations.push(artifact_violation(
                "centroid-netlist-parity",
                Some(format!(
                    "centroid reference {reference} has no matching netlist pin record"
                )),
            ));
        }
    }

    if !bom_sides.is_empty() && !centroid_sides.is_empty() {
        for (reference, bom_side_values) in &bom_sides {
            let Some(centroid_side_values) = centroid_sides.get(reference) else {
                continue;
            };
            if bom_side_values.is_disjoint(centroid_side_values) {
                violations.push(artifact_violation(
                    "bom-centroid-side-parity",
                    Some(format!(
                        "BOM places {reference} on {}, but centroid places it on {}",
                        join_set(bom_side_values),
                        join_set(centroid_side_values)
                    )),
                ));
            }
        }
    }
    compare_reference_metadata(
        &bom_values,
        &centroid_values,
        "bom-centroid-value-parity",
        "value/description",
        &mut violations,
    );
    compare_reference_metadata(
        &bom_packages,
        &centroid_packages,
        "bom-centroid-package-parity",
        "footprint/package",
        &mut violations,
    );
    compare_reference_metadata(
        &bom_rotations,
        &centroid_rotations,
        "bom-centroid-rotation-parity",
        "rotation",
        &mut violations,
    );

    if (centroid_has_bottom_placements(&centroid_sides)
        || centroid_has_bottom_placements(&bom_sides))
        && !readme_mentions_double_sided_assembly(&release_notes)
    {
        violations.push(artifact_violation(
            "double-sided-assembly-handoff",
            Some(
                "BOM or centroid data includes bottom-side placements, but README does not mention double-sided or bottom-side assembly handoff"
                    .to_string(),
            ),
        ));
    }

    if !through_hole_refs.is_empty() && !readme_mentions_selective_or_wave_solder(&release_notes) {
        violations.push(artifact_violation(
            "bom-readme-assembly-process-parity",
            Some(format!(
                "BOM includes likely through-hole or hand-soldered references ({}) but README does not mention selective, wave, or hand-solder process notes",
                join_limited_set(&through_hole_refs, 8)
            )),
        ));
    }

    if !inspection_sensitive_refs.is_empty() && !readme_mentions_inspection_process(&release_notes)
    {
        violations.push(artifact_violation(
            "bom-readme-assembly-process-parity",
            Some(format!(
                "BOM includes likely BGA/CSP/LGA inspection-sensitive references ({}) but README does not mention X-ray, AOI, or inspection handoff",
                join_limited_set(&inspection_sensitive_refs, 8)
            )),
        ));
    }

    if !programmable_refs.is_empty() && !readme_mentions_programming_handoff(&release_notes) {
        violations.push(artifact_violation(
            "bom-readme-assembly-process-parity",
            Some(format!(
                "BOM includes likely programmable references ({}) but README does not mention firmware, programming, or test handoff",
                join_limited_set(&programmable_refs, 8)
            )),
        ));
    }
    if !programmable_refs.is_empty() && readme_mentions_programming_handoff(&release_notes) {
        if !readme_mentions_firmware_revision(&release_notes) {
            violations.push(artifact_violation(
                "bom-readme-programming-traceability",
                Some(format!(
                    "BOM includes likely programmable references ({}) but README programming handoff does not mention firmware revision, image, or checksum traceability",
                    join_limited_set(&programmable_refs, 8)
                )),
            ));
        }
        if !readme_mentions_programming_method(&release_notes) {
            violations.push(artifact_violation(
                "bom-readme-programming-method",
                Some(format!(
                    "BOM includes likely programmable references ({}) but README programming handoff does not mention SWD/JTAG/bootloader/fixture method",
                    join_limited_set(&programmable_refs, 8)
                )),
            ));
        }
        if !readme_mentions_test_acceptance(&release_notes) {
            violations.push(artifact_violation(
                "bom-readme-test-acceptance",
                Some(format!(
                    "BOM includes likely programmable references ({}) but README does not mention functional-test acceptance, pass/fail, or test record criteria",
                    join_limited_set(&programmable_refs, 8)
                )),
            ));
        }
    }

    // IPC-7351B makes package orientation conventions part of the assembly
    // land-pattern handoff, while IPC J-STD-001H ties soldering acceptance to
    // documented production controls. These package-class warnings therefore
    // bridge row-level BOM metadata into the README/drawing release package.
    if !polarized_refs.is_empty() && !readme_mentions_pin1_or_polarity_handoff(&release_notes) {
        violations.push(artifact_violation(
            "bom-readme-polarity-handoff",
            Some(format!(
                "BOM includes likely polarized or pin-1-sensitive references ({}) but README does not mention polarity, pin-1, cathode/anode, or orientation-mark review",
                join_limited_set(&polarized_refs, 8)
            )),
        ));
    }
    if !polarized_refs.is_empty() && assembly_drawing_files.is_empty() {
        violations.push(artifact_violation(
            "bom-assembly-drawing-polarity-parity",
            Some(format!(
                "BOM includes likely polarized or pin-1-sensitive references ({}) but no assembly drawing artifact was provided for visible polarity/pin-1 marks",
                join_limited_set(&polarized_refs, 8)
            )),
        ));
    }
    if !moisture_sensitive_refs.is_empty() && !readme_mentions_moisture_handoff(&release_notes) {
        violations.push(artifact_violation(
            "bom-readme-moisture-handoff",
            Some(format!(
                "BOM includes likely MSL-sensitive package references ({}) but README does not mention MSL, bake, dry-pack, desiccant, humidity-card, or moisture-barrier handling",
                join_limited_set(&moisture_sensitive_refs, 8)
            )),
        ));
    }
    if !reflow_sensitive_refs.is_empty() && !mentions_reflow_profile_handoff(&release_notes) {
        // IPC J-STD-001H treats soldering as a controlled production process,
        // so dense array/fine-pitch rows get a handoff warning when no profile
        // or thermal-recipe language is present.
        violations.push(artifact_violation(
            "bom-readme-reflow-profile-handoff",
            Some(format!(
                "BOM includes likely reflow-profile-sensitive package references ({}) but README does not mention reflow profile, oven recipe, soak/peak/ramp settings, or thermal profiling handoff",
                join_limited_set(&reflow_sensitive_refs, 8)
            )),
        ));
    }
    if !tall_component_refs.is_empty() && !mentions_height_handoff(&release_notes) {
        violations.push(artifact_violation(
            "bom-readme-component-height-handoff",
            Some(format!(
                "BOM includes component heights above 5.0 mm for references ({}) but README does not mention component height, enclosure clearance, mechanical keepout, or mating-height review",
                join_limited_set(&tall_component_refs, 8)
            )),
        ));
    }
    if !tall_component_refs.is_empty() && assembly_drawing_files.is_empty() {
        // IPC-7351B treats package height and courtyard information as part of
        // the assembly land-pattern handoff. A BOM height value catches the
        // procurement fact, but tall connectors, modules, inductors, and
        // batteries still need drawing/review context for keepout and enclosure
        // clearance before release.
        violations.push(artifact_violation(
            "bom-assembly-drawing-height-parity",
            Some(format!(
                "BOM includes component heights above 5.0 mm for references ({}) but no assembly drawing artifact was provided for height/keepout review",
                join_limited_set(&tall_component_refs, 8)
            )),
        ));
    }
    if !thermal_validation_refs.is_empty() && !mentions_thermal_validation_handoff(&release_notes) {
        // QFN thermal behavior depends on board-level parameters such as pad,
        // via, and heat-spreading choices. BOM rows that explicitly name heat
        // sinks, high-power parts, or power modules are therefore promoted
        // into a release-package warning when no thermal validation, derating,
        // temperature-rise, airflow, or thermal-interface handoff is present.
        violations.push(artifact_violation(
            "bom-readme-thermal-validation-handoff",
            Some(format!(
                "BOM includes likely heat-dissipating references ({}) but README does not mention thermal validation, temperature rise, derating, heatsink/TIM, airflow, thermal vias, or heat-spreader review",
                join_limited_set(&thermal_validation_refs, 8)
            )),
        ));
    }
    if !thermal_validation_refs.is_empty() && assembly_drawing_files.is_empty() {
        violations.push(artifact_violation(
            "bom-assembly-drawing-thermal-parity",
            Some(format!(
                "BOM includes likely heat-dissipating references ({}) but no assembly drawing artifact was provided for heatsink, airflow, keepout, or thermal-interface review",
                join_limited_set(&thermal_validation_refs, 8)
            )),
        ));
    }
    if !low_standoff_refs.is_empty() && !mentions_low_standoff_cleanliness_handoff(&release_notes) {
        // IPC J-STD-001H treats cleanliness and residue control as production
        // process evidence, and IPC-7351B makes low-standoff package geometry a
        // package/land-pattern assembly concern. Chen and Lee (2015) show why
        // no-clean flux that is not fully dried under low-standoff component
        // terminations can become a corrosion/reliability risk, so dense
        // no-lead and array packages are promoted into an explicit cleanliness
        // handoff warning.
        violations.push(artifact_violation(
            "bom-readme-low-standoff-cleanliness-handoff",
            Some(format!(
                "BOM includes likely low-standoff package references ({}) but README does not mention no-clean flux, cleanliness, wash process, flux residue, or ionic-contamination controls",
                join_limited_set(&low_standoff_refs, 8)
            )),
        ));
    }
    if !press_fit_refs.is_empty() && !mentions_press_fit_handoff(&release_notes) {
        // IPC-9797 frames compliant press-fit pins around qualification,
        // process control, finished-hole dimensions, insertion/push-out force,
        // and acceptance evidence. Becerra, Willie, and Kurwa's IPC APEX EXPO
        // process paper likewise calls out placement, insertion, inspection,
        // repair, and critical process-control parameters. That makes a plain
        // BOM row too weak for release: the sidecar package should carry the
        // press-fit process handoff explicitly.
        violations.push(artifact_violation(
            "bom-readme-press-fit-handoff",
            Some(format!(
                "BOM includes likely press-fit/compliant-pin references ({}) but README does not mention press-fit process, compliant-pin handling, insertion force, finished-hole tolerance, or press tooling",
                join_limited_set(&press_fit_refs, 8)
            )),
        ));
    }
    if !press_fit_refs.is_empty() && fab_drawing_files.is_empty() {
        violations.push(artifact_violation(
            "bom-fab-drawing-press-fit-parity",
            Some(format!(
                "BOM includes likely press-fit/compliant-pin references ({}) but no fabrication drawing artifact was provided for finished-hole and plating tolerance review",
                join_limited_set(&press_fit_refs, 8)
            )),
        ));
    }
    if !press_fit_refs.is_empty() && assembly_drawing_files.is_empty() {
        violations.push(artifact_violation(
            "bom-assembly-drawing-press-fit-parity",
            Some(format!(
                "BOM includes likely press-fit/compliant-pin references ({}) but no assembly drawing artifact was provided for insertion tooling and support-fixture review",
                join_limited_set(&press_fit_refs, 8)
            )),
        ));
    }
    if !wire_bond_refs.is_empty() && !mentions_wire_bond_handoff(&release_notes) {
        // IPC-4556 treats ENEPIG as a surface finish for solderability and
        // wire-bonding use cases. Oezkoek, McGurran, Metzger, and Roberts show
        // that ENEPIG/ENEP layer choices, gold thickness, and palladium
        // properties materially affect gold and copper wire-bond process
        // windows. A BOM row that implies bare-die or chip-on-board assembly
        // therefore needs release-package language for finish, bond map, loop,
        // and pull-test handoff rather than relying on part metadata alone.
        violations.push(artifact_violation(
            "bom-readme-wire-bond-handoff",
            Some(format!(
                "BOM includes likely wire-bond or chip-on-board references ({}) but README does not mention wire bonding, bond pads, die attach, ENEPIG/soft-gold finish, bond map, loop height, or pull-test handoff",
                join_limited_set(&wire_bond_refs, 8)
            )),
        ));
    }
    if !wire_bond_refs.is_empty() && fab_drawing_files.is_empty() {
        violations.push(artifact_violation(
            "bom-fab-drawing-wire-bond-parity",
            Some(format!(
                "BOM includes likely wire-bond or chip-on-board references ({}) but no fabrication drawing artifact was provided for bondable finish and pad-plating review",
                join_limited_set(&wire_bond_refs, 8)
            )),
        ));
    }
    if !wire_bond_refs.is_empty() && assembly_drawing_files.is_empty() {
        violations.push(artifact_violation(
            "bom-assembly-drawing-wire-bond-parity",
            Some(format!(
                "BOM includes likely wire-bond or chip-on-board references ({}) but no assembly drawing artifact was provided for die attach, bond map, loop-height, and pull-test review",
                join_limited_set(&wire_bond_refs, 8)
            )),
        ));
    }
    for (signature, rotations) in polarized_orientation_groups {
        // IPC-7351B's orientation conventions are especially important for
        // polarized same-package arrays: a 180-degree centroid mismatch may be
        // intentional, but it is usually a pin-1/cathode/anode review item
        // before the assembly package is released.
        violations.push(artifact_violation(
            "bom-centroid-polarized-orientation-parity",
            Some(format!(
                "BOM/centroid data places likely polarized same-package group {signature} at multiple centroid rotations ({}); review pin-1/polarity orientation consistency",
                describe_rotation_groups(&rotations)
            )),
        ));
    }

    if assembly_variants.len() > 1 && !readme_mentions_assembly_variants(&release_notes) {
        violations.push(artifact_violation(
            "bom-readme-variant-parity",
            Some(format!(
                "BOM includes multiple assembly/build variants ({}) but README does not describe variant handling",
                describe_marker_map(&assembly_variants)
            )),
        ));
    }

    if !release_notes.trim().is_empty() {
        if readme_denies_panelization(&release_notes) && !rout_drawing_files.is_empty() {
            violations.push(artifact_violation(
                "readme-rout-drawing-parity",
                Some(
                    "README says the job is not panelized, but rout/panel drawing artifacts were provided"
                        .to_string(),
                ),
            ));
        }
        if readme_requests_panelization(&release_notes) && rout_drawing_files.is_empty() {
            violations.push(artifact_violation(
                "readme-rout-drawing-parity",
                Some(
                    "README requests panelization, tab route, or V-score handling, but no rout/panel drawing artifact was provided"
                        .to_string(),
                ),
            ));
        }
        if readme_requests_controlled_impedance(&release_notes) && fab_drawing_files.is_empty() {
            violations.push(artifact_violation(
                "readme-fab-drawing-parity",
                Some(
                    "README requests controlled impedance, but no fabrication drawing artifact was provided for stackup/coupon notes"
                        .to_string(),
                ),
            ));
        }
        if readme_requests_edge_or_castellation_process(&release_notes)
            && fab_drawing_files.is_empty()
        {
            violations.push(artifact_violation(
                "readme-fab-drawing-parity",
                Some(
                    "README requests edge plating or castellations, but no fabrication drawing artifact was provided for edge-finish notes"
                        .to_string(),
                ),
            ));
        }
        if release_mentions_fabrication_marking && fab_drawing_files.is_empty() {
            violations.push(artifact_violation(
                "readme-fab-drawing-parity",
                Some(
                    "README mentions fabrication markings, labels, date codes, UL marks, or serialization, but no fabrication drawing artifact was provided for allowed marking zones"
                        .to_string(),
                ),
            ));
        }
        if release_mentions_fabrication_marking && !release_mentions_marking_zone_handoff {
            // IPC-2221B and IPC-6012D treat board markings as fabrication
            // information that must remain legible and compatible with board
            // material, solder mask, copper, and customer traceability needs.
            // Date codes, UL marks, revision labels, and serialized barcodes
            // therefore need explicit location/allowed-zone handoff instead of
            // free text that merely asks the fabricator to add a mark.
            violations.push(artifact_violation(
                "readme-fabrication-marking-zone-handoff",
                Some(
                    "README mentions fabrication markings, labels, date codes, UL marks, or serialization but does not identify an allowed marking zone, label location, silkscreen/legend location, or fab drawing marking callout"
                        .to_string(),
                ),
            ));
        }
        if readme_mentions_serialization(&release_notes)
            && !readme_mentions_serialization_handoff(&release_notes)
        {
            violations.push(artifact_violation(
                "readme-serialization-handoff",
                Some(
                    "README mentions serialization or barcodes but not serial format, label location, range, or traceability handoff"
                        .to_string(),
                ),
            ));
        }
        if readme_mentions_packaging(&release_notes)
            && !readme_mentions_packaging_handoff(&release_notes)
        {
            violations.push(artifact_violation(
                "readme-packaging-handoff",
                Some(
                    "README mentions packaging or shipping but not ESD, moisture, labeling, lot, or tray/reel handling notes"
                        .to_string(),
                ),
            ));
        }
        if readme_mentions_double_sided_assembly(&release_notes)
            && !centroid_has_bottom_placements(&centroid_sides)
            && !centroid_has_bottom_placements(&bom_sides)
        {
            violations.push(artifact_violation(
                "double-sided-assembly-handoff",
                Some(
                    "README mentions double-sided or bottom-side assembly, but centroid data has no bottom-side placements"
                        .to_string(),
                ),
            ));
        }
        if readme_mentions_double_sided_assembly(&release_notes)
            && assembly_drawing_files.is_empty()
        {
            violations.push(artifact_violation(
                "readme-assembly-drawing-parity",
                Some(
                    "README mentions double-sided or bottom-side assembly, but no assembly drawing artifact was provided"
                        .to_string(),
                ),
            ));
        }
        if (readme_mentions_selective_or_wave_solder(&release_notes)
            || readme_mentions_conformal_coating(&release_notes))
            && assembly_drawing_files.is_empty()
        {
            violations.push(artifact_violation(
                "readme-assembly-drawing-parity",
                Some(
                    "README mentions special assembly process notes, but no assembly drawing artifact was provided"
                        .to_string(),
                ),
            ));
        }
    }

    violations
}

/// A diagnostic role is present when at least one supported heading resolves to a column.
struct RequiredTextColumn {
    /// Missing-column description for the reviewer.
    label: &'static str,
    /// Accepted headings in lookup priority order.
    candidates: &'static [&'static str],
}

/// Use a dedicated part identifier before a generic value, whatever the file order.
/// The manufacturer name alone is shared across distinct parts.
const BOM_PART_COLUMNS: &[&str] = &[
    "mpn",
    "manufacturerpartnumber",
    "manufacturerpart",
    "partnumber",
    "partno",
    "part",
    "value",
];

/// Prefer explicit designators over component aliases for placement identity.
const CENTROID_REFERENCE_COLUMNS: &[&str] = &[
    "ref",
    "reference",
    "designator",
    "refdes",
    "component",
    "component designator",
];
/// Accepted horizontal axis headings, with the bare axis preferred to position aliases.
const CENTROID_X_COLUMNS: &[&str] = &[
    "x",
    "posx",
    "pos x",
    "mid x",
    "midx",
    "centerx",
    "center x",
    "center-x",
    "x position",
    "xposition",
    "xpos",
    "locationx",
    "location x",
];
/// Vertical axis aliases for the same coordinate convention as X.
const CENTROID_Y_COLUMNS: &[&str] = &[
    "y",
    "posy",
    "pos y",
    "mid y",
    "midy",
    "centery",
    "center y",
    "center-y",
    "y position",
    "yposition",
    "ypos",
    "locationy",
    "location y",
];
/// Priority order for degree-valued rotation columns in placement and parts tables.
const CENTROID_ROTATION_COLUMNS: &[&str] = &[
    "rotation",
    "rot",
    "angle",
    "orientation",
    "rotation degrees",
    "rotationdeg",
];
/// Alternate headings for the board face carrying a placement.
const CENTROID_SIDE_COLUMNS: &[&str] = &[
    "side",
    "layer",
    "mountside",
    "mount side",
    "board side",
    "tb",
    "topbottom",
    "top bottom",
];

impl TextArtifactParserKind {
    /// Human-readable table name for the diagnostic text.
    pub(crate) fn label(self) -> &'static str {
        match self {
            TextArtifactParserKind::Bom => "BOM",
            TextArtifactParserKind::Centroid => "centroid",
            TextArtifactParserKind::Netlist => "netlist",
        }
    }

    /// Namespace shared by numeric and structural warnings for this table kind.
    pub(crate) fn code_prefix(self) -> &'static str {
        match self {
            TextArtifactParserKind::Bom => "artifact-table::bom",
            TextArtifactParserKind::Centroid => "artifact-table::centroid",
            TextArtifactParserKind::Netlist => "artifact-table::netlist",
        }
    }

    /// Minimum structural checks for each parser. Procurement requirements belong to the package
    /// review.
    fn required_columns(self) -> &'static [RequiredTextColumn] {
        match self {
            TextArtifactParserKind::Bom => &[
                RequiredTextColumn {
                    label: "reference/designator",
                    candidates: &["ref", "reference", "designator"],
                },
                RequiredTextColumn {
                    label: "part/value",
                    candidates: BOM_PART_COLUMNS,
                },
            ],
            TextArtifactParserKind::Centroid => &[
                RequiredTextColumn {
                    label: "reference/designator",
                    candidates: CENTROID_REFERENCE_COLUMNS,
                },
                RequiredTextColumn {
                    label: "x coordinate",
                    candidates: CENTROID_X_COLUMNS,
                },
                RequiredTextColumn {
                    label: "y coordinate",
                    candidates: CENTROID_Y_COLUMNS,
                },
                RequiredTextColumn {
                    label: "rotation",
                    candidates: CENTROID_ROTATION_COLUMNS,
                },
                RequiredTextColumn {
                    label: "side/layer",
                    candidates: CENTROID_SIDE_COLUMNS,
                },
            ],
            TextArtifactParserKind::Netlist => &[
                RequiredTextColumn {
                    label: "net",
                    candidates: &["net", "netname", "signal"],
                },
                RequiredTextColumn {
                    label: "reference/designator",
                    candidates: &["ref", "reference", "designator", "component"],
                },
                RequiredTextColumn {
                    label: "pin/pad",
                    candidates: &["pin", "pad", "terminal"],
                },
            ],
        }
    }
}

/// Attach the source label and optional physical row to a warning in the selected namespace.
fn text_artifact_diagnostic(
    artifact: &TextArtifact,
    line: Option<usize>,
    kind: TextArtifactParserKind,
    suffix: &str,
    message: String,
) -> Diagnostic {
    Diagnostic {
        source: artifact.path.clone(),
        line,
        severity: Severity::Warning,
        code: format!("{}::{suffix}", kind.code_prefix()),
        message,
    }
}

/// Validate nonempty X, Y and angle cells in column order. Keep syntax failures separate from
/// exact expansion limits.
fn centroid_numeric_diagnostics(
    artifact: &TextArtifact,
    table: &super::artifact_table::Table,
    kind: TextArtifactParserKind,
) -> Vec<Diagnostic> {
    let mut diagnostics = Vec::new();
    for (label, column, unit) in [
        (
            "x coordinate",
            find_column(&table.headers, CENTROID_X_COLUMNS),
            NumericUnit::Millimeters,
        ),
        (
            "y coordinate",
            find_column(&table.headers, CENTROID_Y_COLUMNS),
            NumericUnit::Millimeters,
        ),
        (
            "rotation",
            find_column(&table.headers, CENTROID_ROTATION_COLUMNS),
            NumericUnit::Degrees,
        ),
    ] {
        let Some(column) = column else {
            continue;
        };
        for (line, row) in &table.rows {
            let value = cell(row, column).trim();
            if value.is_empty() {
                continue;
            }
            if let Err(problem) = ArtifactNumber::parse(value, unit) {
                let unavailable = problem == Problem::Exhausted;
                diagnostics.push(text_artifact_diagnostic(
                    artifact,
                    Some(*line),
                    kind,
                    if unavailable {
                        "number-unavailable"
                    } else {
                        "invalid-number"
                    },
                    format!(
                        "{} sidecar row has {} {label} value {value:?}: {problem:?}",
                        kind.label(),
                        if unavailable {
                            "unavailable exact"
                        } else {
                            "non-numeric"
                        }
                    ),
                ));
            }
        }
    }
    diagnostics
}

/// Evidence collected from one table before combining the package. Unused roles stay empty.
#[derive(Default)]
struct ArtifactAnalysis {
    /// A recognized reference header makes even an empty table comparable.
    has_reference_column: bool,
    /// Populated BOM designators or non-placeholder references seen in a placement or net table.
    refs: BTreeSet<String>,
    /// Unfitted designators retained for placement and connectivity checks.
    not_populated_refs: BTreeSet<String>,
    /// Recognized top and bottom assignments grouped by reference.
    sides: BTreeMap<String, BTreeSet<String>>,
    /// Released values or descriptions for cross-table comparison.
    values: BTreeMap<String, BTreeSet<String>>,
    /// Released footprint or package keys for each designator.
    packages: BTreeMap<String, BTreeSet<String>>,
    /// Exact angles in degrees modulo a full turn, excluding rejected cells.
    rotations: BTreeMap<String, BTreeSet<ArtifactNumber>>,
    /// Candidates for selective, wave or manual solder instructions.
    through_hole_refs: BTreeSet<String>,
    /// Package names suggesting the need for an inspection handoff.
    inspection_sensitive_refs: BTreeSet<String>,
    /// Parts suggesting firmware, fixture or test acceptance checks.
    programmable_refs: BTreeSet<String>,
    /// References requiring orientation and polarity review.
    polarized_refs: BTreeSet<String>,
    /// Parts whose package text suggests moisture handling requirements.
    moisture_sensitive_refs: BTreeSet<String>,
    /// Candidates for thermal profiling or oven settings.
    reflow_sensitive_refs: BTreeSet<String>,
    /// Height-sensitive parts proved strictly above the handoff threshold.
    tall_component_refs: BTreeSet<String>,
    /// Parts suggesting cooling or thermal derating instructions.
    thermal_validation_refs: BTreeSet<String>,
    /// Parts for which residual flux and cleanliness warrant review.
    low_standoff_refs: BTreeSet<String>,
    /// Candidates for insertion and finished-hole drawing checks.
    press_fit_refs: BTreeSet<String>,
    /// Parts suggesting die attach, bonding process and finish checks.
    wire_bond_refs: BTreeSet<String>,
    /// Populated references grouped by declared build option.
    assembly_variants: BTreeMap<String, BTreeSet<String>>,
    /// Source-local warnings to append before package comparisons.
    violations: Vec<Violation>,
}

/// Apply the same quote trimming and ASCII case convention to references in every file.
fn normalize_reference(reference: &str) -> String {
    normalize_bom_key(reference)
}

/// Remove surrounding whitespace and edge quotes, then fold ASCII letters to uppercase for
/// comparison.
fn normalize_bom_key(value: &str) -> String {
    value
        .trim()
        .trim_matches('"')
        .trim_matches('\'')
        .to_ascii_uppercase()
}

/// Return a comparison key only for a value other than a recognized placeholder.
fn released_bom_key(value: &str) -> Option<String> {
    (!is_unreleased_cell(value)).then(|| normalize_bom_key(value))
}

/// Treat blank cells and common unresolved purchasing terms as missing evidence.
fn is_unreleased_cell(value: &str) -> bool {
    let normalized = value
        .trim()
        .trim_matches('"')
        .trim_matches('\'')
        .to_ascii_lowercase();
    normalized.is_empty()
        || matches!(
            normalized.as_str(),
            "tbd"
                | "todo"
                | "unknown"
                | "unk"
                | "n/a"
                | "na"
                | "none"
                | "-"
                | "--"
                | "?"
                | "pending"
                | "placeholder"
                | "select"
                | "choose"
        )
}

/// Check for an alphabetic prefix and a machine-sized unsigned decimal suffix.
fn is_reference_designator(reference: &str) -> bool {
    split_reference_designator(reference).is_some()
}

/// Split at the first ASCII digit. Reject punctuation, missing parts and overflow without
/// altering the original label.
fn split_reference_designator(reference: &str) -> Option<(&str, usize)> {
    let split_at = reference
        .char_indices()
        .find_map(|(index, ch)| ch.is_ascii_digit().then_some(index))?;
    let (prefix, suffix) = reference.split_at(split_at);
    if prefix.is_empty()
        || !prefix.chars().all(|ch| ch.is_ascii_alphabetic())
        || suffix.is_empty()
        || !suffix.chars().all(|ch| ch.is_ascii_digit())
    {
        return None;
    }
    Some((prefix, suffix.parse().ok()?))
}

/// The only explicit unit suffix admitted on this field. Bare values
/// remain in the file's coordinate convention or in degrees for rotations.
#[derive(Clone, Copy)]
enum NumericUnit {
    /// A placement axis or component height permits one `mm` suffix.
    Millimeters,
    /// BOM and placement angles permit one `deg` suffix.
    Degrees,
}

impl NumericUnit {
    /// Strip at most one matching suffix. Wrong or repeated units remain
    /// in the number so the exact parser can reject the entire cell.
    fn number(self, text: &str) -> &str {
        let text = text.trim();
        let suffix = match self {
            Self::Millimeters => "mm",
            Self::Degrees => "deg",
        };
        if let Some((base, unit)) = text.split_at_checked(text.len().saturating_sub(suffix.len()))
            && unit.eq_ignore_ascii_case(suffix)
        {
            base.trim_end()
        } else {
            text
        }
    }
}

/// Exact identity at the structured-text boundary. Presentation is never a key.
///
/// Source numbers are rational; exponent expansion beyond Rational's resource
/// budget is reported as unavailable instead of approximating or dropping it.
#[derive(Clone, Debug, Eq, PartialEq)]
struct ArtifactNumber(
    /// Exact finite cell value, reduced modulo a turn only for rotation keys.
    Rational,
);

impl ArtifactNumber {
    /// Read one exact rational after checking the optional suffix for the expected field.
    fn parse(value: &str, unit: NumericUnit) -> Result<Self, Problem> {
        unit.number(value).parse().map(Self)
    }

    /// Return the Euclidean remainder in [0, 360) degrees, including for negative input.
    fn rotation(self) -> Self {
        let turn = Rational::new(360);
        // The divisor is exactly nonzero. fract preserves the sign, so add a
        // full turn for a negative remainder to obtain Euclidean normalization.
        let remainder = (&self.0 / &turn).fract() * &turn;
        Self(if remainder.is_negative() {
            remainder + turn
        } else {
            remainder
        })
    }
}

impl Ord for ArtifactNumber {
    /// Compare exact rational values so nearby positions and angles remain distinct.
    fn cmp(&self, other: &Self) -> Ordering {
        self.0
            .partial_cmp(&other.0)
            .expect("finite rationals are totally ordered")
    }
}

impl PartialOrd for ArtifactNumber {
    /// Every stored value is finite and has the same order used by the placement maps.
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl fmt::Display for ArtifactNumber {
    /// Show the exact fraction when a rounded decimal would hide the difference between keys.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // Exact fractions keep distinct values legible even when a decimal
        // presentation would round them to the same text.
        fmt::Display::fmt(&self.0, f)
    }
}

/// Distinguish a materialization limit from a rejected numeric spelling in a readiness
/// warning.
fn numeric_failure_kind(problem: Problem) -> &'static str {
    if problem == Problem::Exhausted {
        "unavailable exact"
    } else {
        "invalid"
    }
}

/// Parse a BOM angle before reducing it to the same representative as a placement angle.
fn normalized_rotation(value: &str) -> Result<ArtifactNumber, Problem> {
    ArtifactNumber::parse(value, NumericUnit::Degrees).map(ArtifactNumber::rotation)
}

/// Union each sorted set under its existing key so later files cannot overwrite earlier
/// alternatives.
fn merge_groups<T: Ord>(
    target: &mut BTreeMap<String, BTreeSet<T>>,
    source: BTreeMap<String, BTreeSet<T>>,
) {
    for (key, values) in source {
        target.entry(key).or_default().extend(values);
    }
}

/// Report disjoint nonempty evidence for a shared reference. An overlapping set need not
/// establish agreement of every row.
fn compare_reference_metadata<T: Ord + fmt::Display>(
    bom_metadata: &BTreeMap<String, BTreeSet<T>>,
    centroid_metadata: &BTreeMap<String, BTreeSet<T>>,
    slug: &str,
    label: &str,
    violations: &mut Vec<Violation>,
) {
    if bom_metadata.is_empty() || centroid_metadata.is_empty() {
        return;
    }

    for (reference, bom_values) in bom_metadata {
        let Some(centroid_values) = centroid_metadata.get(reference) else {
            continue;
        };
        if bom_values.is_disjoint(centroid_values) {
            violations.push(artifact_violation(
                slug,
                Some(format!(
                    "BOM {label} for {reference} is {}, but centroid {label} is {}",
                    join_set(bom_values),
                    join_set(centroid_values)
                )),
            ));
        }
    }
}

/// Keep polarized part groups with more than one exact angle across references. Skip
/// references without a unique angle.
fn polarized_orientation_mismatch_groups(
    polarized_refs: &BTreeSet<String>,
    bom_values: &BTreeMap<String, BTreeSet<String>>,
    bom_packages: &BTreeMap<String, BTreeSet<String>>,
    centroid_rotations: &BTreeMap<String, BTreeSet<ArtifactNumber>>,
) -> BTreeMap<String, BTreeMap<ArtifactNumber, BTreeSet<String>>> {
    let mut groups = BTreeMap::<String, BTreeMap<ArtifactNumber, BTreeSet<String>>>::new();

    for reference in polarized_refs {
        let Some(signature) = reference_package_signature(reference, bom_values, bom_packages)
        else {
            continue;
        };
        let Some(rotation) = single_metadata_value(centroid_rotations.get(reference)) else {
            continue;
        };
        groups
            .entry(signature)
            .or_default()
            .entry(rotation)
            .or_default()
            .insert(reference.clone());
    }

    groups.retain(|_, rotations| rotations.len() > 1);
    groups
}

/// Group by unambiguous value and footprint information, using either field alone when the
/// other is unavailable.
fn reference_package_signature(
    reference: &str,
    bom_values: &BTreeMap<String, BTreeSet<String>>,
    bom_packages: &BTreeMap<String, BTreeSet<String>>,
) -> Option<String> {
    let value = single_metadata_value(bom_values.get(reference));
    let package = single_metadata_value(bom_packages.get(reference));
    match (value, package) {
        (Some(value), Some(package)) => Some(format!("value={value} package={package}")),
        (Some(value), None) => Some(format!("value={value}")),
        (None, Some(package)) => Some(format!("package={package}")),
        (None, None) => None,
    }
}

/// Clone the only entry when the set identifies one choice. Absent and conflicting evidence
/// both yield None.
fn single_metadata_value<T: Clone>(values: Option<&BTreeSet<T>>) -> Option<T> {
    let mut iter = values?.iter();
    let first = iter.next()?;
    iter.next().is_none().then(|| first.clone())
}

/// List exact angles in increasing order with at most six named references per angle.
#[expect(
    clippy::mutable_key_type,
    reason = "Rational caches preserve the exact value and ordering"
)]
fn describe_rotation_groups(rotations: &BTreeMap<ArtifactNumber, BTreeSet<String>>) -> String {
    rotations
        .iter()
        .map(|(rotation, references)| format!("{rotation}: {}", join_limited_set(references, 6)))
        .collect::<Vec<_>>()
        .join("; ")
}

/// Format distinct alternatives in key order for deterministic diagnostics.
fn join_set<T: fmt::Display>(values: &BTreeSet<T>) -> String {
    values
        .iter()
        .map(ToString::to_string)
        .collect::<Vec<_>>()
        .join(", ")
}

/// Show the first sorted references and report the number omitted beyond the display limit.
fn join_limited_set(values: &BTreeSet<String>, limit: usize) -> String {
    let mut joined = values.iter().take(limit).cloned().collect::<Vec<_>>();
    if values.len() > limit {
        joined.push(format!("and {} more", values.len() - limit));
    }
    joined.join(", ")
}

/// Check whether any retained side alternative names the bottom face.
fn centroid_has_bottom_placements(sides: &BTreeMap<String, BTreeSet<String>>) -> bool {
    sides
        .values()
        .any(|reference_sides| reference_sides.contains("bottom"))
}

/// Emit a warning identified by a source path or package comparison role, without geometry or
/// measurement claims.
fn artifact_violation(layer: &str, message: Option<String>) -> Violation {
    Violation::new(
        "production-artifact-readiness",
        Severity::Warning,
        vec![layer.to_string()],
        None,
        Vec::new(),
        Vec::new(),
        message,
    )
}
