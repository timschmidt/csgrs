//! Package-level readiness checks over the discovered input manifest.
//!
//! Geometry checks can prove local design-rule problems, but pre-production
//! review also needs the uploaded file set to be coherent. This module catches
//! missing or duplicated manufacturing deliverables using conservative filename
//! role inference and Gerber X2 metadata. The goal is to catch file-set
//! mismatches independently of geometry and electrical results.
//!
//! Names and supplied metadata are review hints. Input counts need not
//! correspond to distinct paths. Read parser diagnostics alongside these
//! findings, since the first supplied X2 value can carry a syntax warning.
//! This pass reads no files and makes no geometric decisions.

use super::artifact_stem;
use crate::date::{current_day_number, parse_compact_day};
use crate::gerber_metadata::{
    file_function_role_fields, normalized_token, valid_creation_date_value,
};
use crate::report::{Severity, Violation};

/// Fallback age limit for both filename tags and Gerber creation dates, in whole days.
const DEFAULT_GENERATED_DATE_STALE_DAYS: i64 = 90;

#[derive(Clone, Debug)]
/// Artwork identity and parsed declarations used for package review.
/// Recognized X2 functions take precedence over role hints in the
/// filename and layer label. Keep paths intact for attribution.
pub struct ManifestGerberLayer {
    /// Human-readable layer name from the geometry parser.
    pub name: String,
    /// Source filename or path for manifest diagnostics.
    pub source_path: String,
    /// Optional Gerber X2 `.Part` attribute, for example `Single`, `Array`,
    /// `FabricationPanel`, `Coupon`, or `Other,<field>`.
    pub part: Option<String>,
    /// Optional Gerber X2 `.FileFunction` attribute, for example
    /// `Copper,L1,Top`.
    pub file_function: Option<String>,
    /// Optional Gerber X2 `.FilePolarity` attribute, for example `Positive` or
    /// `Negative`.
    pub file_polarity: Option<String>,
    /// Optional Gerber X2 `.SameCoordinates` identifier. An empty string means
    /// the attribute was present without an identifier.
    pub same_coordinates: Option<String>,
    /// Optional Gerber X2 `.CreationDate` value.
    pub creation_date: Option<String>,
    /// Optional Gerber X2 `.GenerationSoftware` value.
    pub generation_software: Option<String>,
    /// Optional Gerber X2 `.ProjectId` value.
    pub project_id: Option<String>,
    /// Optional Gerber X2 `.MD5` checksum declaration. This check only
    /// compares presence across layers and does not verify the digest.
    pub md5: Option<String>,
    /// Optional Gerber `%MO...*%` image units, normalized for report output.
    pub units: Option<String>,
    /// Optional Gerber `%FS...*%` coordinate format, normalized for report output.
    pub coordinate_format: Option<String>,
}

#[derive(Clone, Debug, Default)]
/// Evidence for [`file_manifest_readiness`]. Supply file counts along with
/// their paths. Counts drive presence and duplicate checks independently
/// of the filename heuristics. The default requests every deliverable.
pub struct ManifestInput {
    /// One entry per Gerber input. Recognized roles determine the artwork counts.
    pub gerber_layers: Vec<ManifestGerberLayer>,
    /// Additional board and sidecar paths for naming, revision and date checks.
    pub artifact_paths: Vec<String>,
    /// Number of files supplied for bill of materials.
    pub bom_file_count: usize,
    /// Number of files supplied for component placements.
    pub centroid_file_count: usize,
    /// Number of files supplied for netlist.
    pub netlist_file_count: usize,
    /// Number of files supplied for fabrication drawings.
    pub fab_drawing_file_count: usize,
    /// Number of files supplied for assembly drawings.
    pub assembly_drawing_file_count: usize,
    /// Number of files supplied for release notes.
    pub readme_file_count: usize,
    /// Number of files supplied for routing drawings.
    pub rout_drawing_file_count: usize,
    /// Which absent sidecars to flag. File counts are supplied separately.
    pub required_artifacts: ManifestRequirements,
    /// Which absent layers to flag in addition to the unconditional copper check.
    pub required_layers: ManifestLayerRequirements,
    /// Optional expected number of Gerber copper layers from the release declaration.
    pub declared_copper_layer_count: Option<usize>,
    /// Warn about filename and X2 dates older than this many days. Absent, zero
    /// or out-of-range values for `i64` select 90 days.
    pub generated_date_stale_days: Option<usize>,
    /// Optional copper count from the board, compared independently with the Gerbers.
    pub kicad_copper_layer_count: Option<usize>,
    /// A board outline is available even if Gerber role detection finds no profile.
    pub has_board_outline: bool,
    /// The package provides a drill source, such as Excellon or KiCad holes.
    pub has_drill_data: bool,
}

#[derive(Clone, Debug, Eq, PartialEq)]
/// Resolved sidecar policy, normally copied from [`crate::package_policy::ArtifactRequirements`].
/// Each flag gates the missing-file warning. Duplicate files still trigger review.
pub struct ManifestRequirements {
    /// Warn when no file is supplied for bill of materials.
    pub bom: bool,
    /// Warn when no file is supplied for component placements.
    pub centroid: bool,
    /// Warn when no file is supplied for netlist.
    pub netlist: bool,
    /// Warn when no file is supplied for fabrication drawings.
    pub fab_drawing: bool,
    /// Warn when no file is supplied for assembly drawings.
    pub assembly_drawing: bool,
    /// Warn when no file is supplied for release notes.
    pub readme: bool,
    /// Warn when no file is supplied for routing drawings.
    pub rout_drawing: bool,
}

#[derive(Clone, Debug, Eq, PartialEq)]
/// Layer policy supplied by [`crate::package_policy::LayerRequirements`].
/// A missing companion warning requires recognized copper on that side.
/// Orphan and duplicate checks still run when the corresponding flags are off.
pub struct ManifestLayerRequirements {
    /// Warn when neither Gerber nor board data supplies an outline.
    pub board_outline: bool,
    /// Warn when the package supplies no drill data.
    pub drill_data: bool,
    /// Warn when top copper lacks matching solder mask openings.
    pub top_mask: bool,
    /// Warn when bottom copper lacks matching solder mask openings.
    pub bottom_mask: bool,
    /// Warn when top copper lacks matching paste artwork.
    pub top_paste: bool,
    /// Warn when bottom copper lacks matching paste artwork.
    pub bottom_paste: bool,
    /// Warn when top copper lacks matching silkscreen artwork.
    pub top_silkscreen: bool,
    /// Warn when bottom copper lacks matching silkscreen artwork.
    pub bottom_silkscreen: bool,
}

impl Default for ManifestLayerRequirements {
    /// Enable all layer requirements for a full production handoff.
    fn default() -> Self {
        Self {
            board_outline: true,
            drill_data: true,
            top_mask: true,
            bottom_mask: true,
            top_paste: true,
            bottom_paste: true,
            top_silkscreen: true,
            bottom_silkscreen: true,
        }
    }
}

impl Default for ManifestRequirements {
    /// Enable all sidecar requirements for a full production handoff.
    fn default() -> Self {
        Self {
            bom: true,
            centroid: true,
            netlist: true,
            fab_drawing: true,
            assembly_drawing: true,
            readme: true,
            rout_drawing: true,
        }
    }
}

/// Role used to count manufacturing layers and identify missing partners.
/// Manifest review and selection of executable checks have distinct rules.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
enum GerberRole {
    /// Front conductor layer.
    TopCopper,
    /// Back conductor layer.
    BottomCopper,
    /// Conductor without a recognized outer side.
    InnerCopper,
    /// Front solder-mask openings.
    TopMask,
    /// Back solder-mask openings.
    BottomMask,
    /// Front stencil artwork.
    TopPaste,
    /// Back stencil artwork.
    BottomPaste,
    /// Front printed legend.
    TopSilk,
    /// Back printed legend.
    BottomSilk,
    /// Profile or mechanical routing candidate.
    Outline,
    /// No recognized role from either metadata or names.
    Other,
}

/// Compare the supplied package inventory, names and parsed metadata with
/// the requested deliverables. Missing copper is an error even when all
/// optional requirements are disabled. Other findings are warnings.
/// Filename checks use the final component with either path separator.
/// Compare filename and X2 days independently against one UTC run day.
/// Without that day, consistency checks still run but age checks do not.
/// An empty finding list does not verify the contents or geometry of the files.
pub fn file_manifest_readiness(input: &ManifestInput) -> Vec<Violation> {
    let classified = input
        .gerber_layers
        .iter()
        .map(|layer| (layer, classify_gerber_role(layer)))
        .collect::<Vec<_>>();

    let top_copper = role_count(&classified, GerberRole::TopCopper);
    let bottom_copper = role_count(&classified, GerberRole::BottomCopper);
    let inner_copper = role_count(&classified, GerberRole::InnerCopper);
    let copper_count = top_copper + bottom_copper + inner_copper;
    let outline_count = role_count(&classified, GerberRole::Outline);
    let top_mask_count = role_count(&classified, GerberRole::TopMask);
    let bottom_mask_count = role_count(&classified, GerberRole::BottomMask);
    let top_paste_count = role_count(&classified, GerberRole::TopPaste);
    let bottom_paste_count = role_count(&classified, GerberRole::BottomPaste);
    let top_silk_count = role_count(&classified, GerberRole::TopSilk);
    let bottom_silk_count = role_count(&classified, GerberRole::BottomSilk);
    let x2_file_function_count = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.file_function.is_some())
        .count();
    let x2_part_count = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.part.is_some())
        .count();
    let x2_negative_polarity_count = input
        .gerber_layers
        .iter()
        .filter(|layer| {
            layer
                .file_polarity
                .as_deref()
                .is_some_and(is_negative_file_polarity)
        })
        .count();
    let x2_same_coordinates_count = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.same_coordinates.is_some())
        .count();
    let x2_creation_date_count = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.creation_date.is_some())
        .count();
    let x2_generation_software_count = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.generation_software.is_some())
        .count();
    let x2_project_id_count = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.project_id.is_some())
        .count();
    let x2_md5_count = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.md5.is_some())
        .count();
    let mut violations = Vec::new();

    log::trace!(
        "file-manifest-readiness roles: gerber_layers={} x2_parts={} x2_file_functions={} x2_negative_file_polarities={} x2_same_coordinates={} x2_creation_dates={} x2_generation_software={} x2_project_ids={} x2_md5={} copper={} top_copper={} bottom_copper={} inner_copper={} outline={} mask={}/{} paste={}/{} silk={}/{}",
        input.gerber_layers.len(),
        x2_part_count,
        x2_file_function_count,
        x2_negative_polarity_count,
        x2_same_coordinates_count,
        x2_creation_date_count,
        x2_generation_software_count,
        x2_project_id_count,
        x2_md5_count,
        copper_count,
        top_copper,
        bottom_copper,
        inner_copper,
        outline_count,
        top_mask_count,
        bottom_mask_count,
        top_paste_count,
        bottom_paste_count,
        top_silk_count,
        bottom_silk_count
    );

    if copper_count == 0 {
        violations.push(package_violation(
            "missing-copper",
            Severity::Error,
            "Gerber package does not contain any recognizable copper layer",
        ));
    }

    if input.required_layers.board_outline && outline_count == 0 && !input.has_board_outline {
        violations.push(package_violation(
            "missing-board-outline",
            Severity::Warning,
            "Gerber package has no recognizable board outline/profile layer",
        ));
    }

    if input.required_layers.drill_data && !input.has_drill_data {
        violations.push(package_violation(
            "missing-drill-data",
            Severity::Warning,
            "input package has no Excellon or KiCad drill data",
        ));
    }

    if input.required_layers.top_mask && top_copper > 0 && top_mask_count == 0 {
        violations.push(package_violation(
            "missing-top-mask",
            Severity::Warning,
            "top copper is present but no top solder mask opening layer was recognized",
        ));
    }

    if input.required_layers.bottom_mask && bottom_copper > 0 && bottom_mask_count == 0 {
        violations.push(package_violation(
            "missing-bottom-mask",
            Severity::Warning,
            "bottom copper is present but no bottom solder mask opening layer was recognized",
        ));
    }

    if input.required_layers.top_silkscreen && top_copper > 0 && top_silk_count == 0 {
        violations.push(package_violation(
            "missing-top-silkscreen",
            Severity::Warning,
            "top copper is present but no top silkscreen layer was recognized",
        ));
    }

    if input.required_layers.bottom_silkscreen && bottom_copper > 0 && bottom_silk_count == 0 {
        violations.push(package_violation(
            "missing-bottom-silkscreen",
            Severity::Warning,
            "bottom copper is present but no bottom silkscreen layer was recognized",
        ));
    }

    if input.required_layers.top_paste && top_copper > 0 && top_paste_count == 0 {
        violations.push(package_violation(
            "missing-top-paste",
            Severity::Warning,
            "top copper is present but no top paste layer was recognized",
        ));
    }

    if input.required_layers.bottom_paste && bottom_copper > 0 && bottom_paste_count == 0 {
        violations.push(package_violation(
            "missing-bottom-paste",
            Severity::Warning,
            "bottom copper is present but no bottom paste layer was recognized",
        ));
    }

    duplicate_role_warning(
        &classified,
        GerberRole::TopCopper,
        "duplicate-top-copper",
        &mut violations,
    );
    duplicate_role_warning(
        &classified,
        GerberRole::BottomCopper,
        "duplicate-bottom-copper",
        &mut violations,
    );
    duplicate_role_warning(
        &classified,
        GerberRole::TopMask,
        "duplicate-top-mask",
        &mut violations,
    );
    duplicate_role_warning(
        &classified,
        GerberRole::BottomMask,
        "duplicate-bottom-mask",
        &mut violations,
    );
    duplicate_role_warning(
        &classified,
        GerberRole::TopPaste,
        "duplicate-top-paste",
        &mut violations,
    );
    duplicate_role_warning(
        &classified,
        GerberRole::BottomPaste,
        "duplicate-bottom-paste",
        &mut violations,
    );
    duplicate_role_warning(
        &classified,
        GerberRole::TopSilk,
        "duplicate-top-silkscreen",
        &mut violations,
    );
    duplicate_role_warning(
        &classified,
        GerberRole::BottomSilk,
        "duplicate-bottom-silkscreen",
        &mut violations,
    );
    duplicate_role_warning(
        &classified,
        GerberRole::Outline,
        "duplicate-outline",
        &mut violations,
    );
    check_layer_name_side_conflicts(&classified, &mut violations);
    check_negative_copper_file_polarity(&classified, &mut violations);
    check_file_polarity_evidence(input, &classified, &mut violations);
    check_file_function_evidence(input, &mut violations);
    check_part_evidence(input, &mut violations);
    check_same_coordinates_evidence(input, &mut violations);
    check_generation_software_evidence(input, &mut violations);
    check_project_id_evidence(input, &mut violations);
    check_md5_evidence(input, &mut violations);
    check_image_setup_consistency(input, &mut violations);

    check_layer_role_coherence(
        top_copper,
        bottom_copper,
        inner_copper,
        top_mask_count,
        bottom_mask_count,
        top_paste_count,
        bottom_paste_count,
        top_silk_count,
        bottom_silk_count,
        &mut violations,
    );

    verify_kicad_copper_layer_count(
        input.kicad_copper_layer_count,
        copper_count,
        &mut violations,
    );

    check_single_file(
        input.bom_file_count,
        input.required_artifacts.bom,
        "bom",
        "bill of materials",
        &mut violations,
    );

    check_single_file(
        input.centroid_file_count,
        input.required_artifacts.centroid,
        "centroid",
        "centroid",
        &mut violations,
    );

    check_single_file(
        input.netlist_file_count,
        input.required_artifacts.netlist,
        "netlist",
        "netlist",
        &mut violations,
    );

    check_single_file(
        input.fab_drawing_file_count,
        input.required_artifacts.fab_drawing,
        "fab-drawing",
        "fabrication drawing",
        &mut violations,
    );

    check_single_file(
        input.assembly_drawing_file_count,
        input.required_artifacts.assembly_drawing,
        "assembly-drawing",
        "assembly drawing",
        &mut violations,
    );

    check_single_file(
        input.readme_file_count,
        input.required_artifacts.readme,
        "readme",
        "readme",
        &mut violations,
    );
    check_single_file(
        input.rout_drawing_file_count,
        input.required_artifacts.rout_drawing,
        "rout-drawing",
        "rout drawing",
        &mut violations,
    );
    verify_declared_copper_layer_count(
        input.declared_copper_layer_count,
        copper_count,
        &mut violations,
    );
    check_filename_layer_count_consistency(input, copper_count, &mut violations);
    check_revision_consistency(input, &mut violations);
    check_generated_date_consistency(input, &mut violations);
    check_x2_creation_date_consistency(input, &mut violations);
    let today = current_day_number();
    let stale_days = generated_date_stale_days(input);
    check_generated_date_age(input, today, stale_days, &mut violations);
    check_x2_creation_date_age(input, today, stale_days, &mut violations);
    check_project_name_consistency(input, &mut violations);
    check_stale_artifact_names(input, &mut violations);

    violations
}

/// With a UTC day available, list filename dates strictly older than the window and
/// dates after today in separate warnings. Retain paths in package order.
fn check_generated_date_age(
    input: &ManifestInput,
    today: Option<i64>,
    stale_days: i64,
    violations: &mut Vec<Violation>,
) {
    let Some(today) = today else {
        return;
    };

    let dated_paths = manifest_paths(input)
        .into_iter()
        .filter_map(|path| generated_date_tag(&path).map(|date| (path, date)))
        .collect::<Vec<_>>();
    let stale = dated_paths
        .iter()
        .filter(|(_, date)| parse_compact_day(date).is_some_and(|day| today - day > stale_days))
        .map(|(path, date)| format!("{path} ({date})"))
        .collect::<Vec<_>>();
    let future = dated_paths
        .iter()
        .filter(|(_, date)| parse_compact_day(date).is_some_and(|day| day > today))
        .map(|(path, date)| format!("{path} ({date})"))
        .collect::<Vec<_>>();

    if !stale.is_empty() {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:stale-generated-date".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "input package contains generated-date tags older than {stale_days} days: {}",
                stale.join(", ")
            )),
        ));
    }

    if !future.is_empty() {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:future-generated-date".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "input package contains generated-date tags later than the current run date: {}",
                future.join(", ")
            )),
        ));
    }
}

/// Compare the written X2 day on each layer with the run day. Skip age checks without
/// a clock reading and group stale and future paths separately.
fn check_x2_creation_date_age(
    input: &ManifestInput,
    today: Option<i64>,
    stale_days: i64,
    violations: &mut Vec<Violation>,
) {
    let Some(today) = today else {
        return;
    };

    let dated_layers = x2_creation_date_tags(input);
    let stale = dated_layers
        .iter()
        .filter(|(_, date)| parse_compact_day(date).is_some_and(|day| today - day > stale_days))
        .map(|(path, date)| format!("{path} ({date})"))
        .collect::<Vec<_>>();
    let future = dated_layers
        .iter()
        .filter(|(_, date)| parse_compact_day(date).is_some_and(|day| day > today))
        .map(|(path, date)| format!("{path} ({date})"))
        .collect::<Vec<_>>();

    if !stale.is_empty() {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:stale-x2-creation-date".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "Gerber X2 CreationDate values are older than {stale_days} days: {}",
                stale.join(", ")
            )),
        ));
    }

    if !future.is_empty() {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:future-x2-creation-date".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "Gerber X2 CreationDate values are later than the current run date: {}",
                future.join(", ")
            )),
        ));
    }
}

/// Use a positive day count representable as an i64, otherwise the package default.
fn generated_date_stale_days(input: &ManifestInput) -> i64 {
    input
        .generated_date_stale_days
        .and_then(|days| i64::try_from(days).ok())
        .filter(|days| *days > 0)
        .unwrap_or(DEFAULT_GENERATED_DATE_STALE_DAYS)
}

/// When a board count exists, warn if it differs from the number of recognized copper
/// files, including duplicates.
fn verify_kicad_copper_layer_count(
    expected: Option<usize>,
    observed: usize,
    violations: &mut Vec<Violation>,
) {
    let Some(expected) = expected else {
        return;
    };

    if expected != observed {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:copper-layer-parity".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "Gerber package exposes {observed} recognized copper layer role(s), while KiCad data contains {expected} copper layer(s)"
            )),
        ));
    }
}

/// Report a mismatch with the optional release declaration even if no copper was
/// recognized.
fn verify_declared_copper_layer_count(
    expected: Option<usize>,
    observed: usize,
    violations: &mut Vec<Violation>,
) {
    let Some(expected) = expected else {
        return;
    };

    if expected != observed {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:declared-copper-layer-parity".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "Declared manifest copper layer count ({expected}) does not match observed stack ({observed})"
            )),
        ));
    }
}

/// Report competing filename counts together. Compare a unique tag independently with
/// nonzero observed copper and each available declared or board count.
fn check_filename_layer_count_consistency(
    input: &ManifestInput,
    observed_copper_count: usize,
    violations: &mut Vec<Violation>,
) {
    let filename_counts = filename_layer_count_tags(input);
    if filename_counts.is_empty() {
        return;
    }

    if filename_counts.len() > 1 {
        let summary = filename_counts
            .into_iter()
            .map(|(count, paths)| format!("{count}: {}", paths.join(", ")))
            .collect::<Vec<_>>()
            .join("; ");
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:filename-layer-count-conflict".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "input package appears to mix filename layer-count tags across files: {summary}"
            )),
        ));
        return;
    }

    let (filename_count, paths) = filename_counts
        .into_iter()
        .next()
        .expect("non-empty filename layer-count map has one entry");
    let path_summary = paths.join(", ");

    if observed_copper_count > 0 && filename_count != observed_copper_count {
        // IEEE Std 828-2012 treats controlled release files as configuration
        // items. Conservative filename-count parsing catches package baselines
        // where the Gerber set and the advertised layer-count convention cannot
        // both describe the submitted manufacturing stack.
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:filename-copper-layer-parity".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "filename layer-count tag ({filename_count}) does not match observed recognized copper layer role count ({observed_copper_count}): {path_summary}"
            )),
        ));
    }

    if let Some(declared_count) = input.declared_copper_layer_count
        && declared_count != filename_count
    {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:filename-declared-copper-layer-parity".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "filename layer-count tag ({filename_count}) does not match declared manifest copper layer count ({declared_count}): {path_summary}"
            )),
        ));
    }

    if let Some(kicad_count) = input.kicad_copper_layer_count
        && kicad_count != filename_count
    {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:filename-kicad-copper-layer-parity".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "filename layer-count tag ({filename_count}) does not match KiCad copper layer count ({kicad_count}): {path_summary}"
            )),
        ));
    }
}

/// Group full source paths by the count inferred from each filename, ordered by count
/// and then by input position.
fn filename_layer_count_tags(
    input: &ManifestInput,
) -> std::collections::BTreeMap<usize, Vec<String>> {
    let mut counts = std::collections::BTreeMap::<usize, Vec<String>>::new();
    for path in manifest_paths(input) {
        if let Some(count) = filename_layer_count_tag(&path) {
            counts.entry(count).or_default().push(path);
        }
    }
    counts
}

/// Prefer the first attached count such as 4L or 4layer over separated forms such as
/// 4-lyr. Ignore case, directories and the last extension.
fn filename_layer_count_tag(path: &str) -> Option<usize> {
    let stem = artifact_stem(path);
    let tokens = stem
        .split(|ch: char| !ch.is_ascii_alphanumeric())
        .filter(|token| !token.is_empty())
        .map(str::to_ascii_lowercase)
        .collect::<Vec<_>>();

    for token in &tokens {
        if let Some(number) = token
            .strip_suffix("layers")
            .or_else(|| token.strip_suffix("layer"))
            .or_else(|| token.strip_suffix("lyr"))
            .or_else(|| token.strip_suffix('l'))
            .and_then(parse_filename_layer_count_number)
        {
            return Some(number);
        }
    }

    for window in tokens.windows(2) {
        let [count, label] = window else {
            continue;
        };
        if matches!(label.as_str(), "layer" | "layers" | "lyr")
            && let Some(number) = parse_filename_layer_count_number(count)
        {
            return Some(number);
        }
    }

    None
}

/// Restrict filename hints to ASCII decimal counts from 1 through 64. This heuristic
/// places no limit on actual board size.
fn parse_filename_layer_count_number(value: &str) -> Option<usize> {
    if value.is_empty() || !value.chars().all(|ch| ch.is_ascii_digit()) {
        return None;
    }
    let count = value.parse::<usize>().ok()?;
    (1..=64).contains(&count).then_some(count)
}

/// Warn for an absent required sidecar or for multiple copies regardless of policy.
/// One copy always satisfies this count check.
fn check_single_file(
    count: usize,
    required: bool,
    slug: &str,
    name: &str,
    violations: &mut Vec<Violation>,
) {
    if count == 0 && required {
        violations.push(package_violation(
            &format!("missing-{slug}"),
            Severity::Warning,
            &format!("no {name} file was provided"),
        ));
    } else if count > 1 {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec![format!("package:duplicate-{slug}")],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!("expected one {name} file, received {count}")),
        ));
    }
}

/// Flag inner layers missing outer partners, odd stacks above two, orphan artwork,
/// opposite-side outputs on single copper and paste without mask. These checks also
/// apply to optional layers.
#[allow(clippy::too_many_arguments)]
fn check_layer_role_coherence(
    top_copper: usize,
    bottom_copper: usize,
    inner_copper: usize,
    top_mask: usize,
    bottom_mask: usize,
    top_paste: usize,
    bottom_paste: usize,
    top_silk: usize,
    bottom_silk: usize,
    violations: &mut Vec<Violation>,
) {
    if inner_copper > 0 && (top_copper == 0 || bottom_copper == 0) {
        violations.push(package_violation(
            "inner-copper-without-outer-stack",
            Severity::Warning,
            "inner copper was recognized without both top and bottom copper layers",
        ));
    }

    let copper_count = top_copper + bottom_copper + inner_copper;
    if copper_count > 2 && copper_count % 2 == 1 {
        violations.push(package_violation(
            "odd-copper-layer-stack",
            Severity::Warning,
            "recognized copper layer count is odd; production stackups are normally even-layer constructions",
        ));
    }

    check_orphan_side_layer(
        top_copper,
        top_mask,
        "orphan-top-mask",
        "top solder mask was recognized without top copper",
        violations,
    );
    check_orphan_side_layer(
        bottom_copper,
        bottom_mask,
        "orphan-bottom-mask",
        "bottom solder mask was recognized without bottom copper",
        violations,
    );
    check_orphan_side_layer(
        top_copper,
        top_paste,
        "orphan-top-paste",
        "top paste was recognized without top copper",
        violations,
    );
    check_orphan_side_layer(
        bottom_copper,
        bottom_paste,
        "orphan-bottom-paste",
        "bottom paste was recognized without bottom copper",
        violations,
    );
    check_orphan_side_layer(
        top_copper,
        top_silk,
        "orphan-top-silkscreen",
        "top silkscreen was recognized without top copper",
        violations,
    );
    check_orphan_side_layer(
        bottom_copper,
        bottom_silk,
        "orphan-bottom-silkscreen",
        "bottom silkscreen was recognized without bottom copper",
        violations,
    );

    let bottom_outputs = bottom_mask + bottom_paste + bottom_silk;
    if copper_count == 1 && top_copper > 0 && bottom_outputs > 0 {
        violations.push(package_violation(
            "ambiguous-single-copper-with-bottom-outputs",
            Severity::Warning,
            "package has one recognized copper layer but also contains bottom-side manufacturing outputs",
        ));
    }
    let top_outputs = top_mask + top_paste + top_silk;
    if copper_count == 1 && bottom_copper > 0 && top_outputs > 0 {
        violations.push(package_violation(
            "ambiguous-single-copper-with-top-outputs",
            Severity::Warning,
            "package has one recognized copper layer but also contains top-side manufacturing outputs",
        ));
    }
    if top_paste > 0 && top_mask == 0 {
        violations.push(package_violation(
            "top-paste-without-mask",
            Severity::Warning,
            "top paste was recognized without a top solder mask layer; review paste/mask export completeness",
        ));
    }
    if bottom_paste > 0 && bottom_mask == 0 {
        violations.push(package_violation(
            "bottom-paste-without-mask",
            Severity::Warning,
            "bottom paste was recognized without a bottom solder mask layer; review paste/mask export completeness",
        ));
    }
}

/// Warn once for an output role present without copper on its own side.
fn check_orphan_side_layer(
    copper_count: usize,
    side_output_count: usize,
    slug: &str,
    message: &str,
    violations: &mut Vec<Violation>,
) {
    if copper_count == 0 && side_output_count > 0 {
        violations.push(package_violation(slug, Severity::Warning, message));
    }
}

/// Group tagged files by inferred revision and list all groups when at least two
/// disagree. Untagged files supply no vote.
fn check_revision_consistency(input: &ManifestInput, violations: &mut Vec<Violation>) {
    let mut revisions = std::collections::BTreeMap::<String, Vec<String>>::new();
    for path in manifest_paths(input) {
        if let Some(revision) = revision_tag(&path) {
            revisions.entry(revision).or_default().push(path);
        }
    }

    if revisions.len() <= 1 {
        return;
    }

    let summary = revisions
        .into_iter()
        .map(|(revision, paths)| format!("{revision}: {}", paths.join(", ")))
        .collect::<Vec<_>>()
        .join("; ");
    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:mixed-revisions".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "input package appears to mix revision tags across files: {summary}"
        )),
    ));
}

/// Warn about multiple distinct calendar days inferred from filenames, independently
/// of age and clock availability.
fn check_generated_date_consistency(input: &ManifestInput, violations: &mut Vec<Violation>) {
    let mut dates = std::collections::BTreeMap::<String, Vec<String>>::new();
    for path in manifest_paths(input) {
        if let Some(date) = generated_date_tag(&path) {
            dates.entry(date).or_default().push(path);
        }
    }

    if dates.len() <= 1 {
        return;
    }

    let summary = dates
        .into_iter()
        .map(|(date, paths)| format!("{date}: {}", paths.join(", ")))
        .collect::<Vec<_>>()
        .join("; ");
    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:mixed-generated-dates".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "input package appears to mix generated date tags across files: {summary}"
        )),
    ));
}

/// List distinct declared Gerber days and their paths if layers disagree. Ignore time
/// of day and layers without a usable date.
fn check_x2_creation_date_consistency(input: &ManifestInput, violations: &mut Vec<Violation>) {
    let mut dates = std::collections::BTreeMap::<String, Vec<String>>::new();
    for (path, date) in x2_creation_date_tags(input) {
        dates.entry(date).or_default().push(path);
    }

    if dates.len() <= 1 {
        return;
    }

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, section 5.6.6:
    // `.CreationDate` defines each Gerber file creation timestamp. Mixed dates
    // across parseable Gerber headers can indicate a stale layer was left in
    // the release package even when filenames are opaque.
    let summary = dates
        .into_iter()
        .map(|(date, paths)| format!("{date}: {}", paths.join(", ")))
        .collect::<Vec<_>>()
        .join("; ");
    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:mixed-x2-creation-dates".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "Gerber X2 CreationDate values differ across layers: {summary}"
        )),
    ));
}

/// List conflicting project hints from artwork and sidecar names. A common token
/// cannot establish a shared project identity.
fn check_project_name_consistency(input: &ManifestInput, violations: &mut Vec<Violation>) {
    let mut names = std::collections::BTreeMap::<String, Vec<String>>::new();
    for path in manifest_paths(input) {
        if let Some(name) = project_name_tag(&path) {
            names.entry(name).or_default().push(path);
        }
    }

    if names.len() <= 1 {
        return;
    }

    let summary = names
        .into_iter()
        .map(|(name, paths)| format!("{name}: {}", paths.join(", ")))
        .collect::<Vec<_>>()
        .join("; ");
    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:mixed-project-names".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "input package appears to mix project or job name tags across files: {summary}"
        )),
    ));
}

/// Combine files bearing archival name tokens into one warning, regardless of their
/// actual age.
fn check_stale_artifact_names(input: &ManifestInput, violations: &mut Vec<Violation>) {
    let stale_paths = manifest_paths(input)
        .into_iter()
        .filter(|path| has_stale_name_token(path))
        .collect::<Vec<_>>();

    if stale_paths.is_empty() {
        return;
    }

    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:stale-artifact-name".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "input package contains filenames that look stale or archival: {}",
            stale_paths.join(", ")
        )),
    ));
}

/// Copy Gerber source paths followed by additional artifact paths, preserving
/// duplicates and order for diagnostics.
fn manifest_paths(input: &ManifestInput) -> Vec<String> {
    input
        .gerber_layers
        .iter()
        .map(|layer| layer.source_path.clone())
        .chain(input.artifact_paths.iter().cloned())
        .collect()
}

/// Pair each usable creation day with its original Gerber path, in layer order.
fn x2_creation_date_tags(input: &ManifestInput) -> Vec<(String, String)> {
    input
        .gerber_layers
        .iter()
        .filter_map(|layer| {
            layer
                .creation_date
                .as_deref()
                .and_then(normalize_x2_creation_date)
                .map(|date| (layer.source_path.clone(), date))
        })
        .collect()
}

/// Read a validated ISO day before an optional T suffix, without inspecting the time
/// or adjusting the zone. Also accept a standalone compact day from 2000 through 2099.
fn normalize_x2_creation_date(value: &str) -> Option<String> {
    let trimmed = value.trim();
    if valid_creation_date_value(trimmed) {
        let date = &trimmed[..10];
        return Some(format!("{}{}{}", &date[0..4], &date[5..7], &date[8..10]));
    }

    normalize_date_token(trimmed)
}

/// Match whole archival words in the filename stem so that solder does not match old.
fn has_stale_name_token(path: &str) -> bool {
    let stem = artifact_stem(path);
    stem.split(|ch: char| !ch.is_ascii_alphanumeric())
        .filter(|token| !token.is_empty())
        .any(|token| {
            matches!(
                token.to_ascii_lowercase().as_str(),
                "backup" | "bak" | "old" | "obsolete" | "previous" | "archive" | "archived"
            )
        })
}

/// Take the first REV suffix or labeled revision, folding ASCII case. Retain a
/// digit-led V tag as a distinct spelling. Punctuation delimits tokens.
fn revision_tag(path: &str) -> Option<String> {
    let stem = artifact_stem(path);
    let tokens = stem
        .split(|ch: char| !ch.is_ascii_alphanumeric())
        .filter(|token| !token.is_empty())
        .collect::<Vec<_>>();

    for (index, token) in tokens.iter().enumerate() {
        let normalized = token.to_ascii_uppercase();
        if matches!(normalized.as_str(), "REV" | "REVISION") {
            if let Some(next) = tokens.get(index + 1)
                && looks_revision_value(next)
            {
                return Some(format!("REV{}", next.to_ascii_uppercase()));
            }
        } else if let Some(suffix) = normalized.strip_prefix("REV") {
            if !super::is_revision_prose(&normalized.to_ascii_lowercase())
                && looks_revision_value(suffix)
            {
                return Some(normalized);
            }
        } else if let Some(suffix) = normalized.strip_prefix('V')
            && suffix.chars().next().is_some_and(|ch| ch.is_ascii_digit())
        {
            return Some(normalized);
        }
    }

    None
}

/// Prefer the first compact calendar day over separated year, month and day tokens.
/// Pad single-digit months and days before validation.
fn generated_date_tag(path: &str) -> Option<String> {
    let stem = artifact_stem(path);
    let tokens = stem
        .split(|ch: char| !ch.is_ascii_alphanumeric())
        .filter(|token| !token.is_empty())
        .collect::<Vec<_>>();

    for token in &tokens {
        if let Some(date) = normalize_date_token(token) {
            return Some(date);
        }
    }

    for window in tokens.windows(3) {
        let [year, month, day] = window else {
            continue;
        };
        if year.len() == 4
            && year.chars().all(|ch| ch.is_ascii_digit())
            && month.chars().all(|ch| ch.is_ascii_digit())
            && day.chars().all(|ch| ch.is_ascii_digit())
        {
            let candidate = format!("{year}{month:0>2}{day:0>2}");
            if let Some(date) = normalize_date_token(&candidate) {
                return Some(date);
            }
        }
    }

    None
}

/// Use the first lowercase ASCII word in the stem surviving the noise and compact-date
/// filters. A match is only a naming hint.
fn project_name_tag(path: &str) -> Option<String> {
    let stem = artifact_stem(path);
    stem.split(|ch: char| !ch.is_ascii_alphanumeric())
        .filter(|token| !token.is_empty())
        .find_map(|token| {
            let normalized = token.to_ascii_lowercase();
            (!is_manifest_noise_token(&normalized) && normalize_date_token(&normalized).is_none())
                .then_some(normalized)
        })
}

/// Exclude short tokens, layer and deliverable labels and revision prefixes from
/// lowercase project candidates.
fn is_manifest_noise_token(token: &str) -> bool {
    token.len() <= 2
        || token.contains("copper")
        || token.contains("mask")
        || token.contains("paste")
        || token.contains("silk")
        || token.contains("soldermask")
        || token.contains("silkscreen")
        || token.contains("outline")
        || token.contains("profile")
        || token.starts_with("inner")
        || matches!(
            token,
            "gerber"
                | "top"
                | "bottom"
                | "front"
                | "back"
                | "copper"
                | "cu"
                | "mask"
                | "soldermask"
                | "paste"
                | "silk"
                | "silkscreen"
                | "outline"
                | "profile"
                | "edge"
                | "cuts"
                | "board"
                | "layer"
                | "inner"
                | "fab"
                | "fabrication"
                | "assembly"
                | "assy"
                | "drawing"
                | "bom"
                | "centroid"
                | "placement"
                | "positions"
                | "pnp"
                | "netlist"
                | "readme"
                | "release"
                | "notes"
                | "rout"
                | "route"
                | "routing"
                | "panel"
                | "tooling"
                | "rev"
                | "revision"
                | "version"
        )
        || token.starts_with("rev")
}

/// Retain exactly eight ASCII digits denoting a Gregorian day in 2000 through 2099.
/// The year range limits accidental filename matches.
fn normalize_date_token(token: &str) -> Option<String> {
    if token.len() != 8 || !token.chars().all(|ch| ch.is_ascii_digit()) {
        return None;
    }
    let year = token[0..4].parse::<u16>().ok()?;
    if !(2000..=2099).contains(&year) || parse_compact_day(token).is_none() {
        return None;
    }
    Some(token.to_string())
}

/// Accept one to eight ASCII letters, digits or dots. The filename tokenizer already
/// splits dotted revisions into separate words.
fn looks_revision_value(value: &str) -> bool {
    !value.is_empty()
        && value.len() <= 8
        && value
            .chars()
            .all(|ch| ch.is_ascii_alphanumeric() || ch == '.')
}

/// Prefer recognized X2 metadata, then inspect the filename and layer
/// label after dropping their parent directories. Outline hints precede
/// copper, mask, paste and legend. A heuristic match cannot prove intent.
fn classify_gerber_role(layer: &ManifestGerberLayer) -> GerberRole {
    if let Some(role) = layer
        .file_function
        .as_deref()
        .and_then(classify_file_function)
    {
        return role;
    }

    let path = crate::io::artwork_name(&layer.source_path).to_ascii_lowercase();
    let name = crate::io::artwork_name(&layer.name).to_ascii_lowercase();
    let combined = format!("{path} {name}");

    if has_any(
        &combined,
        &["edge.cuts", "outline", "profile", "boardoutline"],
    ) || path.ends_with(".gko")
        || path.ends_with(".gm1")
        || path.ends_with(".gm2")
        || path.ends_with(".gml")
    {
        GerberRole::Outline
    } else if has_any(
        &combined,
        &[
            "topcopper",
            "top_copper",
            "top-copper",
            "f.cu",
            "front copper",
        ],
    ) || path.ends_with(".gtl")
    {
        GerberRole::TopCopper
    } else if has_any(
        &combined,
        &[
            "bottomcopper",
            "bottom_copper",
            "bottom-copper",
            "b.cu",
            "back copper",
        ],
    ) || path.ends_with(".gbl")
    {
        GerberRole::BottomCopper
    } else if has_any(&combined, &["inner", "in1", "in2", "g1", "g2"]) {
        GerberRole::InnerCopper
    } else if has_any(
        &combined,
        &[
            "topsoldermask",
            "top_soldermask",
            "top-soldermask",
            "top-mask",
            "f.mask",
        ],
    ) || path.ends_with(".gts")
    {
        GerberRole::TopMask
    } else if has_any(
        &combined,
        &[
            "bottomsoldermask",
            "bottom_soldermask",
            "bottom-soldermask",
            "bottom-mask",
            "b.mask",
        ],
    ) || path.ends_with(".gbs")
    {
        GerberRole::BottomMask
    } else if has_any(
        &combined,
        &[
            "topsolderpaste",
            "top_solderpaste",
            "top-solderpaste",
            "top-paste",
            "f.paste",
        ],
    ) || path.ends_with(".gtp")
        || path.ends_with(".gpt")
    {
        GerberRole::TopPaste
    } else if has_any(
        &combined,
        &[
            "bottomsolderpaste",
            "bottom_solderpaste",
            "bottom-solderpaste",
            "bottom-paste",
            "b.paste",
        ],
    ) || path.ends_with(".gbp")
        || path.ends_with(".gpb")
    {
        GerberRole::BottomPaste
    } else if has_any(
        &combined,
        &[
            "topsilkscreen",
            "top_silkscreen",
            "top-silkscreen",
            "top-silk",
            "f.silk",
        ],
    ) || path.ends_with(".gto")
    {
        GerberRole::TopSilk
    } else if has_any(
        &combined,
        &[
            "bottomsilkscreen",
            "bottom_silkscreen",
            "bottom-silkscreen",
            "bottom-silk",
            "b.silk",
        ],
    ) || path.ends_with(".gbo")
    {
        GerberRole::BottomSilk
    } else {
        GerberRole::Other
    }
}

/// Map a function and its positional side to a package role. Copper without
/// an outer side or L1 hint counts as inner. Unsided surface functions and
/// declarations with empty fields fall through to filename inference.
fn classify_file_function(file_function: &str) -> Option<GerberRole> {
    let (function, side) = file_function_role_fields(file_function)?;
    let function = normalized_token(function);
    let side = side.and_then(file_function_side);

    match function.as_str() {
        "copper" => match side {
            Some(GerberSide::Top) => Some(GerberRole::TopCopper),
            Some(GerberSide::Bottom) => Some(GerberRole::BottomCopper),
            None => Some(GerberRole::InnerCopper),
        },
        "soldermask" | "mask" => match side {
            Some(GerberSide::Top) => Some(GerberRole::TopMask),
            Some(GerberSide::Bottom) => Some(GerberRole::BottomMask),
            None => None,
        },
        "paste" | "solderpaste" => match side {
            Some(GerberSide::Top) => Some(GerberRole::TopPaste),
            Some(GerberSide::Bottom) => Some(GerberRole::BottomPaste),
            None => None,
        },
        "legend" | "silk" | "silkscreen" => match side {
            Some(GerberSide::Top) => Some(GerberRole::TopSilk),
            Some(GerberSide::Bottom) => Some(GerberRole::BottomSilk),
            None => None,
        },
        "profile" | "outline" => Some(GerberRole::Outline),
        _ => None,
    }
}

/// Interpret the selected side field. L1 hints at the front only
/// when there is no explicit copper side. An inner layer has no outer side.
fn file_function_side(value: &str) -> Option<GerberSide> {
    match normalized_token(value).as_str() {
        "top" | "front" | "l1" => Some(GerberSide::Top),
        "bot" | "bottom" | "back" => Some(GerberSide::Bottom),
        _ => None,
    }
}

/// Check for any case-sensitive substring without splitting words.
fn has_any(haystack: &str, needles: &[&str]) -> bool {
    needles.iter().any(|needle| haystack.contains(needle))
}

/// Count occurrences of one package role, including duplicate files.
fn role_count(classified: &[(&ManifestGerberLayer, GerberRole)], role: GerberRole) -> usize {
    classified
        .iter()
        .filter(|(_, classified_role)| *classified_role == role)
        .count()
}

/// List every path in input order when a single-file role occurs more than once. Inner
/// copper may repeat and is checked separately as part of the stack.
fn duplicate_role_warning(
    classified: &[(&ManifestGerberLayer, GerberRole)],
    role: GerberRole,
    slug: &str,
    violations: &mut Vec<Violation>,
) {
    let paths = classified
        .iter()
        .filter_map(|(layer, classified_role)| {
            (*classified_role == role).then_some(layer.source_path.clone())
        })
        .collect::<Vec<_>>();

    if paths.len() > 1 {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec![format!("package:{slug}")],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "multiple files were recognized for one manufacturing role: {}",
                paths.join(", ")
            )),
        ));
    }
}

/// Warn per sided role when either the filename or the label carries an opposite-side
/// marker. Keep the full source path in the finding.
fn check_layer_name_side_conflicts(
    classified: &[(&ManifestGerberLayer, GerberRole)],
    violations: &mut Vec<Violation>,
) {
    for (layer, role) in classified {
        let Some(expected_side) = gerber_role_side(*role) else {
            continue;
        };
        let text = format!(
            "{} {}",
            crate::io::artwork_name(&layer.source_path),
            crate::io::artwork_name(&layer.name)
        )
        .to_ascii_lowercase();
        let has_wrong_side = match expected_side {
            GerberSide::Top => has_bottom_side_marker(&text),
            GerberSide::Bottom => has_top_side_marker(&text),
        };
        if !has_wrong_side {
            continue;
        }

        let side = match expected_side {
            GerberSide::Top => "top",
            GerberSide::Bottom => "bottom",
        };
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:layer-side-name-conflict".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "file {:?} was classified as a {side}-side manufacturing layer, but its name also contains opposite-side tokens",
                layer.source_path
            )),
        ));
    }
}

/// List negative copper images for CAM review without inverting any geometry. Mask
/// polarity is independent.
fn check_negative_copper_file_polarity(
    classified: &[(&ManifestGerberLayer, GerberRole)],
    violations: &mut Vec<Violation>,
) {
    let negative_copper_paths = classified
        .iter()
        .filter(|(layer, role)| {
            is_copper_role(*role)
                && layer
                    .file_polarity
                    .as_deref()
                    .is_some_and(is_negative_file_polarity)
        })
        .map(|(layer, _)| layer.source_path.clone())
        .collect::<Vec<_>>();

    if negative_copper_paths.is_empty() {
        return;
    }

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, section 5.6.4:
    // `.FilePolarity` changes interpretation, not image geometry. Negative
    // copper means image objects represent absence of copper, so the release
    // package needs explicit CAM review before fabrication.
    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:negative-copper-file-polarity".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "copper Gerber layer(s) declare X2 FilePolarity=Negative; review negative-plane CAM polarity before fabrication: {}",
            negative_copper_paths.join(", ")
        )),
    ));
}

/// Include both outer and all inner copper in polarity checks.
fn is_copper_role(role: GerberRole) -> bool {
    matches!(
        role,
        GerberRole::TopCopper | GerberRole::BottomCopper | GerberRole::InnerCopper
    )
}

/// Recognize only the trimmed word Negative, ignoring ASCII case.
fn is_negative_file_polarity(file_polarity: &str) -> bool {
    file_polarity.trim().eq_ignore_ascii_case("negative")
}

/// Check declaration coverage across all layers. Compare nonempty normalized values
/// only within copper because mask polarity can legitimately differ.
fn check_file_polarity_evidence(
    input: &ManifestInput,
    classified: &[(&ManifestGerberLayer, GerberRole)],
    violations: &mut Vec<Violation>,
) {
    let attested_layers = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.file_polarity.is_some())
        .count();
    if attested_layers == 0 {
        return;
    }

    if attested_layers < input.gerber_layers.len() {
        let missing = input
            .gerber_layers
            .iter()
            .filter(|layer| layer.file_polarity.is_none())
            .map(|layer| layer.source_path.clone())
            .collect::<Vec<_>>();
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:partial-x2-file-polarity-evidence".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "some Gerber layers declare X2 FilePolarity but others do not; review CAM polarity evidence: {}",
                missing.join(", ")
            )),
        ));
    }

    let mut polarities = std::collections::BTreeMap::<String, Vec<String>>::new();
    for (layer, role) in classified {
        if !is_copper_role(*role) {
            continue;
        }
        let Some(value) = layer.file_polarity.as_deref() else {
            continue;
        };
        let normalized = normalize_file_polarity(value);
        if normalized.is_empty() {
            continue;
        }
        polarities
            .entry(normalized)
            .or_default()
            .push(layer.source_path.clone());
    }

    if polarities.len() <= 1 {
        return;
    }

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, section 5.6.4:
    // `.FilePolarity` declares whether the file image is positive or negative.
    // Mixed polarity is expected between positive artwork and negative
    // soldermask openings, so this review is intentionally scoped to copper
    // roles where it can change the CAM interpretation of conductive material.
    let summary = polarities
        .into_iter()
        .map(|(value, paths)| format!("{value}: {}", paths.join(", ")))
        .collect::<Vec<_>>()
        .join("; ");
    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:mixed-x2-file-polarities".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "Gerber X2 FilePolarity values differ across layers: {summary}"
        )),
    ));
}

/// Canonicalize Positive and Negative ignoring ASCII case. Keep other trimmed
/// spellings distinct for diagnostics.
fn normalize_file_polarity(value: &str) -> String {
    match value.trim().to_ascii_lowercase().as_str() {
        "positive" => "Positive".to_string(),
        "negative" => "Negative".to_string(),
        _ => value.trim().to_string(),
    }
}

/// List missing function declarations when some layers supply them. Presence counts
/// independently of parser warnings and role recognition.
fn check_file_function_evidence(input: &ManifestInput, violations: &mut Vec<Violation>) {
    let attested_layers = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.file_function.is_some())
        .count();
    if attested_layers == 0 || attested_layers == input.gerber_layers.len() {
        return;
    }

    let missing = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.file_function.is_none())
        .map(|layer| layer.source_path.clone())
        .collect::<Vec<_>>();

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, section 5.6.3:
    // `.FileFunction` is the machine-readable layer role. Partial coverage
    // means some layers are explicitly attested while others still depend on
    // filename conventions, which weakens release-package traceability.
    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:partial-x2-file-function-evidence".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "some Gerber layers declare X2 FileFunction but others do not; review layer-role provenance: {}",
            missing.join(", ")
        )),
    ));
}

/// Compare supplied unit and coordinate format labels verbatim. For each, warn
/// independently about mixed values and partial coverage.
fn check_image_setup_consistency(input: &ManifestInput, violations: &mut Vec<Violation>) {
    let mut units = std::collections::BTreeMap::<String, Vec<String>>::new();
    let mut formats = std::collections::BTreeMap::<String, Vec<String>>::new();
    let mut missing_units = Vec::new();
    let mut missing_formats = Vec::new();

    for layer in &input.gerber_layers {
        match layer.units.as_deref() {
            Some(value) => units
                .entry(value.to_string())
                .or_default()
                .push(layer.source_path.clone()),
            None => missing_units.push(layer.source_path.clone()),
        }
        match layer.coordinate_format.as_deref() {
            Some(value) => formats
                .entry(value.to_string())
                .or_default()
                .push(layer.source_path.clone()),
            None => missing_formats.push(layer.source_path.clone()),
        }
    }

    if units.len() > 1 {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:mixed-gerber-units".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "Gerber package mixes image units across layers; review parser normalization: {}",
                format_evidence_groups(&units)
            )),
        ));
    }

    if !units.is_empty() && !missing_units.is_empty() {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:partial-gerber-unit-evidence".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "some Gerber layers declare image units while others do not; review source-unit provenance: {}",
                missing_units.join(", ")
            )),
        ));
    }

    if formats.len() > 1 {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:mixed-gerber-coordinate-format".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "Gerber package mixes coordinate formats across layers; review fixed-coordinate interpretation: {}",
                format_evidence_groups(&formats)
            )),
        ));
    }

    if !formats.is_empty() && !missing_formats.is_empty() {
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:partial-gerber-coordinate-format-evidence".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "some Gerber layers declare coordinate format while others do not; review fixed-coordinate provenance: {}",
                missing_formats.join(", ")
            )),
        ));
    }
}

/// Render labels in sorted order with their original path lists for a single review
/// message.
fn format_evidence_groups(groups: &std::collections::BTreeMap<String, Vec<String>>) -> String {
    groups
        .iter()
        .map(|(value, paths)| format!("{value} in {}", paths.join(", ")))
        .collect::<Vec<_>>()
        .join("; ")
}

/// Report partial part declarations and disagreement among nonempty normalized part
/// descriptions independently.
fn check_part_evidence(input: &ManifestInput, violations: &mut Vec<Violation>) {
    let attested_layers = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.part.is_some())
        .count();
    if attested_layers == 0 {
        return;
    }

    if attested_layers < input.gerber_layers.len() {
        let missing = input
            .gerber_layers
            .iter()
            .filter(|layer| layer.part.is_none())
            .map(|layer| layer.source_path.clone())
            .collect::<Vec<_>>();
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:partial-x2-part-evidence".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "some Gerber layers declare X2 Part but others do not; review single/panel/coupon package intent: {}",
                missing.join(", ")
            )),
        ));
    }

    let mut parts = std::collections::BTreeMap::<String, Vec<String>>::new();
    for layer in &input.gerber_layers {
        let Some(value) = layer.part.as_deref() else {
            continue;
        };
        let normalized = normalize_part(value);
        if normalized.is_empty() {
            continue;
        }
        parts
            .entry(normalized)
            .or_default()
            .push(layer.source_path.clone());
    }

    if parts.len() <= 1 {
        return;
    }

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, section 5.6.2:
    // `.Part` distinguishes Single, Array, FabricationPanel, Coupon, and
    // Other-part files. Mixing those values in one ordinary layer set often
    // means a panel, coupon, or stale single-board layer was packaged with the
    // wrong release artifact.
    let summary = parts
        .into_iter()
        .map(|(value, paths)| format!("{value}: {}", paths.join(", ")))
        .collect::<Vec<_>>()
        .join("; ");
    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:mixed-x2-parts".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "Gerber X2 Part values differ across layers: {summary}"
        )),
    ));
}

/// Canonicalize familiar part names and panel aliases. Preserve Other details,
/// unfamiliar fields and malformed field positions for comparison.
fn normalize_part(value: &str) -> String {
    let fields = value.split(',').map(str::trim).collect::<Vec<_>>();
    if fields.contains(&"") {
        return fields.join(",");
    }
    let kind = fields[0].to_ascii_lowercase();
    match kind.as_str() {
        "single" => "Single".to_string(),
        "array" => "Array".to_string(),
        "fabricationpanel" | "fabrication-panel" | "fabrication_panel" => {
            "FabricationPanel".to_string()
        }
        "coupon" => "Coupon".to_string(),
        "other" => {
            if fields.len() > 1 {
                format!("Other,{}", fields[1..].join(","))
            } else {
                "Other".to_string()
            }
        }
        _ => fields.join(","),
    }
}

/// Count an empty identifier as a declaration. Report missing declarations and
/// conflicting nonempty trimmed identifiers separately. No alignment is measured.
fn check_same_coordinates_evidence(input: &ManifestInput, violations: &mut Vec<Violation>) {
    let attested_layers = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.same_coordinates.is_some())
        .count();
    if attested_layers == 0 {
        return;
    }

    if attested_layers < input.gerber_layers.len() {
        let missing = input
            .gerber_layers
            .iter()
            .filter(|layer| layer.same_coordinates.is_none())
            .map(|layer| layer.source_path.clone())
            .collect::<Vec<_>>();
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:partial-same-coordinates-evidence".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "some Gerber layers declare X2 SameCoordinates but others do not; review package alignment evidence: {}",
                missing.join(", ")
            )),
        ));
    }

    let mut identifiers = std::collections::BTreeMap::<String, Vec<String>>::new();
    for layer in &input.gerber_layers {
        let Some(identifier) = layer.same_coordinates.as_deref() else {
            continue;
        };
        let identifier = identifier.trim();
        if !identifier.is_empty() {
            identifiers
                .entry(identifier.to_string())
                .or_default()
                .push(layer.source_path.clone());
        }
    }

    if identifiers.len() <= 1 {
        return;
    }

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, section 5.6.5:
    // `.SameCoordinates` can carry an identifier so files generated after a CAD
    // origin change do not falsely claim alignment with older output. Mixed
    // identifiers therefore deserve release-package review.
    let summary = identifiers
        .into_iter()
        .map(|(identifier, paths)| format!("{identifier}: {}", paths.join(", ")))
        .collect::<Vec<_>>()
        .join("; ");
    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:mixed-same-coordinates-identifiers".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "Gerber layers declare different X2 SameCoordinates identifiers: {summary}"
        )),
    ));
}

/// Report partial tool provenance and differences in the trimmed vendor, application
/// and version fields, including gaps.
fn check_generation_software_evidence(input: &ManifestInput, violations: &mut Vec<Violation>) {
    let attested_layers = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.generation_software.is_some())
        .count();
    if attested_layers == 0 {
        return;
    }

    if attested_layers < input.gerber_layers.len() {
        let missing = input
            .gerber_layers
            .iter()
            .filter(|layer| layer.generation_software.is_none())
            .map(|layer| layer.source_path.clone())
            .collect::<Vec<_>>();
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:partial-x2-generation-software-evidence".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "some Gerber layers declare X2 GenerationSoftware but others do not; review output provenance: {}",
                missing.join(", ")
            )),
        ));
    }

    let mut software = std::collections::BTreeMap::<String, Vec<String>>::new();
    for layer in &input.gerber_layers {
        let Some(value) = layer.generation_software.as_deref() else {
            continue;
        };
        let normalized = normalize_provenance_fields(value);
        if normalized.is_empty() {
            continue;
        }
        software
            .entry(normalized)
            .or_default()
            .push(layer.source_path.clone());
    }

    if software.len() <= 1 {
        return;
    }

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, section 5.6.7:
    // `.GenerationSoftware` identifies the program that created the layer.
    // Mixed tools or versions in one release can be legitimate, but they are a
    // strong signal for stale CAM output or post-processed layers.
    let summary = software
        .into_iter()
        .map(|(value, paths)| format!("{value}: {}", paths.join(", ")))
        .collect::<Vec<_>>()
        .join("; ");
    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:mixed-x2-generation-software".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "Gerber X2 GenerationSoftware values differ across layers: {summary}"
        )),
    ));
}

/// Trim each software or project field while retaining empty slots,
/// so later values cannot silently change their meaning.
fn normalize_provenance_fields(value: &str) -> String {
    value
        .split(',')
        .map(str::trim)
        .collect::<Vec<_>>()
        .join(",")
}

/// Compare supplied project, identifier and revision fields and list missing
/// declarations separately. Syntax checks belong to the metadata parser.
fn check_project_id_evidence(input: &ManifestInput, violations: &mut Vec<Violation>) {
    let attested_layers = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.project_id.is_some())
        .count();
    if attested_layers == 0 {
        return;
    }

    if attested_layers < input.gerber_layers.len() {
        let missing = input
            .gerber_layers
            .iter()
            .filter(|layer| layer.project_id.is_none())
            .map(|layer| layer.source_path.clone())
            .collect::<Vec<_>>();
        violations.push(Violation::new(
            "file-manifest-readiness",
            Severity::Warning,
            vec!["package:partial-x2-project-id-evidence".to_string()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "some Gerber layers declare X2 ProjectId but others do not; review project/revision provenance: {}",
                missing.join(", ")
            )),
        ));
    }

    let mut project_ids = std::collections::BTreeMap::<String, Vec<String>>::new();
    for layer in &input.gerber_layers {
        let Some(value) = layer.project_id.as_deref() else {
            continue;
        };
        let normalized = normalize_provenance_fields(value);
        if normalized.is_empty() {
            continue;
        }
        project_ids
            .entry(normalized)
            .or_default()
            .push(layer.source_path.clone());
    }

    if project_ids.len() <= 1 {
        return;
    }

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, section 5.6.8:
    // `.ProjectId` is intended to identify the project and revision across a
    // fabrication set. Mixed values therefore map directly to release-baseline
    // consistency review, just like filename revision tags but without relying
    // on naming conventions.
    let summary = project_ids
        .into_iter()
        .map(|(value, paths)| format!("{value}: {}", paths.join(", ")))
        .collect::<Vec<_>>()
        .join("; ");
    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:mixed-x2-project-ids".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "Gerber X2 ProjectId values differ across layers: {summary}"
        )),
    ));
}

/// List missing checksum declarations if some layers provide them. No digest is
/// recomputed and no integrity claim follows from full coverage.
fn check_md5_evidence(input: &ManifestInput, violations: &mut Vec<Violation>) {
    let attested_layers = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.md5.is_some())
        .count();
    if attested_layers == 0 || attested_layers == input.gerber_layers.len() {
        return;
    }

    let missing = input
        .gerber_layers
        .iter()
        .filter(|layer| layer.md5.is_none())
        .map(|layer| layer.source_path.clone())
        .collect::<Vec<_>>();

    // Ucamco Gerber Layer Format Specification, rev. 2024.05, section 5.6.9:
    // `.MD5` is per-file checksum evidence. HyperDRC does not recompute the
    // digest yet, but partial coverage still matters: it tells review that only
    // part of the fabrication set carries integrity evidence.
    violations.push(Violation::new(
        "file-manifest-readiness",
        Severity::Warning,
        vec!["package:partial-x2-md5-evidence".to_string()],
        None,
        Vec::new(),
        Vec::new(),
        Some(format!(
            "some Gerber layers declare X2 MD5 checksums but others do not; review package integrity evidence: {}",
            missing.join(", ")
        )),
    ));
}

/// Outer surface used to interpret artwork labels and detect opposite-side markers.
#[derive(Copy, Clone)]
enum GerberSide {
    /// Front surface, including front copper and its companion artwork.
    Top,
    /// Back surface, including back copper and its companion artwork.
    Bottom,
}

/// Return the outer surface for copper or companion artwork. Inner copper, outlines
/// and unknown roles have no side to check.
fn gerber_role_side(role: GerberRole) -> Option<GerberSide> {
    match role {
        GerberRole::TopCopper
        | GerberRole::TopMask
        | GerberRole::TopPaste
        | GerberRole::TopSilk => Some(GerberSide::Top),
        GerberRole::BottomCopper
        | GerberRole::BottomMask
        | GerberRole::BottomPaste
        | GerberRole::BottomSilk => Some(GerberSide::Bottom),
        GerberRole::InnerCopper | GerberRole::Outline | GerberRole::Other => None,
    }
}

/// Look for whole front-side tokens or the f.cu substring in lowercase artwork names.
fn has_top_side_marker(text: &str) -> bool {
    super::has_ascii_token(text, &["top", "front", "f"]) || text.contains("f.cu")
}

/// Look for whole back-side tokens or the b.cu substring in lowercase artwork names.
fn has_bottom_side_marker(text: &str) -> bool {
    super::has_ascii_token(text, &["bottom", "bot", "back", "b"]) || text.contains("b.cu")
}

/// Attach one package slug and message to the manifest check without a location,
/// polygon or geometric measurement.
fn package_violation(slug: &str, severity: Severity, message: &str) -> Violation {
    Violation::new(
        "file-manifest-readiness",
        severity,
        vec![format!("package:{slug}")],
        None,
        Vec::new(),
        Vec::new(),
        Some(message.to_string()),
    )
}

/// Exercise package policy, role inference, source attribution, X2 comparisons and
/// calendar boundaries using in-memory manifests.
#[cfg(test)]
mod tests {
    use crate::date::parse_iso_day;

    use super::{
        GerberRole, ManifestGerberLayer, ManifestInput, ManifestLayerRequirements,
        ManifestRequirements, check_generated_date_age, check_x2_creation_date_age,
        check_x2_creation_date_consistency, classify_file_function, classify_gerber_role,
        file_manifest_readiness, normalize_date_token,
    };

    /// Opposite-side directory names cannot contradict a role, even
    /// when source and label use different path separators.
    #[test]
    fn manifest_review_side_markers_belong_to_the_filename() {
        let mut top = layer("bottom/order.gtl");
        top.name = r"back\order".into();
        let mut bottom = layer(r"top\order.gbl");
        bottom.name = "front/order".into();
        let input = ManifestInput {
            gerber_layers: vec![top, bottom],
            ..Default::default()
        };
        assert!(
            !violation_slugs(&file_manifest_readiness(&input))
                .iter()
                .any(|slug| slug == "package:layer-side-name-conflict")
        );
    }

    /// A real conflict in the label still identifies the complete source path.
    #[test]
    fn manifest_review_retains_source_paths_in_conflicts() {
        let mut top = layer("orders/subset/order.gtl");
        top.name = r"front\order_bottom".into();
        let reports = file_manifest_readiness(&ManifestInput {
            gerber_layers: vec![top],
            ..Default::default()
        });
        let conflict = reports
            .iter()
            .find(|v| v.layers == ["package:layer-side-name-conflict"])
            .unwrap();
        assert!(
            conflict
                .message
                .as_deref()
                .unwrap()
                .contains("orders/subset/order.gtl")
        );
    }

    /// Release tags in enclosing directories cannot supply dates, layer
    /// counts or revisions, mark a file stale or rename the project.
    #[test]
    fn manifest_review_tags_ignore_packaging_directories() {
        for separator in ["/", r"\"] {
            let path =
                format!("Archive_1999_old_6L_revD_20240229{separator}Widget_2L_revA_20260301.gtl");
            assert_eq!(super::filename_layer_count_tag(&path), Some(2));
            assert_eq!(super::revision_tag(&path).as_deref(), Some("REVA"));
            assert_eq!(
                super::generated_date_tag(&path).as_deref(),
                Some("20260301")
            );
            assert_eq!(super::project_name_tag(&path).as_deref(), Some("widget"));
            assert!(!super::has_stale_name_token(&path));
            let input = ManifestInput {
                gerber_layers: vec![layer("Widget.gtl")],
                artifact_paths: vec![format!("old_4L{separator}Widget_bom.csv")],
                ..Default::default()
            };
            assert!(
                !violation_slugs(&file_manifest_readiness(&input))
                    .iter()
                    .any(|slug| matches!(
                        slug.as_str(),
                        "package:filename-copper-layer-parity"
                            | "package:mixed-project-names"
                            | "package:stale-artifact-name"
                    ))
            );
        }
    }

    /// An explicit copper side wins over the layer number and any
    /// extra qualifier. Keep the legacy L1 hint for unsided copper.
    #[test]
    fn manifest_review_respects_the_declared_copper_side() {
        for (function, role) in [
            ("Copper,L1,Bot", GerberRole::BottomCopper),
            ("Copper,L1,Inr", GerberRole::InnerCopper),
            ("Copper,L2,Inr,Top", GerberRole::InnerCopper),
            ("Copper,L2,Bot,Top", GerberRole::BottomCopper),
            ("Copper,L1", GerberRole::TopCopper),
        ] {
            assert_eq!(classify_file_function(function), Some(role), "{function}");
        }
    }

    /// Malformed X2 declarations cannot move a later field into an
    /// earlier slot and suppress the missing-copper error.
    #[test]
    fn manifest_review_empty_function_fields_cannot_supply_roles() {
        for value in ["Copper,,L1,Top", ",Copper,L1,Top", "Legend,,Top"] {
            let report = crate::gerber_metadata::parse_gerber_metadata_report(
                format!("%TF.FileFunction,{value}*%").as_bytes(),
            );
            assert_eq!(report.issues.len(), 1);
            let mut artwork = layer("opaque.gbr");
            artwork.file_function = report.metadata.file_function;
            assert_eq!(classify_gerber_role(&artwork), GerberRole::Other);
            let input = ManifestInput {
                gerber_layers: vec![artwork],
                ..Default::default()
            };
            assert!(
                file_manifest_readiness(&input)
                    .iter()
                    .any(|v| v.layers == ["package:missing-copper"]
                        && v.severity == crate::report::Severity::Error)
            );
        }
    }

    /// Preserve empty positions when comparing software, project and
    /// part evidence. Whitespace around a field remains insignificant.
    #[test]
    fn manifest_review_distinguishes_gaps_in_provenance() {
        let mut top = layer("top.gtl");
        let mut bottom = layer("bottom.gbl");
        top.generation_software = Some("Exporter, ,App,1".into());
        bottom.generation_software = Some("Exporter,App,1".into());
        top.part = Some("Other,,panel".into());
        bottom.part = Some("Other,panel".into());
        top.project_id = Some("Widget,,id,A".into());
        bottom.project_id = Some("Widget,id,A".into());
        let mut input = ManifestInput {
            gerber_layers: vec![top, bottom],
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));
        let expected = [
            "package:mixed-x2-generation-software",
            "package:mixed-x2-parts",
            "package:mixed-x2-project-ids",
        ];
        for slug in expected {
            assert!(slugs.iter().any(|s| s == slug), "{slug}");
        }
        input.gerber_layers[0].generation_software = Some("Exporter, App, 1".into());
        input.gerber_layers[0].project_id = Some("Widget, id, A".into());
        input.gerber_layers[0].part = Some("Other, panel".into());
        assert!(
            violation_slugs(&file_manifest_readiness(&input))
                .iter()
                .all(|s| !expected.contains(&s.as_str()))
        );
    }

    /// Unrelated digits cannot manufacture a calendar day. Retain
    /// compact days and compare ISO dates before timezone conversion.
    #[test]
    fn manifest_review_rejects_spurious_creation_dates() {
        for value in [
            "bad20240229",
            "2024-02-290",
            "2024-02-29extra",
            "2024-0x2-29",
        ] {
            assert_eq!(super::normalize_x2_creation_date(value), None, "{value}");
        }
        for value in ["20240229", "2024-02-29T23:00:00-08:00"] {
            assert_eq!(
                super::normalize_x2_creation_date(value).as_deref(),
                Some("20240229")
            );
        }
    }

    /// Ignore prose beginning with rev and read the value after the
    /// full revision label. A long compact revision remains usable.
    #[test]
    fn manifest_tags_review_words_do_not_override_revision_labels() {
        for word in [
            "review", "reviews", "revise", "revised", "reverse", "revert",
        ] {
            assert_eq!(super::revision_tag(&format!("Widget_{word}.csv")), None);
        }
        for path in ["Widget_Revision_ABCD1234.gbr", "Widget_revABCD1234.csv"] {
            assert_eq!(super::revision_tag(path).as_deref(), Some("REVABCD1234"));
        }
    }

    /// Ignore both styles of parent directory for layer labels and
    /// paths. Preserve X2 metadata precedence and the filename itself.
    #[test]
    fn gerber_parent_names_cannot_change_manifest_roles() {
        for prefix in ["board-outline/", r"top_copper\", "profile/board/"] {
            for (name, role) in [
                ("x.gbr", GerberRole::Other),
                ("x.GTL", GerberRole::TopCopper),
                ("board.B.Mask.gbr", GerberRole::BottomMask),
            ] {
                let mut source = layer(&format!("{prefix}{name}"));
                assert_eq!(classify_gerber_role(&source), role);
                source.file_function = Some("Paste,Bot".into());
                assert_eq!(classify_gerber_role(&source), GerberRole::BottomPaste);
            }
        }
    }

    /// A full two-sided handoff with a Gerber outline satisfies the default
    /// requirements.
    #[test]
    fn complete_gerber_package_with_full_manufacturing_roles_has_no_manifest_gaps() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("Gerber_TopCopperLayer.GTL"),
                layer("Gerber_BottomCopperLayer.GBL"),
                layer("Gerber_TopSolderMaskLayer.GTS"),
                layer("Gerber_BottomSolderMaskLayer.GBS"),
                layer("Gerber_TopSolderPasteLayer.GTP"),
                layer("Gerber_BottomSolderPasteLayer.GBP"),
                layer("Gerber_TopSilkscreenLayer.GTO"),
                layer("Gerber_BottomSilkscreenLayer.GBO"),
                layer("Gerber_BoardOutlineLayer.GKO"),
            ],
            has_board_outline: false,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };

        let violations = file_manifest_readiness(&input);
        assert!(violations.is_empty(), "{violations:#?}");
    }

    /// One top copper layer exposes each missing top companion, outline and drill
    /// independently.
    #[test]
    fn missing_production_deliverables_are_reported_independently() {
        let input = ManifestInput {
            gerber_layers: vec![layer("board-top.gtl")],
            has_board_outline: false,
            has_drill_data: false,
            ..Default::default()
        };

        let violations = file_manifest_readiness(&input);
        let layers = violations
            .iter()
            .flat_map(|violation| violation.layers.clone())
            .collect::<Vec<_>>();

        assert!(layers.contains(&"package:missing-board-outline".to_string()));
        assert!(layers.contains(&"package:missing-drill-data".to_string()));
        assert!(layers.contains(&"package:missing-top-mask".to_string()));
        assert!(layers.contains(&"package:missing-top-silkscreen".to_string()));
        assert!(layers.contains(&"package:missing-top-paste".to_string()));
    }

    /// Duplicate copper and paste roles must both survive aggregation.
    #[test]
    fn duplicate_role_detection_lists_conflicting_files() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("first.gtl"),
                layer("second-top-copper.gbr"),
                layer("outline.gko"),
                layer("top-mask.gts"),
                layer("top-silk.gto"),
                layer("top-solderpaste.gtp"),
                layer("top-solderpaste-backup.gtp"),
            ],
            has_board_outline: false,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };

        let violations = file_manifest_readiness(&input);

        assert!(violations.iter().any(|violation| {
            violation
                .layers
                .contains(&"package:duplicate-top-copper".to_string())
        }));

        assert!(violations.iter().any(|violation| {
            violation
                .layers
                .contains(&"package:duplicate-top-paste".to_string())
        }));
    }

    /// Two inner copper files may coexist with all outer artwork and a profile.
    #[test]
    fn complete_multi_role_package_with_mixed_layers_has_no_delivery_gaps() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("TopCopper.gtl"),
                layer("BottomCopper.gbl"),
                layer("Inner1.g2"),
                layer("Inner2.g3"),
                layer("TopMask.gts"),
                layer("BottomMask.gbs"),
                layer("TopPaste.gtp"),
                layer("BottomPaste.gbp"),
                layer("TopSilk.gto"),
                layer("BottomSilk.gbo"),
                layer("Profile-outline.gko"),
            ],
            has_board_outline: false,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };

        let violations = file_manifest_readiness(&input);
        assert!(violations.is_empty(), "{violations:#?}");
    }

    /// Report absent BOM and assembly files alongside excess centroid, netlist and
    /// routing files.
    #[test]
    fn production_readiness_files_require_exactly_one_input_each() {
        let input = ManifestInput {
            bom_file_count: 0,
            centroid_file_count: 2,
            netlist_file_count: 2,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 0,
            readme_file_count: 1,
            rout_drawing_file_count: 2,
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);
        let slugs = violations
            .iter()
            .flat_map(|violation| violation.layers.iter())
            .cloned()
            .collect::<Vec<_>>();

        assert!(slugs.contains(&"package:missing-bom".to_string()));
        assert!(slugs.contains(&"package:duplicate-centroid".to_string()));
        assert!(slugs.contains(&"package:missing-assembly-drawing".to_string()));
        assert!(slugs.contains(&"package:duplicate-netlist".to_string()));
        assert!(slugs.contains(&"package:duplicate-rout-drawing".to_string()));
    }

    /// Disabling four sidecar requirements permits their omission individually.
    #[test]
    fn optional_production_artifacts_do_not_report_missing_inputs() {
        let input = ManifestInput {
            gerber_layers: vec![layer("TopCopper.GTL")],
            has_board_outline: true,
            has_drill_data: true,
            required_artifacts: ManifestRequirements {
                bom: true,
                centroid: false,
                netlist: false,
                fab_drawing: true,
                assembly_drawing: false,
                readme: true,
                rout_drawing: false,
            },
            bom_file_count: 1,
            fab_drawing_file_count: 1,
            readme_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(!slugs.contains(&"package:missing-centroid".to_string()));
        assert!(!slugs.contains(&"package:missing-netlist".to_string()));
        assert!(!slugs.contains(&"package:missing-assembly-drawing".to_string()));
        assert!(!slugs.contains(&"package:missing-rout-drawing".to_string()));
    }

    /// Optional placement files remain subject to the single-copy rule.
    #[test]
    fn optional_production_artifacts_still_report_duplicate_inputs() {
        let input = ManifestInput {
            gerber_layers: vec![layer("TopCopper.GTL")],
            has_board_outline: true,
            has_drill_data: true,
            required_artifacts: ManifestRequirements {
                centroid: false,
                ..ManifestRequirements::default()
            },
            bom_file_count: 1,
            centroid_file_count: 2,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:duplicate-centroid".to_string()));
    }

    /// Disabling top, outline and drill requirements permits a bare top layer.
    #[test]
    fn optional_layer_roles_do_not_report_missing_layers() {
        let input = ManifestInput {
            gerber_layers: vec![layer("TopCopper.GTL")],
            required_layers: ManifestLayerRequirements {
                board_outline: false,
                drill_data: false,
                top_mask: false,
                bottom_mask: true,
                top_paste: false,
                bottom_paste: true,
                top_silkscreen: false,
                bottom_silkscreen: true,
            },
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(!slugs.contains(&"package:missing-board-outline".to_string()));
        assert!(!slugs.contains(&"package:missing-drill-data".to_string()));
        assert!(!slugs.contains(&"package:missing-top-mask".to_string()));
        assert!(!slugs.contains(&"package:missing-top-paste".to_string()));
        assert!(!slugs.contains(&"package:missing-top-silkscreen".to_string()));
    }

    /// An optional top paste role can still conflict with its backup copy.
    #[test]
    fn optional_layer_roles_still_report_duplicate_layers() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("TopCopper.GTL"),
                layer("TopPaste.GTP"),
                layer("TopPaste-backup.GTP"),
            ],
            required_layers: ManifestLayerRequirements {
                top_paste: false,
                ..ManifestLayerRequirements::default()
            },
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:duplicate-top-paste".to_string()));
    }

    /// Check three observed copper layers against a four-layer declaration.
    #[test]
    fn declared_copper_layer_count_is_checked_against_manifest() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("TopCopper.GTL"),
                layer("BottomCopper.GBL"),
                layer("Inner1.G2"),
            ],
            declared_copper_layer_count: Some(4),
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);
        let slugs = violations
            .iter()
            .flat_map(|violation| violation.layers.iter())
            .cloned()
            .collect::<Vec<_>>();

        assert!(slugs.contains(&"package:declared-copper-layer-parity".to_string()));
    }

    /// The KiCad mismatch message must include the observed two-layer count.
    #[test]
    fn kicad_and_gerber_copper_layer_counts_are_compared() {
        let input = ManifestInput {
            gerber_layers: vec![layer("TopCopper.GTL"), layer("BottomCopper.GBL")],
            kicad_copper_layer_count: Some(4),
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);
        let slugs = violations
            .iter()
            .flat_map(|violation| violation.layers.iter())
            .cloned()
            .collect::<Vec<_>>();

        assert!(slugs.contains(&"package:copper-layer-parity".to_string()));
        assert!(violations.iter().any(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("exposes 2"))
        }));
    }

    /// Report the four-layer filename claim alongside a two-layer stack.
    #[test]
    fn filename_layer_count_tags_are_checked_against_manifest_stack() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("Widget_4layer_TopCopper.GTL"),
                layer("Widget_4layer_BottomCopper.GBL"),
                layer("Widget_4layer_TopMask.GTS"),
                layer("Widget_4layer_BottomMask.GBS"),
                layer("Widget_4layer_TopPaste.GTP"),
                layer("Widget_4layer_BottomPaste.GBP"),
                layer("Widget_4layer_TopSilk.GTO"),
                layer("Widget_4layer_BottomSilk.GBO"),
                layer("Widget_4layer_Outline.GKO"),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);
        let slugs = violation_slugs(&violations);

        assert!(slugs.contains(&"package:filename-copper-layer-parity".to_string()));
        assert!(violations.iter().any(|violation| {
            violation.message.as_deref().is_some_and(|message| {
                message.contains("filename layer-count tag (4)") && message.contains("observed")
            })
        }));
    }

    /// Conflicting four- and six-layer names preclude a unique filename comparison.
    #[test]
    fn conflicting_filename_layer_count_tags_are_reported() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("Widget_4layer_TopCopper.GTL"),
                layer("Widget_6layer_BottomCopper.GBL"),
                layer("Widget_4layer_TopMask.GTS"),
                layer("Widget_6layer_BottomMask.GBS"),
                layer("Widget_4layer_TopPaste.GTP"),
                layer("Widget_6layer_BottomPaste.GBP"),
                layer("Widget_4layer_TopSilk.GTO"),
                layer("Widget_6layer_BottomSilk.GBO"),
                layer("Widget_4layer_Outline.GKO"),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);
        let slugs = violation_slugs(&violations);

        assert!(slugs.contains(&"package:filename-layer-count-conflict".to_string()));
        assert!(!slugs.contains(&"package:filename-copper-layer-parity".to_string()));
    }

    /// With top copper only, report all orphan back outputs and the single-sided
    /// ambiguity.
    #[test]
    fn orphan_side_outputs_are_reported_without_matching_copper() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("TopCopper.GTL"),
                layer("BottomSolderMask.GBS"),
                layer("BottomSilkscreen.GBO"),
                layer("BottomPaste.GBP"),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:orphan-bottom-mask".to_string()));
        assert!(slugs.contains(&"package:orphan-bottom-silkscreen".to_string()));
        assert!(slugs.contains(&"package:orphan-bottom-paste".to_string()));
        assert!(slugs.contains(&"package:ambiguous-single-copper-with-bottom-outputs".to_string()));
    }

    /// With back copper only, report all orphan front outputs and the single-sided
    /// ambiguity.
    #[test]
    fn bottom_single_copper_with_top_outputs_is_reported() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("BottomCopper.GBL"),
                layer("TopSolderMask.GTS"),
                layer("TopSilkscreen.GTO"),
                layer("TopPaste.GTP"),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:orphan-top-mask".to_string()));
        assert!(slugs.contains(&"package:orphan-top-silkscreen".to_string()));
        assert!(slugs.contains(&"package:orphan-top-paste".to_string()));
        assert!(slugs.contains(&"package:ambiguous-single-copper-with-top-outputs".to_string()));
    }

    /// Paste needs a mask review even when the missing-mask requirement is disabled.
    #[test]
    fn paste_without_matching_mask_is_reported_even_when_mask_is_optional() {
        let input = ManifestInput {
            gerber_layers: vec![layer("TopCopper.GTL"), layer("TopPaste.GTP")],
            required_layers: ManifestLayerRequirements {
                top_mask: false,
                top_silkscreen: false,
                board_outline: false,
                drill_data: false,
                ..ManifestLayerRequirements::default()
            },
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:top-paste-without-mask".to_string()));
        assert!(!slugs.contains(&"package:missing-top-mask".to_string()));
    }

    /// Detect contradictory side markers independently on copper and mask.
    #[test]
    fn layer_name_side_conflicts_are_reported() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("Widget_B_Cu.gtl"),
                layer("Widget_top_layer.gbs"),
                layer("Widget_EdgeCuts.gko"),
            ],
            has_board_outline: false,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);

        assert!(
            violation_slugs(&violations)
                .iter()
                .filter(|slug| *slug == "package:layer-side-name-conflict")
                .count()
                >= 2
        );
    }

    /// An inner layer alone supports neither outer mask and lacks both outer
    /// conductors.
    #[test]
    fn inner_copper_without_outer_stack_is_reported() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("Inner1.G2"),
                layer("TopSolderMask.GTS"),
                layer("BottomSolderMask.GBS"),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:inner-copper-without-outer-stack".to_string()));
        assert!(slugs.contains(&"package:orphan-top-mask".to_string()));
        assert!(slugs.contains(&"package:orphan-bottom-mask".to_string()));
    }

    /// Count both outer layers and one inner layer when warning about odd stacks.
    #[test]
    fn odd_copper_layer_stack_is_reported() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("TopCopper.GTL"),
                layer("Inner1.G2"),
                layer("BottomCopper.GBL"),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:odd-copper-layer-stack".to_string()));
    }

    /// Exercise keyword, extension, label and unknown fallback paths across all
    /// artwork roles.
    #[test]
    fn role_classification_handles_multiple_naming_patterns_across_keywords_and_extensions() {
        let samples = [
            (layer("TopCopperLayer.gtl"), GerberRole::TopCopper),
            (layer("front copper"), GerberRole::TopCopper),
            (layer("B.Cu"), GerberRole::BottomCopper),
            (layer("back copper"), GerberRole::BottomCopper),
            (layer("in1.g2"), GerberRole::InnerCopper),
            (layer("inner1.g3"), GerberRole::InnerCopper),
            (layer("top-solder-mask.gts"), GerberRole::TopMask),
            (layer("bottom-soldermask"), GerberRole::BottomMask),
            (layer("top paste .GTP"), GerberRole::TopPaste),
            (layer("bottom-paste.gpb"), GerberRole::BottomPaste),
            (layer("TopSilkScreen.gto"), GerberRole::TopSilk),
            (layer("B.Silk screen"), GerberRole::BottomSilk),
            (layer("Edge.Cuts"), GerberRole::Outline),
            (layer("profile.GKO"), GerberRole::Outline),
            (layer("random-layer"), GerberRole::Other),
        ];

        for (layer, expected) in samples {
            assert_eq!(
                classify_gerber_role(&layer),
                expected,
                "mismatch for {}",
                layer.source_path
            );
        }
    }

    /// X2 declarations alone can describe a complete four-layer package with opaque
    /// names.
    #[test]
    fn x2_file_function_attributes_classify_opaque_layer_names() {
        let input = ManifestInput {
            gerber_layers: vec![
                x2_layer("Widget_opaque01.gbr", "Copper,L1,Top", "Positive"),
                x2_layer("Widget_opaque02.gbr", "Copper,L2,Inr,Plane", "Positive"),
                x2_layer("Widget_opaque03.gbr", "Copper,L3,Inr,Signal", "Positive"),
                x2_layer("Widget_opaque04.gbr", "Copper,L4,Bot", "Positive"),
                x2_layer("Widget_opaque05.gbr", "Soldermask,Top", "Negative"),
                x2_layer("Widget_opaque06.gbr", "Soldermask,Bot", "Negative"),
                x2_layer("Widget_opaque07.gbr", "Paste,Top", "Positive"),
                x2_layer("Widget_opaque08.gbr", "Paste,Bot", "Positive"),
                x2_layer("Widget_opaque09.gbr", "Legend,Top", "Positive"),
                x2_layer("Widget_opaque10.gbr", "Legend,Bot", "Positive"),
                x2_layer("Widget_opaque11.gbr", "Profile,NP", "Positive"),
            ],
            has_board_outline: false,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };

        let violations = file_manifest_readiness(&input);
        assert!(violations.is_empty(), "{violations:#?}");
    }

    /// List missing role evidence when only one layer declares its function.
    #[test]
    fn partial_x2_file_function_role_evidence_is_reported() {
        let input = ManifestInput {
            gerber_layers: vec![
                x2_layer("Widget_opaque01.gbr", "Copper,L1,Top", "Positive"),
                layer("Widget_B_Cu.gbl"),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:partial-x2-file-function-evidence".to_string()));
    }

    /// Negative inner copper needs CAM review with the plane path in the report.
    #[test]
    fn negative_x2_copper_file_polarity_is_reported() {
        let input = ManifestInput {
            gerber_layers: vec![
                x2_layer("plane.gbr", "Copper,L2,Inr,Plane", "Negative"),
                x2_layer("top.gbr", "Copper,L1,Top", "Positive"),
                x2_layer("bottom.gbr", "Copper,L4,Bot", "Positive"),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            required_layers: ManifestLayerRequirements {
                top_mask: false,
                bottom_mask: false,
                top_paste: false,
                bottom_paste: false,
                top_silkscreen: false,
                bottom_silkscreen: false,
                ..ManifestLayerRequirements::default()
            },
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);

        assert!(
            violation_slugs(&violations)
                .contains(&"package:negative-copper-file-polarity".to_string())
        );
        assert!(violations.iter().any(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("plane.gbr"))
        }));
    }

    /// A missing declaration and mixed copper polarities must produce independent
    /// warnings.
    #[test]
    fn partial_and_mixed_x2_file_polarity_evidence_is_reported() {
        let input = ManifestInput {
            gerber_layers: vec![
                x2_layer("top.gbr", "Copper,L1,Top", "Positive"),
                x2_layer("plane.gbr", "Copper,L2,Inr,Plane", "Negative"),
                layer("bottom.gbr"),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            required_layers: ManifestLayerRequirements {
                top_mask: false,
                bottom_mask: false,
                top_paste: false,
                bottom_paste: false,
                top_silkscreen: false,
                bottom_silkscreen: false,
                ..ManifestLayerRequirements::default()
            },
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);
        let slugs = violation_slugs(&violations);

        assert!(slugs.contains(&"package:partial-x2-file-polarity-evidence".to_string()));
        assert!(slugs.contains(&"package:mixed-x2-file-polarities".to_string()));
        assert!(violations.iter().any(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("bottom.gbr"))
        }));
    }

    /// Identify the back file lacking the front layer’s coordinate declaration.
    #[test]
    fn partial_x2_same_coordinates_evidence_is_reported() {
        let mut top = x2_layer("Widget_top.gbr", "Copper,L1,Top", "Positive");
        top.same_coordinates = Some("PX1".to_string());
        let bottom = x2_layer("Widget_bottom.gbr", "Copper,L2,Bot", "Positive");
        let input = ManifestInput {
            gerber_layers: vec![top, bottom],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            required_layers: ManifestLayerRequirements {
                top_mask: false,
                bottom_mask: false,
                top_paste: false,
                bottom_paste: false,
                top_silkscreen: false,
                bottom_silkscreen: false,
                ..ManifestLayerRequirements::default()
            },
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);

        assert!(
            violation_slugs(&violations)
                .contains(&"package:partial-same-coordinates-evidence".to_string())
        );
        assert!(violations.iter().any(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("Widget_bottom.gbr"))
        }));
    }

    /// Distinct coordinate identifiers disagree despite complete declaration coverage.
    #[test]
    fn mixed_x2_same_coordinates_identifiers_are_reported() {
        let mut top = x2_layer("Widget_top.gbr", "Copper,L1,Top", "Positive");
        top.same_coordinates = Some("PX1".to_string());
        let mut bottom = x2_layer("Widget_bottom.gbr", "Copper,L2,Bot", "Positive");
        bottom.same_coordinates = Some("PX2".to_string());
        let input = ManifestInput {
            gerber_layers: vec![top, bottom],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            required_layers: ManifestLayerRequirements {
                top_mask: false,
                bottom_mask: false,
                top_paste: false,
                bottom_paste: false,
                top_silkscreen: false,
                bottom_silkscreen: false,
                ..ManifestLayerRequirements::default()
            },
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:mixed-same-coordinates-identifiers".to_string()));
        assert!(!slugs.contains(&"package:partial-same-coordinates-evidence".to_string()));
    }

    /// Check outer and inner copper, sided companions, profile and unknown X2
    /// functions.
    #[test]
    fn file_function_parser_maps_standard_fabrication_roles() {
        let cases = [
            ("Copper,L1,Top", Some(GerberRole::TopCopper)),
            ("Copper,L4,Bot", Some(GerberRole::BottomCopper)),
            ("Copper,L2,Inr,Plane", Some(GerberRole::InnerCopper)),
            ("Soldermask,Top", Some(GerberRole::TopMask)),
            ("Paste,Bot", Some(GerberRole::BottomPaste)),
            ("Legend,Top", Some(GerberRole::TopSilk)),
            ("Profile,NP", Some(GerberRole::Outline)),
            ("Drillmap", None),
        ];

        for (file_function, expected) in cases {
            assert_eq!(classify_file_function(file_function), expected);
        }
    }

    /// Keep the ordered list of all conflicting top copper paths in one warning.
    #[test]
    fn duplicate_role_message_lists_all_conflicting_paths() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("primary-top.gtl"),
                layer("secondary-top-copper.gbr"),
                layer("alt-top-copper.gbr"),
                layer("top_mask.gts"),
                layer("top_mask_backup.gts"),
            ],
            has_board_outline: false,
            has_drill_data: true,
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);
        let duplicate = violations
            .iter()
            .find(|violation| {
                violation
                    .layers
                    .iter()
                    .any(|layer| layer == "package:duplicate-top-copper")
            })
            .expect("top copper duplicate warning should be emitted");
        let message = duplicate
            .message
            .as_ref()
            .expect("duplicate-top-copper should include a message");
        let source_paths = input
            .gerber_layers
            .iter()
            .filter_map(|layer| {
                (classify_gerber_role(layer) == GerberRole::TopCopper)
                    .then_some(layer.source_path.as_str())
                    .map(str::to_owned)
            })
            .collect::<Vec<_>>()
            .join(", ");

        assert!(message.contains(&source_paths));
    }

    /// Unrecognized inputs leave copper missing without inventing top mask
    /// requirements.
    #[test]
    fn manifest_allows_other_layers_without_manifest_gap_when_non_required_roles_are_unavailable() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("random_a.ly1"),
                layer("random_b.ly2"),
                layer("readme.txt"),
            ],
            has_board_outline: true,
            has_drill_data: true,
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);

        let warnings = violations
            .iter()
            .map(|violation| violation.layers.join(","))
            .collect::<Vec<_>>();

        assert!(
            warnings
                .iter()
                .any(|value| value.contains("package:missing-copper"))
        );
        assert!(
            !warnings
                .iter()
                .any(|value| value.contains("package:missing-board-outline"))
        );
        assert!(
            !warnings
                .iter()
                .any(|value| value.contains("package:missing-drill-data"))
        );
        assert!(
            !warnings
                .iter()
                .any(|value| value.contains("package:missing-top-mask"))
        );
    }

    /// A BOM at revision B conflicts with revision A artwork and placement data.
    #[test]
    fn mixed_revision_tags_are_reported_across_layers_and_artifacts() {
        let input = ManifestInput {
            gerber_layers: vec![layer("Widget_revA_F_Cu.gtl"), layer("Widget_revA_B_Cu.gbl")],
            artifact_paths: vec![
                "Widget_revB_bom.csv".to_string(),
                "Widget_revA_centroid.csv".to_string(),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);

        assert!(violations.iter().any(|violation| {
            violation
                .layers
                .contains(&"package:mixed-revisions".to_string())
        }));
    }

    /// Report both normalized days when a placement date differs from the artwork.
    #[test]
    fn mixed_generated_date_tags_are_reported_across_layers_and_artifacts() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("Widget_20260501_F_Cu.gtl"),
                layer("Widget_20260501_B_Cu.gbl"),
            ],
            artifact_paths: vec![
                "Widget_2026-05-01_bom.csv".to_string(),
                "Widget_2026-05-03_centroid.csv".to_string(),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);

        assert!(violations.iter().any(|violation| {
            violation
                .layers
                .contains(&"package:mixed-generated-dates".to_string())
        }));
        assert!(violations.iter().any(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("20260501") && message.contains("20260503"))
        }));
    }

    /// Compact, hyphenated and underscored spellings of the same day agree.
    #[test]
    fn matching_generated_date_tags_do_not_warn() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("Widget_20260501_F_Cu.gtl"),
                layer("Widget_2026-05-01_B_Cu.gbl"),
            ],
            artifact_paths: vec!["Widget_2026_05_01_bom.csv".to_string()],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(!slugs.contains(&"package:mixed-generated-dates".to_string()));
    }

    /// Reject February 29 in an ordinary year and retain it in a leap year.
    #[test]
    fn impossible_generated_date_tags_are_ignored_as_dates() {
        assert_eq!(normalize_date_token("20260229"), None);
        assert_eq!(
            normalize_date_token("20240229"),
            Some("20240229".to_string())
        );
    }

    /// At a fixed reference day, report old and future filenames separately.
    #[test]
    fn stale_and_future_generated_dates_are_reported() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("Widget_20260101_F_Cu.gtl"),
                layer("Widget_20260514_B_Cu.gbl"),
                layer("Widget_20260513_GKO.gko"),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let mut violations = Vec::new();

        check_generated_date_age(&input, parse_iso_day("2026-05-13"), 90, &mut violations);
        let slugs = violation_slugs(&violations);

        assert!(slugs.contains(&"package:stale-generated-date".to_string()));
        assert!(slugs.contains(&"package:future-generated-date".to_string()));
        assert!(violations.iter().any(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("20260101"))
        }));
    }

    /// A seven-day window flags a twelve-day-old filename.
    #[test]
    fn configured_generated_date_freshness_window_is_applied() {
        let input = ManifestInput {
            gerber_layers: vec![layer("Widget_20260501_F_Cu.gtl")],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let mut violations = Vec::new();

        check_generated_date_age(&input, parse_iso_day("2026-05-13"), 7, &mut violations);
        let slugs = violation_slugs(&violations);

        assert!(slugs.contains(&"package:stale-generated-date".to_string()));
    }

    /// Opaque names still admit independent mixed, stale and future X2 day findings.
    #[test]
    fn x2_creation_dates_are_checked_for_mixed_stale_and_future_outputs() {
        let mut old_top = layer("opaque-top.gbr");
        old_top.creation_date = Some("2026-01-01T08:00:00Z".to_string());
        let mut fresh_bottom = layer("opaque-bottom.gbr");
        fresh_bottom.creation_date = Some("2026-05-14T08:00:00Z".to_string());
        let mut future_outline = layer("opaque-outline.gbr");
        future_outline.creation_date = Some("2026-05-18T08:00:00Z".to_string());
        let input = ManifestInput {
            gerber_layers: vec![old_top, fresh_bottom, future_outline],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let mut violations = Vec::new();

        check_x2_creation_date_consistency(&input, &mut violations);
        check_x2_creation_date_age(&input, parse_iso_day("2026-05-13"), 90, &mut violations);
        let slugs = violation_slugs(&violations);

        assert!(slugs.contains(&"package:mixed-x2-creation-dates".to_string()));
        assert!(slugs.contains(&"package:stale-x2-creation-date".to_string()));
        assert!(slugs.contains(&"package:future-x2-creation-date".to_string()));
    }

    /// Mixed Single and Array intent can coexist with missing part evidence.
    #[test]
    fn x2_part_intent_gaps_are_reported() {
        let mut top = layer("top.gbr");
        top.part = Some("Single".to_string());
        let mut bottom = layer("bottom.gbr");
        bottom.part = Some("Array".to_string());
        let input = ManifestInput {
            gerber_layers: vec![top, bottom, layer("coupon.gbr")],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:partial-x2-part-evidence".to_string()));
        assert!(slugs.contains(&"package:mixed-x2-parts".to_string()));
    }

    /// Trimming whitespace around an Other description preserves agreement.
    #[test]
    fn x2_part_normalization_allows_consistent_other_values() {
        let mut top = layer("top.gbr");
        top.part = Some("Other, impedance coupon carrier".to_string());
        let mut bottom = layer("bottom.gbr");
        bottom.part = Some("Other,impedance coupon carrier".to_string());
        let input = ManifestInput {
            gerber_layers: vec![top, bottom],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(!slugs.contains(&"package:mixed-x2-parts".to_string()));
    }

    /// Two tool versions disagree even when a third layer omits the declaration.
    #[test]
    fn x2_generation_software_provenance_gaps_are_reported() {
        let mut top = layer("top.gbr");
        top.generation_software = Some("KiCad, KiCad, 9.0".to_string());
        let mut bottom = layer("bottom.gbr");
        bottom.generation_software = Some("KiCad,KiCad,8.0".to_string());
        let input = ManifestInput {
            gerber_layers: vec![top, bottom, layer("outline.gbr")],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:partial-x2-generation-software-evidence".to_string()));
        assert!(slugs.contains(&"package:mixed-x2-generation-software".to_string()));
    }

    /// A changed revision matters even with identical project name and identifier.
    #[test]
    fn x2_project_id_revision_gaps_are_reported() {
        let mut top = layer("top.gbr");
        top.project_id = Some("Widget,550e8400-e29b-41d4-a716-446655440000,A".to_string());
        let mut bottom = layer("bottom.gbr");
        bottom.project_id = Some("Widget,550e8400-e29b-41d4-a716-446655440000,B".to_string());
        let input = ManifestInput {
            gerber_layers: vec![top, bottom, layer("outline.gbr")],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:partial-x2-project-id-evidence".to_string()));
        assert!(slugs.contains(&"package:mixed-x2-project-ids".to_string()));
    }

    /// A single declared digest leaves the other file without checksum evidence.
    #[test]
    fn x2_md5_integrity_evidence_gaps_are_reported() {
        let mut top = layer("top.gbr");
        top.md5 = Some("d41d8cd98f00b204e9800998ecf8427e".to_string());
        let input = ManifestInput {
            gerber_layers: vec![top, layer("bottom.gbr")],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:partial-x2-md5-evidence".to_string()));
    }

    /// Different per-file digests satisfy the presence check without validating the
    /// bytes.
    #[test]
    fn x2_md5_integrity_evidence_is_clean_when_all_layers_have_checksums() {
        let mut top = layer("top.gbr");
        top.md5 = Some("d41d8cd98f00b204e9800998ecf8427e".to_string());
        let mut bottom = layer("bottom.gbr");
        bottom.md5 = Some("0cc175b9c0f1b6a831c399e269772661".to_string());
        let input = ManifestInput {
            gerber_layers: vec![top, bottom],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(!slugs.contains(&"package:partial-x2-md5-evidence".to_string()));
    }

    /// Name both project hints when a BOM appears to belong to another job.
    #[test]
    fn mixed_project_name_tags_are_reported_across_layers_and_artifacts() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("Widget_revA_20260501_F_Cu.gtl"),
                layer("Widget_revA_20260501_B_Cu.gbl"),
            ],
            artifact_paths: vec![
                "Gizmo_revA_20260501_bom.csv".to_string(),
                "Widget_revA_20260501_centroid.csv".to_string(),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);

        assert!(violations.iter().any(|violation| {
            violation
                .layers
                .contains(&"package:mixed-project-names".to_string())
        }));
        assert!(violations.iter().any(|violation| {
            violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("widget") && message.contains("gizmo"))
        }));
    }

    /// A common project name survives distinct artwork and sidecar suffixes.
    #[test]
    fn matching_project_name_tags_do_not_warn() {
        let input = ManifestInput {
            gerber_layers: vec![layer("Widget_revA_F_Cu.gtl"), layer("Widget_revA_B_Cu.gbl")],
            artifact_paths: vec![
                "Widget_revA_bom.csv".to_string(),
                "Widget_revA_centroid.csv".to_string(),
            ],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(!slugs.contains(&"package:mixed-project-names".to_string()));
    }

    /// Report a backup BOM while leaving the solder mask filename unflagged.
    #[test]
    fn stale_artifact_name_tokens_are_reported_without_matching_solder_substrings() {
        let input = ManifestInput {
            gerber_layers: vec![
                layer("Widget_revA_TopSolderMask.gts"),
                layer("Widget_revA_TopCopper.gtl"),
            ],
            artifact_paths: vec!["Widget_revA_bom_backup.csv".to_string()],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let violations = file_manifest_readiness(&input);

        assert!(violations.iter().any(|violation| {
            violation
                .layers
                .contains(&"package:stale-artifact-name".to_string())
        }));
        assert!(violations.iter().all(|violation| {
            !violation
                .message
                .as_deref()
                .is_some_and(|message| message.contains("TopSolderMask"))
        }));
    }

    /// Different unit labels and coordinate formats need independent review.
    #[test]
    fn mixed_gerber_image_setup_is_reported() {
        let mut top = layer("Widget_F_Cu.gtl");
        top.units = Some("millimeters".to_string());
        top.coordinate_format = Some("4:6".to_string());
        let mut bottom = layer("Widget_B_Cu.gbl");
        bottom.units = Some("inches".to_string());
        bottom.coordinate_format = Some("2:6".to_string());
        let input = ManifestInput {
            gerber_layers: vec![top, bottom],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:mixed-gerber-units".to_string()));
        assert!(slugs.contains(&"package:mixed-gerber-coordinate-format".to_string()));
    }

    /// One undeclared layer can leave both image setup attributes incomplete.
    #[test]
    fn partial_gerber_image_setup_evidence_is_reported() {
        let mut top = layer("Widget_F_Cu.gtl");
        top.units = Some("millimeters".to_string());
        top.coordinate_format = Some("4:6".to_string());
        let input = ManifestInput {
            gerber_layers: vec![top, layer("Widget_B_Cu.gbl")],
            has_board_outline: true,
            has_drill_data: true,
            bom_file_count: 1,
            centroid_file_count: 1,
            netlist_file_count: 1,
            fab_drawing_file_count: 1,
            assembly_drawing_file_count: 1,
            readme_file_count: 1,
            rout_drawing_file_count: 1,
            ..Default::default()
        };
        let slugs = violation_slugs(&file_manifest_readiness(&input));

        assert!(slugs.contains(&"package:partial-gerber-unit-evidence".to_string()));
        assert!(slugs.contains(&"package:partial-gerber-coordinate-format-evidence".to_string()));
    }

    /// Use the same label and source path with no X2 declarations.
    fn layer(path: &str) -> ManifestGerberLayer {
        ManifestGerberLayer {
            name: path.to_string(),
            source_path: path.to_string(),
            part: None,
            file_function: None,
            file_polarity: None,
            same_coordinates: None,
            creation_date: None,
            generation_software: None,
            project_id: None,
            md5: None,
            units: None,
            coordinate_format: None,
        }
    }

    /// Build an artwork fixture with just the supplied X2 role and polarity
    /// declarations.
    fn x2_layer(path: &str, file_function: &str, file_polarity: &str) -> ManifestGerberLayer {
        ManifestGerberLayer {
            name: path.to_string(),
            source_path: path.to_string(),
            part: None,
            file_function: Some(file_function.to_string()),
            file_polarity: Some(file_polarity.to_string()),
            same_coordinates: None,
            creation_date: None,
            generation_software: None,
            project_id: None,
            md5: None,
            units: None,
            coordinate_format: None,
        }
    }

    /// Collect every layer tag in report order, retaining repeated warnings for count
    /// assertions.
    fn violation_slugs(violations: &[crate::report::Violation]) -> Vec<String> {
        violations
            .iter()
            .flat_map(|violation| violation.layers.iter().cloned())
            .collect()
    }
}
