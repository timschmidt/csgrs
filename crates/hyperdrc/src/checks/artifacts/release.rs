//! Check drawing metadata, filenames and release identifiers without opening files.

use super::*;

/// Expected drawing role controls size, suffix and naming advice.
#[derive(Copy, Clone)]
pub(super) enum DrawingKind {
    /// Board fabrication drawing or plot.
    Fabrication,
    /// Placement or assembly drawing, including common raster formats.
    Assembly,
    /// Routing, scoring or panel drawing, including outline layers.
    Rout,
}

/// File role for path checks, including free-form notes that have no table schema.
#[derive(Copy, Clone)]
pub(super) enum TextArtifactKind {
    /// Parts and procurement table.
    Bom,
    /// Pick-and-place table or position export.
    Centroid,
    /// Connectivity or test sidecar.
    Netlist,
    /// Free-form manufacturing and release notes.
    Readme,
}

/// Flag empty files and nonempty drawings below 64 bytes. Check extension and role name
/// independently of byte count.
pub(super) fn analyze_file_artifacts(
    artifacts: &[FileArtifact],
    kind: DrawingKind,
) -> Vec<Violation> {
    let mut violations = Vec::new();
    for artifact in artifacts {
        if artifact.byte_len == 0 {
            violations.push(artifact_violation(
                &artifact.path,
                Some(format!("{} artifact is empty", kind.name())),
            ));
        } else if artifact.byte_len < 64 {
            violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "{} artifact is only {} bytes; this looks like a placeholder rather than a usable drawing",
                    kind.name(),
                    artifact.byte_len
                )),
            ));
        }

        let extension = path_extension(&artifact.path);
        if !kind.allowed_extensions().contains(&extension.as_str()) {
            violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "{} artifact extension {:?} is not a common supported drawing/package format",
                    kind.name(),
                    extension
                )),
            ));
        }

        if !filename_has_any(&artifact.path, kind.filename_tokens()) {
            violations.push(artifact_violation(
                &artifact.path,
                Some(format!(
                    "{} artifact filename does not include an expected role token such as {}",
                    kind.name(),
                    kind.filename_tokens().join(", ")
                )),
            ));
        }
    }

    violations
}

/// Collect role labels for each date and revision found in stems and note text. Warn when
/// more than one distinct value is present.
pub(super) fn analyze_release_marker_consistency(markers: &[(String, String)]) -> Vec<Violation> {
    let mut violations = Vec::new();
    let mut revisions = BTreeMap::<String, BTreeSet<String>>::new();
    let mut dates = BTreeMap::<String, BTreeSet<String>>::new();

    for (label, text) in markers {
        for revision in extract_revision_markers(text) {
            revisions.entry(revision).or_default().insert(label.clone());
        }
        for date in extract_date_markers(text) {
            dates.entry(date).or_default().insert(label.clone());
        }
    }

    if revisions.len() > 1 {
        violations.push(artifact_violation(
            "release-marker-consistency",
            Some(format!(
                "release artifacts mention multiple revision markers: {}",
                describe_marker_map(&revisions)
            )),
        ));
    }
    if dates.len() > 1 {
        violations.push(artifact_violation(
            "release-marker-consistency",
            Some(format!(
                "release artifacts mention multiple generated/release dates: {}",
                describe_marker_map(&dates)
            )),
        ));
    }

    violations
}

/// List sorted keys with their associated roles or references for deterministic review
/// messages.
pub(super) fn describe_marker_map(markers: &BTreeMap<String, BTreeSet<String>>) -> String {
    markers
        .iter()
        .map(|(marker, labels)| format!("{marker} in {}", join_set(labels)))
        .collect::<Vec<_>>()
        .join("; ")
}

/// Normalize separate revision labels, short rev suffixes and numeric v tags. Exclude common
/// prose words beginning with rev.
pub(super) fn extract_revision_markers(text: &str) -> BTreeSet<String> {
    let tokens = release_tokens(text);
    let mut revisions = BTreeSet::new();
    for (index, token) in tokens.iter().enumerate() {
        if matches!(token.as_str(), "rev" | "revision" | "version") {
            if let Some(next) = tokens.get(index + 1)
                && looks_like_revision_value(next)
            {
                revisions.insert(format!("rev{}", next.to_ascii_uppercase()));
            }
        } else if let Some(suffix) = token.strip_prefix("rev")
            && !matches!(
                token.as_str(),
                "review" | "reviews" | "revise" | "revised" | "reverse" | "revert"
            )
            && looks_like_compact_revision_suffix(suffix)
        {
            revisions.insert(format!("rev{}", suffix.to_ascii_uppercase()));
        } else if let Some(suffix) = token.strip_prefix('v')
            && suffix.chars().next().is_some_and(|ch| ch.is_ascii_digit())
            && looks_like_revision_value(suffix)
        {
            revisions.insert(format!("rev{}", suffix.to_ascii_uppercase()));
        }
    }
    revisions
}

/// Accept one to eight ASCII alphanumerics as the token following a revision label.
fn looks_like_revision_value(value: &str) -> bool {
    let len = value.len();
    (1..=8).contains(&len) && value.chars().all(|ch| ch.is_ascii_alphanumeric())
}

/// Restrict the part attached to rev to one through four ASCII alphanumerics.
fn looks_like_compact_revision_suffix(value: &str) -> bool {
    let len = value.len();
    (1..=4).contains(&len) && value.chars().all(|ch| ch.is_ascii_alphanumeric())
}

/// Collect distinct compact or separated Gregorian calendar dates in normalized
/// year-month-day order.
fn extract_date_markers(text: &str) -> BTreeSet<String> {
    let tokens = release_tokens(text);
    let mut dates = BTreeSet::new();
    for (index, token) in tokens.iter().enumerate() {
        if token.len() == 8 && token.chars().all(|ch| ch.is_ascii_digit()) {
            let year = &token[0..4];
            let month = &token[4..6];
            let day = &token[6..8];
            if is_plausible_date_parts(year, month, day) {
                dates.insert(format!("{year}-{month}-{day}"));
            }
        }
        if token.len() == 4
            && token.chars().all(|ch| ch.is_ascii_digit())
            && let (Some(month), Some(day)) = (tokens.get(index + 1), tokens.get(index + 2))
            && is_plausible_date_parts(token, month, day)
        {
            dates.insert(format!("{token}-{month:0>2}-{day:0>2}"));
        }
    }
    dates
}

/// Validate calendar days in 2000–2099 with one or two digits per month and day.
fn is_plausible_date_parts(year: &str, month: &str, day: &str) -> bool {
    year.starts_with("20")
        && (1..=2).contains(&month.len())
        && (1..=2).contains(&day.len())
        && crate::date::parse_compact_day(&format!("{year}{month:0>2}{day:0>2}")).is_some()
}

/// Fold ASCII alphanumeric runs to lowercase and discard punctuation between marker
/// components.
fn release_tokens(text: &str) -> Vec<String> {
    text.split(|ch: char| !ch.is_ascii_alphanumeric())
        .filter(|token| !token.is_empty())
        .map(|token| token.to_ascii_lowercase())
        .collect()
}

/// Check the suffix and role-specific filename independently. A recognized suffix says
/// nothing about table validity.
pub(super) fn analyze_text_artifact_path(
    artifact: &TextArtifact,
    kind: TextArtifactKind,
) -> Vec<Violation> {
    let mut violations = Vec::new();
    let extension = path_extension(&artifact.path);
    if !kind.allowed_extensions().contains(&extension.as_str()) {
        violations.push(artifact_violation(
            &artifact.path,
            Some(format!(
                "{} artifact extension {:?} is not a common supported text/package format",
                kind.name(),
                extension
            )),
        ));
    }

    if !filename_has_any(&artifact.path, kind.filename_tokens()) {
        violations.push(artifact_violation(
            &artifact.path,
            Some(format!(
                "{} artifact filename does not include an expected role token such as {}",
                kind.name(),
                kind.filename_tokens().join(", ")
            )),
        ));
    }

    violations
}

/// Return the final suffix in ASCII lowercase or an empty string without one.
fn path_extension(path: &str) -> String {
    std::path::Path::new(path)
        .extension()
        .and_then(|extension| extension.to_str())
        .unwrap_or("")
        .to_ascii_lowercase()
}

/// Restrict filename and release marker evidence to the final component without its extension.
pub(super) fn artifact_stem(path: &str) -> &str {
    std::path::Path::new(path)
        .file_stem()
        .and_then(|stem| stem.to_str())
        .unwrap_or(path)
}

/// Look for a role substring in the lowercase file stem, ignoring the parent path.
fn filename_has_any(path: &str, tokens: &[&str]) -> bool {
    let stem = artifact_stem(path).to_ascii_lowercase();
    tokens.iter().any(|token| stem.contains(token))
}

impl DrawingKind {
    /// Display the role in filename and content warnings.
    fn name(self) -> &'static str {
        match self {
            DrawingKind::Fabrication => "fabrication drawing",
            DrawingKind::Assembly => "assembly drawing",
            DrawingKind::Rout => "rout drawing",
        }
    }

    /// List common lowercase file suffixes for this role. This list does not select a decoder.
    fn allowed_extensions(self) -> &'static [&'static str] {
        match self {
            DrawingKind::Fabrication => &[
                "pdf", "dxf", "dxb", "svg", "dwg", "sat", "sab", "acis", "ps", "eps", "plt",
                "hpgl", "hpg",
            ],
            DrawingKind::Assembly => &[
                "pdf", "dxf", "dxb", "svg", "dwg", "sat", "sab", "acis", "png", "jpg", "jpeg",
                "ps", "eps", "plt", "hpgl", "hpg",
            ],
            DrawingKind::Rout => &[
                "pdf", "dxf", "dxb", "svg", "dwg", "sat", "sab", "acis", "gko", "gm1", "gm2",
                "gml", "ps", "eps", "plt", "hpgl", "hpg",
            ],
        }
    }

    /// Supply the stem fragments used to recognize this role in a package directory.
    fn filename_tokens(self) -> &'static [&'static str] {
        match self {
            DrawingKind::Fabrication => &["fab", "fabrication", "fabricator", "drawing"],
            DrawingKind::Assembly => &["assy", "assembly", "placement", "drawing"],
            DrawingKind::Rout => &[
                "rout", "route", "routing", "vscore", "v-score", "panel", "tool",
            ],
        }
    }
}

impl TextArtifactKind {
    /// Display the role in filename and content warnings.
    fn name(self) -> &'static str {
        match self {
            TextArtifactKind::Bom => "BOM",
            TextArtifactKind::Centroid => "centroid",
            TextArtifactKind::Netlist => "netlist",
            TextArtifactKind::Readme => "README",
        }
    }

    /// List common lowercase file suffixes for this role. This list does not select a decoder.
    fn allowed_extensions(self) -> &'static [&'static str] {
        match self {
            TextArtifactKind::Bom => &[
                "csv", "tsv", "txt", "xlsx", "xls", "xlsm", "xlsb", "ods", "json",
            ],
            TextArtifactKind::Centroid => &[
                "csv", "tsv", "txt", "pos", "xlsx", "xls", "xlsm", "xlsb", "ods", "json",
            ],
            TextArtifactKind::Netlist => &[
                "csv", "tsv", "txt", "net", "ipc", "356", "xlsx", "xls", "xlsm", "xlsb", "ods",
                "json",
            ],
            TextArtifactKind::Readme => &["md", "markdown", "txt"],
        }
    }

    /// Supply the stem fragments used to recognize this role in a package directory.
    fn filename_tokens(self) -> &'static [&'static str] {
        match self {
            TextArtifactKind::Bom => &["bom", "bill-of-materials", "bill_of_materials"],
            TextArtifactKind::Centroid => &[
                "centroid",
                "placement",
                "positions",
                "pick-place",
                "pick_place",
                "pnp",
            ],
            TextArtifactKind::Netlist => &["netlist", "ipc356", "ipc-356", "net"],
            TextArtifactKind::Readme => &["readme", "release", "notes", "fabrication"],
        }
    }
}
