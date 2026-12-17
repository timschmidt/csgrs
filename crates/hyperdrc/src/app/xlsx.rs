//! SpreadsheetML loss warnings for the workbook sidecar reader.
//! Inspect conventional ZIP part names across the package independently
//! of tab selection. Counts do not prove relationship reachability, schema
//! validity, rendering, or the presence of a feature in an extracted row.

use super::xml::{self, Inventory};
use crate::checks::TextArtifactParserKind;
use crate::report::{Diagnostic, Severity};
use anyhow::{Context, Result, ensure};
use std::{fs::File, io::Read, path::Path};
use zip::ZipArchive;

/// Accept unqualified documents and the transitional and strict main
/// namespaces. The root selects the namespace for core descendants.
/// The worksheet visitor checks supported extensions separately.
fn root_namespace(namespace: Option<&str>, name: &str, expected: &str) -> Result<Option<String>> {
    ensure!(
        name == expected
            && matches!(
                namespace,
                None | Some(
                    "http://schemas.openxmlformats.org/spreadsheetml/2006/main"
                        | "http://purl.oclc.org/ooxml/spreadsheetml/main"
                )
            ),
        "expected SpreadsheetML {expected} root"
    );
    Ok(namespace.map(str::to_owned))
}

/// Count definitions in their own top-level groups. Attributes such as
/// `count` and format IDs are not evidence of extra definitions.
#[derive(Default)]
struct Styles {
    /// Namespace of the stylesheet being inspected.
    namespace: Option<String>,
    /// Open elements including the current start or empty tag.
    depth: usize,
    /// Main-namespace group directly under the stylesheet, empty otherwise.
    group: String,
    /// Explicit number formats outside differential styles.
    numbers: usize,
    /// Base formats for named styles.
    bases: usize,
    /// Cell format records, including the default if present.
    cells: usize,
    /// Fill definitions including the two conventional defaults.
    fills: usize,
    /// Border definitions including the conventional default.
    borders: usize,
    /// Differential styles such as those for conditional rules.
    differential: usize,
}

impl Inventory for Styles {
    /// Match direct members only. A nested fill inside a differential
    /// style cannot increase the workbook's fill count.
    fn element(&mut self, root: bool, ns: Option<&str>, name: &str) -> Result<bool> {
        self.depth += 1;
        if root {
            self.namespace = root_namespace(ns, name, "styleSheet")?;
        } else if self.depth == 2 {
            self.group.clear();
            if self.namespace.as_deref() == ns {
                self.group.push_str(name);
            }
        } else if self.depth == 3 && self.namespace.as_deref() == ns {
            match (self.group.as_str(), name) {
                ("numFmts", "numFmt") => self.numbers += 1,
                ("cellStyleXfs", "xf") => self.bases += 1,
                ("cellXfs", "xf") => self.cells += 1,
                ("fills", "fill") => self.fills += 1,
                ("borders", "border") => self.borders += 1,
                ("dxfs", "dxf") => self.differential += 1,
                _ => {}
            }
        }
        Ok(false)
    }

    /// Leave the current level after both empty and paired tags.
    fn end(&mut self) {
        self.depth -= 1;
    }
}

/// Worksheet element occurrences. No formula or formatting rule is evaluated.
#[derive(Default)]
struct Worksheet {
    /// Namespace chosen by this part, independent of the other sheets.
    namespace: Option<String>,
    /// Conditional formatting containers, including x14 extensions.
    conditions: usize,
    /// Input validation rules, including x14 extensions.
    validations: usize,
    /// Autofilter declarations, irrespective of row visibility.
    filters: usize,
    /// Hyperlink declarations, without opening their targets.
    links: usize,
}

impl Inventory for Worksheet {
    /// Count by expanded name. An extension with an unrelated namespace
    /// cannot stand in for a main worksheet element.
    fn element(&mut self, root: bool, ns: Option<&str>, name: &str) -> Result<bool> {
        if root {
            self.namespace = root_namespace(ns, name, "worksheet")?;
        }
        let main = self.namespace.as_deref() == ns;
        let x14 = ns == Some("http://schemas.microsoft.com/office/spreadsheetml/2009/9/main");
        match name {
            "conditionalFormatting" if main || x14 => self.conditions += 1,
            "dataValidation" if main || x14 => self.validations += 1,
            "autoFilter" if main => self.filters += 1,
            "hyperlink" if main => self.links += 1,
            _ => {}
        }
        Ok(false)
    }
}

/// Read a single UTF-8 XML member into memory. Only return its inventory
/// after successful decompression and a complete scan. Lines refer to the
/// member's text, never to a byte position in the workbook.
fn inspect<T: Inventory>(archive: &mut ZipArchive<File>, index: usize) -> Result<T> {
    let mut entry = archive.by_index(index).context("could not open part")?;
    ensure!(entry.is_file(), "expected a regular file");
    let mut text = String::new();
    entry
        .read_to_string(&mut text)
        .context("could not read part")?;
    xml::scan(&text).map_err(|(line, error)| error.context(format!("line {line}")))
}

/// Match a numbered XML part without accepting siblings such as chart
/// style definitions, directory entries or nested relationship files.
fn numbered(name: &str, prefix: &str) -> bool {
    name.strip_prefix(prefix)
        .and_then(|rest| rest.strip_suffix(".xml"))
        .is_some_and(|id| !id.is_empty() && id.bytes().all(|b| b.is_ascii_digit()))
}

/// Report workbook-wide extraction losses for XLSX, XLSM and XLAM
/// packages. Inspect one XML part at a time without a separate size cap.
/// Failed parts produce source-attributed warnings and contribute no
/// provisional counts. Missing optional parts need no warning.
pub(super) fn xlsx_metadata_diagnostics(
    path: &Path,
    kind: TextArtifactParserKind,
    source: &str,
) -> Vec<Diagnostic> {
    if !path
        .extension()
        .and_then(|ext| ext.to_str())
        .is_some_and(|s| {
            ["xlsx", "xlsm", "xlam"]
                .iter()
                .any(|ext| s.eq_ignore_ascii_case(ext))
        })
    {
        return Vec::new();
    }
    let warning = |suffix: &str, detail: String| Diagnostic {
        source: source.to_owned(),
        line: None,
        severity: Severity::Warning,
        code: format!("{}::spreadsheet-{suffix}", kind.code_prefix()),
        message: format!("{} spreadsheet {detail}", kind.label()),
    };
    let unreadable = |detail| warning("xlsx-metadata-unreadable", detail);
    let file = match File::open(path) {
        Ok(file) => file,
        Err(error) => {
            return vec![unreadable(format!(
                "XLSX metadata could not be opened: {error}"
            ))];
        }
    };
    let mut archive = match ZipArchive::new(file) {
        Ok(archive) => archive,
        Err(error) => {
            return vec![unreadable(format!(
                "XLSX metadata could not be inspected as a ZIP package: {error}"
            ))];
        }
    };

    let mut diagnostics = Vec::new();
    let mut totals = Worksheet::default();
    let mut partial = false;
    let (mut drawings, mut media, mut comments, mut charts, mut pivots) = (0, 0, 0, 0, 0);
    for index in 0..archive.len() {
        let Some(name) = archive.name_for_index(index) else {
            continue;
        };
        if name == "xl/styles.xml" {
            match inspect::<Styles>(&mut archive, index) {
                Ok(styles) => {
                    if styles.numbers > 0 {
                        diagnostics.push(warning(
                            "custom-number-formats",
                            format!(
                                "contains {} custom number format(s). Converted values can lose the original display format.",
                                styles.numbers
                            ),
                        ));
                    }
                    if styles.cells > 1
                        || styles.bases > 1
                        || styles.fills > 2
                        || styles.borders > 1
                        || styles.differential > 0
                    {
                        diagnostics.push(warning(
                            "cell-styles",
                            "contains workbook cell style metadata. Extraction can lose colors, borders and conditional styles.".into(),
                        ));
                    }
                }
                Err(error) => diagnostics.push(unreadable(format!(
                    "could not inspect xl/styles.xml: {error:#}"
                ))),
            }
            continue;
        }
        if name
            .strip_prefix("xl/worksheets/")
            .is_some_and(|s| !s.contains('/') && s.ends_with(".xml"))
        {
            let name = name.to_owned();
            match inspect::<Worksheet>(&mut archive, index) {
                Ok(sheet) => {
                    totals.conditions += sheet.conditions;
                    totals.validations += sheet.validations;
                    totals.filters += sheet.filters;
                    totals.links += sheet.links;
                }
                Err(error) => {
                    partial = true;
                    diagnostics.push(unreadable(format!("could not inspect {name}: {error:#}")));
                }
            }
            continue;
        }
        let count = if numbered(name, "xl/drawings/drawing") {
            &mut drawings
        } else if name
            .strip_prefix("xl/media/")
            .is_some_and(|s| !s.is_empty() && !s.contains('/'))
        {
            &mut media
        } else if numbered(name, "xl/comments")
            || numbered(name, "xl/comments/comment")
            || numbered(name, "xl/threadedComments/threadedComment")
        {
            &mut comments
        } else if numbered(name, "xl/charts/chart") {
            &mut charts
        } else if numbered(name, "xl/pivotTables/pivotTable") {
            &mut pivots
        } else {
            continue;
        };
        let name = name.to_owned();
        match archive.by_index_raw(index) {
            Ok(entry) => *count += usize::from(entry.is_file()),
            Err(error) => {
                diagnostics.push(unreadable(format!("could not inspect {name}: {error}")))
            }
        }
    }

    for (code, count, part, loss) in [
        (
            "drawing-objects",
            drawings,
            "drawing object part(s)",
            "shapes, callouts or layout annotations",
        ),
        (
            "embedded-media",
            media,
            "embedded media object(s)",
            "images or visual review evidence",
        ),
        (
            "comments",
            comments,
            "comment/threaded-comment part(s)",
            "reviewer comments",
        ),
        (
            "charts",
            charts,
            "chart part(s)",
            "charted review summaries",
        ),
        (
            "pivot-tables",
            pivots,
            "pivot table part(s)",
            "pivot cache or aggregation semantics",
        ),
    ] {
        if count > 0 {
            diagnostics.push(warning(
                code,
                format!("contains {count} {part}. Extraction does not preserve {loss}."),
            ));
        }
    }
    let qualifier = if partial {
        " (partial worksheet inventory)"
    } else {
        ""
    };
    for (code, count, feature, loss) in [
        (
            "conditional-formatting",
            totals.conditions,
            "conditional formatting region(s)",
            "style-driven review cues",
        ),
        (
            "data-validations",
            totals.validations,
            "data validation rule(s)",
            "workbook input constraints",
        ),
        (
            "autofilters",
            totals.filters,
            "worksheet autofilter(s)",
            "filter visibility semantics",
        ),
        (
            "hyperlinks",
            totals.links,
            "hyperlink(s)",
            "linked destinations",
        ),
    ] {
        if count > 0 {
            diagnostics.push(warning(
                code,
                format!(
                    "contains {count} {feature}{qualifier}. Extraction does not preserve {loss}."
                ),
            ));
        }
    }
    diagnostics
}
