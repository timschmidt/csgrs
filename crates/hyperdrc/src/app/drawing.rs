//! File evidence for fabrication, assembly and routing drawings.
//!
//! These readers load entire files and emit warnings for human review.
//! The checks of drawing filenames and byte sizes run independently.

mod dxf;
mod svg;

use super::{PackageInputs, image_dimension_evidence, image_header_dimensions, review_image_label};
use crate::io;
use crate::report::{Diagnostic, Severity};

/// Inspect fabrication, assembly and routing files in that order. A
/// failed reader leaves the remaining files available for inspection.
pub(super) fn drawing_sidecar_parser_diagnostics(
    package_inputs: &PackageInputs,
) -> Vec<Diagnostic> {
    let mut diagnostics = Vec::new();
    diagnostics.extend(drawing_artifact_kind_diagnostics(
        &package_inputs.fab_drawing_files,
        "fabrication drawing",
    ));
    diagnostics.extend(drawing_artifact_kind_diagnostics(
        &package_inputs.assembly_drawing_files,
        "assembly drawing",
    ));
    diagnostics.extend(drawing_artifact_kind_diagnostics(
        &package_inputs.rout_drawing_files,
        "rout/panel drawing",
    ));
    diagnostics
}

/// Dispatch on the lowercase suffix, preserving the supplied role and
/// display path on each warning. Binary CAD receives presence evidence
/// only. Files with unrecognized suffixes contribute no parser warning.
fn drawing_artifact_kind_diagnostics(
    files: &[io::DiscoveredFile],
    role_label: &str,
) -> Vec<Diagnostic> {
    let mut diagnostics = Vec::new();
    for file in files {
        let source = file.path.display().to_string();
        let extension = file
            .path
            .extension()
            .and_then(|extension| extension.to_str())
            .unwrap_or_default()
            .to_ascii_lowercase();
        match extension.as_str() {
            "svg" => diagnostics.extend(svg::diagnostics(&file.path, role_label, &source)),
            "dxf" => diagnostics.extend(dxf::diagnostics(&file.path, role_label, &source)),
            "pdf" => diagnostics.extend(pdf_drawing_diagnostics(&file.path, role_label, &source)),
            "ps" | "eps" => {
                diagnostics.extend(postscript_drawing_diagnostics(&file.path, role_label, &source))
            }
            "plt" | "hpgl" | "hpg" => {
                diagnostics.extend(hpgl_drawing_diagnostics(&file.path, role_label, &source))
            }
            ext if io::is_review_image_extension(ext) => {
                diagnostics.extend(raster_drawing_diagnostics(
                    &file.path,
                    role_label,
                    &source,
                    &extension,
                ))
            }
            "dwg" | "dxb" | "sat" | "sab" | "acis" => diagnostics.push(Diagnostic {
                source,
                line: None,
                severity: Severity::Warning,
                code: "drawing::binary-cad-present".to_string(),
                message: format!(
                    "{role_label} CAD sidecar uses {extension:?}; HyperDRC retains it in the input manifest but does not import binary/mechanical CAD geometry into checks yet"
                ),
            }),
            _ => {}
        }
    }
    diagnostics
}

/// Count case-sensitive PDF marker substrings in a lossy UTF-8 view.
/// For example, stream also occurs in endstream. No object decoding
/// or decompression is attempted. Check the header against the bytes.
fn pdf_drawing_diagnostics(
    path: &std::path::Path,
    role_label: &str,
    source: &str,
) -> Vec<Diagnostic> {
    match std::fs::read(path) {
        Ok(bytes) => {
            let text = String::from_utf8_lossy(&bytes);
            let page_marker_count = text.matches("/Page").count();
            let annotation_count = text.matches("/Annots").count();
            let image_count = text.matches("/Image").count();
            let stream_count = text.matches("stream").count();
            let font_count = text.matches("/Font").count();
            let xobject_count = text.matches("/XObject").count();
            let text_object_count = text.matches("BT").count();
            let text_show_count = text.matches(" Tj").count() + text.matches(" TJ").count();
            let media_box_count = text.matches("/MediaBox").count();
            let mut diagnostics = vec![Diagnostic {
                source: source.to_string(),
                line: None,
                severity: Severity::Warning,
                code: "drawing::pdf-summary".to_string(),
                message: format!(
                    "{role_label} PDF marker occurrences: bytes={} page-markers={} annotations={} images={} streams={} fonts={} xobjects={} text-objects={} text-shows={} media-boxes={}",
                    bytes.len(),
                    page_marker_count,
                    annotation_count,
                    image_count,
                    stream_count,
                    font_count,
                    xobject_count,
                    text_object_count,
                    text_show_count,
                    media_box_count
                ),
            }];
            if !bytes.starts_with(b"%PDF-") {
                diagnostics.push(Diagnostic {
                    source: source.to_string(),
                    line: None,
                    severity: Severity::Warning,
                    code: "drawing::pdf-invalid-header".to_string(),
                    message: format!("{role_label} PDF does not start with a %PDF header"),
                });
            }
            diagnostics
        }
        Err(error) => vec![Diagnostic {
            source: source.to_string(),
            line: None,
            severity: Severity::Warning,
            code: "drawing::pdf-unreadable".to_string(),
            message: format!("{role_label} PDF sidecar could not be read: {error}"),
        }],
    }
}

/// Count lines and ASCII-case-insensitive markers in UTF-8 PostScript.
/// Drawing verbs require a preceding space or newline. Comments and
/// strings can match. No PostScript is executed.
fn postscript_drawing_diagnostics(
    path: &std::path::Path,
    role_label: &str,
    source: &str,
) -> Vec<Diagnostic> {
    match std::fs::read_to_string(path) {
        Ok(text) => {
            let lower = text.to_ascii_lowercase();
            let line_count = lower.lines().count();
            let bounding_box_count = lower.matches("%%boundingbox:").count();
            let moveto_count = lower.matches(" moveto").count() + lower.matches("\nmoveto").count();
            let lineto_count = lower.matches(" lineto").count() + lower.matches("\nlineto").count();
            let stroke_count = lower.matches(" stroke").count() + lower.matches("\nstroke").count();
            let showpage_count = lower.matches("showpage").count();
            vec![Diagnostic {
                source: source.to_string(),
                line: None,
                severity: Severity::Warning,
                code: "drawing::postscript-summary".to_string(),
                message: format!(
                    "{role_label} PostScript/EPS marker occurrences: lines={line_count} bounding-boxes={bounding_box_count} moveto={moveto_count} lineto={lineto_count} strokes={stroke_count} showpage={showpage_count}"
                ),
            }]
        }
        Err(error) => vec![Diagnostic {
            source: source.to_string(),
            line: None,
            severity: Severity::Warning,
            code: "drawing::postscript-unreadable".to_string(),
            message: format!("{role_label} PostScript/EPS sidecar could not be read: {error}"),
        }],
    }
}

/// Count two-letter markers anywhere in UTF-8 plot text, including
/// label payloads. These counts cannot establish pen motion or geometry.
fn hpgl_drawing_diagnostics(
    path: &std::path::Path,
    role_label: &str,
    source: &str,
) -> Vec<Diagnostic> {
    match std::fs::read_to_string(path) {
        Ok(text) => {
            let upper = text.to_ascii_uppercase();
            let pen_up_count = upper.matches("PU").count();
            let pen_down_count = upper.matches("PD").count();
            let absolute_count = upper.matches("PA").count();
            let relative_count = upper.matches("PR").count();
            let pen_select_count = upper.matches("SP").count();
            let circle_count = upper.matches("CI").count();
            let label_count = upper.matches("LB").count();
            vec![Diagnostic {
                source: source.to_string(),
                line: None,
                severity: Severity::Warning,
                code: "drawing::hpgl-summary".to_string(),
                message: format!(
                    "{role_label} HPGL/plot marker occurrences: pen-up={pen_up_count} pen-down={pen_down_count} absolute={absolute_count} relative={relative_count} pen-select={pen_select_count} circles={circle_count} labels={label_count}"
                ),
            }]
        }
        Err(error) => vec![Diagnostic {
            source: source.to_string(),
            line: None,
            severity: Severity::Warning,
            code: "drawing::hpgl-unreadable".to_string(),
            message: format!("{role_label} HPGL/plot sidecar could not be read: {error}"),
        }],
    }
}

/// Label by extension but probe the bytes for dimensions using the shared
/// image readers. Distinguish an inaccessible file from an unknown size.
fn raster_drawing_diagnostics(
    path: &std::path::Path,
    role_label: &str,
    source: &str,
    extension: &str,
) -> Vec<Diagnostic> {
    match std::fs::read(path) {
        Ok(bytes) => match image_header_dimensions(&bytes) {
            Some((width, height)) => vec![Diagnostic {
                source: source.to_string(),
                line: None,
                severity: Severity::Warning,
                code: "drawing::raster-summary".to_string(),
                message: format!(
                    "{role_label} {} parser evidence: {}; raster drawings are retained for visual review and not imported as dimensional geometry",
                    review_image_label(extension),
                    image_dimension_evidence(width, height)
                ),
            }],
            None => vec![Diagnostic {
                source: source.to_string(),
                line: None,
                severity: Severity::Warning,
                code: "drawing::raster-unknown-dimensions".to_string(),
                message: format!("{role_label} raster drawing dimensions could not be read"),
            }],
        },
        Err(error) => vec![Diagnostic {
            source: source.to_string(),
            line: None,
            severity: Severity::Warning,
            code: "drawing::raster-unreadable".to_string(),
            message: format!("{role_label} raster drawing sidecar could not be read: {error}"),
        }],
    }
}
