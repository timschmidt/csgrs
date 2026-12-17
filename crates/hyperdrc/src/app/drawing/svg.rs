//! SVG markup evidence for review drawings, without rendering or layout.

use crate::app::xml;
use crate::report::{Diagnostic, Severity};

/// Retain the drawing role on read errors, invalid documents and markup
/// summaries. Warn separately when no basic geometry tags were found.
pub(super) fn diagnostics(
    path: &std::path::Path,
    role_label: &str,
    source: &str,
) -> Vec<Diagnostic> {
    match std::fs::read_to_string(path) {
        Ok(text) => match xml::scan::<Summary>(&text) {
            Ok(summary) => {
                let geometry_count = summary.geometry_count();
                let mut diagnostics = vec![Diagnostic {
                    source: source.to_string(),
                    line: None,
                    severity: Severity::Warning,
                    code: "drawing::svg-summary".to_string(),
                    message: format!(
                        "{role_label} SVG parsed as root=\"svg\" geometry={geometry_count} paths={} rects={} circles={} ellipses={} lines={} polylines={} polygons={} text={} images={} uses={} groups={} width={} height={} viewBox={} ids={} classes={} style-attrs={} transforms={} hrefs={}",
                        summary.path_count,
                        summary.rect_count,
                        summary.circle_count,
                        summary.ellipse_count,
                        summary.line_count,
                        summary.polyline_count,
                        summary.polygon_count,
                        summary.text_count,
                        summary.image_count,
                        summary.use_count,
                        summary.group_count,
                        summary.width.as_deref().unwrap_or("<missing>"),
                        summary.height.as_deref().unwrap_or("<missing>"),
                        summary.view_box.as_deref().unwrap_or("<missing>"),
                        summary.id_count,
                        summary.class_count,
                        summary.style_attr_count,
                        summary.transform_count,
                        summary.href_count
                    ),
                }];
                if geometry_count == 0 {
                    diagnostics.push(Diagnostic {
                        source: source.to_string(),
                        line: None,
                        severity: Severity::Warning,
                        code: "drawing::svg-no-geometry".to_string(),
                        message: format!(
                            "{role_label} SVG contains no common drawable geometry elements"
                        ),
                    });
                }
                diagnostics
            }
            Err((line, error)) => vec![Diagnostic {
                source: source.to_string(),
                line: Some(line),
                severity: Severity::Warning,
                code: "drawing::svg-invalid".to_string(),
                message: format!("{role_label} SVG could not be parsed: {error}"),
            }],
        },
        Err(error) => vec![Diagnostic {
            source: source.to_string(),
            line: None,
            severity: Severity::Warning,
            code: "drawing::svg-unreadable".to_string(),
            message: format!("{role_label} SVG sidecar could not be read: {error}"),
        }],
    }
}

/// Occurrences in the SVG namespace or in an unqualified SVG document.
#[derive(Default)]
struct Summary {
    /// Allow unprefixed elements when the outermost SVG omits a namespace.
    unqualified: bool,
    /// Path elements, including those in definitions.
    path_count: usize,
    /// Rectangle elements, including any background.
    rect_count: usize,
    /// Circle elements regardless of radius.
    circle_count: usize,
    /// Ellipse elements without checking their axes.
    ellipse_count: usize,
    /// Line elements regardless of endpoint equality.
    line_count: usize,
    /// Polyline elements, counted once per point list.
    polyline_count: usize,
    /// Polygon elements without evaluating fill or winding.
    polygon_count: usize,
    /// Text elements, excluding separate span counts.
    text_count: usize,
    /// Image elements without reading their targets.
    image_count: usize,
    /// Use elements counted without expanding instances.
    use_count: usize,
    /// Group elements at all depths.
    group_count: usize,
    /// Normalized root width spelling, including any units.
    width: Option<String>,
    /// Normalized root height spelling, including any units.
    height: Option<String>,
    /// Root viewBox text before any transform.
    view_box: Option<String>,
    /// Occurrences of unqualified id attributes, including repeated values.
    id_count: usize,
    /// Class attributes, regardless of the number of tokens.
    class_count: usize,
    /// Inline style attributes without CSS interpretation.
    style_attr_count: usize,
    /// Transform attributes without composing their matrices.
    transform_count: usize,
    /// Unqualified and XLink href occurrences, including local references.
    href_count: usize,
}

impl Summary {
    /// Sum the seven basic shape categories. Exclude text, images and
    /// references even if a renderer would draw them.
    fn geometry_count(&self) -> usize {
        self.path_count
            + self.rect_count
            + self.circle_count
            + self.ellipse_count
            + self.line_count
            + self.polyline_count
            + self.polygon_count
    }
}

impl xml::Inventory for Summary {
    /// Count SVG names in the standard namespace, plus unqualified names
    /// under an unqualified SVG root. Reject another root vocabulary.
    fn element(&mut self, root: bool, namespace: Option<&str>, name: &str) -> anyhow::Result<bool> {
        if root {
            self.unqualified = namespace.is_none();
        }
        let svg = namespace == Some("http://www.w3.org/2000/svg")
            || (self.unqualified && namespace.is_none());
        anyhow::ensure!(!root || (svg && name == "svg"), "expected an SVG root");
        if svg {
            match name {
                "path" => self.path_count += 1,
                "rect" => self.rect_count += 1,
                "circle" => self.circle_count += 1,
                "ellipse" => self.ellipse_count += 1,
                "line" => self.line_count += 1,
                "polyline" => self.polyline_count += 1,
                "polygon" => self.polygon_count += 1,
                "text" => self.text_count += 1,
                "image" => self.image_count += 1,
                "use" => self.use_count += 1,
                "g" => self.group_count += 1,
                _ => {}
            }
        }
        Ok(svg)
    }

    /// Only the outermost SVG contributes viewport dimensions. Count
    /// unqualified and XLink references without following them.
    fn attribute(
        &mut self,
        root: bool,
        namespace: Option<&str>,
        key: &str,
        value: std::borrow::Cow<'_, str>,
    ) {
        match (namespace, key) {
            (None, "width") if root => self.width = Some(value.into_owned()),
            (None, "height") if root => self.height = Some(value.into_owned()),
            (None, "viewBox") if root => self.view_box = Some(value.into_owned()),
            (None, "id") => self.id_count += 1,
            (None, "class") => self.class_count += 1,
            (None, "style") => self.style_attr_count += 1,
            (None, "transform") => self.transform_count += 1,
            (None | Some("http://www.w3.org/1999/xlink"), "href") => self.href_count += 1,
            _ => {}
        }
    }
}
