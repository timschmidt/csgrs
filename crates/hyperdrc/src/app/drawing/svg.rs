//! SVG markup evidence for review drawings, without rendering or layout.

use crate::report::{Diagnostic, Severity};
use anyhow::Context;

/// Retain the drawing role on read errors, invalid documents and markup
/// summaries. Warn separately when no basic geometry tags were found.
pub(super) fn diagnostics(
    path: &std::path::Path,
    role_label: &str,
    source: &str,
) -> Vec<Diagnostic> {
    match std::fs::read_to_string(path) {
        Ok(text) => match summarize(&text) {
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
            Err(error) => vec![Diagnostic {
                source: source.to_string(),
                line: None,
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

/// Scan one SVG document and keep the viewport of its outermost element.
/// Accept unqualified names in a namespace-free drawing. Ignore foreign
/// elements when counting SVG tags. Check aliases for duplicate expanded
/// attribute names on the same tag. No external resource is loaded.
/// The XML event checks are not a complete SVG or DTD validator.
fn summarize(text: &str) -> anyhow::Result<Summary> {
    use anyhow::{bail, ensure};
    use quick_xml::XmlVersion;
    use quick_xml::events::Event;
    use quick_xml::name::Namespace;
    use quick_xml::reader::NsReader;

    let mut summary = Summary::default();
    let mut reader = NsReader::from_str(text);
    reader.config_mut().check_comments = true;
    let mut version = XmlVersion::default();
    let mut root_seen = false;
    let mut unqualified = false;
    let mut depth = 0usize;
    loop {
        let event = reader.read_event()?;
        let opens = matches!(event, Event::Start(_));
        match event {
            Event::Start(element) | Event::Empty(element) => {
                let root = depth == 0;
                let (namespace, name) = reader.resolver().resolve_element(element.name());
                let namespace = Option::<Namespace>::try_from(namespace)?;
                if root {
                    ensure!(!root_seen, "multiple document elements");
                    root_seen = true;
                    unqualified = namespace.is_none();
                }
                let svg = namespace == Some(Namespace("http://www.w3.org/2000/svg"))
                    || (unqualified && namespace.is_none());
                ensure!(
                    !root || (svg && name.as_ref() == "svg"),
                    "expected an SVG root"
                );
                depth += usize::from(opens);
                let mut qualified = std::collections::BTreeSet::new();
                for attribute in element.attributes() {
                    let attribute = attribute?;
                    let value = attribute.normalized_value(version)?;
                    if attribute.key.as_namespace_binding().is_some() {
                        continue;
                    }
                    let (ns, key) = reader.resolver().resolve_attribute(attribute.key);
                    let ns = Option::<Namespace>::try_from(ns)?;
                    if let Some(ns) = ns {
                        ensure!(
                            qualified.insert((ns, key)),
                            "duplicate namespaced attribute {}",
                            attribute.key.as_ref()
                        );
                        if svg
                            && ns == Namespace("http://www.w3.org/1999/xlink")
                            && key.as_ref() == "href"
                        {
                            summary.href_count += 1;
                        }
                        continue;
                    }
                    if !svg {
                        continue;
                    }
                    match key.as_ref() {
                        "width" if root => summary.width = Some(value.into_owned()),
                        "height" if root => summary.height = Some(value.into_owned()),
                        "viewBox" if root => summary.view_box = Some(value.into_owned()),
                        "id" => summary.id_count += 1,
                        "class" => summary.class_count += 1,
                        "style" => summary.style_attr_count += 1,
                        "transform" => summary.transform_count += 1,
                        "href" => summary.href_count += 1,
                        _ => {}
                    }
                }
                if svg {
                    match name.as_ref() {
                        "path" => summary.path_count += 1,
                        "rect" => summary.rect_count += 1,
                        "circle" => summary.circle_count += 1,
                        "ellipse" => summary.ellipse_count += 1,
                        "line" => summary.line_count += 1,
                        "polyline" => summary.polyline_count += 1,
                        "polygon" => summary.polygon_count += 1,
                        "text" => summary.text_count += 1,
                        "image" => summary.image_count += 1,
                        "use" => summary.use_count += 1,
                        "g" => summary.group_count += 1,
                        _ => {}
                    }
                }
            }
            Event::End(_) => depth = depth.checked_sub(1).context("unexpected closing tag")?,
            Event::Text(text) if depth == 0 => {
                ensure!(text.trim().is_empty(), "text outside SVG root")
            }
            Event::CData(_) if depth == 0 => bail!("CDATA outside SVG root"),
            Event::GeneralRef(reference) => {
                ensure!(depth != 0, "reference outside SVG root");
                ensure!(
                    reference.resolve_char_ref()?.is_some()
                        || quick_xml::escape::resolve_xml_entity(&reference).is_some(),
                    "unsupported XML entity"
                );
            }
            Event::Decl(declaration) => {
                ensure!(!root_seen, "misplaced XML declaration");
                version = declaration.xml_version()?;
            }
            Event::Eof => {
                ensure!(root_seen && depth == 0, "missing or unclosed SVG root");
                return Ok(summary);
            }
            _ => {}
        }
    }
}
