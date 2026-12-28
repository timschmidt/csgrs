//! HyperDRC XML annotations for manufacturing review. This custom companion uses an
//! IPC-2581-style organization. It has its own root and supplies no standards-
//! conforming production package.

use crate::report::{OverlayBounds, Report, ReviewError, Violation};

/// Write counts, ordered check outcomes with reasons, active annotations and a
/// separate waived section when present. Coordinates and areas use at most six
/// decimal places. Each annotation carries a display ID and a separate
/// evidence digest. Repeated occurrences can share both values.
///
/// Return [`ReviewError::NonFinite`] for nonfinite geometry in either finding list.
/// This in-memory view omits source spans, detailed diagnostics and input metadata.
/// Retain the report for that evidence.
pub fn report_to_ipc2581_review(report: &Report) -> Result<String, ReviewError> {
    report.validate_export_geometry()?;
    let mut text = String::new();
    text.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    text.push_str("<HyperDRCIPC2581Review version=\"1\">\n");
    text.push_str("  <Summary");
    push_attr(
        &mut text,
        "activeFindings",
        &report.violation_count.to_string(),
    );
    push_attr(
        &mut text,
        "waivedFindings",
        &report.waived_count.to_string(),
    );
    push_attr(
        &mut text,
        "diagnostics",
        &report.diagnostics.len().to_string(),
    );
    text.push_str("/>\n");
    text.push_str("  <Coverage>\n");
    for record in &report.coverage.checks {
        text.push_str("    <Check");
        push_attr(&mut text, "name", &record.check);
        push_attr(&mut text, "status", &format!("{:?}", record.status));
        push_attr(&mut text, "findingCount", &record.finding_count.to_string());
        if let Some(reason) = &record.reason {
            push_attr(&mut text, "reason", reason);
        }
        text.push_str("/>\n");
    }
    text.push_str("  </Coverage>\n  <DFMAnnotations>\n");
    for violation in &report.violations {
        push_violation(&mut text, violation);
    }
    text.push_str("  </DFMAnnotations>\n");
    if !report.waived_violations.is_empty() {
        text.push_str("  <WaivedAnnotations>\n");
        for violation in &report.waived_violations {
            push_violation(&mut text, violation);
        }
        text.push_str("  </WaivedAnnotations>\n");
    }
    text.push_str("</HyperDRCIPC2581Review>\n");
    Ok(text)
}

/// Emit keys, check, severity, comma-joined layer labels, optional index and message,
/// locations and polygons. Compute polygon bounds across all of its rings without
/// inferring topology.
fn push_violation(text: &mut String, violation: &Violation) {
    text.push_str("    <Annotation");
    push_attr(text, "id", violation.id());
    push_attr(text, "evidenceId", violation.evidence_id());
    if let Some(index) = violation.island_index() {
        push_attr(text, "islandIndex", &index.to_string());
    }
    push_attr(text, "check", violation.check());
    push_attr(text, "severity", violation.severity().label());
    push_attr(text, "layers", &violation.layers().join(","));
    push_attr(
        text,
        "polygonCount",
        &violation.polygons().len().to_string(),
    );
    push_attr(text, "pointCount", &violation.locations().len().to_string());
    push_attr(text, "areaMm2", &format_float(violation.total_area()));
    if let Some(message) = violation.message() {
        push_attr(text, "message", message);
    }
    text.push_str(">\n");
    for location in violation.locations() {
        text.push_str("      <Location");
        push_attr(text, "x", &format_float(location[0]));
        push_attr(text, "y", &format_float(location[1]));
        text.push_str("/>\n");
    }
    for (index, polygon) in violation.polygons().iter().enumerate() {
        text.push_str("      <Region");
        push_attr(text, "index", &index.to_string());
        push_attr(text, "areaMm2", &format_float(polygon.area));
        push_attr(
            text,
            "exteriorVertices",
            &polygon.exterior.len().to_string(),
        );
        push_attr(text, "holeCount", &polygon.holes.len().to_string());
        let bounds = OverlayBounds::from_points(polygon.points());
        if let Some(bounds) = bounds {
            push_attr(text, "minX", &format_float(bounds.min_x));
            push_attr(text, "minY", &format_float(bounds.min_y));
            push_attr(text, "maxX", &format_float(bounds.max_x));
            push_attr(text, "maxY", &format_float(bounds.max_y));
        }
        text.push_str(">\n");
        push_ring(text, "Exterior", &polygon.exterior);
        for hole in &polygon.holes {
            push_ring(text, "Hole", hole);
        }
        text.push_str("      </Region>\n");
    }
    text.push_str("    </Annotation>\n");
}

/// Write space-separated coordinate pairs in supplied order, preserving any explicit
/// closing vertex.
fn push_ring(text: &mut String, tag: &str, ring: &[[f64; 2]]) {
    text.push_str(&format!("        <{tag}>"));
    for &[x, y] in ring {
        text.push_str(&format!("{},{} ", format_float(x), format_float(y)));
    }
    text.push_str(&format!("</{tag}>\n"));
}

/// Append a quoted attribute with a fixed internal name and escaped report value.
fn push_attr(text: &mut String, name: &str, value: &str) {
    text.push_str(&format!(" {name}=\"{}\"", escape_xml(value)));
}

/// Encode markup and quotes. Preserve tab and line break characters with numeric
/// references and replace forbidden XML 1.0 characters with U+FFFD.
fn escape_xml(value: &str) -> String {
    value
        .chars()
        .map(|ch| match ch {
            '\t' | '\n' | '\r' => ch,
            '\0'..='\u{1f}' | '\u{fffe}' | '\u{ffff}' => '\u{fffd}',
            _ => ch,
        })
        .collect::<String>()
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
        .replace('\r', "&#13;")
        .replace('\n', "&#10;")
        .replace('\t', "&#9;")
}

/// Round a finite value to six places and strip trailing fractional zeros and the
/// unused decimal point. A negative value can round to `-0`.
fn format_float(value: f64) -> String {
    let formatted = format!("{value:.6}");
    formatted
        .trim_end_matches('0')
        .trim_end_matches('.')
        .to_string()
}

/// Check annotations, bounds, text encoding and incomplete check evidence.
#[cfg(test)]
mod tests {
    use crate::report::{Report, Severity, Violation, ViolationPolygon, report_summary};

    use super::report_to_ipc2581_review;

    /// Verify the root, summary, both identifiers, layer geometry and escaped message.
    #[test]
    fn ipc2581_review_writes_xml_annotations_and_escapes_values() {
        let violations = vec![Violation::new(
            "drill-to-copper-clearance",
            Severity::Error,
            vec!["F.Cu".to_string(), "Drill".to_string()],
            None,
            vec![ViolationPolygon {
                area: 1.25,
                exterior: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 0.0]],
                holes: Vec::new(),
            }],
            vec![[0.5, 0.25]],
            Some("clearance < limit & review".to_string()),
        )];
        let report = Report {
            files: Vec::new(),
            inputs: Vec::new(),
            diagnostics: Vec::new(),
            coverage: Default::default(),
            violation_count: violations.len(),
            waived_count: 0,
            waived_violations: Vec::new(),
            summary: report_summary(&violations, 0),
            violations,
        };

        let xml = report_to_ipc2581_review(&report).unwrap();

        assert!(xml.starts_with("<?xml version=\"1.0\""));
        assert!(xml.contains("<HyperDRCIPC2581Review version=\"1\">"));
        assert!(xml.contains("activeFindings=\"1\""));
        assert!(xml.contains("check=\"drill-to-copper-clearance\""));
        assert!(!xml.contains("geometryHash="));
        let finding = &report.violations[0];
        assert!(xml.contains(&format!(
            "id=\"{}\" evidenceId=\"{}\"",
            finding.id(),
            finding.evidence_id()
        )));
        assert!(xml.contains("severity=\"error\""));
        assert!(xml.contains("message=\"clearance &lt; limit &amp; review\""));
        assert!(xml.contains("<Location x=\"0.5\" y=\"0.25\"/>"));
        assert!(xml.contains("exteriorVertices=\"4\""));
        assert!(xml.contains("holeCount=\"0\""));
        assert!(xml.contains("minX=\"0\""));
        assert!(xml.contains("minY=\"0\""));
        assert!(xml.contains("maxX=\"1\""));
        assert!(xml.contains("maxY=\"1\""));
        assert!(xml.contains("<Exterior>0,0 1,0 1,1 0,0 </Exterior>"));
    }

    /// A hole count cannot recover the missing contour. Preserve ordered
    /// coordinates and both the finding and check evidence in the XML.
    #[test]
    fn holes_and_coverage_survive_annotation() {
        let mut report = crate::report::review_fixture();
        report.violations[0] = crate::report::review_fixture_finding(
            "first",
            vec![ViolationPolygon {
                area: 15.,
                exterior: vec![[0., 0.], [4., 0.], [4., 4.], [0., 4.]],
                holes: vec![vec![[1., 1.], [2., 1.], [2., 2.], [1., 2.]]],
            }],
            vec![[2., 3.]],
        );
        let xml = report_to_ipc2581_review(&report).unwrap();
        assert!(xml.contains("<Hole>1,1 2,1 2,2 1,2 </Hole>"));
        assert!(xml.contains("missing stackup"));
        assert!(xml.contains(report.violations[0].evidence_id()));
        assert!(xml.contains(report.waived_violations[0].evidence_id()));
    }

    /// Preserve attribute whitespace across XML normalization. Replace forbidden controls.
    #[test]
    fn attribute_text_stays_on_one_line() {
        let mut report = crate::report::review_fixture();
        report.violations[0] =
            crate::report::review_fixture_finding("one\n\ttwo\r\u{0}", vec![], vec![[2., 3.]]);
        assert!(
            report_to_ipc2581_review(&report)
                .unwrap()
                .contains("message=\"one&#10;&#9;two&#13;\u{fffd}\"")
        );
    }
}
