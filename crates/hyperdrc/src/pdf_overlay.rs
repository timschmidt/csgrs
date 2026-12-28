//! Single-page PDF review of active findings. Filled polygons and circular markers
//! use severity colors. The page represents a rounded display projection. Consult
//! the report for coverage, labels, waivers and provenance.

use crate::report::{OverlayBounds, Report, ReviewError, Severity, ViolationPolygon};

/// Convert board millimeters to default PDF user units at 72 points per inch.
const PT_PER_MM: f64 = 72.0 / 25.4;
/// Leave half an inch between each extent and the corresponding page edge.
const PAGE_MARGIN_PT: f64 = 36.0;

/// Fit a page around active points and rings at board scale with a one millimeter
/// minimum span per axis. Use a 100 mm square before margins when geometry is absent.
/// Draw even-odd fills and cubic circle approximations with coordinates rounded to
/// thousandths of a point.
///
/// Return [`ReviewError`] for nonfinite active geometry or overflowing page
/// arithmetic. The document and stream are buffered in memory. Large finite pages can
/// exceed viewer limits. No topology or printer-scale guarantee is implied.
pub fn report_to_pdf(report: &Report) -> Result<Vec<u8>, ReviewError> {
    let bounds = report.overlay_bounds()?.unwrap_or(OverlayBounds {
        min_x: 0.0,
        min_y: 0.0,
        max_x: 100.0,
        max_y: 100.0,
    });
    let geometry_width_mm = (bounds.max_x - bounds.min_x).max(1.0);
    let geometry_height_mm = (bounds.max_y - bounds.min_y).max(1.0);
    let page_width = geometry_width_mm * PT_PER_MM + PAGE_MARGIN_PT * 2.0;
    let page_height = geometry_height_mm * PT_PER_MM + PAGE_MARGIN_PT * 2.0;
    for value in [page_width, page_height] {
        if !value.is_finite() {
            return Err(ReviewError::OutOfRange {
                format: "PDF",
                value,
            });
        }
    }
    let marker_radius =
        (geometry_width_mm.max(geometry_height_mm) * PT_PER_MM * 0.005).clamp(2.0, 8.0);

    let mut content = String::new();
    content.push_str("q\n");
    content.push_str("0.8 w\n");
    for violation in &report.violations {
        let style = style_for(violation.severity());
        content.push_str(&format!(
            "{:.3} {:.3} {:.3} rg {:.3} {:.3} {:.3} RG\n",
            style.fill[0],
            style.fill[1],
            style.fill[2],
            style.stroke[0],
            style.stroke[1],
            style.stroke[2]
        ));
        for polygon in violation.polygons() {
            append_polygon(&mut content, polygon, bounds);
        }
        for location in violation.locations() {
            let [x, y] = map_point(*location, bounds);
            append_circle(&mut content, x, y, marker_radius);
        }
    }
    content.push_str("Q\n");

    Ok(build_pdf(page_width, page_height, content.into_bytes()))
}

/// Fill the exterior and holes together by parity, independently of winding. This
/// operator consumes the path without stroking its edges.
fn append_polygon(out: &mut String, polygon: &ViolationPolygon, bounds: OverlayBounds) {
    append_ring(out, &polygon.exterior, bounds);
    for hole in &polygon.holes {
        append_ring(out, hole, bounds);
    }
    out.push_str("f*\n");
}

/// Add one closed subpath in page units, ignoring an empty ring.
fn append_ring(out: &mut String, ring: &[[f64; 2]], bounds: OverlayBounds) {
    let Some(first) = ring.first().copied() else {
        return;
    };
    let [x, y] = map_point(first, bounds);
    out.push_str(&format!("{x:.3} {y:.3} m\n"));
    for point in ring.iter().skip(1) {
        let [x, y] = map_point(*point, bounds);
        out.push_str(&format!("{x:.3} {y:.3} l\n"));
    }
    out.push_str("h\n");
}

/// Approximate the marker by four cubic segments with shared tangent directions, then
/// fill and stroke the closed path.
fn append_circle(out: &mut String, x: f64, y: f64, radius: f64) {
    let c = radius * 0.552_284_749_831;
    out.push_str(&format!("{:.3} {:.3} m\n", x + radius, y));
    out.push_str(&format!(
        "{:.3} {:.3} {:.3} {:.3} {:.3} {:.3} c\n",
        x + radius,
        y + c,
        x + c,
        y + radius,
        x,
        y + radius
    ));
    out.push_str(&format!(
        "{:.3} {:.3} {:.3} {:.3} {:.3} {:.3} c\n",
        x - c,
        y + radius,
        x - radius,
        y + c,
        x - radius,
        y
    ));
    out.push_str(&format!(
        "{:.3} {:.3} {:.3} {:.3} {:.3} {:.3} c\n",
        x - radius,
        y - c,
        x - c,
        y - radius,
        x,
        y - radius
    ));
    out.push_str(&format!(
        "{:.3} {:.3} {:.3} {:.3} {:.3} {:.3} c\n",
        x + c,
        y - radius,
        x + radius,
        y - c,
        x + radius,
        y
    ));
    out.push_str("h\nB\n");
}

/// Translate the lower left board extent to the page margins. Preserve the positive
/// direction of both axes in PDF user space.
fn map_point(point: [f64; 2], bounds: OverlayBounds) -> [f64; 2] {
    [
        PAGE_MARGIN_PT + (point[0] - bounds.min_x) * PT_PER_MM,
        PAGE_MARGIN_PT + (point[1] - bounds.min_y) * PT_PER_MM,
    ]
}

/// Serialize a catalog, page tree, page and uncompressed stream. Record byte offsets
/// after the binary header and append a classic cross-reference table and trailer.
fn build_pdf(page_width: f64, page_height: f64, content: Vec<u8>) -> Vec<u8> {
    let mut objects = Vec::<Vec<u8>>::new();
    objects.push(b"<< /Type /Catalog /Pages 2 0 R >>".to_vec());
    objects.push(b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>".to_vec());
    objects.push(
        format!(
            "<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {:.3} {:.3}] /Contents 4 0 R >>",
            page_width, page_height
        )
        .into_bytes(),
    );
    let mut stream = format!("<< /Length {} >>\nstream\n", content.len()).into_bytes();
    stream.extend_from_slice(&content);
    stream.extend_from_slice(b"endstream");
    objects.push(stream);

    let mut pdf = Vec::new();
    pdf.extend_from_slice(b"%PDF-1.4\n%\xE2\xE3\xCF\xD3\n");
    let mut offsets = Vec::with_capacity(objects.len() + 1);
    offsets.push(0usize);
    for (index, object) in objects.iter().enumerate() {
        offsets.push(pdf.len());
        pdf.extend_from_slice(format!("{} 0 obj\n", index + 1).as_bytes());
        pdf.extend_from_slice(object);
        pdf.extend_from_slice(b"\nendobj\n");
    }

    let xref_offset = pdf.len();
    pdf.extend_from_slice(format!("xref\n0 {}\n", objects.len() + 1).as_bytes());
    pdf.extend_from_slice(b"0000000000 65535 f \n");
    for offset in offsets.iter().skip(1) {
        pdf.extend_from_slice(format!("{offset:010} 00000 n \n").as_bytes());
    }
    pdf.extend_from_slice(
        format!(
            "trailer\n<< /Size {} /Root 1 0 R >>\nstartxref\n{}\n%%EOF\n",
            objects.len() + 1,
            xref_offset
        )
        .as_bytes(),
    );
    pdf
}

/// Pair RGB fill and stroke colors for one severity.
struct Style {
    /// RGB components for polygons and marker interiors.
    fill: [f64; 3],
    /// RGB components for marker edges.
    stroke: [f64; 3],
}

/// Select red for errors and yellow for warnings with darker marker edges.
fn style_for(severity: Severity) -> Style {
    match severity {
        Severity::Error => Style {
            fill: [1.0, 0.23, 0.19],
            stroke: [0.56, 0.07, 0.05],
        },
        Severity::Warning => Style {
            fill: [1.0, 0.80, 0.0],
            stroke: [0.54, 0.43, 0.0],
        },
    }
}

/// Check the content stream, object indexing, coordinate orientation and page range.
#[cfg(test)]
mod tests {
    use crate::report::{Report, Severity, Violation, ViolationPolygon, report_summary};

    use super::report_to_pdf;

    /// Require the PDF envelope, polygon fill and marker paint operations.
    #[test]
    fn renders_a_valid_pdf_with_geometry_stream() {
        let violations = vec![
            Violation::new(
                "poly",
                Severity::Error,
                vec!["F.Cu".to_string()],
                None,
                vec![ViolationPolygon {
                    area: 1.0,
                    exterior: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 0.0]],
                    holes: Vec::new(),
                }],
                Vec::new(),
                None,
            ),
            Violation::new(
                "point",
                Severity::Warning,
                vec!["B.Cu".to_string()],
                None,
                Vec::new(),
                vec![[2.0, 2.0]],
                None,
            ),
        ];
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

        let pdf = report_to_pdf(&report).unwrap();
        let text = String::from_utf8_lossy(&pdf);

        assert!(pdf.starts_with(b"%PDF-1.4"));
        assert!(text.contains("/Type /Catalog"));
        assert!(text.contains("\nstream\n"));
        assert!(text.contains("\nf*\n"));
        assert!(text.contains("\nB\n"));
        assert!(text.ends_with("%%EOF\n"));
    }

    /// A 25.4 mm rise on the board moves the top vertex one inch up in PDF space.
    #[test]
    fn asymmetric_triangle_uses_board_axes() {
        let mut report = crate::report::review_fixture();
        report.violations[0] = crate::report::review_fixture_finding(
            "first",
            vec![ViolationPolygon {
                area: 322.58,
                exterior: vec![[0., 0.], [25.4, 0.], [25.4, 25.4]],
                holes: vec![],
            }],
            vec![[2., 3.]],
        );
        let pdf = report_to_pdf(&report).unwrap();
        let text = String::from_utf8_lossy(&pdf);
        assert!(text.contains("36.000 36.000 m\n108.000 36.000 l\n108.000 108.000 l"));
        let xref = text
            .split("startxref\n")
            .nth(1)
            .unwrap()
            .lines()
            .next()
            .unwrap()
            .parse::<usize>()
            .unwrap();
        assert!(pdf[xref..].starts_with(b"xref\n"));
    }

    /// Reject an overflowing page width despite all input coordinates being finite.
    #[test]
    fn finite_endpoints_can_exceed_page_arithmetic() {
        let mut report = crate::report::review_fixture();
        report.violations[0] = crate::report::review_fixture_finding(
            "first",
            vec![],
            vec![[f64::MAX, 0.], [-f64::MAX, 0.]],
        );
        assert!(matches!(
            report_to_pdf(&report),
            Err(crate::report::ReviewError::OutOfRange { .. })
        ));
    }
}
