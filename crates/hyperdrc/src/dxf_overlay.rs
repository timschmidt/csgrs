//! ASCII DXF review drawing with one layer per severity. The drawing shows active
//! outlines and location markers. Source identity, coverage and waiver evidence stay
//! in the report.

use crate::report::{Report, ReviewError, Severity, ViolationPolygon};

/// Build an AC1015 drawing in millimeters with six decimal places. Emit exterior and
/// hole outlines as independent closed polylines, plus a circle for every location.
/// The marker radius is 0.5 percent of the larger extent clamped to 0.025–0.25 mm.
///
/// Return [`ReviewError::NonFinite`] for nonfinite active geometry. Rings with fewer
/// than two entries are skipped. The drawing carries no fill semantics or guarantee
/// against features collapsing on the decimal grid.
pub fn report_to_dxf(report: &Report) -> Result<String, ReviewError> {
    let point_radius = report.overlay_bounds()?.map_or(0.125, |bounds| {
        (bounds.marker_span() * 0.005).clamp(0.025, 0.25)
    });
    let mut out = String::new();
    out.push_str("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1015\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n");
    out.push_str("0\nSECTION\n2\nTABLES\n");
    out.push_str("0\nTABLE\n2\nLAYER\n5\n1\n100\nAcDbSymbolTable\n70\n2\n");
    append_layer(&mut out, "HYPERDRC_ERROR", 1);
    append_layer(&mut out, "HYPERDRC_WARNING", 2);
    out.push_str("0\nENDTAB\n0\nENDSEC\n");
    out.push_str("0\nSECTION\n2\nENTITIES\n");

    for violation in &report.violations {
        let layer = match violation.severity() {
            Severity::Error => "HYPERDRC_ERROR",
            Severity::Warning => "HYPERDRC_WARNING",
        };
        for polygon in violation.polygons() {
            append_polygon(&mut out, layer, polygon);
        }
        for point in violation.locations() {
            append_circle(&mut out, layer, *point, point_radius);
        }
    }

    out.push_str("0\nENDSEC\n0\nEOF\n");
    Ok(out)
}

/// Declare a continuous layer with a fixed name and indexed color in the layer table.
fn append_layer(out: &mut String, name: &str, color: i32) {
    out.push_str(&format!(
        "0\nLAYER\n100\nAcDbSymbolTableRecord\n100\nAcDbLayerTableRecord\n2\n{name}\n70\n0\n62\n{color}\n6\nCONTINUOUS\n"
    ));
}

/// Emit each ring independently, starting with the exterior. No hatch or hole
/// association is added.
fn append_polygon(out: &mut String, layer: &str, polygon: &ViolationPolygon) {
    append_polyline(out, layer, &polygon.exterior);
    for hole in &polygon.holes {
        append_polyline(out, layer, hole);
    }
}

/// Omit a repeated final vertex and set the closed flag. Skip sequences shorter than
/// two points before removing closure.
fn append_polyline(out: &mut String, layer: &str, ring: &[[f64; 2]]) {
    if ring.len() < 2 {
        return;
    }
    let closed_len = if ring.first() == ring.last() {
        ring.len() - 1
    } else {
        ring.len()
    };
    out.push_str(&format!(
        "0\nLWPOLYLINE\n100\nAcDbEntity\n8\n{layer}\n100\nAcDbPolyline\n90\n{closed_len}\n70\n1\n"
    ));
    for point in ring.iter().take(closed_len) {
        out.push_str(&format!("10\n{:.6}\n20\n{:.6}\n", point[0], point[1]));
    }
}

/// Place a marker on the finding layer at zero elevation using the shared drawing
/// radius.
fn append_circle(out: &mut String, layer: &str, point: [f64; 2], radius: f64) {
    out.push_str(&format!(
        "0\nCIRCLE\n100\nAcDbEntity\n8\n{layer}\n100\nAcDbCircle\n10\n{:.6}\n20\n{:.6}\n30\n0.000000\n40\n{radius:.6}\n",
        point[0], point[1]
    ));
}

/// Verify DXF section, layer, entity and vertex-count records.
#[cfg(test)]
mod tests {
    use crate::report::{Report, Severity, Violation, ViolationPolygon, report_summary};

    use super::report_to_dxf;

    /// Require a closed outline and a location marker in a terminated drawing.
    #[test]
    fn renders_polylines_and_circles() {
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

        let dxf = report_to_dxf(&report).unwrap();

        assert!(dxf.contains("SECTION\n2\nENTITIES"));
        assert!(dxf.contains("LWPOLYLINE"));
        assert!(dxf.contains("CIRCLE"));
        assert!(dxf.contains("HYPERDRC_ERROR"));
        assert!(dxf.ends_with("0\nEOF\n"));
    }

    /// LWPOLYLINE requires a modern DXF header and the polyline subclass.
    #[test]
    fn modern_reader_can_locate_ring_vertices() {
        let mut report = crate::report::review_fixture();
        report.violations[0] = crate::report::review_fixture_finding(
            "first",
            vec![ViolationPolygon {
                area: 15.,
                exterior: vec![[0., 0.], [4., 0.], [4., 4.], [0., 4.], [0., 0.]],
                holes: vec![vec![[1., 1.], [2., 1.], [2., 2.], [1., 2.]]],
            }],
            vec![[2., 3.]],
        );
        let text = report_to_dxf(&report).unwrap();
        assert!(text.contains("$ACADVER\n1\nAC1015\n"));
        assert!(text.contains("TABLE\n2\nLAYER\n5\n1\n100\nAcDbSymbolTable\n"));
        assert_eq!(text.matches("100\nAcDbPolyline\n90\n4\n70\n1\n").count(), 2);
        assert_eq!(text.matches("100\nAcDbCircle\n").count(), 2);
    }
}
