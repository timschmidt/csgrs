//! Excellon-style drill-map review of active findings. Marker sizes depend on the
//! displayed extent and have no machining meaning. Check the structured report for
//! evidence and geometry without a marker.

use crate::report::{OverlayBounds, Report, ReviewError, Severity, Violation, ViolationPolygon};

/// Fixed integer units per millimeter used for review hits.
const COORD_SCALE: f64 = 1000.0;

/// Emit locations as hits on one metric tool. For findings without locations, emit
/// the bounding-box center of each nonempty polygon exterior. This point can lie
/// outside the material or inside a hole. Set tool diameter to one percent of the
/// larger extent clamped to 0.10–0.80 mm.
///
/// Declare three fractional digits and at least four integer digits so a short hit
/// such as `X5` means 0.005 mm. The full map is built in memory. Return
/// [`ReviewError`] for nonfinite active geometry or a scaled hit outside the signed
/// 64-bit range.
pub fn report_to_excellon(report: &Report) -> Result<String, ReviewError> {
    let limits = report.overlay_bounds()?;
    let diameter = limits.map_or(0.30, |bounds| {
        (bounds.marker_span() * 0.01).clamp(0.10, 0.80)
    });
    let mut out = String::new();
    out.push_str("; HyperDRC finding marker drill map - review artifact only\n");
    let integer_digits = limits.map_or(4, |b| {
        let span = b
            .min_x
            .abs()
            .max(b.max_x.abs())
            .max(b.min_y.abs())
            .max(b.max_y.abs());
        format!("{:.0}", (span * COORD_SCALE).round())
            .len()
            .saturating_sub(3)
            .max(4)
    });
    out.push_str(&format!("M48\n;FILE_FORMAT={integer_digits}:3\n"));
    out.push_str("METRIC,TZ\n");
    out.push_str(&format!("T01C{diameter:.3}\n"));
    out.push_str("%\n");
    out.push_str("T01\n");

    for violation in &report.violations {
        append_violation_comment(&mut out, violation);
        for location in violation.locations() {
            out.push_str(&format!("{}\n", coordinate(*location)?));
        }
        if violation.locations().is_empty() {
            for polygon in violation.polygons() {
                if let Some(center) = polygon_center(polygon) {
                    out.push_str(&format!("{}\n", coordinate(center)?));
                }
            }
        }
    }

    out.push_str("M30\n");
    Ok(out)
}

/// Write a single semicolon comment carrying severity, display key, check and
/// optional message.
fn append_violation_comment(out: &mut String, violation: &Violation) {
    out.push_str("; ");
    out.push_str(match violation.severity() {
        Severity::Error => "ERROR",
        Severity::Warning => "WARNING",
    });
    out.push(' ');
    out.push_str(&comment_text(violation.id()));
    out.push(' ');
    out.push_str(&comment_text(violation.check()));
    if let Some(message) = violation.message() {
        out.push(' ');
        out.push_str(&comment_text(message));
    }
    out.push('\n');
}

/// Use the midpoint of each exterior extent, avoiding overflow in the sum. Return no
/// marker for an empty exterior.
fn polygon_center(polygon: &ViolationPolygon) -> Option<[f64; 2]> {
    let bounds = OverlayBounds::from_points(&polygon.exterior)?;
    Some([
        bounds.min_x.midpoint(bounds.max_x),
        bounds.min_y.midpoint(bounds.max_y),
    ])
}

/// Encode both axes with the same fixed decimal scale, preserving signs and zero.
fn coordinate(point: [f64; 2]) -> Result<String, ReviewError> {
    Ok(format!(
        "X{}Y{}",
        excellon_number(point[0])?,
        excellon_number(point[1])?
    ))
}

/// Scale finite millimeters in binary64, round ties away from zero and reject
/// saturation before converting the hit to a signed decimal integer.
fn excellon_number(value: f64) -> Result<String, ReviewError> {
    let scaled = (value * COORD_SCALE).round();
    if scaled < i64::MIN as f64 || scaled >= -(i64::MIN as f64) {
        return Err(ReviewError::OutOfRange {
            format: "Excellon",
            value,
        });
    }
    Ok((scaled as i64).to_string())
}

/// Keep printable ASCII on one line, collapse spaces and substitute a question mark
/// for unsupported characters.
fn comment_text(value: &str) -> String {
    value
        .chars()
        .map(|ch| match ch {
            '\n' | '\r' => ' ',
            ch if ch.is_ascii_graphic() || ch == ' ' => ch,
            _ => '?',
        })
        .collect::<String>()
        .split_whitespace()
        .collect::<Vec<_>>()
        .join(" ")
}

/// Verify tool selection and metric hit values through the Excellon reader.
#[cfg(test)]
mod tests {
    use crate::report::{Report, Severity, Violation, ViolationPolygon, report_summary};

    use super::report_to_excellon;

    /// Check explicit points, a polygon fallback center, comment separation and the
    /// end record.
    #[test]
    fn renders_drill_markers_for_points_and_polygons() {
        let violations = vec![
            Violation::new(
                "point",
                Severity::Warning,
                vec!["F.Cu".to_string()],
                None,
                Vec::new(),
                vec![[1.25, 2.5]],
                Some("point marker".to_string()),
            ),
            Violation::new(
                "poly",
                Severity::Error,
                vec!["B.Cu".to_string()],
                None,
                vec![ViolationPolygon {
                    area: 4.0,
                    exterior: vec![[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 0.0]],
                    holes: Vec::new(),
                }],
                Vec::new(),
                Some("poly marker\ncomment".to_string()),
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

        let excellon = report_to_excellon(&report).unwrap();

        assert!(excellon.contains("M48\n"));
        assert!(excellon.contains("METRIC,TZ\n"));
        assert!(excellon.contains("T01C"));
        assert!(excellon.contains("X1250Y2500"));
        assert!(excellon.contains("X1000Y1000"));
        assert!(excellon.ends_with("M30\n"));
        assert!(!excellon.contains('\r'));
    }

    /// Integer hit fields shorter than four digits also represent thousandths.
    #[test]
    fn submillimeter_hits_reimport_at_the_declared_scale() {
        use crate::scalar::scalar;
        let mut report = crate::report::review_fixture();
        report.violations[0] = crate::report::review_fixture_finding(
            "first",
            vec![],
            vec![[0.005, -0.25], [0.0, 0.999]],
        );
        let text = report_to_excellon(&report).unwrap();
        let hits = crate::excellon::parse_excellon(&text);
        assert_eq!(hits.len(), 3);
        assert_eq!(hits[0].location, [scalar("0.005"), scalar("-0.25")]);
        assert_eq!(hits[1].location, [scalar("0"), scalar("0.999")]);
        assert_eq!(hits[2].location, [scalar("2"), scalar("3")]);
    }

    /// Increase the integer width on a decimal carry and refuse saturated conversions.
    #[test]
    fn wide_hits_declare_the_rounded_width() {
        let mut report = crate::report::review_fixture();
        report.violations[0] =
            crate::report::review_fixture_finding("first", vec![], vec![[9999.9999, 0.]]);
        let text = report_to_excellon(&report).unwrap();
        assert!(text.contains(";FILE_FORMAT=5:3"));
        assert_eq!(
            crate::excellon::parse_excellon(&text)[0].location[0],
            crate::Scalar::from(10000)
        );
        report.violations[0] =
            crate::report::review_fixture_finding("first", vec![], vec![[f64::MAX, 0.]]);
        assert!(matches!(
            report_to_excellon(&report),
            Err(crate::report::ReviewError::OutOfRange { .. })
        ));
    }
}
