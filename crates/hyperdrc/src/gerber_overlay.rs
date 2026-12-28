//! Gerber review drawings of active findings in board millimeters. Regions and round
//! flashes are quantized display geometry for a viewer. Keep the structured report
//! for check coverage, waivers and evidence.

use crate::report::{Report, ReviewError, Severity, Violation, ViolationPolygon};

/// Integer grid units per millimeter for the declared 4.6 coordinate format.
const COORD_SCALE: f64 = 1_000_000.0;

/// Render each active polygon and flash every location using aperture D10. Set its
/// diameter to one percent of the larger extent clamped to 0.05–0.50 mm. Emit a
/// comment even for a finding with no geometry.
///
/// # Errors
///
/// Return [`ReviewError`] on nonfinite active geometry, coordinates outside the
/// signed 4.6 format or fewer than three distinct grid vertices in a contour. Valid
/// simple rings with disjoint interior holes are caller inputs. Rounding can change
/// topology. No post-rounding simplicity or area proof is performed.
pub fn report_to_gerber(report: &Report) -> Result<String, ReviewError> {
    report_to_gerber_with_options(
        report,
        "HyperDRC violation overlay - review artifact only",
        1.0,
    )
}

/// Produce a review drawing with twice the point diameter of [`report_to_gerber`].
/// The same geometry checks and errors apply. Polygon dimensions stay unchanged. No
/// clearance offset or manufacturing rule is computed.
pub fn report_to_gerber_keepout(report: &Report) -> Result<String, ReviewError> {
    report_to_gerber_with_options(
        report,
        "HyperDRC generated keepout overlay - review artifact only",
        2.0,
    )
}

/// Build the complete drawing in memory. Select the aperture before any exposure and
/// track whether a later clear would affect earlier findings.
fn report_to_gerber_with_options(
    report: &Report,
    title: &str,
    point_scale: f64,
) -> Result<String, ReviewError> {
    let point_diameter = report.overlay_bounds()?.map_or(0.25, |bounds| {
        (bounds.marker_span() * 0.01).clamp(0.05, 0.50)
    }) * point_scale;
    let mut out = String::new();
    out.push_str("G04 ");
    out.push_str(title);
    out.push_str("*\n");
    out.push_str("%FSLAX46Y46*%\n");
    out.push_str("%MOMM*%\n");
    out.push_str("%TF.FileFunction,Other,Drawing*%\n");
    out.push_str("%TF.Part,Single*%\n");
    out.push_str(&format!("%ADD10C,{point_diameter:.6}*%\n"));
    out.push_str("G01*\n");
    out.push_str("%LPD*%\n");

    out.push_str("D10*\n");
    let mut previous_exposure = false;
    for violation in &report.violations {
        append_violation_comment(&mut out, violation);
        for polygon in violation.polygons() {
            append_polygon_region(&mut out, polygon, previous_exposure)?;
            previous_exposure = true;
        }
        for location in violation.locations() {
            let [x, y] = coordinate(*location)?;
            out.push_str(&format!("X{x}Y{y}D03*\n"));
            previous_exposure = true;
        }
    }

    out.push_str("M02*\n");
    Ok(out)
}

/// Encode severity, display key, check and any message in one sanitized G04 record.
fn append_violation_comment(out: &mut String, violation: &Violation) {
    out.push_str("G04 ");
    out.push_str(match violation.severity() {
        Severity::Error => "ERROR",
        Severity::Warning => "WARNING",
    });
    out.push(' ');
    out.push_str(&gerber_comment_text(violation.id()));
    out.push(' ');
    out.push_str(&gerber_comment_text(violation.check()));
    if let Some(message) = violation.message() {
        out.push(' ');
        out.push_str(&gerber_comment_text(message));
    }
    out.push_str("*\n");
}

/// Use dark and clear exposures for the first polygon on a blank image. After any
/// prior exposure, put all contours of this polygon in one even-odd region so holes
/// preserve existing material.
fn append_polygon_region(
    out: &mut String,
    polygon: &ViolationPolygon,
    previous_exposure: bool,
) -> Result<(), ReviewError> {
    out.push_str("G36*\n");
    append_contour(out, &polygon.exterior)?;
    if previous_exposure {
        // A clear exposure would subtract material from every earlier finding.
        // Keep the holes local to this one even-odd region.
        for hole in &polygon.holes {
            append_contour(out, hole)?;
        }
    }
    out.push_str("G37*\n");
    if !previous_exposure {
        // Preserve the initial dark/clear layout for single-profile viewers.
        for hole in &polygon.holes {
            out.push_str("%LPC*%\nG36*\n");
            append_contour(out, hole)?;
            out.push_str("G37*\n%LPD*%\n");
        }
    }
    Ok(())
}

/// Move to the first grid vertex and draw a closed contour. Skip consecutive repeats
/// and reject fewer than three distinct vertices. A failed append discards the
/// enclosing drawing.
fn append_contour(out: &mut String, ring: &[[f64; 2]]) -> Result<(), ReviewError> {
    let mut points = ring.iter().copied().map(coordinate);
    let first = points.next().ok_or(ReviewError::CollapsedContour)??;
    out.push_str(&format!("X{}Y{}D02*\n", first[0], first[1]));
    let mut previous = first;
    let mut second = None;
    let mut third = false;
    for point in points {
        let point = point?;
        if point == previous {
            continue;
        }
        if point != first && *second.get_or_insert(point) != point {
            third = true;
        }
        out.push_str(&format!("X{}Y{}D01*\n", point[0], point[1]));
        previous = point;
    }
    if !third {
        return Err(ReviewError::CollapsedContour);
    }
    if previous != first {
        out.push_str(&format!("X{}Y{}D01*\n", first[0], first[1]));
    }
    Ok(())
}

/// Round both board axes to the declared Gerber grid, returning the first range
/// failure.
fn coordinate(point: [f64; 2]) -> Result<[i64; 2], ReviewError> {
    Ok([gerber_number(point[0])?, gerber_number(point[1])?])
}

/// Scale a finite millimeter coordinate in binary64 and round ties away from zero.
/// Check the resulting ten-digit magnitude before casting.
fn gerber_number(value: f64) -> Result<i64, ReviewError> {
    let scaled = (value * COORD_SCALE).round();
    if scaled.abs() >= 10_000_000_000. {
        return Err(ReviewError::OutOfRange {
            format: "Gerber 4.6",
            value,
        });
    }
    Ok(scaled as i64)
}

/// Remove record and parameter delimiters, collapse spaces and replace unsupported
/// characters with question marks.
fn gerber_comment_text(value: &str) -> String {
    value
        .chars()
        .map(|ch| match ch {
            '*' | '%' | '\n' | '\r' => ' ',
            ch if ch.is_ascii_graphic() || ch == ' ' => ch,
            _ => '?',
        })
        .collect::<String>()
        .split_whitespace()
        .collect::<Vec<_>>()
        .join(" ")
}

/// Inspect drawing commands and classify points after importing the emitted image.
#[cfg(test)]
mod tests {
    use crate::report::{Report, Severity, Violation, ViolationPolygon, report_summary};

    use super::{report_to_gerber, report_to_gerber_keepout};

    /// Check the first clear hole, flash operation, header, terminator and comment
    /// delimiters.
    #[test]
    fn renders_regions_and_flashes() {
        let violations = vec![
            Violation::new(
                "test-poly",
                Severity::Error,
                vec!["F.Cu".to_string()],
                None,
                vec![ViolationPolygon {
                    area: 1.0,
                    exterior: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]],
                    holes: vec![vec![[0.2, 0.2], [0.3, 0.2], [0.3, 0.3], [0.2, 0.2]]],
                }],
                Vec::new(),
                Some("poly".to_string()),
            ),
            Violation::new(
                "test-point",
                Severity::Warning,
                vec!["F.Cu".to_string()],
                None,
                Vec::new(),
                vec![[2.0, 2.0]],
                Some("bad * comment % chars".to_string()),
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

        let gerber = report_to_gerber(&report).unwrap();

        assert!(gerber.contains("%FSLAX46Y46*%"));
        assert!(gerber.contains("%MOMM*%"));
        assert!(gerber.contains("G36*"));
        assert!(gerber.contains("%LPC*%"));
        assert!(gerber.contains("D03*"));
        assert!(gerber.ends_with("M02*\n"));
        assert!(!gerber.contains("bad * comment"));
    }

    /// Distinguish the two aperture diameters at the minimum marker size.
    #[test]
    fn renders_keepout_overlay_with_larger_marker_aperture() {
        let violations = vec![Violation::new(
            "test-point",
            Severity::Warning,
            vec!["F.Cu".to_string()],
            None,
            Vec::new(),
            vec![[2.0, 2.0]],
            Some("point".to_string()),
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

        let overlay = report_to_gerber(&report).unwrap();
        let keepout = report_to_gerber_keepout(&report).unwrap();

        assert!(keepout.contains("generated keepout overlay"));
        assert!(keepout.contains("%ADD10C,0.100000*%"));
        assert!(overlay.contains("%ADD10C,0.050000*%"));
    }

    /// A D03 flash requires the declared aperture to be selected on both outputs.
    #[test]
    fn select_marker_before_the_first_flash() {
        use crate::gerber_metadata::{GerberMetadataIssueKind, parse_gerber_metadata_report};
        let report = crate::report::review_fixture();
        for render in [report_to_gerber, report_to_gerber_keepout] {
            let text = render(&report).unwrap();
            let metadata = parse_gerber_metadata_report(text.as_bytes());
            assert!(!metadata.issues.iter().any(|i| matches!(
                i.kind,
                GerberMetadataIssueKind::MissingCurrentAperture { .. }
            )));
            let image = crate::PcbRegion::from_gerber(text.as_bytes(), None).unwrap();
            assert_eq!(
                image.classify_xy(2.into(), 3.into()).unwrap(),
                hypercurve::RegionPointLocation::Inside
            );
        }
    }

    /// The middle of the outer window contains a separate earlier finding.
    /// A later clear exposure must not cut it out of the accumulated image.
    #[test]
    fn holes_preserve_other_findings_in_either_order() {
        use hypercurve::RegionPointLocation::{Inside, Outside};
        let square = |a, b| vec![[a, a], [b, a], [b, b], [a, b]];
        let mut report = crate::report::review_fixture();
        report.violations[0] = crate::report::review_fixture_finding(
            "first",
            vec![ViolationPolygon {
                area: 4.,
                exterior: square(4., 6.),
                holes: vec![],
            }],
            vec![],
        );
        report.violations[1] = crate::report::review_fixture_finding(
            "second",
            vec![ViolationPolygon {
                area: 64.,
                exterior: square(0., 10.),
                holes: vec![square(2., 8.)],
            }],
            vec![],
        );
        for _ in 0..2 {
            let text = report_to_gerber(&report).unwrap();
            let image = crate::PcbRegion::from_gerber(text.as_bytes(), None).unwrap();
            for (x, expected) in [
                (1, Inside),
                (3, Outside),
                (5, Inside),
                (9, Inside),
                (11, Outside),
            ] {
                assert_eq!(
                    image.classify_xy(x.into(), 5.into()).unwrap(),
                    expected,
                    "x={x}"
                );
            }
            assert!(text.contains("X2000000Y8000000D01*\nX2000000Y2000000D01*\nG37*"));
            report.violations.reverse();
        }
    }

    /// Reject coordinates that carry into the fifth integer digit and
    /// contours whose distinct vertices coalesce on the export grid.
    #[test]
    fn grid_boundaries_fail_before_returning_an_image() {
        use crate::report::ReviewError;
        let mut report = crate::report::review_fixture();
        report.violations[0] = crate::report::review_fixture_finding(
            "first",
            vec![],
            vec![[-9999.999999, 9999.999999]],
        );
        assert!(
            report_to_gerber(&report)
                .unwrap()
                .contains("X-9999999999Y9999999999D03*")
        );
        report.violations[0] = crate::report::review_fixture_finding(
            "first",
            vec![],
            vec![[-9999.999999, 9999.9999999]],
        );
        assert!(matches!(
            report_to_gerber(&report),
            Err(ReviewError::OutOfRange { .. })
        ));
        report.violations[0] = crate::report::review_fixture_finding(
            "first",
            vec![ViolationPolygon {
                area: 1e-8,
                exterior: vec![[0., 0.], [1., 0.], [1., 2e-8]],
                holes: vec![],
            }],
            vec![],
        );
        assert!(matches!(
            report_to_gerber_keepout(&report),
            Err(ReviewError::CollapsedContour)
        ));
    }
}
