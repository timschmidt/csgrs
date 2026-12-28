//! JUnit XML report sink for CI systems that do not ingest SARIF.
//!
//! JUnit XML is a de facto interchange format rather than a tightly maintained
//! standard. The adapter therefore emits the conservative subset most CI
//! systems accept: one testsuite, one testcase per active finding, and one
//! failure element per testcase carrying the geometric context in text.

use crate::report::{Report, Severity, Violation};

/// Build one XML 1.0 suite with a failing case for every active finding,
/// including warnings. Waived findings contribute only to the waived summary
/// property. Invalid XML scalar values in display text render as U+FFFD.
pub fn report_to_junit(report: &Report) -> String {
    let mut out = String::new();
    out.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    out.push_str(&format!(
        "<testsuite name=\"hyperdrc\" tests=\"{}\" failures=\"{}\" errors=\"0\" skipped=\"0\">\n",
        report.violations.len(),
        report.violations.len()
    ));
    out.push_str("  <properties>\n");
    out.push_str(&format!(
        "    <property name=\"errors\" value=\"{}\"/>\n",
        report.summary.errors
    ));
    out.push_str(&format!(
        "    <property name=\"warnings\" value=\"{}\"/>\n",
        report.summary.warnings
    ));
    out.push_str(&format!(
        "    <property name=\"waived\" value=\"{}\"/>\n",
        report.waived_count
    ));
    out.push_str(&format!(
        "    <property name=\"diagnostics\" value=\"{}\"/>\n",
        report.diagnostics.len()
    ));
    out.push_str("  </properties>\n");

    for violation in &report.violations {
        out.push_str(&testcase(violation));
    }

    out.push_str("</testsuite>\n");
    out
}

/// Escape the check name and finding ID for the testcase and attach a single failure with severity and geometry context.
fn testcase(violation: &Violation) -> String {
    let mut out = String::new();
    out.push_str(&format!(
        "  <testcase classname=\"hyperdrc.{}\" name=\"{}\">\n",
        escape_attr(violation.check()),
        escape_attr(violation.id())
    ));
    out.push_str(&format!(
        "    <failure type=\"{}\" message=\"{}\">{}</failure>\n",
        severity_name(violation.severity()),
        escape_attr(&failure_message(violation)),
        escape_text(&failure_body(violation))
    ));
    out.push_str("  </testcase>\n");
    out
}

/// Use the report severity as a lowercase JUnit failure type.
fn severity_name(severity: Severity) -> &'static str {
    match severity {
        Severity::Error => "error",
        Severity::Warning => "warning",
    }
}

/// Use the original diagnostic when present or describe the check and layers.
fn failure_message(violation: &Violation) -> String {
    violation.message().map(str::to_owned).unwrap_or_else(|| {
        format!(
            "{} on {}",
            violation.check(),
            violation.layers().join(" + ")
        )
    })
}

/// Render the finding ID, check, severity, layers and available point or polygon summary.
fn failure_body(violation: &Violation) -> String {
    let mut body = vec![
        format!("id: {}", violation.id()),
        format!("check: {}", violation.check()),
        format!("severity: {}", severity_name(violation.severity())),
        format!("layers: {}", violation.layers().join(", ")),
    ];
    if !violation.locations().is_empty() {
        body.push(format!("locations: {}", coordinates(violation.locations())));
    }
    if !violation.polygons().is_empty() {
        body.push(format!(
            "polygons: {}, total area: {:.6}",
            violation.polygons().len(),
            violation.total_area()
        ));
    }
    body.join("\n")
}

/// Format the first eight point locations with six fractional digits.
fn coordinates(locations: &[[f64; 2]]) -> String {
    locations
        .iter()
        .take(8)
        .map(|point| format!("({:.6}, {:.6})", point[0], point[1]))
        .collect::<Vec<_>>()
        .join(", ")
}

/// Escape both quote characters after escaping XML character data.
fn escape_attr(value: &str) -> String {
    escape_text(value)
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

/// Replace scalars excluded by XML 1.0 and escape markup delimiters in display text.
fn escape_text(value: &str) -> String {
    value
        .replace(|ch| matches!(ch, '\0'..='\u{8}' | '\u{b}' | '\u{c}' | '\u{e}'..='\u{1f}' | '\u{fffe}' | '\u{ffff}'), "�")
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

#[cfg(test)]
/// Case accounting and XML display-text boundary fixtures.
mod tests {
    use crate::report::{Report, Severity, Violation, report_summary};

    use super::report_to_junit;

    #[test]
    /// Check active-only case accounting, the waived property and XML-escaped diagnostic content.
    fn junit_report_contains_testcase_failures_and_escaped_geometry() {
        let violations = vec![Violation::new(
            "copper<overlap>",
            Severity::Warning,
            vec!["F.Cu".to_string(), "B.Cu".to_string()],
            None,
            Vec::new(),
            vec![[3.0, 4.0]],
            Some("overlap at U1 & U2".to_string()),
        )];
        let report = Report {
            files: Vec::new(),
            inputs: Vec::new(),
            diagnostics: Vec::new(),
            coverage: Default::default(),
            violation_count: violations.len(),
            waived_count: 1,
            waived_violations: Vec::new(),
            summary: report_summary(&violations, 1),
            violations,
        };

        let junit = report_to_junit(&report);

        assert!(junit.contains("<testsuite name=\"hyperdrc\" tests=\"1\" failures=\"1\""));
        assert!(junit.contains("skipped=\"0\""));
        assert!(junit.contains("<property name=\"waived\" value=\"1\"/>"));
        assert!(junit.contains("hyperdrc.copper&lt;overlap&gt;"));
        assert!(junit.contains("overlap at U1 &amp; U2"));
        assert!(!junit.contains("geometry hash:"));
        assert!(junit.contains(&format!("id: {}", report.violations[0].id())));
        assert!(junit.contains("locations: (3.000000, 4.000000)"));
    }
    /// XML 1.0 permits tab, CR, LF and supplementary Unicode. Forbidden
    /// controls and the two excluded BMP code points must yield valid XML text.
    #[test]
    fn unrepresentable_xml_scalars_are_visible_replacements() {
        let input = "before\0\u{000b}\u{fffe}\u{ffff}after\t\n\r🧩";
        let expected = "before����after\t\n\r🧩";
        assert_eq!(super::escape_text(input), expected);
        assert_eq!(super::escape_attr(input), expected);
    }
}
