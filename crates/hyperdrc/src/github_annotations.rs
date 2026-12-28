//! GitHub Actions annotation sink.
//!
//! GitHub workflow commands create log annotations using a compact stdout
//! protocol. PCB findings do not have source line numbers, so hyperdrc pins the
//! annotation to the first reported layer name and carries coordinates in the
//! message instead of fabricating line/column data.

use crate::report::{Report, Severity, Violation};

/// Emit one newline-terminated workflow command per active finding in report
/// order. An empty active set produces an empty string. The command carries the
/// reported severity, layer label, check name and display geometry.
pub fn report_to_github_annotations(report: &Report) -> String {
    let mut output = String::new();
    for violation in &report.violations {
        output.push_str(&annotation(violation));
        output.push('\n');
    }
    output
}

/// Use the first layer as the file property, falling back to “hyperdrc” when absent.
fn annotation(violation: &Violation) -> String {
    let command = match violation.severity() {
        Severity::Error => "error",
        Severity::Warning => "warning",
    };
    let file = violation
        .layers()
        .first()
        .map(String::as_str)
        .unwrap_or("hyperdrc");
    let title = format!("hyperdrc {}", violation.check());

    format!(
        "::{command} file={},title={}::{}",
        escape_property(file),
        escape_property(&title),
        escape_message(&message(violation))
    )
}

/// Join the display ID, message or fallback description and available geometry summaries.
fn message(violation: &Violation) -> String {
    let mut parts = vec![
        format!("id {}", violation.id()),
        violation.message().map(str::to_owned).unwrap_or_else(|| {
            format!(
                "{} on {}",
                violation.check(),
                violation.layers().join(" + ")
            )
        }),
    ];

    if !violation.locations().is_empty() {
        parts.push(format!(
            "locations {}",
            coordinate_list(violation.locations())
        ));
    }
    if !violation.polygons().is_empty() {
        parts.push(format!(
            "{} polygon(s), total area {:.6}",
            violation.polygons().len(),
            violation.total_area()
        ));
    }

    parts.join("; ")
}

/// Show the first four point locations in report order with six fractional digits.
fn coordinate_list(locations: &[[f64; 2]]) -> String {
    locations
        .iter()
        .take(4)
        .map(|point| format!("({:.6}, {:.6})", point[0], point[1]))
        .collect::<Vec<_>>()
        .join(", ")
}

/// Encode literal percent signs before CR and LF so a message stays on one command line.
fn escape_message(value: &str) -> String {
    value
        .replace('%', "%25")
        .replace('\r', "%0D")
        .replace('\n', "%0A")
}

/// Also encode colon and comma in file and title properties.
fn escape_property(value: &str) -> String {
    escape_message(value)
        .replace(':', "%3A")
        .replace(',', "%2C")
}

#[cfg(test)]
/// Workflow command encoding witnesses for active findings.
mod tests {
    use crate::report::{Report, Severity, Violation, report_summary};

    use super::report_to_github_annotations;

    #[test]
    /// Verify property delimiters, message newlines and the rendered point location.
    fn github_annotations_escape_protocol_fields_and_include_geometry() {
        let violations = vec![Violation::new(
            "silkscreen-clearance",
            Severity::Warning,
            vec!["top,silk.gbr".to_string()],
            None,
            Vec::new(),
            vec![[1.25, 2.5]],
            Some("legend crosses pad: U1\nreview".to_string()),
        )];
        let report = Report {
            files: vec!["top,silk.gbr".to_string()],
            inputs: Vec::new(),
            diagnostics: Vec::new(),
            coverage: Default::default(),
            violation_count: violations.len(),
            waived_count: 0,
            waived_violations: Vec::new(),
            summary: report_summary(&violations, 0),
            violations,
        };

        let annotations = report_to_github_annotations(&report);

        assert!(annotations.starts_with("::warning file=top%2Csilk.gbr"));
        assert!(annotations.contains("legend crosses pad: U1%0Areview"));
        assert!(!annotations.contains("geometry_hash"));
        assert!(annotations.contains(&format!("id {}", report.violations[0].id())));
        assert!(annotations.contains("locations (1.250000, 2.500000)"));
    }
}
