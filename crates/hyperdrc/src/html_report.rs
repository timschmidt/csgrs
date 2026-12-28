//! Self-contained HTML report sink for design and manufacturing review packets.
//!
//! The HTML report intentionally embeds the existing SVG overlay instead of
//! creating a second drawing path. That keeps visual review consistent across
//! `--svg-overlay` artifacts and browser-based report bundles.

use crate::report::{Report, Violation};
use crate::svg_overlay;

/// Build a self-contained browser review with stored totals, check outcomes,
/// diagnostics, inputs, active and waived cards and an active-only SVG overlay.
/// Filters change visibility without recomputing counts. Use the structured report to
/// retrieve all coordinates, source ranges and coverage metadata.
pub fn report_to_html(report: &Report) -> String {
    let parts = report.parts();
    let mut out = String::new();
    out.push_str("<!doctype html>\n<html lang=\"en\">\n<head>\n");
    out.push_str("<meta charset=\"utf-8\">\n");
    out.push_str("<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n");
    out.push_str("<title>hyperdrc report</title>\n");
    out.push_str("<style>\n");
    out.push_str(STYLE);
    out.push_str("</style>\n<script>\n");
    out.push_str(SCRIPT);
    out.push_str("</script>\n</head>\n<body>\n");
    out.push_str("<main>\n");
    out.push_str("<header>\n<h1>hyperdrc report</h1>\n");
    out.push_str(&format!(
        "<p>{} active finding(s), {} waived, {} error(s), {} warning(s).</p>\n",
        parts.violations.len(),
        parts.waived_violations.len(),
        report.summary().errors,
        report.summary().warnings
    ));
    out.push_str("</header>\n");

    out.push_str("<section>\n<h2>Summary</h2>\n");
    out.push_str("<table><thead><tr><th>Check</th><th>Findings</th></tr></thead><tbody>\n");
    for check in &report.summary().checks {
        out.push_str(&format!(
            "<tr><td>{}</td><td>{}</td></tr>\n",
            escape_html(&check.check),
            check.count
        ));
    }
    if report.summary().checks.is_empty() {
        out.push_str("<tr><td colspan=\"2\">No active findings.</td></tr>\n");
    }
    out.push_str("</tbody></table>\n</section>\n");

    if !parts.coverage.checks.is_empty() {
        out.push_str("<section>\n<h2>Check coverage</h2>\n<table><thead><tr><th>Check</th><th>Status</th><th>Reason</th></tr></thead><tbody>\n");
        for record in &parts.coverage.checks {
            out.push_str(&format!(
                "<tr><td>{}</td><td>{:?}</td><td>{}</td></tr>\n",
                escape_html(&record.check),
                record.status,
                escape_html(record.reason.as_deref().unwrap_or_default()),
            ));
        }
        out.push_str("</tbody></table>\n</section>\n");
    }

    out.push_str("<section>\n<h2>Parser Diagnostics</h2>\n");
    if parts.diagnostics.is_empty() {
        out.push_str("<p>No parser diagnostics were recorded.</p>\n");
    } else {
        out.push_str("<table><thead><tr><th>Severity</th><th>Source</th><th>Line</th><th>Code</th><th>Message</th></tr></thead><tbody>\n");
        for diagnostic in &parts.diagnostics {
            out.push_str(&format!(
                "<tr><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td></tr>\n",
                escape_html(&format!("{:?}", diagnostic.severity)),
                escape_html(&diagnostic.source),
                diagnostic
                    .line
                    .map(|line| line.to_string())
                    .unwrap_or_default(),
                escape_html(&diagnostic.code),
                escape_html(&diagnostic.message)
            ));
        }
        out.push_str("</tbody></table>\n");
    }
    out.push_str("</section>\n");

    out.push_str("<section>\n<h2>Overlay</h2>\n<div class=\"overlay\">\n");
    out.push_str(&svg_overlay::report_to_svg(report));
    out.push_str("</div>\n</section>\n");

    let states = finding_states(report);
    if !states.is_empty() {
        out.push_str("<section>\n<h2>Finding State</h2>\n<div class=\"filter-controls\">\n");
        for state in &states {
            out.push_str(&format!(
                "<label><input type=\"checkbox\" data-state-toggle=\"{}\" checked> {}</label>\n",
                escape_html_attr(state),
                escape_html(state)
            ));
        }
        out.push_str("</div>\n</section>\n");
    }

    let layers = finding_layers(report);
    if !layers.is_empty() {
        out.push_str("<section>\n<h2>Layers</h2>\n<div class=\"filter-controls\">\n");
        for layer in &layers {
            out.push_str(&format!(
                "<label><input type=\"checkbox\" data-layer-toggle=\"{}\" checked> {}</label>\n",
                escape_html_attr(layer),
                escape_html(layer)
            ));
        }
        out.push_str("</div>\n</section>\n");
    }

    out.push_str("<section>\n<h2>Inputs</h2>\n");
    if parts.inputs.is_empty() {
        out.push_str("<p>No structured input manifest was recorded.</p>\n");
    } else {
        out.push_str("<table><thead><tr><th>Role</th><th>Adapter</th><th>Path</th><th>Origin</th></tr></thead><tbody>\n");
        for input in &parts.inputs {
            out.push_str(&format!(
                "<tr><td>{}</td><td>{}</td><td>{}</td><td>{}</td></tr>\n",
                escape_html(&format!("{:?}", input.role)),
                escape_html(&format!("{:?}", input.adapter)),
                escape_html(&input.path),
                escape_html(input.origin.as_deref().unwrap_or(""))
            ));
        }
        out.push_str("</tbody></table>\n");
    }
    out.push_str("</section>\n");

    out.push_str("<section>\n<h2>Findings</h2>\n");
    if parts.violations.is_empty() && parts.waived_violations.is_empty() {
        out.push_str("<p>No active findings.</p>\n");
    } else {
        out.push_str("<div class=\"findings\">\n");
        for violation in &parts.violations {
            out.push_str(&finding_card(violation, "active"));
        }
        for violation in &parts.waived_violations {
            out.push_str(&finding_card(violation, "waived"));
        }
        out.push_str("</div>\n");
    }
    out.push_str("</section>\n");
    out.push_str("</main>\n</body>\n</html>\n");
    out
}

/// Display the finding ID and evidence digest for one active or waived occurrence.
/// Multiple cards can have the same finding ID, including on the same layer.
fn finding_card(violation: &Violation, state: &str) -> String {
    let severity = violation.severity().label();
    let mut out = String::new();
    out.push_str(&format!(
        "<article class=\"finding {severity} {state}\" data-state=\"{}\" {} data-finding-id=\"{}\">\n",
        escape_html_attr(state),
        svg_overlay::layer_attributes(violation.layers()),
        escape_html_attr(violation.id())
    ));
    out.push_str(&format!(
        "<h3>{}</h3>\n<p class=\"meta\">{} · {} · {}</p>\n",
        escape_html(violation.check()),
        escape_html(state),
        escape_html(violation.id()),
        escape_html(&violation.layers().join(", "))
    ));
    out.push_str(&format!(
        "<p class=\"meta\">Evidence ID: <code>{}</code></p>\n",
        escape_html(violation.evidence_id())
    ));
    if let Some(message) = violation.message() {
        out.push_str(&format!("<p>{}</p>\n", escape_html(message)));
    }
    if !violation.locations().is_empty() {
        out.push_str(&format!(
            "<p class=\"meta\">Locations: {}</p>\n",
            escape_html(&coordinates(violation.locations()))
        ));
    }
    if !violation.polygons().is_empty() {
        out.push_str(&format!(
            "<p class=\"meta\">{} polygon(s), total area {:.6}</p>\n",
            violation.polygons().len(),
            violation.total_area()
        ));
    }
    out.push_str("</article>\n");
    out
}

/// Offer only states present in the report, with active findings first.
fn finding_states(report: &Report) -> Vec<String> {
    let parts = report.parts();
    let mut states = Vec::new();
    if !parts.violations.is_empty() {
        states.push("active".to_string());
    }
    if !parts.waived_violations.is_empty() {
        states.push("waived".to_string());
    }
    states
}

/// Collect sorted distinct nonempty layer names across both waiver states.
fn finding_layers(report: &Report) -> Vec<String> {
    let mut layers = std::collections::BTreeSet::new();
    for violation in report
        .parts()
        .violations
        .iter()
        .chain(report.parts().waived_violations.iter())
    {
        for layer in violation.layers() {
            if !layer.is_empty() {
                layers.insert(layer.clone());
            }
        }
    }
    layers.into_iter().collect()
}

/// Preview at most the first six points to six decimal places in report units.
fn coordinates(locations: &[[f64; 2]]) -> String {
    locations
        .iter()
        .take(6)
        .map(|point| format!("({:.6}, {:.6})", point[0], point[1]))
        .collect::<Vec<_>>()
        .join(", ")
}

/// Encode markup delimiters, ampersands and both quote characters in report text.
fn escape_html(value: &str) -> String {
    value
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&#39;")
}

/// Apply the same escaping to values inside quoted HTML attributes.
fn escape_html_attr(value: &str) -> String {
    escape_html(value)
}

/// Inline layout, severity accents and waiver cues for offline review.
const STYLE: &str = r#"
:root {
  color-scheme: light;
  font-family: Inter, ui-sans-serif, system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
  color: #17202a;
  background: #f6f8fa;
}
body {
  margin: 0;
}
main {
  max-width: 1120px;
  margin: 0 auto;
  padding: 32px 20px 48px;
}
header, section {
  margin-bottom: 28px;
}
h1, h2, h3, p {
  margin-top: 0;
}
table {
  width: 100%;
  border-collapse: collapse;
  background: #ffffff;
  border: 1px solid #d8dee4;
}
th, td {
  padding: 8px 10px;
  border-bottom: 1px solid #d8dee4;
  text-align: left;
  vertical-align: top;
}
th {
  background: #eef2f5;
}
.overlay {
  overflow: auto;
  background: #ffffff;
  border: 1px solid #d8dee4;
}
.overlay svg {
  display: block;
  width: 100%;
  min-height: 280px;
}
.filter-controls {
  display: flex;
  flex-wrap: wrap;
  gap: 8px;
}
.filter-controls label {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  background: #ffffff;
  border: 1px solid #d8dee4;
  padding: 6px 10px;
}
.findings {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(280px, 1fr));
  gap: 12px;
}
.finding {
  background: #ffffff;
  border: 1px solid #d8dee4;
  border-left-width: 6px;
  padding: 12px;
}
.finding.error {
  border-left-color: #cf222e;
}
.finding.warning {
  border-left-color: #9a6700;
}
.finding.waived {
  opacity: 0.72;
  border-left-style: dashed;
}
.meta {
  overflow-wrap: anywhere;
  color: #57606a;
  font-size: 0.92rem;
}
"#;

/// Show cards and active overlay marks only for selected states and at least one
/// selected layer. Layerless items depend on state alone. Read JSON names to preserve
/// embedded separators.
const SCRIPT: &str = r#"
document.addEventListener("DOMContentLoaded", () => {
  const toggles = Array.from(document.querySelectorAll("[data-layer-toggle]"));
  const stateToggles = Array.from(document.querySelectorAll("[data-state-toggle]"));
  const activeLayers = () => new Set(
    toggles
      .filter((toggle) => toggle.checked)
      .map((toggle) => toggle.getAttribute("data-layer-toggle"))
  );
  const activeStates = () => new Set(
    stateToggles
      .filter((toggle) => toggle.checked)
      .map((toggle) => toggle.getAttribute("data-state-toggle"))
  );
  const itemLayers = (item) => JSON.parse(item.getAttribute("data-layers-json"))
    .filter(Boolean);
  const refresh = () => {
    const active = activeLayers();
    const states = activeStates();
    document.querySelectorAll("[data-layers-json]").forEach((item) => {
      const layers = itemLayers(item);
      const state = item.getAttribute("data-state");
      const layerVisible = layers.length === 0 || layers.some((layer) => active.has(layer));
      const stateVisible = !state || states.has(state);
      const visible = layerVisible && stateVisible;
      item.style.display = visible ? "" : "none";
    });
  };
  toggles.forEach((toggle) => toggle.addEventListener("change", refresh));
  stateToggles.forEach((toggle) => toggle.addEventListener("change", refresh));
  refresh();
});
"#;

/// Check embedded SVG, report text escaping and shared filter metadata.
#[cfg(test)]
mod tests {
    use crate::report::{ReportParts, Severity, Violation};

    use super::report_to_html;

    /// Verify both waiver states, controls, display IDs and escaped user text.
    #[test]
    fn html_report_contains_summary_overlay_and_escaped_findings() {
        let violations = vec![Violation::new(
            "mask<sliver>",
            Severity::Error,
            vec!["F.Mask".to_string()],
            None,
            Vec::new(),
            vec![[1.0, 2.0]],
            Some("opening crosses R1 & C1".to_string()),
        )];
        let waived = vec![Violation::new(
            "waived-check",
            Severity::Warning,
            vec!["B.Mask".to_string()],
            None,
            Vec::new(),
            vec![[3.0, 4.0]],
            Some("accepted finding".to_string()),
        )];
        let report = ReportParts {
            files: vec!["board.gbr".to_string()],
            waived_violations: waived,
            violations,
            ..Default::default()
        }
        .finish();

        let html = report_to_html(&report);

        assert!(html.contains("<!doctype html>"));
        assert!(html.contains("1 active finding(s), 1 waived, 1 error(s), 0 warning(s)."));
        assert!(html.contains("<svg"));
        assert!(html.contains("data-layer-toggle=\"F.Mask\""));
        assert!(html.contains("data-layer-toggle=\"B.Mask\""));
        assert!(html.contains("data-state-toggle=\"active\""));
        assert!(html.contains("data-state-toggle=\"waived\""));
        assert!(html.contains("data-layers=\"F.Mask\""));
        assert!(html.contains("data-state=\"waived\""));
        assert!(!html.contains("data-geometry-hash="));
        assert!(!html.contains("Geometry hash:"));
        for finding in [
            &report.parts().violations[0],
            &report.parts().waived_violations[0],
        ] {
            assert!(html.contains(&format!("data-finding-id=\"{}\"", finding.id())));
            assert!(html.contains(&format!(
                "Evidence ID: <code>{}</code>",
                finding.evidence_id()
            )));
        }
        assert!(html.contains("mask&lt;sliver&gt;"));
        assert!(html.contains("opening crosses R1 &amp; C1"));
        assert!(html.contains("1 waived"));
    }

    /// Layer names can contain the legacy separator. Coverage and state must remain visible.
    #[test]
    fn isolated_layer_names_and_uncertain_checks() {
        let report = crate::report::review_fixture();
        let html = report_to_html(&report);
        assert!(html.contains("missing stackup"));
        assert!(html.contains(report.parts().violations[0].evidence_id()));
        assert_eq!(html.matches("data-state=\"active\"").count(), 4);
        assert_eq!(
            html.matches(r#"data-layers-json="[&quot;A|B&quot;]""#)
                .count(),
            4
        );
        assert_eq!(
            html.matches(r#"data-layers-json="[&quot;A&quot;]""#)
                .count(),
            1
        );
        assert!(!html.contains("states.size === 0"));
    }
}
