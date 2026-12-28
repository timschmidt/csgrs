//! Waiver loading, matching, and governance checks.
//!
//! Waivers suppress known findings only when their scope matches. Separate
//! governance checks keep those suppressions reviewable by requiring ownership,
//! reason, review date, source, and geometry hash metadata.

use std::path::Path;

use anyhow::{Context, Result};
use serde::Deserialize;

use crate::date::{current_day_number, parse_iso_day};
use crate::report::{Severity, Violation};

/// Top-level JSON waiver file. Unknown keys fail parsing so a misspelled
/// list cannot silently appear empty.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WaiverFile {
    /// Ordered entries, defaulting to an empty list when omitted.
    #[serde(default)]
    pub waivers: Vec<Waiver>,
}

/// One waiver entry. Matching requires at least one nonblank selector.
/// Every supplied selector must match the finding. Review metadata is audited
/// separately and does not determine whether a scoped waiver matches.
/// Unknown keys fail parsing so an unrecognized restriction cannot
/// broaden the scope of a suppression.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Waiver {
    /// Optional exact violation id.
    pub id: Option<String>,
    /// Optional check identifier.
    pub check: Option<String>,
    /// Optional layer names that must all be present on the violation.
    #[serde(default)]
    pub layers: Vec<String>,
    /// Optional substring that must appear in the violation message.
    pub message_contains: Option<String>,
    /// Reviewable reason for accepting the finding.
    #[serde(default)]
    pub reason: Option<String>,
    /// Person or team responsible for re-review.
    #[serde(default)]
    pub owner: Option<String>,
    /// Review date in `YYYY-MM-DD` format.
    #[serde(default)]
    pub review_date: Option<String>,
    /// Ticket, ECO, drawing note, or other source reference.
    #[serde(default)]
    pub source: Option<String>,
    /// Reviewer-supplied geometry fingerprint. Governance checks presence only.
    #[serde(default)]
    pub geometry_hash: Option<String>,
}

/// Read UTF-8 JSON and return its entries in file order. I/O and schema errors
/// include the file path. An unknown field rejects the entire file.
/// Matching and governance checks run separately.
pub fn load_waivers(path: &Path) -> Result<Vec<Waiver>> {
    let text = std::fs::read_to_string(path)
        .with_context(|| format!("failed to read {}", path.display()))?;
    let file: WaiverFile = serde_json::from_str(&text)
        .with_context(|| format!("failed to parse waiver file {}", path.display()))?;
    Ok(file.waivers)
}

/// Partition findings in input order. A finding enters the waived vector once
/// if any scoped entry matches. Unscoped entries leave all findings active.
/// Malformed numeric evidence stays active so export can report its failure.
pub fn apply_waivers(
    violations: Vec<Violation>,
    waivers: &[Waiver],
) -> (Vec<Violation>, Vec<Violation>) {
    let mut active = Vec::new();
    let mut waived = Vec::new();

    for violation in violations {
        if !waivers.is_empty()
            && violation.validate_geometry().is_ok()
            && waivers.iter().any(|waiver| waiver.matches(&violation))
        {
            waived.push(violation);
        } else {
            active.push(violation);
        }
    }

    (active, waived)
}

/// Report missing scope or review metadata and malformed, expired or
/// unverifiable review dates. A date remains current throughout its UTC day.
/// The CLI appends these warnings after matching when governance is selected.
/// Metadata presence does not authenticate the source or fingerprint.
pub fn governance_violations(waivers: &[Waiver]) -> Vec<Violation> {
    governance_violations_on(waivers, current_day_number())
}

/// Emit warnings in waiver order, checking scope, rationale, owner, date,
/// source and fingerprint. A missing clock permits format validation only.
fn governance_violations_on(waivers: &[Waiver], today: Option<i64>) -> Vec<Violation> {
    let mut violations = Vec::new();

    for (index, waiver) in waivers.iter().enumerate() {
        let label = waiver_scope_label(index, waiver);

        if !waiver.has_scope() {
            violations.push(Violation::new(
                "waiver-governance-scope",
                Severity::Warning,
                vec!["waiver".to_string()],
                None,
                Vec::new(),
                Vec::new(),
                Some(format!(
                    "{label} has no targeting scope; set one of id, check, layers, or message_contains"
                )),
            ));
        }

        if !Waiver::has_text(&waiver.reason) {
            violations.push(Violation::new(
                "waiver-governance-reason",
                Severity::Warning,
                vec!["waiver".to_string()],
                None,
                Vec::new(),
                Vec::new(),
                Some(format!("{label} is missing a reason")),
            ));
        }

        if !Waiver::has_text(&waiver.owner) {
            violations.push(Violation::new(
                "waiver-governance-owner",
                Severity::Warning,
                vec!["waiver".to_string()],
                None,
                Vec::new(),
                Vec::new(),
                Some(format!("{label} is missing an owner")),
            ));
        }

        match waiver.review_date_status(today) {
            ReviewDateStatus::Missing => {
                violations.push(Violation::new(
                    "waiver-governance-review-date",
                    Severity::Warning,
                    vec!["waiver".to_string()],
                    None,
                    Vec::new(),
                    Vec::new(),
                    Some(format!("{label} is missing a review_date")),
                ));
            }
            ReviewDateStatus::Malformed(value) => {
                violations.push(Violation::new(
                    "waiver-governance-review-date-format",
                    Severity::Warning,
                    vec!["waiver".to_string()],
                    None,
                    Vec::new(),
                    Vec::new(),
                    Some(format!(
                        "{label} has invalid review_date {value:?}; use YYYY-MM-DD"
                    )),
                ));
            }
            ReviewDateStatus::Expired(value) => {
                violations.push(Violation::new(
                    "waiver-governance-review-date-expired",
                    Severity::Warning,
                    vec!["waiver".to_string()],
                    None,
                    Vec::new(),
                    Vec::new(),
                    Some(format!("{label} review_date {value} has expired")),
                ));
            }
            ReviewDateStatus::ClockUnavailable => {
                violations.push(Violation::new(
                    "waiver-governance-review-date-unverified", Severity::Warning,
                    vec!["waiver".to_string()], None, Vec::new(), Vec::new(),
                    Some(format!("{label} review_date expiration could not be checked against the system clock")),
                ));
            }
            ReviewDateStatus::Current => {}
        }

        if !Waiver::has_text(&waiver.source) {
            violations.push(Violation::new(
                "waiver-governance-source",
                Severity::Warning,
                vec!["waiver".to_string()],
                None,
                Vec::new(),
                Vec::new(),
                Some(format!("{label} is missing a source link")),
            ));
        }

        if !Waiver::has_text(&waiver.geometry_hash) {
            violations.push(Violation::new(
                "waiver-governance-geometry-hash",
                Severity::Warning,
                vec!["waiver".to_string()],
                None,
                Vec::new(),
                Vec::new(),
                Some(format!("{label} is missing a geometry_hash")),
            ));
        }
    }

    violations
}

/// Governance classification for the supplied review day at the evaluation date.
enum ReviewDateStatus {
    /// The parsed review day is today or later.
    Current,
    /// The parsed review day precedes today.
    Expired(
        /// Trimmed source date used in the warning.
        String,
    ),
    /// The nonblank value failed strict Gregorian date parsing.
    Malformed(
        /// Trimmed source text used in the warning.
        String,
    ),
    /// No date was supplied, or the value contained only whitespace.
    Missing,
    /// The date parsed successfully, but there is no current day for comparison.
    ClockUnavailable,
}

impl Waiver {
    /// Require nonblank scope, exact ID and check equality, every requested
    /// layer, and a literal case-sensitive message substring when specified.
    /// Match strings as supplied. Only the scope-presence check trims whitespace.
    fn matches(&self, violation: &Violation) -> bool {
        if !self.has_scope() {
            return false;
        }

        if let Some(id) = &self.id
            && id != violation.id()
        {
            return false;
        }

        if let Some(check) = &self.check
            && check != violation.check()
        {
            return false;
        }

        if !self.layers.is_empty()
            && !self
                .layers
                .iter()
                .all(|layer| violation.layers().iter().any(|value| value == layer))
        {
            return false;
        }

        if let Some(message_contains) = &self.message_contains
            && !violation
                .message()
                .is_some_and(|message| message.contains(message_contains))
        {
            return false;
        }

        true
    }

    /// At least one selector must name an actual target before matching can suppress a finding.
    fn has_scope(&self) -> bool {
        Self::has_text(&self.id)
            || Self::has_text(&self.check)
            || self.layers.iter().any(|layer| !layer.trim().is_empty())
            || Self::has_text(&self.message_contains)
    }

    /// Test whether an optional source string contains any non-whitespace text.
    fn has_text(text: &Option<String>) -> bool {
        text.as_ref().is_some_and(|value| !value.trim().is_empty())
    }

    /// Parse the trimmed date, then compare by whole UTC days when a clock reading exists.
    fn review_date_status(&self, today: Option<i64>) -> ReviewDateStatus {
        let Some(review_date) = self.review_date.as_deref().map(str::trim) else {
            return ReviewDateStatus::Missing;
        };
        if review_date.is_empty() {
            return ReviewDateStatus::Missing;
        }
        let Some(review_day) = parse_iso_day(review_date) else {
            return ReviewDateStatus::Malformed(review_date.to_string());
        };
        let Some(today) = today else {
            return ReviewDateStatus::ClockUnavailable;
        };
        if review_day < today {
            return ReviewDateStatus::Expired(review_date.to_string());
        }

        ReviewDateStatus::Current
    }
}

/// Label the one-based position in the combined list and the first supplied
/// selector. Label precedence has no effect on the matching conjunction.
fn waiver_scope_label(index: usize, waiver: &Waiver) -> String {
    if let Some(id) = &waiver.id {
        return format!("Waiver #{}, id={id}", index + 1);
    }
    if let Some(check) = &waiver.check {
        return format!("Waiver #{}, check={check}", index + 1);
    }
    if !waiver.layers.is_empty() {
        return format!("Waiver #{}, layers={}", index + 1, waiver.layers.join(", "));
    }
    if let Some(message_contains) = &waiver.message_contains {
        return format!("Waiver #{}, message_contains={message_contains}", index + 1);
    }

    format!("Waiver #{}", index + 1)
}

#[cfg(test)]
/// Matching, JSON import and governance outcomes for review policy entries.
mod tests {
    use std::fs;

    use crate::report::{Severity, Violation};

    use crate::date::parse_iso_day;

    use super::{
        Waiver, apply_waivers, governance_violations, governance_violations_on, load_waivers,
    };

    #[test]
    /// A check, layer and message selector jointly match despite missing review metadata.
    fn applies_check_and_layer_waivers() {
        let violation = Violation::new(
            "acid-trap-candidate",
            Severity::Warning,
            vec!["F.Cu".to_string()],
            None,
            Vec::new(),
            vec![[1.0, 2.0]],
            Some("acute vertex".to_string()),
        );
        let waiver = Waiver {
            id: None,
            check: Some("acid-trap-candidate".to_string()),
            layers: vec!["F.Cu".to_string()],
            message_contains: Some("acute".to_string()),
            reason: Some("accepted".to_string()),
            owner: None,
            review_date: None,
            source: None,
            geometry_hash: None,
        };

        let (active, waived) = apply_waivers(vec![violation], &[waiver]);

        assert!(active.is_empty());
        assert_eq!(waived.len(), 1);
    }

    /// Missing selectors and blank-only selectors cannot authorize suppressing
    /// any finding, including a finding with a message containing whitespace.
    #[test]
    fn unscoped_waivers_leave_findings_active_and_request_scope() {
        let finding = || {
            Violation::new(
                "clearance",
                Severity::Error,
                vec!["F.Cu".into()],
                None,
                Vec::new(),
                Vec::new(),
                Some("two  pads".into()),
            )
        };
        for fields in [
            serde_json::json!({}),
            serde_json::json!({"message_contains": ""}),
            serde_json::json!({"message_contains": "  "}),
            serde_json::json!({"id": " ", "check": "", "layers": ["  "]}),
        ] {
            let waiver: Waiver = serde_json::from_value(fields).unwrap();
            let waivers = [waiver];
            let (active, waived) = apply_waivers(vec![finding()], &waivers);
            assert_eq!(active.len(), 1);
            assert!(waived.is_empty());
            assert!(
                governance_violations_on(&waivers, Some(0))
                    .iter()
                    .any(|v| v.check() == "waiver-governance-scope")
            );
        }
    }

    #[test]
    /// An exact check mismatch keeps an otherwise eligible finding active.
    fn non_matching_waiver_leaves_violation_active() {
        let violation = Violation::new(
            "acid-trap-candidate",
            Severity::Warning,
            vec!["F.Cu".to_string()],
            None,
            Vec::new(),
            vec![[1.0, 2.0]],
            Some("acute vertex".to_string()),
        );
        let waiver = Waiver {
            id: None,
            check: Some("different-check".to_string()),
            layers: Vec::new(),
            message_contains: None,
            reason: None,
            owner: None,
            review_date: None,
            source: None,
            geometry_hash: None,
        };

        let (active, waived) = apply_waivers(vec![violation], &[waiver]);

        assert_eq!(active.len(), 1);
        assert!(waived.is_empty());
    }

    #[test]
    /// Return an import error for a syntactically incomplete JSON object.
    fn rejects_malformed_waiver_json() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-bad-waiver.json");
        fs::write(&path, "{bad").unwrap();

        let result = load_waivers(&path);

        assert!(result.is_err());
    }

    #[test]
    /// An empty entry emits each of the six missing-scope and metadata warnings.
    fn governance_violations_require_scope_and_metadata() {
        let waivers = vec![Waiver {
            id: None,
            check: None,
            layers: Vec::new(),
            message_contains: None,
            reason: None,
            owner: None,
            review_date: None,
            source: None,
            geometry_hash: None,
        }];

        let violations = governance_violations(&waivers);

        assert_eq!(violations.len(), 6);
        assert!(
            violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-scope")
        );
        assert!(
            violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-reason")
        );
        assert!(
            violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-owner")
        );
        assert!(
            violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-review-date")
        );
        assert!(
            violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-source")
        );
        assert!(
            violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-geometry-hash")
        );
    }

    #[test]
    /// A scoped entry with complete text and a future date has no governance findings.
    fn governance_violations_allow_complete_waiver_metadata() {
        let waivers = vec![Waiver {
            id: Some("acid-trap-candidate".to_string()),
            check: None,
            layers: Vec::new(),
            message_contains: None,
            reason: Some("accept known DNP footprint".to_string()),
            owner: Some("PCB platform team".to_string()),
            review_date: Some("2027-05-01".to_string()),
            source: Some("https://jira.example/issues/123".to_string()),
            geometry_hash: Some("sha256:0000".to_string()),
        }];

        assert!(governance_violations_on(&waivers, parse_iso_day("2026-05-13")).is_empty());
    }

    #[test]
    /// At a fixed clock day distinguish invalid, past, same-day and future dates.
    fn governance_violations_report_malformed_and_expired_review_dates() {
        let waivers = vec![
            complete_waiver_with_review_date("2026-05-12"),
            complete_waiver_with_review_date("2026-02-30"),
            complete_waiver_with_review_date("2026/05/14"),
            complete_waiver_with_review_date("2026-05-13"),
            complete_waiver_with_review_date("2026-05-14"),
        ];

        let today = parse_iso_day("2026-05-13");
        let violations = governance_violations_on(&waivers, today);

        assert_eq!(violations.len(), 3);
        assert!(
            violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-review-date-expired")
        );
        assert_eq!(
            violations
                .iter()
                .filter(|violation| violation.check() == "waiver-governance-review-date-format")
                .count(),
            2
        );
    }

    /// An unavailable clock cannot certify that a well-formed review date is current.
    #[test]
    fn governance_reports_unverifiable_expiration() {
        let waiver = complete_waiver_with_review_date("2026-05-13");
        let findings = governance_violations_on(&[waiver], None);
        assert_eq!(findings.len(), 1);
        assert_eq!(
            findings[0].check(),
            "waiver-governance-review-date-unverified"
        );
    }

    #[test]
    /// Whitespace-only metadata leaves a scoped waiver with five governance findings.
    fn governance_violations_treat_blank_fields_as_missing() {
        let waivers = vec![Waiver {
            id: Some("acid-trap-candidate".to_string()),
            check: None,
            layers: Vec::new(),
            message_contains: None,
            reason: Some("   ".to_string()),
            owner: Some(String::new()),
            review_date: None,
            source: Some("".to_string()),
            geometry_hash: Some("   ".to_string()),
        }];

        let violations = governance_violations(&waivers);

        assert_eq!(violations.len(), 5);
        assert!(
            violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-owner")
        );
        assert!(
            violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-review-date")
        );
        assert!(
            violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-source")
        );
        assert!(
            violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-reason")
        );
        assert!(
            violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-geometry-hash")
        );
        assert!(
            !violations
                .iter()
                .any(|violation| violation.check() == "waiver-governance-scope")
        );
    }

    /// Construct a fully populated scope and metadata record with one configurable date.
    fn complete_waiver_with_review_date(review_date: &str) -> Waiver {
        Waiver {
            id: Some("acid-trap-candidate".to_string()),
            check: None,
            layers: Vec::new(),
            message_contains: None,
            reason: Some("accept known footprint".to_string()),
            owner: Some("PCB platform team".to_string()),
            review_date: Some(review_date.to_string()),
            source: Some("https://jira.example/issues/123".to_string()),
            geometry_hash: Some("sha256:0000".to_string()),
        }
    }
}
