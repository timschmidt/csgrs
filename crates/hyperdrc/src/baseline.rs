//! Waiver-stub and baseline report generation.
//!
//! These sinks are intentionally separate from waiver matching. Matching decides
//! whether an existing exception suppresses a finding; baseline generation
//! records the active finding set so reviewers can create controlled waivers or
//! compare release-to-release drift without changing the current run result.

use std::collections::BTreeMap;
use std::path::Path;

use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};

use crate::report::{Report, ReviewError, Severity, Violation, quantize};

/// Initial state of the version-two 64-bit FNV-1a fingerprint.
const GEOMETRY_HASH_OFFSET: u64 = 0xcbf29ce484222325;
/// FNV-1a multiplier folded into the state once per input byte.
const GEOMETRY_HASH_PRIME: u64 = 0x00000100000001b3;

/// File containing generated waiver templates.
#[derive(Debug, Deserialize, Serialize)]
pub struct WaiverStubFile {
    /// Generated waiver templates.
    pub waivers: Vec<WaiverStub>,
}

/// Waiver template generated from an active finding.
#[derive(Debug, Deserialize, Serialize)]
pub struct WaiverStub {
    /// Finding id to target.
    pub id: String,
    /// Check identifier to target.
    pub check: String,
    /// Layers involved in the finding.
    pub layers: Vec<String>,
    /// Optional message excerpt for additional targeting.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub message_contains: Option<String>,
    /// Placeholder for the accepted-risk rationale.
    pub reason: String,
    /// Placeholder for the responsible reviewer.
    pub owner: String,
    /// Placeholder review date in `YYYY-MM-DD` format.
    pub review_date: String,
    /// Placeholder review source such as an ECO, ticket, or note.
    pub source: String,
    /// Versioned fingerprint of the ordered, quantized report geometry for review.
    pub geometry_hash: String,
}

/// Serialized baseline of active findings for release-to-release comparison.
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct BaselineFile {
    /// Active findings captured in the baseline.
    pub findings: Vec<BaselineFinding>,
}

/// Stable baseline representation of one finding.
#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct BaselineFinding {
    /// Finding id from the report.
    pub id: String,
    /// Check identifier.
    pub check: String,
    /// Finding severity.
    pub severity: Severity,
    /// Layers involved in the finding.
    pub layers: Vec<String>,
    /// Versioned fingerprint used with the check name to group baseline occurrences.
    pub geometry_hash: String,
    /// Optional finding detail text.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub message: Option<String>,
    /// Number of polygon geometries associated with the finding.
    pub polygon_count: usize,
    /// Number of point locations associated with the finding.
    pub point_count: usize,
    /// Total polygon area in square millimeters.
    #[serde(serialize_with = "crate::report::serialize_area")]
    pub total_area: f64,
}

/// Baseline comparison result.
#[derive(Debug, Serialize)]
pub struct BaselineDiffFile {
    /// Aggregate diff counts.
    pub summary: BaselineDiffSummary,
    /// Findings present in current but absent from reference.
    pub new_findings: Vec<BaselineFinding>,
    /// Findings present in reference but absent from current.
    pub resolved_findings: Vec<BaselineFinding>,
    /// Findings present in both baselines.
    pub unchanged_findings: Vec<BaselineFinding>,
}

/// Aggregate baseline diff counts.
#[derive(Debug, Serialize)]
pub struct BaselineDiffSummary {
    /// Number of reference findings.
    pub reference_findings: usize,
    /// Number of current findings.
    pub current_findings: usize,
    /// Number of newly introduced findings.
    pub new_findings: usize,
    /// Number of resolved findings.
    pub resolved_findings: usize,
    /// Number of unchanged findings.
    pub unchanged_findings: usize,
}

/// Generate waiver templates for every active finding in a report.
/// Reject nonfinite active geometry before fingerprinting any row.
pub fn report_to_waiver_stubs(report: &Report) -> Result<WaiverStubFile, ReviewError> {
    report.validate_active_geometry()?;
    Ok(WaiverStubFile {
        waivers: report.violations.iter().map(waiver_stub).collect(),
    })
}

/// Generate a baseline file from a report's active findings.
/// Reject nonfinite active geometry before fingerprinting any row.
pub fn report_to_baseline(report: &Report) -> Result<BaselineFile, ReviewError> {
    report.validate_active_geometry()?;
    Ok(BaselineFile {
        findings: report.violations.iter().map(baseline_finding).collect(),
    })
}

/// Read a UTF-8 JSON baseline. I/O and deserialization errors include the path.
/// Imported fingerprints are used verbatim during comparison.
pub fn load_baseline(path: &Path) -> Result<BaselineFile> {
    let text = std::fs::read_to_string(path)
        .with_context(|| format!("failed to read {}", path.display()))?;
    serde_json::from_str(&text)
        .with_context(|| format!("failed to parse baseline file {}", path.display()))
}

/// Compare occurrences by check and geometry fingerprint. Repeated keys pair
/// up to the smaller multiplicity. When counts differ, equal IDs take priority,
/// then remaining occurrences pair in input order. Unchanged rows come from
/// the current baseline and may carry revised severity, message or other detail.
/// Output groups sort by joined key, then check length in bytes.
/// Reject nonfinite area in either input, including a reference row
/// that would disappear when paired. Treat supplied IDs and hashes as opaque.
pub fn compare_baselines(
    reference: &BaselineFile,
    current: &BaselineFile,
) -> Result<BaselineDiffFile, ReviewError> {
    for row in reference.findings.iter().chain(&current.findings) {
        if !row.total_area.is_finite() {
            return Err(ReviewError::NonFinite {
                check: row.check.clone(),
                id: row.id.clone(),
            });
        }
    }
    let mut groups: BTreeMap<_, FindingGroup> = BTreeMap::new();
    for finding in &reference.findings {
        groups
            .entry(finding_key(finding))
            .or_default()
            .reference
            .push(finding);
    }
    for finding in &current.findings {
        groups
            .entry(finding_key(finding))
            .or_default()
            .current
            .push(finding);
    }
    let mut new_findings = Vec::new();
    let mut resolved_findings = Vec::new();
    let mut unchanged_findings = Vec::new();
    for FindingGroup { reference, current } in groups.into_values() {
        if reference.len() > current.len() {
            let (_, surplus) = partition_occurrences(reference, &current);
            resolved_findings.extend(surplus.into_iter().cloned());
            unchanged_findings.extend(current.into_iter().cloned());
        } else {
            let (paired, surplus) = partition_occurrences(current, &reference);
            unchanged_findings.extend(paired.into_iter().cloned());
            new_findings.extend(surplus.into_iter().cloned());
        }
    }

    Ok(BaselineDiffFile {
        summary: BaselineDiffSummary {
            reference_findings: reference.findings.len(),
            current_findings: current.findings.len(),
            new_findings: new_findings.len(),
            resolved_findings: resolved_findings.len(),
            unchanged_findings: unchanged_findings.len(),
        },
        new_findings,
        resolved_findings,
        unchanged_findings,
    })
}

/// Copy the finding selectors and fingerprint, truncate the optional message to 120 characters and trim it, and fill in review prompts.
fn waiver_stub(violation: &Violation) -> WaiverStub {
    WaiverStub {
        id: violation.id().to_owned(),
        check: violation.check().to_owned(),
        layers: violation.layers().to_owned(),
        message_contains: violation.message().map(|message| {
            message
                .chars()
                .take(120)
                .collect::<String>()
                .trim()
                .to_string()
        }),
        reason: "TODO: document accepted risk or manufacturing disposition".to_string(),
        owner: "TODO".to_string(),
        review_date: "TODO: YYYY-MM-DD".to_string(),
        source: "TODO: review ticket, ECO, or fabrication note".to_string(),
        geometry_hash: geometry_hash(violation),
    }
}

/// Copy the report identity, display fields and geometry counts into one baseline row.
fn baseline_finding(violation: &Violation) -> BaselineFinding {
    BaselineFinding {
        id: violation.id().to_owned(),
        check: violation.check().to_owned(),
        severity: violation.severity(),
        layers: violation.layers().to_owned(),
        geometry_hash: geometry_hash(violation),
        message: violation.message().map(str::to_owned),
        polygon_count: violation.polygons().len(),
        point_count: violation.locations().len(),
        total_area: violation.total_area(),
    }
}

/// Borrow all occurrences of one check and fingerprint in each source's input order.
#[derive(Default)]
struct FindingGroup<'a> {
    /// Rows from the previous snapshot.
    reference: Vec<&'a BaselineFinding>,
    /// Rows from the snapshot under review.
    current: Vec<&'a BaselineFinding>,
}

/// Separate the larger group's paired rows from its surplus. Reserve one
/// occurrence per matching ID before filling remaining slots in input order.
/// Equal multiplicities and empty peers require no ID table.
fn partition_occurrences<'a>(
    rows: Vec<&'a BaselineFinding>,
    peers: &[&BaselineFinding],
) -> (Vec<&'a BaselineFinding>, Vec<&'a BaselineFinding>) {
    if rows.len() == peers.len() {
        return (rows, Vec::new());
    }
    if peers.is_empty() {
        return (Vec::new(), rows);
    }
    let mut available = BTreeMap::new();
    for peer in peers {
        *available.entry(peer.id.as_str()).or_insert(0usize) += 1;
    }
    let (mut paired, mut unmatched): (Vec<_>, Vec<_>) = rows.into_iter().partition(|row| {
        if let Some(count) = available.get_mut(row.id.as_str())
            && *count > 0
        {
            *count -= 1;
            true
        } else {
            false
        }
    });
    let surplus = unmatched.split_off(peers.len() - paired.len());
    paired.append(&mut unmatched);
    (paired, surplus)
}

/// Order by joined key. The delimiter's byte offset distinguishes
/// different pairs whose imported strings happen to have the same joined spelling.
fn finding_key(finding: &BaselineFinding) -> (String, usize) {
    (
        format!("{}|{}", finding.check, finding.geometry_hash),
        finding.check.len(),
    )
}

/// Fingerprint the check, ordered layers, island selector, polygons with holes
/// and ordered point locations. Each variable-length sequence carries its length.
/// Quantization and the 64-bit hash can collide. The hash excludes severity,
/// text, structured subjects and release context.
fn geometry_hash(violation: &Violation) -> String {
    let mut hash = GeometryHasher::new();
    hash.write_str(violation.check());
    hash.write_usize(violation.layers().len());
    for layer in violation.layers() {
        hash.write_str(layer);
    }
    match violation.island_index() {
        Some(island_index) => {
            hash.write_u8(1);
            hash.write_usize(island_index);
        }
        None => hash.write_u8(0),
    }
    hash.write_usize(violation.polygons().len());
    for polygon in violation.polygons() {
        hash.write_i64(quantize(polygon.area));
        hash.write_usize(polygon.exterior.len());
        for point in &polygon.exterior {
            hash.write_point(*point);
        }
        hash.write_usize(polygon.holes.len());
        for hole in &polygon.holes {
            hash.write_usize(hole.len());
            for point in hole {
                hash.write_point(*point);
            }
        }
    }
    hash.write_usize(violation.locations().len());
    for location in violation.locations() {
        hash.write_point(*location);
    }

    // IEEE 828-2012 treats baseline identity and status accounting as part of
    // configuration management. Use an explicit FNV-1a byte stream rather than
    // Rust's DefaultHasher so generated waiver fingerprints remain stable
    // across toolchain releases and can be reviewed as production artifacts.
    format!("hyperdrc-geometry-v2:{:016x}", hash.finish())
}

/// Streaming little-endian encoder for the v2 report fingerprint.
struct GeometryHasher {
    /// FNV-1a state after all bytes written so far.
    state: u64,
}

impl GeometryHasher {
    /// Start at the FNV-1a offset basis.
    fn new() -> Self {
        Self {
            state: GEOMETRY_HASH_OFFSET,
        }
    }

    /// Consume the encoder and return the accumulated fingerprint.
    fn finish(self) -> u64 {
        self.state
    }

    /// Feed a one-byte selector tag.
    fn write_u8(&mut self, value: u8) {
        self.write_bytes(&[value]);
    }

    /// Encode a host index or length as eight little-endian bytes.
    fn write_usize(&mut self, value: usize) {
        self.write_bytes(&(value as u64).to_le_bytes());
    }

    /// Encode a signed quantized value as eight little-endian bytes.
    fn write_i64(&mut self, value: i64) {
        self.write_bytes(&value.to_le_bytes());
    }

    /// Hash the quantized x coordinate followed by y.
    fn write_point(&mut self, point: [f64; 2]) {
        self.write_i64(quantize(point[0]));
        self.write_i64(quantize(point[1]));
    }

    /// Hash the UTF-8 byte count followed by the string bytes.
    fn write_str(&mut self, value: &str) {
        self.write_usize(value.len());
        self.write_bytes(value.as_bytes());
    }

    /// Fold bytes in order with XOR and wrapping FNV multiplication.
    fn write_bytes(&mut self, bytes: &[u8]) {
        for byte in bytes {
            self.state ^= u64::from(*byte);
            self.state = self.state.wrapping_mul(GEOMETRY_HASH_PRIME);
        }
    }
}

#[cfg(test)]
/// Baseline, fingerprint and waiver-stub contract witnesses.
mod tests {
    use crate::report::{Report, Severity, Violation, ViolationPolygon, report_summary};

    use super::{compare_baselines, geometry_hash, report_to_baseline, report_to_waiver_stubs};

    #[test]
    /// Verify generated selectors, the fingerprint version and an editable reason.
    fn waiver_stubs_preserve_scope_and_governance_placeholders() {
        let report = sample_report();

        let stubs = report_to_waiver_stubs(&report).unwrap();

        assert_eq!(stubs.waivers.len(), 1);
        assert_eq!(stubs.waivers[0].check, "acid-trap-candidate");
        assert_eq!(stubs.waivers[0].layers, vec!["F.Cu"]);
        assert!(
            stubs.waivers[0]
                .geometry_hash
                .starts_with("hyperdrc-geometry-v2:")
        );
        assert_eq!(
            stubs.waivers[0].geometry_hash,
            "hyperdrc-geometry-v2:16b3c072e8da189e"
        );
        assert!(stubs.waivers[0].reason.contains("TODO"));
    }

    #[test]
    /// Rewording a diagnostic preserves its fingerprint while moving a polygon vertex changes this fixture.
    fn geometry_hash_ignores_message_but_tracks_geometry() {
        let base = polygon_violation("first diagnostic", [[0.0, 0.0], [1.0, 0.0]]);
        let same_geometry = polygon_violation("reworded diagnostic", [[0.0, 0.0], [1.0, 0.0]]);
        let moved_geometry = polygon_violation("first diagnostic", [[0.0, 0.0], [2.0, 0.0]]);

        assert_eq!(geometry_hash(&base), geometry_hash(&same_geometry));
        assert_ne!(geometry_hash(&base), geometry_hash(&moved_geometry));
    }

    #[test]
    /// Preserve severity, point count and zero polygon area on the active point row.
    fn baseline_records_active_finding_summary() {
        let report = sample_report();

        let baseline = report_to_baseline(&report).unwrap();

        assert_eq!(baseline.findings.len(), 1);
        assert_eq!(baseline.findings[0].severity, Severity::Warning);
        assert_eq!(baseline.findings[0].point_count, 1);
        assert_eq!(baseline.findings[0].total_area, 0.0);
    }

    #[test]
    /// Check counts and identities for one shared and two distinct keys.
    fn baseline_diff_classifies_new_resolved_and_unchanged_findings() {
        let first = baseline_finding("old-check", "old-id");
        let shared_reference = baseline_finding("shared-check", "shared-id");
        let shared_current = baseline_finding("shared-check", "shared-id");
        let new = baseline_finding("new-check", "new-id");
        let reference = super::BaselineFile {
            findings: vec![first, shared_reference],
        };
        let current = super::BaselineFile {
            findings: vec![shared_current, new],
        };

        let diff = compare_baselines(&reference, &current).unwrap();

        assert_eq!(diff.summary.reference_findings, 2);
        assert_eq!(diff.summary.current_findings, 2);
        assert_eq!(diff.summary.new_findings, 1);
        assert_eq!(diff.summary.resolved_findings, 1);
        assert_eq!(diff.summary.unchanged_findings, 1);
        assert_eq!(diff.new_findings[0].check, "new-check");
        assert_eq!(diff.resolved_findings[0].check, "old-check");
        assert_eq!(diff.unchanged_findings[0].check, "shared-check");
    }

    /// Two co-located findings share a key. Pair in input order, preserving
    /// original records and classifying every surplus occurrence in either direction.
    #[test]
    fn baseline_diff_preserves_repeated_finding_keys() {
        let first = baseline_finding("spacing", "shared");
        let mut second = first.clone();
        second.message = Some("second pair".into());
        let mut third = first.clone();
        third.message = Some("third pair".into());
        let small = super::BaselineFile {
            findings: vec![first.clone(), second.clone()],
        };
        let large = super::BaselineFile {
            findings: vec![first, second, third],
        };
        for (reference, current) in [(&small, &large), (&large, &small)] {
            let diff = compare_baselines(reference, current).unwrap();
            assert_eq!(diff.unchanged_findings.len(), 2);
            assert_eq!(
                diff.unchanged_findings[1].message.as_deref(),
                Some("second pair")
            );
            assert_eq!(
                diff.summary.unchanged_findings + diff.summary.new_findings,
                current.findings.len()
            );
            assert_eq!(
                diff.summary.unchanged_findings + diff.summary.resolved_findings,
                reference.findings.len()
            );
            let surplus: Vec<_> = diff
                .new_findings
                .iter()
                .chain(&diff.resolved_findings)
                .collect();
            assert_eq!(surplus.len(), 1);
            assert_eq!(surplus[0].message.as_deref(), Some("third pair"));
        }
    }

    /// Prefer the surviving ID even when a surplus row was listed first.
    /// A renamed ID can still pair by check and fingerprint after exact IDs pair.
    #[test]
    fn repeated_geometry_prefers_surviving_ids_before_pairing_by_order() {
        let row = |id: &str| {
            let mut finding = baseline_finding("spacing", "same-geometry");
            finding.id = id.into();
            finding
        };
        let large = super::BaselineFile {
            findings: ["first", "extra", "kept"].map(row).into(),
        };
        let small = super::BaselineFile {
            findings: ["kept", "renamed"].map(row).into(),
        };
        let added = compare_baselines(&small, &large).unwrap();
        assert_eq!(added.new_findings.len(), 1);
        assert_eq!(added.new_findings[0].id, "extra");
        assert_eq!(
            added
                .unchanged_findings
                .iter()
                .map(|r| r.id.as_str())
                .collect::<Vec<_>>(),
            ["kept", "first"]
        );
        let removed = compare_baselines(&large, &small).unwrap();
        assert_eq!(removed.resolved_findings.len(), 1);
        assert_eq!(removed.resolved_findings[0].id, "extra");
        assert_eq!(
            removed
                .unchanged_findings
                .iter()
                .map(|r| r.id.as_str())
                .collect::<Vec<_>>(),
            ["kept", "renamed"]
        );
    }

    /// Distinct imported check/hash pairs can share a delimiter-joined spelling.
    #[test]
    fn baseline_keys_preserve_component_boundaries() {
        let mut old = baseline_finding("a|b", "old");
        old.geometry_hash = "c".into();
        let mut new = baseline_finding("a", "new");
        new.geometry_hash = "b|c".into();
        let diff = compare_baselines(
            &super::BaselineFile {
                findings: vec![old],
            },
            &super::BaselineFile {
                findings: vec![new],
            },
        )
        .unwrap();
        assert!(diff.unchanged_findings.is_empty());
        assert_eq!(diff.resolved_findings[0].id, "old");
        assert_eq!(diff.new_findings[0].id, "new");
    }

    /// Create a single active point finding with a matching report summary.
    fn sample_report() -> Report {
        let violations = vec![Violation::new(
            "acid-trap-candidate",
            Severity::Warning,
            vec!["F.Cu".to_string()],
            None,
            Vec::new(),
            vec![[1.0, 2.0]],
            Some("acute copper vertex below threshold".to_string()),
        )];
        Report {
            files: Vec::new(),
            inputs: Vec::new(),
            diagnostics: Vec::new(),
            coverage: Default::default(),
            violation_count: violations.len(),
            waived_count: 0,
            waived_violations: Vec::new(),
            summary: report_summary(&violations, 0),
            violations,
        }
    }

    /// Build a serialized-row fixture whose check and hash can be varied independently.
    fn baseline_finding(check: &str, id: &str) -> super::BaselineFinding {
        super::BaselineFinding {
            id: id.to_string(),
            check: check.to_string(),
            severity: Severity::Warning,
            layers: vec!["F.Cu".to_string()],
            geometry_hash: format!("hyperdrc-geometry-v2:{id}"),
            message: Some("sample".to_string()),
            polygon_count: 0,
            point_count: 1,
            total_area: 0.0,
        }
    }

    /// Build a closed polygon fixture with configurable first edge and diagnostic text.
    fn polygon_violation(message: &str, exterior_prefix: [[f64; 2]; 2]) -> Violation {
        Violation::new(
            "copper-overlap",
            Severity::Warning,
            vec!["F.Cu".to_string()],
            Some(0),
            vec![ViolationPolygon {
                area: 1.0,
                exterior: vec![
                    exterior_prefix[0],
                    exterior_prefix[1],
                    [1.0, 1.0],
                    [0.0, 1.0],
                    exterior_prefix[0],
                ],
                holes: Vec::new(),
            }],
            vec![[0.5, 0.5]],
            Some(message.to_string()),
        )
    }

    /// Pair a single marker by the three identities used for review,
    /// waivers and release evidence, then compare actual baseline rows.
    fn distinct_markers(a: f64, b: f64) {
        let report = |x| {
            let mut report = sample_report();
            report.violations[0] = Violation::new(
                "marker",
                Severity::Warning,
                vec!["A".into()],
                None,
                vec![],
                vec![[x, 0.]],
                None,
            );
            report
        };
        let left = report(a);
        let right = report(b);
        let old = report_to_baseline(&left).unwrap();
        let current = report_to_baseline(&right).unwrap();
        let diff = compare_baselines(&old, &current).unwrap();
        assert_eq!(diff.summary.unchanged_findings, 0);
        assert_eq!(diff.summary.resolved_findings, 1);
        assert_eq!(diff.summary.new_findings, 1);
        assert_ne!(
            left.violations[0].evidence_id(),
            right.violations[0].evidence_id()
        );
        let waiver: crate::waiver::Waiver =
            serde_json::from_value(serde_json::json!({"id":left.violations[0].id()})).unwrap();
        let (active, waived) = crate::waiver::apply_waivers(right.violations, &[waiver]);
        assert!(waived.is_empty());
        assert_eq!(active.len(), 1);
    }

    /// The dyadic value of the literal 5e-7 is below the positive half
    /// tick. Rounding the scaled product first moved it into tick one.
    #[test]
    fn millionth_boundary_uses_the_input_value() {
        for sign in [-1., 1.] {
            distinct_markers(sign * 5e-7, sign * 1e-6);
        }
    }

    /// Adjacent representable markers at these magnitudes lie farther
    /// than a millionth apart, even after the i64 tick range ends.
    #[test]
    fn large_finite_markers_keep_their_identity() {
        for sign in [-1., 1.] {
            for edge in [1e14_f64, f64::MAX] {
                distinct_markers(sign * edge, sign * f64::from_bits(edge.to_bits() - 1));
            }
        }
    }

    /// The same coordinates in a cutout and as independent markers
    /// must not let one waiver suppress both occurrences.
    #[test]
    fn waiver_separates_holes_and_locations() {
        let ring = vec![[1., 1.], [1., 2.], [2., 1.], [1., 1.]];
        let finding = |holes, locations| {
            Violation::new(
                "web",
                Severity::Error,
                vec!["A".into()],
                None,
                vec![ViolationPolygon {
                    area: 16.,
                    exterior: vec![[0., 0.], [4., 0.], [4., 4.], [0., 4.], [0., 0.]],
                    holes,
                }],
                locations,
                None,
            )
        };
        let a = finding(vec![ring.clone()], vec![]);
        let b = finding(vec![], ring);
        assert_ne!(a.evidence_id(), b.evidence_id());
        assert_ne!(geometry_hash(&a), geometry_hash(&b));
        let waiver: crate::waiver::Waiver =
            serde_json::from_value(serde_json::json!({"id": a.id()})).unwrap();
        let (active, waived) = crate::waiver::apply_waivers(vec![a, b], &[waiver]);
        assert_eq!(active.len(), 1);
        assert_eq!(waived.len(), 1);
        assert_eq!(active[0].locations().len(), 4);
    }

    /// Round a sum of already projected areas only after accounting for
    /// every occurrence. At 2^53 each unit would be lost in isolation.
    #[test]
    fn finding_total_is_independent_of_polygon_order() {
        let total = |areas: [f64; 3]| {
            Violation::new(
                "sum",
                Severity::Warning,
                vec![],
                None,
                areas
                    .map(|area| ViolationPolygon {
                        area,
                        exterior: vec![],
                        holes: vec![],
                    })
                    .into(),
                vec![],
                None,
            )
            .total_area()
        };
        let large = 2_f64.powi(53);
        assert_eq!(total([large, 1., 1.]), large + 2.);
        assert_eq!(total([1., 1., large]), large + 2.);
        assert_eq!(total([f64::MAX, f64::MAX, -f64::MAX]), f64::MAX);
        for sign in [-1., 1.] {
            let huge = sign * f64::MAX;
            assert_eq!(total([huge, huge, 1.]), sign * f64::INFINITY);
        }
    }

    /// Direct serializers must not silently replace coordinates with null.
    #[test]
    fn finding_json_rejects_nonfinite_locations() {
        let mut report = sample_report();
        report.violations[0] =
            crate::report::review_fixture_finding("first", vec![], vec![[f64::NAN, 2.]]);
        assert!(serde_json::to_vec(&report).is_err());
    }

    /// Reject a nonfinite total even if the matched current row would
    /// replace it with a finite value in the serialized comparison.
    #[test]
    fn baseline_validates_both_sides_before_pairing() {
        let good = report_to_baseline(&sample_report()).unwrap();
        let mut bad = good.clone();
        bad.findings[0].total_area = f64::NAN;
        assert!(serde_json::to_vec(&bad).is_err());
        for (a, b) in [(&good, &bad), (&bad, &good)] {
            assert!(matches!(
                compare_baselines(a, b),
                Err(super::ReviewError::NonFinite { .. })
            ));
        }
    }

    /// A replacement drawing must report its own area, identify the
    /// moved marker and remain active under the previous ID waiver.
    #[test]
    fn replacing_drawing_cannot_reuse_waiver_or_stored_area() {
        use crate::waiver::{Waiver, apply_waivers};
        let row = |x| {
            Violation::new(
                "trace",
                Severity::Warning,
                vec!["F.Cu".into()],
                None,
                vec![ViolationPolygon {
                    area: x,
                    exterior: vec![[0., 0.], [2., 0.], [0., x], [0., 0.]],
                    holes: vec![],
                }],
                vec![[x, 0.]],
                None,
            )
        };
        let old = row(1.);
        let replacement = row(2.);
        let waiver: Waiver = serde_json::from_value(serde_json::json!({"id":old.id()})).unwrap();
        assert_ne!(old.id(), replacement.id());
        assert_ne!(old.evidence_id(), replacement.evidence_id());
        let (active, waived) = apply_waivers(vec![old, replacement], &[waiver]);
        assert_eq!(waived.len(), 1);
        assert_eq!(waived[0].total_area(), 1.);
        assert_eq!(active.len(), 1);
        let data = serde_json::to_value(&active[0]).unwrap();
        assert_eq!(data["total_area"], 2.);
        assert_eq!(data["locations"][0][0], 2.);
        assert_eq!(data["polygons"][0]["exterior"][2][1], 2.);
        assert_eq!(data["id"], active[0].id());
        assert_eq!(data["evidence_id"], active[0].evidence_id());
    }

    /// Promotion changes the summary exactly once, after evidence
    /// binding, without losing the release or policy identity.
    #[test]
    fn promotion_preserves_bound_evidence() {
        let context = crate::EvidenceContext {
            release_digest: Some("release".into()),
            policy_digest: Some("policy".into()),
        };
        let mut report = sample_report();
        let row = &mut report.violations[0];
        assert_eq!(row.severity(), Severity::Warning);
        let unbound = row.evidence_id().to_owned();
        row.bind_evidence_context(&context);
        let id = row.id().to_owned();
        let evidence = row.evidence_id().to_owned();
        assert_ne!(unbound, evidence);
        assert!(row.promote_to_error());
        assert!(!row.promote_to_error());
        assert_eq!(row.id(), id);
        assert_eq!(row.evidence_id(), evidence);
        assert_eq!(row.severity(), Severity::Error);
        let summary = report_summary(&report.violations, 0);
        assert_eq!((summary.errors, summary.warnings), (1, 0));
        assert_eq!(
            report_to_baseline(&report).unwrap().findings[0].severity,
            Severity::Error
        );
    }
}
