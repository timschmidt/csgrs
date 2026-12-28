//! Serializable report model and report format helpers.
//!
//! Checks return [`Violation`] values, and the application layer collects those
//! findings with source provenance and parser diagnostics into a [`Report`].
//! The same model is used for JSON output and as the source for SARIF, GeoJSON,
//! JUnit, HTML, SVG, and streaming formats.

use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};

use crate::io::SourceRecord;
use crate::readiness::CheckCoverage;

/// Findings and evidence collected for a run. Inspect [`Self::coverage`] even
/// when the active list is empty. An uncertain check can have no findings.
/// Counts and digests are stored values. Mutating a public field does not
/// synchronize the other fields or establish the validity of a report.
#[derive(Debug, Serialize)]
pub struct Report {
    /// Display paths for Gerber-like layer files that participated in the run.
    pub files: Vec<String>,
    /// Structured provenance records for every source file or generated input.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inputs: Vec<SourceRecord>,
    /// Non-finding parser, loader, or readiness diagnostics.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub diagnostics: Vec<Diagnostic>,
    /// Explicit outcome for every check selected in this run.
    pub coverage: CheckCoverage,
    /// Number of active, non-waived violations.
    pub violation_count: usize,
    /// Number of violations suppressed by waiver policy.
    pub waived_count: usize,
    /// Findings suppressed by waiver policy, retained for review sinks.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub waived_violations: Vec<Violation>,
    /// Aggregated counts by severity and check.
    pub summary: ReportSummary,
    /// Active findings emitted by checks after waiver filtering.
    pub violations: Vec<Violation>,
}

/// Parser or package diagnostic that is not tied to one geometric finding.
#[derive(Debug, Serialize)]
pub struct Diagnostic {
    /// Source file, artifact, or subsystem that produced the diagnostic.
    pub source: String,
    /// Optional one-based source line number.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub line: Option<usize>,
    /// Severity used by report sinks and CI integrations.
    pub severity: Severity,
    /// Stable machine-readable diagnostic code.
    pub code: String,
    /// Human-readable explanation.
    pub message: String,
}

/// Summary counts for the active report.
#[derive(Debug, Serialize)]
pub struct ReportSummary {
    /// Number of active error findings.
    pub errors: usize,
    /// Number of active warning findings.
    pub warnings: usize,
    /// Number of waived findings.
    pub waived: usize,
    /// Active finding count grouped by check id.
    pub checks: Vec<CheckSummary>,
}

/// Per-check count in a report summary.
#[derive(Debug, Serialize)]
pub struct CheckSummary {
    /// Stable check identifier.
    pub check: String,
    /// Number of active findings for this check.
    pub count: usize,
}

/// A single design-readiness finding.
#[derive(Debug, Serialize)]
pub struct Violation {
    /// Display and waiver key derived from ordered layers, check, island,
    /// quantized geometry and subjects. Repeated findings may share it.
    /// The default Rust hash algorithm can change across releases.
    pub id: String,
    /// Versioned SHA-256 digest of quantized evidence and any bound release
    /// and policy context. Excludes severity, waiver state and message.
    /// Digest equality cannot prove exact geometry or distinguish repetitions.
    pub evidence_id: String,
    /// Stable check identifier.
    pub check: String,
    /// Finding severity.
    pub severity: Severity,
    /// Source layers or package roles involved in the finding.
    pub layers: Vec<String>,
    /// Optional geometry island index from checks that split multi-polygons.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub island_index: Option<usize>,
    /// Sum of the supplied polygon areas in square millimeters. The
    /// constructor adds binary64 values in order, counting overlaps and
    /// repeats. Rounding and overflow are possible. No union is computed.
    pub total_area: f64,
    /// Polygon geometry associated with the finding.
    pub polygons: Vec<ViolationPolygon>,
    /// Point geometry associated with the finding.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub locations: Vec<[f64; 2]>,
    /// Structured semantic objects and source ranges involved in the finding.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub subjects: Vec<FindingSubject>,
    /// Optional human-readable finding details.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub message: Option<String>,
}

/// Release context bound into a durable finding identity.
#[derive(Clone, Debug, Default, Eq, PartialEq, Serialize)]
pub struct EvidenceContext {
    /// Digest of the unsigned canonical release core, when available.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub release_digest: Option<String>,
    /// Digest of the resolved capability and rule policy, when available.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub policy_digest: Option<String>,
}

/// One exact source position supplied by a native authoring system.
#[derive(Clone, Debug, Eq, Hash, PartialEq, Serialize)]
pub struct FindingSourcePosition {
    /// Zero-based byte offset.
    pub byte: u64,
    /// One-based source line.
    pub line: u32,
    /// One-based source column.
    pub column: u32,
}

/// Half-open source range supplied by a native authoring system.
#[derive(Clone, Debug, Eq, Hash, PartialEq, Serialize)]
pub struct FindingSourceSpan {
    /// File path, URI, or registry locator.
    pub uri: String,
    /// Inclusive start.
    pub start: FindingSourcePosition,
    /// Exclusive end.
    pub end: FindingSourcePosition,
}

/// Structured semantic subject attached to one finding.
#[derive(Clone, Debug, Eq, Hash, PartialEq, Serialize)]
pub struct FindingSubject {
    /// Stable subject family, such as `net`, `instance`, `pin`, or `role`.
    pub kind: String,
    /// Stable identity within that family.
    pub id: String,
    /// Optional source-language range.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source: Option<FindingSourceSpan>,
}

/// Polygon geometry serialized with a violation.
#[derive(Debug, Serialize)]
pub struct ViolationPolygon {
    /// Reported square millimeters. Profile exports round the exact
    /// area of the stored chords once, after subtracting holes. Density
    /// windows likewise round once from the displayed corners. Callers can supply
    /// this field directly. It can differ from native material area and
    /// contributes to finding identity after quantization.
    pub area: f64,
    /// Exterior ring coordinates.
    pub exterior: Vec<[f64; 2]>,
    /// Interior rings, when present.
    pub holes: Vec<Vec<[f64; 2]>>,
}

/// Failure to produce a review artifact. No partial rendering is returned.
#[derive(Debug)]
pub enum ReviewError {
    /// A finding contains a nonfinite area or coordinate.
    NonFinite {
        /// Check name on the malformed finding.
        check: String,
        /// Display key, which can occur more than once.
        id: String,
    },
    /// A finite coordinate or a derived extent cannot be encoded.
    OutOfRange {
        /// Output format whose numeric range was exceeded.
        format: &'static str,
        /// Board coordinate in millimeters, or computed page extent in points.
        value: f64,
    },
    /// A Gerber contour has fewer than three distinct grid vertices.
    CollapsedContour,
    /// An invalid board or conflicting layer table prevents a marker merge.
    Board(
        /// Explanation of the structural failure.
        String,
    ),
    /// Checked conversion of an exact IPC-D-356 measurement failed.
    Probe {
        /// One-based test pin ordinal across all input files.
        index: usize,
        /// Underlying rounding, resource or cancellation failure.
        source: hyperreal::Problem,
    },
}

impl std::fmt::Display for ReviewError {
    /// Include the affected finding, format, board structure or pin in the diagnostic.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NonFinite { check, id } => {
                write!(f, "nonfinite report geometry for {check} ({id})")
            }
            Self::OutOfRange { format, value } => write!(f, "{format} cannot represent {value}"),
            Self::CollapsedContour => {
                f.write_str("Gerber contour has fewer than three distinct grid vertices")
            }
            Self::Board(reason) => write!(f, "KiCad marker merge failed: {reason}"),
            Self::Probe { index, source } => write!(f, "GenCAD test pin {index}: {source}"),
        }
    }
}

impl std::error::Error for ReviewError {
    /// Preserve the scalar error for callers that distinguish aborted evaluation.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Probe { source, .. } => Some(source),
            _ => None,
        }
    }
}

/// Finite review limits in board millimeters, computed from the display points.
#[derive(Clone, Copy)]
pub(crate) struct OverlayBounds {
    /// Smallest included horizontal coordinate.
    pub(crate) min_x: f64,
    /// Lowest included board coordinate.
    pub(crate) min_y: f64,
    /// Largest included horizontal coordinate.
    pub(crate) max_x: f64,
    /// Highest included board coordinate.
    pub(crate) max_y: f64,
}

impl OverlayBounds {
    /// Bound an already validated point stream. Empty streams have no bounds.
    pub(crate) fn from_points<'a>(points: impl IntoIterator<Item = &'a [f64; 2]>) -> Option<Self> {
        let mut points = points.into_iter();
        let &[x, y] = points.next()?;
        let mut bounds = Self {
            min_x: x,
            min_y: y,
            max_x: x,
            max_y: y,
        };
        for &[x, y] in points {
            bounds.min_x = bounds.min_x.min(x);
            bounds.max_x = bounds.max_x.max(x);
            bounds.min_y = bounds.min_y.min(y);
            bounds.max_y = bounds.max_y.max(y);
        }
        Some(bounds)
    }

    /// Size markers relative to the larger extent, with a one millimeter
    /// reference floor. Each format applies its own marker limits.
    pub(crate) fn marker_span(self) -> f64 {
        (self.max_x - self.min_x)
            .max(self.max_y - self.min_y)
            .max(1.)
    }
}

impl Report {
    /// Reject nonfinite geometry before encoding the full report, including waivers.
    pub(crate) fn validate_export_geometry(&self) -> Result<(), ReviewError> {
        self.violations
            .iter()
            .chain(&self.waived_violations)
            .try_for_each(Violation::validate_geometry)
    }

    /// Check active geometry and bound its locations and polygon rings. Waived
    /// findings do not contribute to an active overlay or its marker sizes.
    pub(crate) fn overlay_bounds(&self) -> Result<Option<OverlayBounds>, ReviewError> {
        self.violations
            .iter()
            .try_for_each(Violation::validate_geometry)?;
        Ok(OverlayBounds::from_points(self.violations.iter().flat_map(
            |v| {
                v.polygons
                    .iter()
                    .flat_map(ViolationPolygon::points)
                    .chain(&v.locations)
            },
        )))
    }
}

impl ViolationPolygon {
    /// Visit exterior coordinates followed by each hole in report order.
    pub(crate) fn points(&self) -> impl Iterator<Item = &[f64; 2]> {
        self.exterior.iter().chain(self.holes.iter().flatten())
    }
}

impl Violation {
    /// Check numeric finiteness. Ring validity and area consistency remain caller obligations.
    fn validate_geometry(&self) -> Result<(), ReviewError> {
        if self.total_area.is_finite()
            && self.locations.iter().flatten().all(|x| x.is_finite())
            && self
                .polygons
                .iter()
                .all(|p| p.area.is_finite() && p.points().flatten().all(|x| x.is_finite()))
        {
            Ok(())
        } else {
            Err(ReviewError::NonFinite {
                check: self.check.clone(),
                id: self.id.clone(),
            })
        }
    }
}

/// Severity level used by checks and report sinks.
#[derive(Copy, Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum Severity {
    /// A release-blocking readiness issue.
    Error,
    /// A non-blocking readiness concern.
    Warning,
}

impl Severity {
    /// Lowercase spelling used by the database, columnar files and review adapters.
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Error => "error",
            Self::Warning => "warning",
        }
    }
}

/// Count every active occurrence by severity and check name in sorted name
/// order. Copy the supplied waiver count independently of active findings.
pub fn report_summary(violations: &[Violation], waived_count: usize) -> ReportSummary {
    let mut checks = std::collections::BTreeMap::<String, usize>::new();
    let mut errors = 0;
    let mut warnings = 0;

    for violation in violations {
        match violation.severity {
            Severity::Error => errors += 1,
            Severity::Warning => warnings += 1,
        }
        *checks.entry(violation.check.clone()).or_default() += 1;
    }

    ReportSummary {
        errors,
        warnings,
        waived: waived_count,
        checks: checks
            .into_iter()
            .map(|(check, count)| CheckSummary { check, count })
            .collect(),
    }
}

impl Violation {
    /// Sum the supplied polygon areas and derive both keys without subjects
    /// or release context. Use finite board coordinates and areas. This
    /// constructor trusts rings, indices and area values without validation.
    /// Both keys round coordinates and areas to millionths for hashing.
    /// Bind subjects before adding release and policy digests.
    pub fn new(
        check: impl Into<String>,
        severity: Severity,
        layers: Vec<String>,
        island_index: Option<usize>,
        polygons: Vec<ViolationPolygon>,
        locations: Vec<[f64; 2]>,
        message: Option<String>,
    ) -> Self {
        let check = check.into();
        let total_area = polygons.iter().map(|polygon| polygon.area).sum();
        let id = violation_id(&check, &layers, island_index, &polygons, &locations, &[]);
        let evidence_id = evidence_id(
            &check,
            &layers,
            island_index,
            &polygons,
            &locations,
            &[],
            &EvidenceContext::default(),
        );

        Self {
            id,
            evidence_id,
            check,
            severity,
            layers,
            island_index,
            total_area,
            polygons,
            locations,
            subjects: Vec::new(),
            message,
        }
    }

    /// Replace the subjects and recompute both identities with the default
    /// evidence context. Attach any release and policy digests afterwards.
    pub fn with_subjects(mut self, subjects: Vec<FindingSubject>) -> Self {
        self.subjects = subjects;
        self.refresh_ids()
    }

    /// Attach the source profile index before binding the release context.
    /// Distinguish failures on the same layer even when both have no geometry.
    pub(crate) fn with_island_index(mut self, index: usize) -> Self {
        self.island_index = Some(index);
        self.refresh_ids()
    }

    /// Refresh the waiver and evidence identities after changing their inputs.
    fn refresh_ids(mut self) -> Self {
        self.id = violation_id(
            &self.check,
            &self.layers,
            self.island_index,
            &self.polygons,
            &self.locations,
            &self.subjects,
        );
        self.bind_evidence_context(&EvidenceContext::default());
        self
    }

    /// Binds this finding to a canonical release and resolved policy context.
    ///
    /// The display/waiver id remains unchanged; detached signatures and release
    /// manifests should use `evidence_id`.
    pub fn with_evidence_context(mut self, context: &EvidenceContext) -> Self {
        self.bind_evidence_context(context);
        self
    }

    /// Rebinds durable identity in place while retaining display geometry/id.
    pub fn bind_evidence_context(&mut self, context: &EvidenceContext) {
        self.evidence_id = evidence_id(
            &self.check,
            &self.layers,
            self.island_index,
            &self.polygons,
            &self.locations,
            &self.subjects,
            context,
        );
    }
}

/// Emit active polygons and locations as separate GeoJSON features in board
/// coordinates. Findings without geometry contribute no features. Use the report for
/// diagnostics, coverage and waivers. Coordinates must be finite for numeric JSON
/// output. No projection to geographic coordinates or topology validation occurs.
pub fn report_to_geojson(report: &Report) -> Value {
    let features = report
        .violations
        .iter()
        .flat_map(violation_to_features)
        .collect::<Vec<_>>();

    json!({
        "type": "FeatureCollection",
        "features": features,
    })
}

/// Emit polygons first and then points, preserving the order within each list.
fn violation_to_features(violation: &Violation) -> Vec<Value> {
    let mut features = Vec::new();

    for polygon in &violation.polygons {
        features.push(json!({
            "type": "Feature",
            "properties": feature_properties(violation),
            "geometry": {
                "type": "Polygon",
                "coordinates": polygon_coordinates(polygon),
            },
        }));
    }

    for location in &violation.locations {
        features.push(json!({
            "type": "Feature",
            "properties": feature_properties(violation),
            "geometry": {
                "type": "Point",
                "coordinates": location,
            },
        }));
    }

    features
}

/// Copy both keys, subjects and the whole finding area onto each of its features.
/// Summing the area across features can count one finding repeatedly.
fn feature_properties(violation: &Violation) -> Value {
    json!({
        "id": violation.id,
        "evidence_id": violation.evidence_id,
        "check": violation.check,
        "severity": violation.severity,
        "layers": violation.layers,
        "island_index": violation.island_index,
        "total_area": violation.total_area,
        "message": violation.message,
        "subjects": violation.subjects,
    })
}

/// Copy the exterior followed by each hole. Preserve supplied closure and winding.
fn polygon_coordinates(polygon: &ViolationPolygon) -> Vec<Vec<[f64; 2]>> {
    let mut rings = Vec::with_capacity(polygon.holes.len() + 1);
    rings.push(polygon.exterior.clone());
    rings.extend(polygon.holes.clone());
    rings
}

/// Hash the ordered display fields and rounded coordinates. The ring traversal
/// contributes successive points without boundary tags. This legacy key is unsuitable
/// for authenticating a report.
fn violation_id(
    check: &str,
    layers: &[String],
    island_index: Option<usize>,
    polygons: &[ViolationPolygon],
    locations: &[[f64; 2]],
    subjects: &[FindingSubject],
) -> String {
    let mut hasher = DefaultHasher::new();
    check.hash(&mut hasher);
    layers.hash(&mut hasher);
    island_index.hash(&mut hasher);

    for polygon in polygons {
        quantize(polygon.area).hash(&mut hasher);
        for point in &polygon.exterior {
            quantize_point(*point).hash(&mut hasher);
        }
        for hole in &polygon.holes {
            for point in hole {
                quantize_point(*point).hash(&mut hasher);
            }
        }
    }

    for location in locations {
        quantize_point(*location).hash(&mut hasher);
    }
    subjects.hash(&mut hasher);

    format!("{:016x}", hasher.finish())
}

/// Hash versioned, length-delimited fields with sorted layers, polygon encodings,
/// point coordinates and subjects. Keep multiplicity and bind optional context.
/// Subject source ranges break ties after kind and ID.
fn evidence_id(
    check: &str,
    layers: &[String],
    island_index: Option<usize>,
    polygons: &[ViolationPolygon],
    locations: &[[f64; 2]],
    subjects: &[FindingSubject],
    context: &EvidenceContext,
) -> String {
    let mut hasher = Sha256::new();
    digest_field(&mut hasher, b"namespace", b"hyperdrc-evidence-v1");
    digest_field(&mut hasher, b"check", check.as_bytes());
    digest_field(&mut hasher, b"check-version", b"1");
    digest_optional_usize(&mut hasher, b"island-index", island_index);
    digest_optional_string(
        &mut hasher,
        b"release-digest",
        context.release_digest.as_deref(),
    );
    digest_optional_string(
        &mut hasher,
        b"policy-digest",
        context.policy_digest.as_deref(),
    );

    let mut canonical_layers = layers.iter().map(String::as_str).collect::<Vec<_>>();
    canonical_layers.sort_unstable();
    for layer in canonical_layers {
        digest_field(&mut hasher, b"layer", layer.as_bytes());
    }

    let mut canonical_polygons = polygons
        .iter()
        .map(canonical_polygon_bytes)
        .collect::<Vec<_>>();
    canonical_polygons.sort_unstable();
    for polygon in canonical_polygons {
        digest_field(&mut hasher, b"polygon", &polygon);
    }

    let mut canonical_locations = locations
        .iter()
        .map(|location| quantize_point(*location))
        .collect::<Vec<_>>();
    canonical_locations.sort_unstable();
    for [x, y] in canonical_locations {
        let mut bytes = Vec::with_capacity(16);
        bytes.extend_from_slice(&x.to_be_bytes());
        bytes.extend_from_slice(&y.to_be_bytes());
        digest_field(&mut hasher, b"location", &bytes);
    }

    let mut canonical_subjects = subjects.iter().collect::<Vec<_>>();
    canonical_subjects.sort_unstable_by(|left, right| {
        (
            left.kind.as_str(),
            left.id.as_str(),
            source_sort_key(left.source.as_ref()),
        )
            .cmp(&(
                right.kind.as_str(),
                right.id.as_str(),
                source_sort_key(right.source.as_ref()),
            ))
    });
    for subject in canonical_subjects {
        let bytes = serde_json::to_vec(subject)
            .expect("finding subjects are infallibly serializable evidence carriers");
        digest_field(&mut hasher, b"subject", &bytes);
    }

    format!("sha256:{:x}", hasher.finalize())
}

/// Encode area and exterior before the sorted hole encodings. Preserve the starting
/// vertex, direction and explicit closing point of each ring.
fn canonical_polygon_bytes(polygon: &ViolationPolygon) -> Vec<u8> {
    let mut bytes = Vec::new();
    bytes.extend_from_slice(&quantize(polygon.area).to_be_bytes());
    digest_ring_bytes(&mut bytes, &polygon.exterior);
    let mut holes = polygon
        .holes
        .iter()
        .map(|hole| {
            let mut encoded = Vec::new();
            digest_ring_bytes(&mut encoded, hole);
            encoded
        })
        .collect::<Vec<_>>();
    holes.sort_unstable();
    for hole in holes {
        bytes.extend_from_slice(&(hole.len() as u64).to_be_bytes());
        bytes.extend_from_slice(&hole);
    }
    bytes
}

/// Prefix the vertex count and append each rounded coordinate as a big-endian signed
/// integer.
fn digest_ring_bytes(bytes: &mut Vec<u8>, ring: &[[f64; 2]]) {
    bytes.extend_from_slice(&(ring.len() as u64).to_be_bytes());
    for point in ring {
        for coordinate in quantize_point(*point) {
            bytes.extend_from_slice(&coordinate.to_be_bytes());
        }
    }
}

/// Order by source locator and both byte and line positions. Missing sources sort as
/// an empty locator and all zero positions.
fn source_sort_key(source: Option<&FindingSourceSpan>) -> (&str, u64, u32, u32, u64, u32, u32) {
    source.map_or(("", 0, 0, 0, 0, 0, 0), |source| {
        (
            source.uri.as_str(),
            source.start.byte,
            source.start.line,
            source.start.column,
            source.end.byte,
            source.end.line,
            source.end.column,
        )
    })
}

/// Frame the name and payload separately with big-endian byte lengths to preserve
/// boundaries across successive hash updates.
fn digest_field(hasher: &mut Sha256, name: &[u8], value: &[u8]) {
    hasher.update((name.len() as u64).to_be_bytes());
    hasher.update(name);
    hasher.update((value.len() as u64).to_be_bytes());
    hasher.update(value);
}

/// Use the v1 literal `<unbound>` for absent digests. A caller supplying that exact
/// string cannot distinguish it from absence.
fn digest_optional_string(hasher: &mut Sha256, name: &[u8], value: Option<&str>) {
    match value {
        Some(value) => digest_field(hasher, name, value.as_bytes()),
        None => digest_field(hasher, name, b"<unbound>"),
    }
}

/// Represent an index in eight big-endian bytes and absence with the shorter v1
/// marker `<none>`.
fn digest_optional_usize(hasher: &mut Sha256, name: &[u8], value: Option<usize>) {
    match value {
        Some(value) => digest_field(hasher, name, &(value as u64).to_be_bytes()),
        None => digest_field(hasher, name, b"<none>"),
    }
}

/// Round the two board coordinates independently for both finding keys.
fn quantize_point(point: [f64; 2]) -> [i64; 2] {
    [quantize(point[0]), quantize(point[1])]
}

/// Scale by one million in binary64 and round ties away from zero. The integer cast
/// saturates out of range and maps NaN to zero. Use only for legacy identity
/// encoding.
fn quantize(value: f64) -> i64 {
    (value * 1_000_000.0).round() as i64
}

/// Exercise repeated observations, a waived record and a separate unresolved check
/// through each report adapter. The two active messages share both identities.
#[cfg(test)]
pub(crate) fn review_fixture() -> Report {
    use crate::readiness::{CheckRunDisposition, ReadinessRunner};
    let finding = |message: &str| {
        Violation::new(
            "copper-overlap",
            Severity::Error,
            vec!["A|B".into()],
            Some(7),
            vec![],
            vec![[2.0, 3.0]],
            Some(message.into()),
        )
        .with_subjects(vec![FindingSubject {
            kind: "net".into(),
            id: "N1".into(),
            source: None,
        }])
        .with_evidence_context(&EvidenceContext {
            release_digest: Some("sha256:test".into()),
            policy_digest: None,
        })
    };
    let mut violations = vec![];
    let coverage = ReadinessRunner::new([
        crate::Check::CopperOverlap,
        crate::Check::CopperOverlap,
        crate::Check::StackupReadiness,
    ])
    .run(&mut violations, |check, out| {
        if check == crate::Check::StackupReadiness {
            return Ok::<_, ()>(CheckRunDisposition::Uncertain("missing stackup".into()));
        }
        out.push(finding(if out.is_empty() { "first" } else { "second" }));
        Ok(CheckRunDisposition::Executed)
    })
    .unwrap();
    let waived = Violation::new(
        "silk",
        Severity::Warning,
        vec!["A".into()],
        None,
        vec![],
        vec![[1.0, 1.0]],
        None,
    );
    Report {
        files: vec!["board.gbr".into()],
        inputs: vec![],
        diagnostics: vec![],
        coverage,
        violation_count: violations.len(),
        waived_count: 1,
        waived_violations: vec![waived],
        summary: report_summary(&violations, 1),
        violations,
    }
}

/// Exercise report summaries, identity inputs, feature projections and file export
/// guards.
#[cfg(test)]
mod tests {
    use super::{
        EvidenceContext, FindingSubject, Report, Severity, Violation, ViolationPolygon,
        report_summary, report_to_geojson,
    };

    /// Check repeatability and the algorithm tag on a freshly constructed finding.
    #[test]
    fn violation_ids_are_stable_for_identical_input() {
        let left = sample_violation();
        let right = sample_violation();

        assert_eq!(left.id, right.id);
        assert_eq!(left.evidence_id, right.evidence_id);
        assert!(left.evidence_id.starts_with("sha256:"));
    }

    /// Vary only the release digest under one policy and check waiver key stability.
    #[test]
    fn durable_evidence_identity_binds_release_and_policy_context() {
        let base = sample_violation();
        let release_a = base.with_evidence_context(&EvidenceContext {
            release_digest: Some("sha256:release-a".into()),
            policy_digest: Some("sha256:prototype".into()),
        });
        let release_b = sample_violation().with_evidence_context(&EvidenceContext {
            release_digest: Some("sha256:release-b".into()),
            policy_digest: Some("sha256:prototype".into()),
        });

        assert_eq!(release_a.id, release_b.id);
        assert_ne!(release_a.evidence_id, release_b.evidence_id);
    }

    /// Separate active severity counts from the externally supplied waiver count.
    #[test]
    fn summary_counts_errors_warnings_waivers_and_checks() {
        let violations = vec![
            sample_violation(),
            Violation::new(
                "point-check",
                Severity::Warning,
                vec!["B.Cu".to_string()],
                None,
                Vec::new(),
                vec![[1.0, 2.0]],
                None,
            ),
        ];

        let summary = report_summary(&violations, 3);

        assert_eq!(summary.errors, 1);
        assert_eq!(summary.warnings, 1);
        assert_eq!(summary.waived, 3);
        assert_eq!(summary.checks.len(), 2);
    }

    /// Check feature multiplicity for a polygon and a separate point finding.
    #[test]
    fn geojson_contains_polygon_and_point_features() {
        let violations = vec![
            sample_violation(),
            Violation::new(
                "point-check",
                Severity::Warning,
                vec!["B.Cu".to_string()],
                None,
                Vec::new(),
                vec![[1.0, 2.0]],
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

        let geojson = report_to_geojson(&report);
        assert_eq!(geojson["type"], "FeatureCollection");
        assert_eq!(geojson["features"].as_array().unwrap().len(), 2);
    }

    /// Supply a closed triangle with a caller-provided area for identity tests.
    fn sample_violation() -> Violation {
        Violation::new(
            "sample-check",
            Severity::Error,
            vec!["F.Cu".to_string()],
            None,
            vec![ViolationPolygon {
                area: 1.0,
                exterior: vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 0.0]],
                holes: Vec::new(),
            }],
            Vec::new(),
            Some("sample".to_string()),
        )
    }

    /// Distinguish two instance IDs on the same geometry and the unbound case.
    #[test]
    fn structured_subjects_participate_in_stable_finding_identity() {
        let base = Violation::new(
            "semantic-check",
            Severity::Error,
            vec!["F.Cu".into()],
            None,
            Vec::new(),
            vec![[1.0, 2.0]],
            None,
        );
        let left = Violation::new(
            "semantic-check",
            Severity::Error,
            vec!["F.Cu".into()],
            None,
            Vec::new(),
            vec![[1.0, 2.0]],
            None,
        )
        .with_subjects(vec![FindingSubject {
            kind: "instance".into(),
            id: "C1".into(),
            source: None,
        }]);
        let right = Violation::new(
            "semantic-check",
            Severity::Error,
            vec!["F.Cu".into()],
            None,
            Vec::new(),
            vec![[1.0, 2.0]],
            None,
        )
        .with_subjects(vec![FindingSubject {
            kind: "instance".into(),
            id: "C2".into(),
            source: None,
        }]);

        assert_ne!(base.id, left.id);
        assert_ne!(left.id, right.id);
    }

    /// Geometry stored in JSON must never turn a nonfinite coordinate into a null.
    #[test]
    fn reject_nonfinite_review_geometry() {
        let dir = tempfile::tempdir().unwrap();
        let mut report = super::review_fixture();
        report.waived_violations[0].locations[0][1] = f64::NAN;
        for write in [
            crate::arrow_report::write_report_arrow,
            crate::parquet_report::write_report_parquet,
            crate::sqlite_report::write_report_sqlite,
        ] {
            let path = dir.path().join("invalid");
            assert!(write(&report, &path).is_err());
            assert!(!path.exists());
        }
    }

    /// Waived geometry is irrelevant to active drawings but participates in
    /// full annotations. A nonfinite hole vertex must not escape either guard.
    #[test]
    fn review_validation_follows_the_exported_occurrences() {
        let mut report = super::review_fixture();
        report.waived_violations[0].polygons.push(ViolationPolygon {
            area: 0.,
            exterior: vec![],
            holes: vec![vec![[f64::NAN, 0.]]],
        });
        assert!(crate::dxf_overlay::report_to_dxf(&report).is_ok());
        assert!(matches!(
            crate::ipc2581_review::report_to_ipc2581_review(&report),
            Err(super::ReviewError::NonFinite { .. })
        ));
        report
            .violations
            .push(report.waived_violations.pop().unwrap());
        assert!(matches!(
            crate::dxf_overlay::report_to_dxf(&report),
            Err(super::ReviewError::NonFinite { .. })
        ));
    }
}
