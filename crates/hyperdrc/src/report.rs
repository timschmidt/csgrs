//! Serializable report model and report format helpers.
//!
//! Checks return [`Violation`] values, and the application layer collects those
//! findings with source provenance and parser diagnostics into a [`Report`].
//! The same model is used for JSON output and as the source for SARIF, GeoJSON,
//! JUnit, HTML, SVG, and streaming formats.

mod replay;

use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};

use serde::{Deserialize, Serialize, Serializer, ser::Error};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};

use crate::io::SourceRecord;
use crate::readiness::CheckCoverage;

/// Editable inputs to a [`Report`]. Supply the observed coverage and the
/// two finding lists after waiver matching, in their intended output order.
/// Use [`Self::finish`] to compute totals before sending the run to a sink.
#[derive(Debug, Default)]
pub struct ReportParts {
    /// Display paths for Gerber-like layer files that participated in the run.
    pub files: Vec<String>,
    /// Structured provenance records for every source file or generated input.
    pub inputs: Vec<SourceRecord>,
    /// Non-finding parser, loader, or readiness diagnostics.
    pub diagnostics: Vec<Diagnostic>,
    /// Ordered check executions, including repeated selections and uncertainty.
    /// Counts here describe execution before waiver filtering.
    pub coverage: CheckCoverage,
    /// Active findings after waiver filtering. Repeated occurrences count separately.
    pub violations: Vec<Violation>,
    /// Findings suppressed by waiver policy, retained for review sinks.
    pub waived_violations: Vec<Violation>,
}

impl ReportParts {
    /// Count the active findings by severity and check, and record the number
    /// waived. Moves the inputs without cloning or reordering the two lists.
    ///
    /// The caller owns the waiver decision and the correspondence between
    /// findings, inputs and coverage. Finishing neither reruns checks nor
    /// certifies geometry. Individual formats can still reject a drawing.
    pub fn finish(self) -> Report {
        let summary = report_summary(&self.violations, self.waived_violations.len());
        Report {
            parts: self,
            summary,
        }
    }
}

/// Findings and evidence with a summary computed from this run's lists.
/// Inspect [`ReportParts::coverage`] through [`Self::parts`] even when the
/// active list is empty. An uncertain check can have no findings.
///
/// Construct a report with [`ReportParts::finish`]. To change the waiver
/// partition or promote a warning, take ownership with [`Self::into_parts`]
/// and finish the edited parts again.
///
/// ```compile_fail,E0596
/// fn remove_findings(report: &mut hyperdrc::Report) {
///     report.parts().violations.clear();
/// }
/// ```
///
/// ```compile_fail,E0594
/// fn clear_errors(report: &mut hyperdrc::Report) {
///     report.summary().errors = 0;
/// }
/// ```
#[derive(Debug)]
pub struct Report {
    /// The original run data, frozen for the lifetime of this summary.
    parts: ReportParts,
    /// Counts computed once when the two finding lists were finalized.
    summary: ReportSummary,
}

impl Serialize for Report {
    /// Write the flat report in field order, deriving list lengths directly
    /// and omitting empty optional collections. Finding serialization rejects
    /// nonfinite geometry in either list.
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        use serde::ser::SerializeStruct;
        let parts = self.parts();
        let fields = 6
            + usize::from(!parts.inputs.is_empty())
            + usize::from(!parts.diagnostics.is_empty())
            + usize::from(!parts.waived_violations.is_empty());
        let mut run = serializer.serialize_struct("Report", fields)?;
        run.serialize_field("files", &parts.files)?;
        if !parts.inputs.is_empty() {
            run.serialize_field("inputs", &parts.inputs)?;
        } else {
            run.skip_field("inputs")?;
        }
        if !parts.diagnostics.is_empty() {
            run.serialize_field("diagnostics", &parts.diagnostics)?;
        } else {
            run.skip_field("diagnostics")?;
        }
        run.serialize_field("coverage", &parts.coverage)?;
        run.serialize_field("violation_count", &parts.violations.len())?;
        run.serialize_field("waived_count", &parts.waived_violations.len())?;
        if !parts.waived_violations.is_empty() {
            run.serialize_field("waived_violations", &parts.waived_violations)?;
        } else {
            run.skip_field("waived_violations")?;
        }
        run.serialize_field("summary", self.summary())?;
        run.serialize_field("violations", &parts.violations)?;
        run.end()
    }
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

/// A finding owns its evidence. Read the geometry, total and keys
/// together. To change coordinates, construct a new finding with
/// [`Self::new`] and attach subjects before binding any context.
///
/// A moved marker must not retain an earlier waiver key.
///
/// ```compile_fail,E0616
/// use hyperdrc::Violation;
/// fn move_marker(row: &mut Violation) {
///     row.locations[0][0] = 2.;
/// }
/// ```
///
/// A caller cannot change a polygon behind its stored total.
///
/// ```compile_fail,E0616
/// use hyperdrc::Violation;
/// fn change_area(row: &mut Violation) {
///     row.polygons[0].area = 2.;
/// }
/// ```
///
/// Source bindings cannot be replaced without updating the digest.
///
/// ```compile_fail,E0616
/// use hyperdrc::Violation;
/// fn drop_sources(row: &mut Violation) {
///     row.subjects.clear();
/// }
/// ```
#[derive(Debug, Serialize)]
pub struct Violation {
    /// Display and waiver key derived from ordered layers, check, island,
    /// quantized geometry and subjects. Repeated findings may share it.
    /// The default Rust hash algorithm can change across releases.
    id: String,
    /// Versioned SHA-256 digest of quantized evidence and any bound release
    /// and policy context. Excludes severity, waiver state and message.
    /// Digest equality cannot prove exact geometry or distinguish repetitions.
    evidence_id: String,
    /// Stable check identifier.
    check: String,
    /// Finding severity.
    severity: Severity,
    /// Source layers or package roles involved in the finding.
    layers: Vec<String>,
    /// Optional geometry island index from checks that split multi-polygons.
    #[serde(skip_serializing_if = "Option::is_none")]
    island_index: Option<usize>,
    /// Sum of supplied square millimeters, counting overlaps and repeats.
    /// Finite inputs are added exactly before rounding once to binary64.
    /// An out-of-range sum overflows to signed infinity. Nonfinite geometry
    /// prevents serialization and checked report export.
    #[serde(serialize_with = "serialize_area")]
    total_area: f64,
    /// Polygon geometry associated with the finding.
    polygons: Vec<ViolationPolygon>,
    /// Point geometry associated with the finding.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    #[serde(serialize_with = "serialize_points")]
    locations: Vec<[f64; 2]>,
    /// Structured semantic objects and source ranges involved in the finding.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    subjects: Vec<FindingSubject>,
    /// Optional human-readable finding details.
    #[serde(skip_serializing_if = "Option::is_none")]
    message: Option<String>,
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
#[derive(Clone, Debug, Deserialize, Eq, Hash, PartialEq, Serialize)]
pub struct FindingSourcePosition {
    /// Zero-based byte offset.
    pub byte: u64,
    /// One-based source line.
    pub line: u32,
    /// One-based source column.
    pub column: u32,
}

/// Half-open source range supplied by a native authoring system.
#[derive(Clone, Debug, Deserialize, Eq, Hash, PartialEq, Serialize)]
pub struct FindingSourceSpan {
    /// File path, URI, or registry locator.
    pub uri: String,
    /// Inclusive start.
    pub start: FindingSourcePosition,
    /// Exclusive end.
    pub end: FindingSourcePosition,
}

/// Structured semantic subject attached to one finding.
#[derive(Clone, Debug, Deserialize, Eq, Hash, PartialEq, Serialize)]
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
    #[serde(serialize_with = "serialize_area")]
    pub area: f64,
    /// Exterior ring coordinates.
    #[serde(serialize_with = "serialize_points")]
    pub exterior: Vec<[f64; 2]>,
    /// Interior rings, when present.
    #[serde(serialize_with = "serialize_holes")]
    pub holes: Vec<Vec<[f64; 2]>>,
}

/// Prevent direct serializers from substituting null for an invalid area.
pub(crate) fn serialize_area<S: Serializer>(area: &f64, serializer: S) -> Result<S::Ok, S::Error> {
    if !area.is_finite() {
        return Err(S::Error::custom("nonfinite report area"));
    }
    serializer.serialize_f64(*area)
}

/// Encode a sequence of report markers or exterior points only if finite.
fn serialize_points<S: Serializer>(points: &[[f64; 2]], serializer: S) -> Result<S::Ok, S::Error> {
    if points.iter().flatten().any(|v| !v.is_finite()) {
        return Err(S::Error::custom("nonfinite report coordinate"));
    }
    points.serialize(serializer)
}

/// Preserve ring boundaries and reject nonfinite vertices even in nested holes.
fn serialize_holes<S: Serializer>(
    holes: &[Vec<[f64; 2]>],
    serializer: S,
) -> Result<S::Ok, S::Error> {
    if holes.iter().flatten().flatten().any(|v| !v.is_finite()) {
        return Err(S::Error::custom("nonfinite report hole coordinate"));
    }
    holes.serialize(serializer)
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
    /// Borrow the run data, including ordered coverage and both finding lists.
    pub fn parts(&self) -> &ReportParts {
        &self.parts
    }

    /// Borrow the counts for this partition. Waived findings contribute
    /// only to [`ReportSummary::waived`].
    pub fn summary(&self) -> &ReportSummary {
        &self.summary
    }

    /// Recover the editable run data without copying findings. Discard the
    /// derived summary so it cannot be reused after a change to either list.
    pub fn into_parts(self) -> ReportParts {
        self.parts
    }

    /// Reject nonfinite geometry before encoding the full report, including waivers.
    pub(crate) fn validate_export_geometry(&self) -> Result<(), ReviewError> {
        self.parts
            .violations
            .iter()
            .chain(&self.parts.waived_violations)
            .try_for_each(Violation::validate_geometry)
    }

    /// Check all active occurrences, including unlocated findings.
    /// Active-only sinks never consult suppressed geometry.
    pub(crate) fn validate_active_geometry(&self) -> Result<(), ReviewError> {
        self.parts
            .violations
            .iter()
            .try_for_each(Violation::validate_geometry)
    }

    /// Check active geometry and bound its locations and polygon rings. Waived
    /// findings do not contribute to an active overlay or its marker sizes.
    pub(crate) fn overlay_bounds(&self) -> Result<Option<OverlayBounds>, ReviewError> {
        self.validate_active_geometry()?;
        Ok(OverlayBounds::from_points(
            self.parts.violations.iter().flat_map(|v| {
                v.polygons
                    .iter()
                    .flat_map(ViolationPolygon::points)
                    .chain(&v.locations)
            }),
        ))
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
    pub(crate) fn validate_geometry(&self) -> Result<(), ReviewError> {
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

/// Add the reported areas with one final rounding. FastTwoSum orders
/// each pair by magnitude. For a finite rounded sum, subtracting the
/// larger operand recovers the smaller exactly iff no bits were lost.
/// This uses binary64 round-to-nearest with gradual underflow. The
/// final addition can round directly, including overflow.
///
/// On overflow or a nonzero residual before the final addition,
/// continue from the exact prefix in temporary rational arithmetic.
/// Dyadic sums have denominator at most 2^1074, so conversion can
/// decline only on final overflow. Nonfinite inputs block export.
fn finding_area(polygons: &[ViolationPolygon]) -> f64 {
    let Some((last, prefix)) = polygons.split_last() else {
        return 0.;
    };
    let mut sum: f64 = 0.;
    for (i, polygon) in prefix.iter().enumerate() {
        let area = polygon.area;
        let (large, small) = if sum.abs() >= area.abs() {
            (sum, area)
        } else {
            (area, sum)
        };
        let rounded = large + small;
        if !rounded.is_finite() || rounded - large != small {
            return hyperreal::Rational::with_transient_arithmetic(|| {
                let mut exact = hyperreal::Rational::try_from(sum).expect("finite exact prefix");
                for term in &polygons[i..] {
                    let Ok(value) = hyperreal::Rational::try_from(term.area) else {
                        return term.area;
                    };
                    exact = exact + value;
                }
                exact.to_f64_lossy().unwrap_or_else(|| {
                    if exact.is_negative() {
                        f64::NEG_INFINITY
                    } else {
                        f64::INFINITY
                    }
                })
            });
        }
        sum = rounded;
    }
    sum + last.area
}

impl Violation {
    /// Ordered display and waiver key. Repeated observations can share
    /// this value. The default Rust hash can change across toolchains.
    pub fn id(&self) -> &str {
        &self.id
    }

    /// Versioned SHA-256 digest of quantized geometry and subjects,
    /// including any bound context. Excludes severity and message.
    /// Equality cannot prove exact geometry or distinguish occurrences.
    pub fn evidence_id(&self) -> &str {
        &self.evidence_id
    }

    /// Check slug recorded on this observation. An uncertain gateway
    /// can report `geometry-uncertainty` under a different planned check.
    pub fn check(&self) -> &str {
        &self.check
    }

    /// Blocking classification before waiver policy is applied.
    pub fn severity(&self) -> Severity {
        self.severity
    }

    /// Apply a release policy that treats this warning as blocking.
    /// Return true only on the transition to an error. Neither key
    /// includes severity, so a bound context survives the promotion.
    /// Apply this before computing report summaries.
    pub fn promote_to_error(&mut self) -> bool {
        let changed = self.severity == Severity::Warning;
        self.severity = Severity::Error;
        changed
    }

    /// Ordered source layer names or package roles used for review
    /// and layer-based waiver selection.
    pub fn layers(&self) -> &[String] {
        &self.layers
    }

    /// Source island selector, when the producing check splits geometry.
    pub fn island_index(&self) -> Option<usize> {
        self.island_index
    }

    /// Sum of the supplied square millimeters, including repeats and
    /// overlaps. Finite inputs round once to binary64. Overflow gives
    /// signed infinity and prevents checked export.
    pub fn total_area(&self) -> f64 {
        self.total_area
    }

    /// Reported boundaries and areas in input order. These drawing
    /// coordinates cannot certify the native material geometry.
    pub fn polygons(&self) -> &[ViolationPolygon] {
        &self.polygons
    }

    /// Ordered point markers in board coordinates, separate from ring vertices.
    pub fn locations(&self) -> &[[f64; 2]] {
        &self.locations
    }

    /// Semantic objects and optional source ranges in supplied order.
    /// Replacing subjects recomputes both keys and clears any context.
    pub fn subjects(&self) -> &[FindingSubject] {
        &self.subjects
    }

    /// Optional diagnostic text. A waiver can select this text even
    /// though the message contributes to neither identity.
    pub fn message(&self) -> Option<&str> {
        self.message.as_deref()
    }

    /// Consume this finding and take its optional text without copying.
    /// This drops the geometry and evidence. Use [`Self::message`] when
    /// the caller still needs to inspect or export the finding.
    pub fn into_message(self) -> Option<String> {
        self.message
    }

    /// Sum the supplied polygon areas and derive both keys without subjects
    /// or release context. Use finite board coordinates and areas. This
    /// constructor trusts rings, indices and area values without validation.
    /// Both keys group coordinates and areas by nearest millionth, with
    /// half ties away from zero. Distinct reports can share a key. A
    /// nonfinite field prevents export, even when a key was computed.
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
        let total_area = finding_area(&polygons);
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
        self.evidence_id = self.evidence_id_for(context);
    }

    /// Check that geometry is finite and recompute the quantized evidence
    /// key without changing the binding.
    /// Severity and message do not participate. A match cannot prove the
    /// check ran, validate geometry or establish who created the finding.
    pub fn matches_evidence_context(&self, context: &EvidenceContext) -> bool {
        self.validate_geometry().is_ok() && self.evidence_id == self.evidence_id_for(context)
    }

    /// Use the same canonical inputs for binding and checking a finding.
    fn evidence_id_for(&self, context: &EvidenceContext) -> String {
        evidence_id(
            &self.check,
            &self.layers,
            self.island_index,
            &self.polygons,
            &self.locations,
            &self.subjects,
            context,
        )
    }
}

/// Emit active polygons and locations as separate GeoJSON features in board
/// coordinates. Findings without geometry contribute no features. Use the report for
/// diagnostics, coverage and waivers. Reject nonfinite active geometry
/// before constructing features. No geographic transform or topology check occurs.
pub fn report_to_geojson(report: &Report) -> Result<Value, ReviewError> {
    report.validate_active_geometry()?;
    let features = report
        .parts()
        .violations
        .iter()
        .flat_map(violation_to_features)
        .collect::<Vec<_>>();

    Ok(json!({
        "type": "FeatureCollection",
        "features": features,
    }))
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

/// Hash the ordered display fields with explicit polygon, ring and
/// location counts. A waiver must distinguish a hole from a list of
/// markers at those vertices. This key cannot authenticate a report.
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

    polygons.len().hash(&mut hasher);
    for polygon in polygons {
        quantize(polygon.area).hash(&mut hasher);
        polygon.exterior.len().hash(&mut hasher);
        for point in &polygon.exterior {
            quantize_point(*point).hash(&mut hasher);
        }
        polygon.holes.len().hash(&mut hasher);
        for hole in &polygon.holes {
            hole.len().hash(&mut hasher);
            for point in hole {
                quantize_point(*point).hash(&mut hasher);
            }
        }
    }

    locations.len().hash(&mut hasher);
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
    digest_field(&mut hasher, b"namespace", b"hyperdrc-evidence-v2");
    digest_field(&mut hasher, b"check", check.as_bytes());
    digest_field(&mut hasher, b"check-version", b"1");
    if let Some(index) = island_index {
        digest_field(&mut hasher, b"island-index", &(index as u64).to_be_bytes());
    }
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
            left.source.as_ref().map(source_sort_key),
        )
            .cmp(&(
                right.kind.as_str(),
                right.id.as_str(),
                right.source.as_ref().map(source_sort_key),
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

/// Prefix the vertex count and append each millionth bucket code in big-endian order.
fn digest_ring_bytes(bytes: &mut Vec<u8>, ring: &[[f64; 2]]) {
    bytes.extend_from_slice(&(ring.len() as u64).to_be_bytes());
    for point in ring {
        for coordinate in quantize_point(*point) {
            bytes.extend_from_slice(&coordinate.to_be_bytes());
        }
    }
}

/// Order present sources by locator, then byte and line positions.
/// The surrounding option orders absence before every supplied span.
fn source_sort_key(source: &FindingSourceSpan) -> (&str, u64, u32, u32, u64, u32, u32) {
    (
        source.uri.as_str(),
        source.start.byte,
        source.start.line,
        source.start.column,
        source.end.byte,
        source.end.line,
        source.end.column,
    )
}

/// Frame the name and payload separately with big-endian byte lengths to preserve
/// boundaries across successive hash updates.
fn digest_field(hasher: &mut Sha256, name: &[u8], value: &[u8]) {
    hasher.update((name.len() as u64).to_be_bytes());
    hasher.update(name);
    hasher.update((value.len() as u64).to_be_bytes());
    hasher.update(value);
}

/// Omit absent fields. An explicit empty digest still has a name
/// and length, distinct from every other field in this namespace.
fn digest_optional_string(hasher: &mut Sha256, name: &[u8], value: Option<&str>) {
    if let Some(value) = value {
        digest_field(hasher, name, value.as_bytes());
    }
}

/// Round the two board coordinates independently for both finding keys.
fn quantize_point(point: [f64; 2]) -> [i64; 2] {
    [quantize(point[0]), quantize(point[1])]
}

/// Encode a nearest millionth with half ties away from zero. Use the
/// exact binary significand to avoid rounding the scaled value twice.
///
/// Below 2^33 the absolute tick fits in 53 bits. At and above 2^33,
/// adjacent binary64 numbers are more than a millionth apart. The
/// predecessor at the boundary also rounds to a distinct tick. Encode
/// those singleton buckets by the magnitude bits, which exceed all
/// small tick codes and fit in i64. Preserve sign except at zero.
/// Nonfinite inputs occupy separate codes until export rejects them.
pub(crate) fn quantize(value: f64) -> i64 {
    let bits = value.abs().to_bits();
    let exponent = bits >> 52;
    let magnitude = if exponent >= 1023 + 33 {
        bits as i64
    } else if exponent < 1023 - 21 {
        // Below 2^-21 even the largest value is less than half a tick.
        0
    } else {
        let significand = (1_u64 << 52) | (bits & ((1_u64 << 52) - 1));
        let shift = 1023 + 52 - exponent;
        // 20..=73 discarded bits and at most 73 product bits.
        let product = u128::from(significand) * 1_000_000;
        ((product + (1_u128 << (shift - 1))) >> shift) as i64
    };
    if value.is_sign_negative() {
        -magnitude
    } else {
        magnitude
    }
}

/// Build the active copper finding for review fixtures, binding the
/// test release to the actual drawing used by each adapter.
#[cfg(test)]
pub(crate) fn review_fixture_finding(
    message: &str,
    polygons: Vec<ViolationPolygon>,
    locations: Vec<[f64; 2]>,
) -> Violation {
    Violation::new(
        "copper-overlap",
        Severity::Error,
        vec!["A|B".into()],
        Some(7),
        polygons,
        locations,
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
}

/// Exercise repeated observations, a waived record and a separate unresolved check
/// through each report adapter. The two active messages share both identities.
#[cfg(test)]
pub(crate) fn review_fixture() -> Report {
    use crate::readiness::{CheckRunDisposition, ReadinessRunner};
    let mut violations = vec![];
    let mut messages = ["first", "second"].into_iter();
    let coverage = ReadinessRunner::new([
        crate::Check::CopperOverlap,
        crate::Check::CopperOverlap,
        crate::Check::StackupReadiness,
    ])
    .run(&mut violations, |check, out| {
        if check == crate::Check::StackupReadiness {
            return Ok::<_, ()>(CheckRunDisposition::Uncertain("missing stackup".into()));
        }
        out.push(review_fixture_finding(
            messages.next().unwrap(),
            vec![],
            vec![[2., 3.]],
        ));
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
    ReportParts {
        files: vec!["board.gbr".into()],
        inputs: vec![],
        diagnostics: vec![],
        coverage,
        waived_violations: vec![waived],
        violations,
    }
    .finish()
}

/// Exercise report summaries, identity inputs, feature projections and file export
/// guards.
#[cfg(test)]
mod tests {
    use super::{
        EvidenceContext, FindingSubject, ReportParts, Severity, Violation, ViolationPolygon,
        report_summary, report_to_geojson,
    };

    /// Reinstating a waiver and promoting a warning changes the release
    /// summary while preserving the original check's two observations.
    #[test]
    fn edited_partition_has_consistent_counts_across_exports() {
        use crate::{Check, CheckRunDisposition, ReadinessRunner};
        use serde_json::{Value, json};

        let mut violations = Vec::new();
        let coverage = ReadinessRunner::new([Check::CopperOverlap])
            .run(&mut violations, |_, sink| {
                for x in [1., 2.] {
                    sink.push(Violation::new(
                        "copper-overlap",
                        Severity::Warning,
                        vec!["F.Cu".into()],
                        None,
                        vec![],
                        vec![[x, 0.]],
                        None,
                    ));
                }
                Ok::<_, ()>(CheckRunDisposition::Executed)
            })
            .unwrap();
        let waived_violations = violations.split_off(1);
        let report = ReportParts {
            coverage,
            violations,
            waived_violations,
            ..Default::default()
        }
        .finish();
        let first = serde_json::to_value(&report).unwrap();
        assert_eq!(first["violation_count"], 1);
        assert_eq!(first["waived_count"], 1);
        assert_eq!(first["summary"]["warnings"], 1);
        assert_eq!(first["summary"]["errors"], 0);
        let restored = first["waived_violations"][0].clone();
        let mut parts = report.into_parts();
        assert!(parts.violations[0].promote_to_error());
        parts.violations.append(&mut parts.waived_violations);
        let report = parts.finish();

        let full = serde_json::to_value(&report).unwrap();
        assert!(full.get("waived_violations").is_none());
        assert_eq!(full["violations"][0]["severity"], "error");
        assert_eq!(full["violations"][1], restored);
        let lines = crate::jsonl::report_to_jsonl(&report).unwrap();
        let records: Vec<Value> = lines
            .lines()
            .map(|s| serde_json::from_str(s).unwrap())
            .collect();
        assert_eq!(records.len(), 3);
        for (i, row) in records[1..].iter().enumerate() {
            assert_eq!(row["waived"], false);
            assert_eq!(row["violation"], full["violations"][i]);
        }
        for header in [&full, &records[0]] {
            assert_eq!(header["coverage"], first["coverage"]);
            assert_eq!(header["coverage"]["checks"][0]["finding_count"], 2);
            assert_eq!(header["violation_count"], 2);
            assert_eq!(header["waived_count"], 0);
            assert_eq!(
                header["summary"],
                json!({
                    "warnings": 1, "errors": 1, "waived": 0,
                    "checks": [{"check": "copper-overlap", "count": 2}]
                })
            );
        }
        let sarif = crate::sarif::report_to_sarif(&report).unwrap();
        let run = &sarif["runs"][0];
        let properties = &run["invocations"][0]["properties"];
        assert_eq!(properties["violationCount"], 2);
        assert_eq!(properties["waivedCount"], 0);
        assert_eq!(properties["errorCount"], 1);
        assert_eq!(properties["warningCount"], 1);
        assert_eq!(run["results"][0]["level"], "error");
        assert_eq!(run["results"][1]["level"], "warning");
        assert!(
            crate::html_report::report_to_html(&report)
                .contains("2 active finding(s), 0 waived, 1 error(s), 1 warning(s).")
        );
        let junit = crate::junit::report_to_junit(&report);
        assert!(junit.contains(r#"<property name="errors" value="1"/>"#));
        assert!(junit.contains(r#"<property name="waived" value="0"/>"#));
        let gencad = crate::gencad_review::report_to_gencad_review(&report, &[]).unwrap();
        assert!(gencad.contains("ACTIVE_FINDINGS 2\nWAIVED_FINDINGS 0\n"));
    }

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
        let report = ReportParts {
            violations,
            ..Default::default()
        }
        .finish();

        let geojson = report_to_geojson(&report).unwrap();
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
        let mut parts = super::review_fixture().into_parts();
        parts.waived_violations[0].locations[0][1] = f64::NAN;
        let report = parts.finish();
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
        let mut parts = super::review_fixture().into_parts();
        parts.waived_violations[0].polygons.push(ViolationPolygon {
            area: 0.,
            exterior: vec![],
            holes: vec![vec![[f64::NAN, 0.]]],
        });
        let report = parts.finish();
        assert!(crate::dxf_overlay::report_to_dxf(&report).is_ok());
        assert!(matches!(
            crate::ipc2581_review::report_to_ipc2581_review(&report),
            Err(super::ReviewError::NonFinite { .. })
        ));
        let mut parts = report.into_parts();
        parts
            .violations
            .push(parts.waived_violations.pop().unwrap());
        let report = parts.finish();
        assert!(matches!(
            crate::dxf_overlay::report_to_dxf(&report),
            Err(super::ReviewError::NonFinite { .. })
        ));
    }

    /// An opaque supplied digest (even an empty string or a former
    /// sentinel) binds a different context from an absent digest.
    #[test]
    fn digest_presence_is_unambiguous() {
        let key = |release_digest, policy_digest| {
            sample_violation()
                .with_evidence_context(&EvidenceContext {
                    release_digest,
                    policy_digest,
                })
                .evidence_id
        };
        for text in ["", "<unbound>"] {
            assert_ne!(key(None, None), key(Some(text.into()), None));
            assert_ne!(key(None, None), key(None, Some(text.into())));
        }
    }

    /// The public carrier can contain an all-zero span. Its presence
    /// must still break ties when ordering otherwise equal subjects.
    #[test]
    fn absent_source_sorts_before_an_empty_span() {
        let position = super::FindingSourcePosition {
            byte: 0,
            line: 0,
            column: 0,
        };
        let a = FindingSubject {
            kind: "net".into(),
            id: "A".into(),
            source: None,
        };
        let b = FindingSubject {
            source: Some(super::FindingSourceSpan {
                uri: String::new(),
                start: position.clone(),
                end: position,
            }),
            ..a.clone()
        };
        let left = sample_violation().with_subjects(vec![a.clone(), b.clone()]);
        let right = sample_violation().with_subjects(vec![b, a]);
        assert_eq!(left.evidence_id, right.evidence_id);
        assert_ne!(left.id, right.id);
    }

    /// Cross-check the integer encoder against certified real rounding
    /// throughout its scaled range, including both half-tick neighbors.
    #[test]
    fn millionth_codes_follow_certified_rounding() {
        use crate::Scalar;
        let verify = |x: f64| {
            for value in [x, -x] {
                let ticks = Scalar::try_from(value).unwrap() * Scalar::from(1_000_000);
                assert_eq!(
                    ticks.round_certified().unwrap(),
                    super::quantize(value).into(),
                    "{value:?}"
                );
            }
        };
        for x in [
            0.,
            f64::from_bits(1),
            f64::MIN_POSITIVE,
            5e-7,
            5e-7_f64.next_up(),
            1. / 128.,
        ] {
            verify(x);
        }
        for exponent in -21..33 {
            let bits = 2_f64.powi(exponent).to_bits();
            for tail in [0, 1, 1 << 51, (1 << 52) - 1] {
                verify(f64::from_bits(bits + tail));
            }
        }
        for exponent in 33..=1023 {
            let edge = 2_f64.powi(exponent);
            for sign in [1., -1.] {
                let codes = [edge.next_down(), edge, edge.next_up()]
                    .map(|x| super::quantize(sign * x).unsigned_abs());
                assert!(codes[0] < codes[1] && codes[1] < codes[2]);
            }
        }
    }

    /// Only active records enter these four artifacts. Exercise every
    /// floating field, direct serialization and a matching ID waiver.
    #[test]
    fn nonfinite_finding_stays_active_and_blocks_export() {
        use crate::baseline::{report_to_baseline, report_to_waiver_stubs};
        use crate::sarif::report_to_sarif;
        use crate::waiver::{Waiver, apply_waivers};
        for field in 0..5 {
            let mut parts = super::review_fixture().into_parts();
            let row = &mut parts.waived_violations[0];
            row.polygons.push(ViolationPolygon {
                area: 1.,
                exterior: vec![[0., 1.]],
                holes: vec![vec![[1., 0.]]],
            });
            let value = match field {
                0 => &mut row.total_area,
                1 => &mut row.locations[0][1],
                2 => &mut row.polygons.last_mut().unwrap().area,
                3 => &mut row.polygons.last_mut().unwrap().exterior[0][1],
                _ => &mut row.polygons.last_mut().unwrap().holes[0][0][0],
            };
            *value = f64::NEG_INFINITY;
            let waiver: Waiver = serde_json::from_value(serde_json::json!({"id":row.id})).unwrap();
            let report = parts.finish();
            assert!(serde_json::to_vec(&report).is_err());
            report_to_baseline(&report).unwrap();
            report_to_waiver_stubs(&report).unwrap();
            report_to_geojson(&report).unwrap();
            report_to_sarif(&report).unwrap();
            let mut parts = report.into_parts();
            let (active, waived) = apply_waivers(parts.waived_violations, &[waiver]);
            assert!(waived.is_empty());
            assert_eq!(active.len(), 1);
            parts.waived_violations = waived;
            parts.violations.extend(active);
            let report = parts.finish();
            for result in [
                report_to_baseline(&report).map(drop),
                report_to_waiver_stubs(&report).map(drop),
                report_to_geojson(&report).map(drop),
                report_to_sarif(&report).map(drop),
            ] {
                assert!(matches!(result, Err(super::ReviewError::NonFinite { .. })));
            }
        }
    }

    /// Force lost bits on both sides of a large operand, including
    /// cancellation to a subnormal. A subtraction from the smaller
    /// operand can falsely report that the addition was exact.
    #[test]
    fn area_sum_preserves_the_exact_prefix() {
        let area = |terms: &[f64]| {
            let rows: Vec<_> = terms
                .iter()
                .map(|&area| ViolationPolygon {
                    area,
                    exterior: vec![],
                    holes: vec![],
                })
                .collect();
            super::finding_area(&rows)
        };
        assert_eq!(area(&[]).to_bits(), 0);
        for scale in [-1022, -800, -52, 0, 500, 1023] {
            let large = 2_f64.powi(scale);
            let tiny = f64::from_bits(1);
            for x in [large, -large] {
                assert_eq!(area(&[tiny, x, -x]), tiny);
                assert_eq!(area(&[x, tiny, -x]), tiny);
                assert_eq!(area(&[x / 2., x / 2., -tiny, -x]), -tiny);
                assert_eq!(area(&[x / 2., -x / 2., x, tiny, -x]), tiny);
            }
        }
        assert_eq!(area(&[f64::MAX, f64::MAX]), f64::INFINITY);
        assert!(area(&[0., f64::NAN, 1.]).is_nan());
    }
}
