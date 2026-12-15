//! Read electrical test records into native millimetres in **file axes**.
//!
//! The parser recognizes 317, 327 and 367 rows. A `P UNITS CUST 0`
//! declaration selects KiCad fixed columns at 0.00254 mm per count.
//! Exported names can be shortened or renamed and measurements can
//! already be quantized. Exact parsing cannot recover the board originals.
//! When comparing a KiCad export with a board, the CLI adds the auxiliary
//! origin to X and subtracts Y from the origin's Y. Library callers must
//! register their own inputs. Fabrication comparisons assume common axes.
//!
//! Headerless loose rows give a net, optional reference and pin,
//! `X…Y…` and an optional attached or separate `D…`. A decimal point
//! makes millimetres explicit. Integers with up to four digits count
//! thousandths, longer integers count ten-thousandths. A single leading
//! slash delimits the net and `HYPERHEX_` escapes UTF-8 bytes once.
//! Fixed access columns without a unit header use the same legacy scale.
//! No global limit on bytes, arithmetic work or allocation is enforced.
//!
//! Use [`parse_ipc356_report`] to distinguish missing data from rejected
//! rows. These points describe test evidence, not filled copper or proof
//! of connectivity.

use std::collections::HashSet;
use std::path::Path;

use anyhow::{Context, Result};

use crate::Scalar;
mod records;
use records::Units;

/// Prefix reserved for hex-encoded UTF-8 in the Hypercircuit dialect.
const ESCAPE_PREFIX: &str = "HYPERHEX_";

/// Encode a nonblank review label as a single ASCII token. Reserve the
/// absence marker, escape prefix and list separator to prevent collisions.
pub(crate) fn net_token(net: &str) -> std::borrow::Cow<'_, str> {
    if net != "<blank>"
        && !net.starts_with(ESCAPE_PREFIX)
        && net.bytes().all(|b| b.is_ascii_graphic() && b != b',')
    {
        return std::borrow::Cow::Borrowed(net);
    }
    use std::fmt::Write;
    let mut encoded = String::from(ESCAPE_PREFIX);
    for byte in net.bytes() {
        write!(encoded, "{byte:02x}").expect("writing to a String cannot fail");
    }
    std::borrow::Cow::Owned(encoded)
}

/// Adapt decoded file labels to the native copper check's trimmed-label
/// contract. Escape significant whitespace and reserved tokens before
/// comparison. All-whitespace labels still count as missing evidence.
/// Ordinary files borrow their points without copying geometry.
pub(crate) fn overlap_points(points: &[Ipc356Point]) -> std::borrow::Cow<'_, [Ipc356Point]> {
    let mut result = std::borrow::Cow::Borrowed(points);
    for (i, point) in points.iter().enumerate() {
        if !point.net.trim().is_empty()
            && let std::borrow::Cow::Owned(label) = net_token(&point.net)
        {
            result.to_mut()[i].net = label;
        }
    }
    result
}

#[derive(Clone, Debug)]
/// One test site. Its optional hints describe the source record and do not certify physical access.
pub struct Ipc356Point {
    /// Decoded label. Whitespace alone and KiCad’s N/C supply no net evidence.
    pub net: String,
    /// Component field when present. A KiCad via can carry the label VIA.
    pub reference: Option<String>,
    /// Pin field when supplied, without a fixed-column separator.
    pub pin: Option<String>,
    /// Test center in millimetres, with X first and the file origin unchanged.
    pub location: [Scalar; 2],
    /// Optional D value in millimetres. Keep zero and negative loose values for diagnostics.
    pub diameter: Option<Scalar>,
    /// Last recognized side hint, independent of numeric access codes.
    pub access_side: Option<Ipc356AccessSide>,
    /// Last recognized class hint, independent of the numeric record code.
    pub feature_type: Option<Ipc356FeatureType>,
    /// Last recognized mask hint. An explicit unknown differs from absence.
    pub soldermask: Option<Ipc356Soldermask>,
}

/// Recognized IPC-D-356 test-record code.
///
/// IPC-D-356B standardizes several electrical-test record classes. HyperDRC
/// keeps the raw class as parser evidence so future checks can distinguish
/// dialect-specific record sources without changing geometry consumers.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum Ipc356RecordCode {
    /// IPC-D-356 `317` test record.
    Code317,
    /// IPC-D-356 `327` test record.
    Code327,
    /// IPC-D-356 `367` test record.
    Code367,
}

/// Per-code recognition counts include rejected rows. Only syntax errors count as malformed.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct Ipc356RecordStats {
    /// Recognized `317` records.
    pub code_317: usize,
    /// Recognized `327` records.
    pub code_327: usize,
    /// Recognized `367` records.
    pub code_367: usize,
    /// Recognized records that were malformed and emitted parser diagnostics.
    pub malformed: usize,
}

/// Report-level IPC-D-356 sidecar metadata summary.
///
/// IPC-D-356B is primarily an electrical-test netlist. Common CAD/CAM
/// exporters add sidecar tokens for probe side, feature class, and soldermask
/// exposure; this summary keeps those pragmatic DFT hints visible at the report
/// boundary.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct Ipc356MetadataStats {
    /// Records with any parsed access-side hint.
    pub access_side_records: usize,
    /// Records explicitly marked top-side accessible.
    pub top_access: usize,
    /// Records explicitly marked bottom-side accessible.
    pub bottom_access: usize,
    /// Records explicitly marked accessible from either side.
    pub both_access: usize,
    /// Records with any parsed feature-type hint.
    pub feature_type_records: usize,
    /// Records marked as through-hole features.
    pub through_hole_features: usize,
    /// Records marked as surface-mount features.
    pub smd_features: usize,
    /// Records marked as vias.
    pub via_features: usize,
    /// Records marked as tooling or fiducial features.
    pub tooling_features: usize,
    /// Records marked as connector or edge-contact features.
    pub connector_features: usize,
    /// Records marked with a known but uncategorized feature class.
    pub other_features: usize,
    /// Records with any parsed soldermask hint.
    pub soldermask_records: usize,
    /// Records marked as exposed to the probe.
    pub open_soldermask: usize,
    /// Records marked as covered by soldermask.
    pub covered_soldermask: usize,
    /// Records with an explicit but unknown soldermask-access state.
    pub unknown_soldermask: usize,
}

/// Report-level IPC-D-356 net-name summary.
///
/// IPC-D-356B records carry electrical-test net identity. HyperDRC preserves a
/// compact net-name summary so DFT and release-package checks can distinguish a
/// useful netlist from coordinate-only probe data before cross-checking against
/// KiCad, Gerber attributes, or assembly fixtures.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct Ipc356NetStats {
    /// Parsed point records with a non-empty net name.
    pub named_records: usize,
    /// Parsed point records whose net field is blank after normalization.
    pub blank_records: usize,
    /// Distinct nonblank decoded labels, preserving case and significant whitespace.
    pub unique_nets: usize,
}

/// Report-level IPC-D-356 component/pin field summary.
///
/// IPC-D-356B test records can carry reference-designator and pin evidence in
/// addition to net identity. Keeping these counts at report scope helps future
/// BOM/centroid/netlist parity checks decide whether a sidecar can support
/// component-level DFT validation.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct Ipc356ComponentStats {
    /// Parsed point records with a reference designator.
    pub reference_records: usize,
    /// Parsed point records with a pin designator.
    pub pin_records: usize,
    /// Parsed point records with both reference and pin fields.
    pub reference_pin_records: usize,
    /// Number of distinct parsed reference designators.
    pub unique_references: usize,
}

/// Report-level IPC-D-356 drill/probe diameter summary.
///
/// IPC-D-356B supports test-access diameter evidence that HyperDRC uses for
/// drill-table and fixture-access checks. These counters expose whether the
/// source file has enough diameter coverage for those checks before comparing
/// against KiCad or Excellon geometry.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct Ipc356DiameterStats {
    /// Parsed point records with any diameter field.
    pub diameter_records: usize,
    /// Parsed point records without a diameter field.
    pub missing_diameter_records: usize,
    /// Parsed point records whose diameter is zero or negative.
    pub non_positive_diameter_records: usize,
}

/// Report-level IPC-D-356 geometry summary.
///
/// IPC-D-356B records carry test-access coordinates and optional probe/drill
/// diameters. HyperDRC keeps this compact geometry envelope so coverage,
/// fixture-access, and drill-diameter checks can inspect package scale and
/// diameter range without rescanning every parsed point.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Ipc356GeometryStats {
    /// Parsed point records included in the geometry summary.
    pub point_records: usize,
    /// Minimum parsed X coordinate.
    pub min_x: Option<Scalar>,
    /// Maximum parsed X coordinate.
    pub max_x: Option<Scalar>,
    /// Minimum parsed Y coordinate.
    pub min_y: Option<Scalar>,
    /// Maximum parsed Y coordinate.
    pub max_y: Option<Scalar>,
    /// Smallest positive parsed diameter.
    pub min_positive_diameter: Option<Scalar>,
    /// Largest positive parsed diameter.
    pub max_positive_diameter: Option<Scalar>,
}

/// Report-level IPC-D-356 parser diagnostic summary.
///
/// IPC-D-356B files are often produced by CAM/test tooling that may preserve
/// usable records beside malformed or dialect-specific records. HyperDRC keeps
/// diagnostic counters at report scope so release checks can fail on parser
/// confidence without re-walking every diagnostic.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct Ipc356IssueStats {
    /// Total parser diagnostics emitted for recognized IPC-D-356 records.
    pub total_issues: usize,
    /// Malformed recognized test records that could not produce a point.
    pub malformed_test_records: usize,
}

/// Probe-side hints from common IPC-D-356 sidecar exports.
///
/// IPC-D-356B standardizes electrical-test records, but many EDA/export flows
/// add pragmatic side tokens beside the record. hyperdrc keeps those tokens as
/// readiness evidence instead of treating them as authoritative geometry.
#[derive(Copy, Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum Ipc356AccessSide {
    /// Front or primary face.
    Top,
    /// Back or secondary face.
    Bottom,
    /// Either face is marked accessible.
    Both,
}

/// Coarse test-feature class recovered from common sidecar annotations.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum Ipc356FeatureType {
    /// Through-hole or plated through-hole hint.
    ThroughHole,
    /// Surface feature, including the loose PAD alias.
    Smd,
    /// Interlayer connection hint.
    Via,
    /// Tooling or fiducial mark.
    Tooling,
    /// Connector or edge contact.
    Connector,
    /// Explicit OTHER, distinct from an unrecognized or absent token.
    Other,
}

/// Soldermask access state recovered from common testpoint annotations.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum Ipc356Soldermask {
    /// An exposed probe window is indicated.
    Open,
    /// Mask or tenting is indicated.
    Covered,
    /// The source explicitly leaves access undetermined.
    Unknown,
}

#[derive(Clone, Debug)]
/// A rejected electrical test record with enough context to locate the source line.
pub struct Ipc356Issue {
    /// One-based input line, including skipped comments and blank lines.
    pub line: usize,
    /// Reason the row could not contribute a point.
    pub kind: Ipc356IssueKind,
    /// Original record with leading and trailing whitespace removed.
    pub detail: String,
}

#[derive(Clone, Debug)]
/// Distinguish malformed fields from an unsupported scale or an undecided order.
pub enum Ipc356IssueKind {
    /// Invalid structure, coordinate or supplied diameter.
    MalformedTestRecord,
    /// A declared unit convention is unsupported or conflicts with another.
    UnsupportedUnits,
    /// STRICT could not order a parsed value for the measurement envelope.
    UnresolvedMeasurement,
}

#[derive(Clone, Debug)]
/// Parsed rows, rejected lines and summaries for one source. Only record-code counts include rejected rows alongside accepted rows.
pub struct Ipc356Report {
    /// Display spelling of the supplied path, potentially lossy for non-UTF-8 paths.
    pub source: String,
    /// Accepted rows in source order, including repeated centers and names.
    pub points: Vec<Ipc356Point>,
    /// One diagnostic per rejected recognized row in source order.
    pub issues: Vec<Ipc356Issue>,
    /// Counts of recognized IPC-D-356 test-record classes.
    pub record_stats: Ipc356RecordStats,
    /// Counts of parsed access-side, feature-type, and soldermask sidecar hints.
    pub metadata_stats: Ipc356MetadataStats,
    /// Counts of parsed net-name coverage.
    pub net_stats: Ipc356NetStats,
    /// Counts of parsed reference-designator and pin coverage.
    pub component_stats: Ipc356ComponentStats,
    /// Counts of parsed diameter-field coverage.
    pub diameter_stats: Ipc356DiameterStats,
    /// Parsed coordinate and positive-diameter envelope.
    pub geometry_stats: Ipc356GeometryStats,
    /// Total refusals and the subset with malformed fields.
    pub issue_stats: Ipc356IssueStats,
}

impl Ipc356Issue {
    /// Describe the reason and line number without copying the source text.
    pub fn message(&self) -> String {
        match self.kind {
            Ipc356IssueKind::MalformedTestRecord => format!(
                "line {}: recognized IPC-D-356 test record could not be parsed",
                self.line
            ),
            Ipc356IssueKind::UnsupportedUnits => format!(
                "line {}: unsupported or conflicting IPC-D-356 units",
                self.line
            ),
            Ipc356IssueKind::UnresolvedMeasurement => format!(
                "line {}: IPC-D-356 measurement order unresolved under STRICT",
                self.line
            ),
        }
    }
}

impl Ipc356RecordStats {
    /// Count a recognized prefix even if its fields later fail validation.
    fn count(&mut self, code: Ipc356RecordCode) {
        match code {
            Ipc356RecordCode::Code317 => self.code_317 += 1,
            Ipc356RecordCode::Code327 => self.code_327 += 1,
            Ipc356RecordCode::Code367 => self.code_367 += 1,
        }
    }
}

impl Ipc356MetadataStats {
    /// Count each supplied category once using its last recognized hint.
    fn count_point(&mut self, point: &Ipc356Point) {
        match point.access_side {
            Some(Ipc356AccessSide::Top) => {
                self.access_side_records += 1;
                self.top_access += 1;
            }
            Some(Ipc356AccessSide::Bottom) => {
                self.access_side_records += 1;
                self.bottom_access += 1;
            }
            Some(Ipc356AccessSide::Both) => {
                self.access_side_records += 1;
                self.both_access += 1;
            }
            None => {}
        }

        match point.feature_type {
            Some(Ipc356FeatureType::ThroughHole) => {
                self.feature_type_records += 1;
                self.through_hole_features += 1;
            }
            Some(Ipc356FeatureType::Smd) => {
                self.feature_type_records += 1;
                self.smd_features += 1;
            }
            Some(Ipc356FeatureType::Via) => {
                self.feature_type_records += 1;
                self.via_features += 1;
            }
            Some(Ipc356FeatureType::Tooling) => {
                self.feature_type_records += 1;
                self.tooling_features += 1;
            }
            Some(Ipc356FeatureType::Connector) => {
                self.feature_type_records += 1;
                self.connector_features += 1;
            }
            Some(Ipc356FeatureType::Other) => {
                self.feature_type_records += 1;
                self.other_features += 1;
            }
            None => {}
        }

        match point.soldermask {
            Some(Ipc356Soldermask::Open) => {
                self.soldermask_records += 1;
                self.open_soldermask += 1;
            }
            Some(Ipc356Soldermask::Covered) => {
                self.soldermask_records += 1;
                self.covered_soldermask += 1;
            }
            Some(Ipc356Soldermask::Unknown) => {
                self.soldermask_records += 1;
                self.unknown_soldermask += 1;
            }
            None => {}
        }
    }
}

impl Ipc356ComponentStats {
    /// Count nonblank identifiers independently and as a pair.
    fn count_point(&mut self, point: &Ipc356Point) {
        let has_reference = point
            .reference
            .as_deref()
            .is_some_and(|value| !value.trim().is_empty());
        let has_pin = point
            .pin
            .as_deref()
            .is_some_and(|value| !value.trim().is_empty());
        if has_reference {
            self.reference_records += 1;
        }
        if has_pin {
            self.pin_records += 1;
        }
        if has_reference && has_pin {
            self.reference_pin_records += 1;
        }
    }
}

impl Ipc356DiameterStats {
    /// Count present fields independently of eligibility for the positive range.
    fn count_point(&mut self, point: &Ipc356Point, positive: bool) {
        if point.diameter.is_some() {
            self.diameter_records += 1;
            self.non_positive_diameter_records += usize::from(!positive);
        } else {
            self.missing_diameter_records += 1;
        }
    }
}

impl Ipc356GeometryStats {
    /// Extend both endpoints of a previously certified range. With no
    /// previous endpoint, the observation itself supplies the bound.
    fn extend(
        min: &Option<Scalar>,
        max: &Option<Scalar>,
        value: &Scalar,
    ) -> Option<(Scalar, Scalar)> {
        let low = match min {
            None => value,
            Some(old) => hyperlimit::real_min(old, value, crate::PREDICATE_POLICY).value()?,
        };
        let high = match max {
            None => value,
            Some(old) => hyperlimit::real_max(old, value, crate::PREDICATE_POLICY).value()?,
        };
        Some((low.clone(), high.clone()))
    }

    /// Stage extrema before changing any field. Return whether the
    /// diameter is positive, or refuse the entire row on unknown order.
    fn count_point(&mut self, point: &Ipc356Point) -> Option<bool> {
        let (x0, x1) = Self::extend(&self.min_x, &self.max_x, &point.location[0])?;
        let (y0, y1) = Self::extend(&self.min_y, &self.max_y, &point.location[1])?;
        let mut positive = false;
        if let Some(value) = &point.diameter
            && crate::scalar::compare(value, &Scalar::zero())?.is_gt()
        {
            let (lo, hi) = Self::extend(
                &self.min_positive_diameter,
                &self.max_positive_diameter,
                value,
            )?;
            self.min_positive_diameter = Some(lo);
            self.max_positive_diameter = Some(hi);
            positive = true;
        }
        self.min_x = Some(x0);
        self.max_x = Some(x1);
        self.min_y = Some(y0);
        self.max_y = Some(y1);
        self.point_records += 1;
        Some(positive)
    }
}

impl Ipc356IssueStats {
    /// Include all refusals in the total and only syntax errors in the malformed count.
    fn count(&mut self, kind: &Ipc356IssueKind) {
        self.total_issues += 1;
        match kind {
            Ipc356IssueKind::MalformedTestRecord => self.malformed_test_records += 1,
            Ipc356IssueKind::UnsupportedUnits | Ipc356IssueKind::UnresolvedMeasurement => {}
        }
    }
}

/// Read a UTF-8 file and retain diagnostics from [`parse_ipc356_report`].
/// Read and encoding errors include the path and return no report.
pub fn load_ipc356_report(path: &Path) -> Result<Ipc356Report> {
    Ok(load_input(path)?.0)
}

/// Load once for the CLI, retaining whether the coordinates need
/// conversion from the electrical test frame to KiCad board axes.
pub(crate) fn load_input(path: &Path) -> Result<(Ipc356Report, bool)> {
    let text = std::fs::read_to_string(path)
        .with_context(|| format!("failed to read {}", path.display()))?;
    let units = Units::read(&text);
    Ok((parse_report(&text, path, units), units == Units::Decimils))
}

/// Read a UTF-8 file and discard row diagnostics. Only file read or
/// encoding errors fail the call. Use [`load_ipc356_report`] for validation.
pub fn load_ipc356(path: &Path) -> Result<Vec<Ipc356Point>> {
    Ok(load_ipc356_report(path)?.points)
}

/// Collect accepted points in file order, dropping all diagnostics.
/// An empty vector can mean that every recognized record failed.
pub fn parse_ipc356(input: &str) -> Vec<Ipc356Point> {
    parse_ipc356_report(input, Path::new("<inline-ipc356>")).points
}

/// Parse records in file axes and use `source` only for attribution.
///
/// Count each recognized prefix before validation. Ignore other record
/// classes. Unsupported or conflicting units reject every recognized row,
/// including those preceding the declaration. A malformed measurement or
/// undecided STRICT bound rejects only that row. Successful rows extend
/// all applicable summaries together. No original row number is retained
/// on successful points.
pub fn parse_ipc356_report(input: &str, source: &Path) -> Ipc356Report {
    parse_report(input, source, Units::read(input))
}

/// Count recognized rows before parsing. Publish each point and its
/// summary contributions together or keep one line-specific issue.
fn parse_report(input: &str, source: &Path, units: Units) -> Ipc356Report {
    let mut points = Vec::new();
    let mut issues = Vec::new();
    let mut record_stats = Ipc356RecordStats::default();
    let mut metadata_stats = Ipc356MetadataStats::default();
    let mut component_stats = Ipc356ComponentStats::default();
    let mut diameter_stats = Ipc356DiameterStats::default();
    let mut geometry_stats = Ipc356GeometryStats::default();
    let mut issue_stats = Ipc356IssueStats::default();
    let mut unique_nets = HashSet::<String>::new();
    let mut unique_references = HashSet::<String>::new();
    let mut blank_net_records = 0usize;
    for (index, raw_line) in input.lines().enumerate() {
        let line = raw_line.trim();
        if line.is_empty()
            || line.starts_with('C')
            || line.starts_with('P')
            || line.starts_with('9')
        {
            continue;
        }
        let Some(record_code) = records::code(line) else {
            continue;
        };
        record_stats.count(record_code);
        let parsed = units.point(line).and_then(|point| {
            let positive = geometry_stats
                .count_point(&point)
                .ok_or(Ipc356IssueKind::UnresolvedMeasurement)?;
            Ok((point, positive))
        });
        match parsed {
            Ok((point, positive)) => {
                metadata_stats.count_point(&point);
                component_stats.count_point(&point);
                diameter_stats.count_point(&point, positive);
                if point.net.trim().is_empty() {
                    blank_net_records += 1;
                } else {
                    unique_nets.insert(point.net.clone());
                }
                if let Some(reference) = point.reference.as_deref() {
                    let reference = reference.trim();
                    if !reference.is_empty() {
                        unique_references.insert(reference.to_string());
                    }
                }
                points.push(point);
            }
            Err(kind) => {
                if matches!(kind, Ipc356IssueKind::MalformedTestRecord) {
                    record_stats.malformed += 1;
                }
                issue_stats.count(&kind);
                issues.push(Ipc356Issue {
                    line: index + 1,
                    kind,
                    detail: line.to_string(),
                });
            }
        }
    }
    let net_stats = Ipc356NetStats {
        named_records: points.len().saturating_sub(blank_net_records),
        blank_records: blank_net_records,
        unique_nets: unique_nets.len(),
    };
    component_stats.unique_references = unique_references.len();

    log::trace!(
        "ipc356 parse: points={} issues={} issue_stats_total={} malformed_test_record_issues={} code_317={} code_327={} code_367={} malformed={} named_net_records={} blank_net_records={} unique_nets={} reference_records={} pin_records={} reference_pin_records={} unique_references={} diameter_records={} missing_diameter_records={} non_positive_diameter_records={} geometry_points={} min_x={:?} max_x={:?} min_y={:?} max_y={:?} min_positive_diameter={:?} max_positive_diameter={:?} access_side_records={} feature_type_records={} soldermask_records={} top_access={} bottom_access={} both_access={} open_soldermask={} covered_soldermask={} unknown_soldermask={}",
        points.len(),
        issues.len(),
        issue_stats.total_issues,
        issue_stats.malformed_test_records,
        record_stats.code_317,
        record_stats.code_327,
        record_stats.code_367,
        record_stats.malformed,
        net_stats.named_records,
        net_stats.blank_records,
        net_stats.unique_nets,
        component_stats.reference_records,
        component_stats.pin_records,
        component_stats.reference_pin_records,
        component_stats.unique_references,
        diameter_stats.diameter_records,
        diameter_stats.missing_diameter_records,
        diameter_stats.non_positive_diameter_records,
        geometry_stats.point_records,
        geometry_stats.min_x,
        geometry_stats.max_x,
        geometry_stats.min_y,
        geometry_stats.max_y,
        geometry_stats.min_positive_diameter,
        geometry_stats.max_positive_diameter,
        metadata_stats.access_side_records,
        metadata_stats.feature_type_records,
        metadata_stats.soldermask_records,
        metadata_stats.top_access,
        metadata_stats.bottom_access,
        metadata_stats.both_access,
        metadata_stats.open_soldermask,
        metadata_stats.covered_soldermask,
        metadata_stats.unknown_soldermask
    );

    Ipc356Report {
        source: source.display().to_string(),
        points,
        issues,
        record_stats,
        metadata_stats,
        net_stats,
        component_stats,
        diameter_stats,
        geometry_stats,
        issue_stats,
    }
}

/// Exercise loose fields, report accounting and generated input.
#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::{
        Ipc356AccessSide, Ipc356FeatureType, Ipc356IssueKind, Ipc356Soldermask, parse_ipc356,
        parse_ipc356_report,
    };

    /// Read a loose component, pin, implied coordinates and attached diameter.
    #[test]
    fn parses_loose_ipc356_test_record() {
        let points = parse_ipc356("327 /GND U1 1 X010000Y020000D000600\n");

        assert_eq!(points.len(), 1);
        assert_eq!(points[0].net, "GND");
        assert_eq!(
            points[0].location,
            [crate::scalar::scalar("1.0"), crate::scalar::scalar("2.0")]
        );
        assert_eq!(points[0].diameter, Some(crate::scalar::scalar("0.06")));
    }

    /// Restore the leading slash carried in an escaped Hypercircuit label.
    #[test]
    fn decodes_lossless_hypercircuit_net_tokens() {
        let points = parse_ipc356("327 /HYPERHEX_2f5854414c31 U1 1 X010000Y020000D000600\n");
        assert_eq!(points.len(), 1);
        assert_eq!(points[0].net, "/XTAL1");
    }

    /// Keep side, class and mask as independent annotations.
    #[test]
    fn parses_optional_access_feature_and_soldermask_metadata() {
        let points = parse_ipc356(
            "327 /USB_D+ J1 2 X010000Y020000D000600 ACCESS=TOP FEATURE=SMD MASK=OPEN\n",
        );

        assert_eq!(points.len(), 1);
        assert_eq!(points[0].access_side, Some(Ipc356AccessSide::Top));
        assert_eq!(points[0].feature_type, Some(Ipc356FeatureType::Smd));
        assert_eq!(points[0].soldermask, Some(Ipc356Soldermask::Open));
    }

    /// Skip comments, parameters and unrecognized record classes.
    #[test]
    fn ignores_comments_and_unknown_records() {
        let points = parse_ipc356(
            r#"
            C comment
            P parameter
            999 /GND X010000Y020000
            327 missing-coordinates
            "#,
        );

        assert!(points.is_empty());
    }

    /// Locate an unusable recognized record after skipped lines.
    #[test]
    fn reports_malformed_recognized_records() {
        let report = parse_ipc356_report(
            r#"
            C comment
            999 /GND X010000Y020000
            327 missing-coordinates
            "#,
            std::path::Path::new("board.ipc"),
        );

        assert!(report.points.is_empty());
        assert_eq!(report.issues.len(), 1);
        assert!(matches!(
            report.issues[0].kind,
            Ipc356IssueKind::MalformedTestRecord
        ));
        assert!(report.issues[0].message().contains("line 4"));
    }

    /// Count both malformed rows without losing a valid neighbor.
    #[test]
    fn records_parser_issue_summary_counts() {
        let report = parse_ipc356_report(
            "\
317 /GND U1 1 X010000Y020000D000600
327 missing-coordinates
367 malformed
999 ignored-unknown-record
",
            std::path::Path::new("board.ipc"),
        );

        assert_eq!(report.points.len(), 1);
        assert_eq!(report.issues.len(), 2);
        assert_eq!(report.issue_stats.total_issues, 2);
        assert_eq!(report.issue_stats.malformed_test_records, 2);
        assert_eq!(report.record_stats.malformed, 2);
    }

    /// Count each recognized code even if its row is incomplete.
    #[test]
    fn records_recognized_test_record_code_counts() {
        let report = parse_ipc356_report(
            "317 /GND U1 1 X010000Y020000D000600\n327 /VCC U2 2 X030000Y040000D000700\n367 missing-coordinates\n999 /IGNORED X010000Y020000\n",
            std::path::Path::new("board.ipc"),
        );

        assert_eq!(report.points.len(), 2);
        assert_eq!(report.record_stats.code_317, 1);
        assert_eq!(report.record_stats.code_327, 1);
        assert_eq!(report.record_stats.code_367, 1);
        assert_eq!(report.record_stats.malformed, 1);
    }

    /// Partition the side, feature and mask counters by their resolved hints.
    #[test]
    fn records_metadata_summary_counts() {
        let report = parse_ipc356_report(
            "\
317 /GND U1 1 X010000Y020000D000600 ACCESS=TOP FEATURE=SMD MASK=OPEN
327 /VCC U2 2 X030000Y040000D000700 ACCESS=BOTTOM FEATURE=VIA MASK=COVERED
327 /PGND TP1 1 X050000Y060000D000800 ACCESS=BOTH FEATURE=TH MASK=UNKNOWN
327 /FID FID1 1 X070000Y080000D000900 FEATURE=TOOLING
327 /EDGE J1 1 X090000Y100000D001000 FEATURE=CONNECTOR MASK=OPEN
327 /MISC U3 3 X110000Y120000D000500 FEATURE=OTHER
327 /NO_META U4 4 X130000Y140000D000500
",
            std::path::Path::new("board.ipc"),
        );

        assert_eq!(report.points.len(), 7);
        assert_eq!(report.metadata_stats.access_side_records, 3);
        assert_eq!(report.metadata_stats.top_access, 1);
        assert_eq!(report.metadata_stats.bottom_access, 1);
        assert_eq!(report.metadata_stats.both_access, 1);
        assert_eq!(report.metadata_stats.feature_type_records, 6);
        assert_eq!(report.metadata_stats.through_hole_features, 1);
        assert_eq!(report.metadata_stats.smd_features, 1);
        assert_eq!(report.metadata_stats.via_features, 1);
        assert_eq!(report.metadata_stats.tooling_features, 1);
        assert_eq!(report.metadata_stats.connector_features, 1);
        assert_eq!(report.metadata_stats.other_features, 1);
        assert_eq!(report.metadata_stats.soldermask_records, 4);
        assert_eq!(report.metadata_stats.open_soldermask, 2);
        assert_eq!(report.metadata_stats.covered_soldermask, 1);
        assert_eq!(report.metadata_stats.unknown_soldermask, 1);
    }

    /// Count repeated names once and a slash without a label as blank.
    #[test]
    fn records_net_name_summary_counts() {
        let report = parse_ipc356_report(
            "\
327 /GND U1 1 X010000Y020000D000600
327 /GND U2 2 X030000Y040000D000600
327 /VCC U3 3 X050000Y060000D000600
327 / U4 4 X070000Y080000D000600
",
            std::path::Path::new("board.ipc"),
        );

        assert_eq!(report.points.len(), 4);
        assert_eq!(report.net_stats.named_records, 3);
        assert_eq!(report.net_stats.blank_records, 1);
        assert_eq!(report.net_stats.unique_nets, 2);
    }

    /// Require a real pin token and distinguish a zero diameter from an absent one.
    #[test]
    fn records_component_pin_and_diameter_summary_counts() {
        let report = parse_ipc356_report(
            "\
327 /GND U1 1 X010000Y020000D000600
327 /VCC U1 2 X030000Y040000D000000
327 /SIG U2  X050000Y060000D000700
327 /NO_DIAM U3 3 X070000Y080000
",
            std::path::Path::new("board.ipc"),
        );

        assert_eq!(report.points.len(), 4);
        assert_eq!(report.component_stats.reference_records, 4);
        assert_eq!(report.points[2].reference.as_deref(), Some("U2"));
        assert_eq!(report.points[2].pin, None);
        assert_eq!(
            report.points[2].location,
            [crate::Scalar::from(5), crate::Scalar::from(6)]
        );
        assert_eq!(report.component_stats.pin_records, 3);
        assert_eq!(report.component_stats.reference_pin_records, 3);
        let complete = parse_ipc356_report(
            "327 /GND U1 1 X010000Y020000D000600\n327 /VCC U1 2 X030000Y040000D000000\n327 /SIG U2 3 X050000Y060000D000700\n327 /NO_DIAM U3 3 X070000Y080000\n",
            std::path::Path::new("complete.ipc"),
        );
        assert_eq!(complete.points[2].pin.as_deref(), Some("3"));
        assert_eq!(complete.component_stats.pin_records, 4);
        assert_eq!(complete.component_stats.reference_pin_records, 4);
        assert_eq!(report.component_stats.unique_references, 3);
        assert_eq!(report.diameter_stats.diameter_records, 3);
        assert_eq!(report.diameter_stats.missing_diameter_records, 1);
        assert_eq!(report.diameter_stats.non_positive_diameter_records, 1);
    }

    /// Bound all centers and only positive diameters, independent of input order.
    #[test]
    fn records_geometry_summary_bounds_and_positive_diameter_range() {
        let report = parse_ipc356_report(
            "\
327 /GND U1 1 X010000Y020000D000600
327 /VCC U2 2 X030000Y010000D000000
327 /SIG U3 3 X005000Y040000D000900
327 /NO_DIAM U4 4 X070000Y080000
",
            std::path::Path::new("board.ipc"),
        );

        assert_eq!(report.geometry_stats.point_records, 4);
        assert_eq!(
            report.geometry_stats.min_x,
            Some(crate::scalar::scalar("0.5"))
        );
        assert_eq!(
            report.geometry_stats.max_x,
            Some(crate::scalar::scalar("7.0"))
        );
        assert_eq!(
            report.geometry_stats.min_y,
            Some(crate::scalar::scalar("1.0"))
        );
        assert_eq!(
            report.geometry_stats.max_y,
            Some(crate::scalar::scalar("8.0"))
        );
        assert_eq!(
            report.geometry_stats.min_positive_diameter,
            Some(crate::scalar::scalar("0.06"))
        );
        assert_eq!(
            report.geometry_stats.max_positive_diameter,
            Some(crate::scalar::scalar("0.09"))
        );
    }

    /// Accept a compact code and net with a separate coordinate pair.
    #[test]
    fn parses_fixed_record_without_panicking() {
        let points = parse_ipc356("327/GND          X010000Y020000D000600\n");

        assert_eq!(points.len(), 1);
        assert!(!points[0].net.is_empty());
        assert!(points[0].location[0].is_finite());
        assert!(points[0].location[1].is_finite());
    }

    proptest! {
        /// Scan arbitrary non-control Unicode text without panicking.
        #[test]
        fn arbitrary_ipc356_text_never_panics(input in "\\PC*") {
            let _ = parse_ipc356(&input);
        }

        /// Verify net identity and exact ten-thousandth scaling on generated six-digit fields.
        #[test]
        fn generated_loose_records_have_finite_coordinates(
            net in "[A-Z0-9_.+-]{1,24}",
            x in 0u32..999_999,
            y in 0u32..999_999,
            diameter in 0u32..999_999,
        ) {
            let text = format!("327 /{net} U1 1 X{x:06}Y{y:06}D{diameter:06}\n");
            let points = parse_ipc356(&text);
            prop_assert_eq!(points.len(), 1);
            prop_assert_eq!(points[0].net.as_str(), net.as_str());
            prop_assert!(points[0].location[0].is_finite());
            prop_assert!(points[0].location[1].is_finite());
            let exact = |value: u32| (crate::Scalar::from(value) / crate::Scalar::from(10_000)).unwrap();
            prop_assert_eq!(&points[0].location,&[exact(x),exact(y)]);
            prop_assert_eq!(&points[0].diameter,&Some(exact(diameter)));
        }
    }
}

/// Test native coordinate, field and label fidelity across the accepted dialects.
#[cfg(test)]
mod regressions;
