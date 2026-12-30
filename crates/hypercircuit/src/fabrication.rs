//! Emit manufacturing files and replay their inventories.
//!
//! The input must pair a layout with its unchanged materialization. The
//! exporter checks layer identities, source counts and blockers. It trusts
//! the supplied unions, anchors and placements. Keep the report for its
//! predicate policy, certainty and original exact geometry.
//!
//! Copper and process images go through [`csgrs::io::gerber::export_gerber`].
//! That exporter requests a 0.001 mm linearization, requires native profile
//! ownership and rounds binary64 samples to millionths of a millimetre,
//! ties to even. Each contour must retain a nonzero signed area of the
//! same sign. A failure identifies the layer and retains the writer error.
//! Hypercircuit writes profile, component,
//! drill and test-point coordinates directly, rounding to six decimal places
//! with ties to even. On the profile grid, reject collapsed line and cubic
//! chords and arcs with zero or unequal endpoint radii. Require the
//! encoded start, end and relative center to preserve the full, major,
//! half or minor turn of the source. These are local checks. The radius
//! and angle can change and new intersections can occur. Copper and
//! profile samples can differ before rounding. Gerber Job
//! dimensions round independently to positive finite binary64 millimetres
//! with ties to even. The total uses the exact sum. Only curved exteriors
//! omit Size. CAM replay checks whether these projections can agree.
//!
//! Digest replay checks consistency with a supplied inventory. A clean CAM
//! audit adds parser and cross-file checks. Neither authenticates the sender,
//! recovers source geometry or clears production omissions.

mod job;

#[cfg(all(feature = "drc", feature = "interchange"))]
pub(crate) use job::verify_job_dimensions;

#[cfg(feature = "drc")]
use crate::predicate::RealPredicateExt as _;

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter, Write};
#[cfg(feature = "drc")]
use std::path::Path;

use csgrs::curve;
use hypercurve::CurveRegion2;
use hyperreal::Real;
use sha2::{Digest, Sha256};

use crate::{
    BoardSide, DrillShape, MaterializationProjection, MaterializedCopperIdentity, PcbLayout,
    PcbMaterializationReport, Plating, ProcessLayerRole, ProcessMaterializationOmission,
    ProductionTextEvidence, StackupLayerKind,
};

/// Manufacturing-file family emitted by [`FabricationPackage`].
#[derive(Clone, Copy, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum FabricationFileKind {
    /// RS-274X image with X2 file attributes.
    GerberX2,
    /// Gerber component layer carrying X3 assembly attributes.
    GerberX3,
    /// Ucamco Gerber Job File JSON sidecar.
    GerberJob,
    /// Excellon drill program.
    Excellon,
    /// IPC-D-356 bare-board electrical-test netlist.
    Ipc356,
    /// Deterministic JSON inventory and integrity evidence for the other files.
    Manifest,
}

/// One deterministic manufacturing file.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FabricationFile {
    /// Suggested archive filename.
    pub name: String,
    /// File format family.
    pub kind: FabricationFileKind,
    /// Complete file bytes.
    pub bytes: Vec<u8>,
}

/// Stable schema name written into every fabrication manifest.
pub const FABRICATION_MANIFEST_SCHEMA: &str = "hypercircuit.fabrication-manifest";
/// Current fabrication-manifest schema version.
pub const FABRICATION_MANIFEST_VERSION: u32 = 10;
/// Ucamco layer-format revision implemented by emitted attributed Gerber.
pub const GERBER_LAYER_FORMAT_REVISION: &str = "2026.05";
/// Ucamco Gerber Job Format specification revision implemented by the sidecar.
pub const GERBER_JOB_FORMAT_REVISION: &str = "2020.08";
/// Ucamco public Gerber Job JSON Schema revision targeted by the sidecar.
pub const GERBER_JOB_SCHEMA_REVISION: &str = "2023.06";

/// Unit in which retained board geometry was authored before millimetre CAM output.
#[derive(Clone, Copy, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum FabricationLengthUnit {
    /// Millimetres.
    Millimeter,
    /// Thousandths of an inch.
    Mil,
    /// Inches.
    Inch,
}

impl FabricationLengthUnit {
    /// Scale one authored unit to millimetres for exact geometry and access conversion.
    pub(crate) fn millimeter_factor(self) -> Real {
        match self {
            Self::Millimeter => Real::one(),
            Self::Mil => {
                (Real::from(127) / Real::from(5000)).expect("5000 is a nonzero exact denominator")
            }
            Self::Inch => crate::LengthUnit::Inch.millimeter_factor(),
        }
    }
}

/// Explicit policy for lowering exact board-contour curves into CAM primitives.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum FabricationContourProjectionPolicy {
    /// Reject cubic contours rather than introducing an implicit approximation.
    #[default]
    RejectCubicBezier,
    /// Round to nearest binary64 with even ties and subdivide there.
    /// Each leaf must have both interior controls within the requested
    /// distance of its closed chord. Input and midpoint rounding and the
    /// final six-place CAM conversion are outside that local test.
    CubicBezierPolyline {
        /// Finite positive flatness target in source units, before CAM rounding.
        chord_error: f64,
    },
}

/// Physical-unit and explicit geometry-projection policy for CAM generation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FabricationExportOptions {
    /// Unit used by retained layout coordinates and dimensions.
    pub source_length_unit: FabricationLengthUnit,
    /// Caller-selected board-contour projection boundary.
    pub contour_projection: FabricationContourProjectionPolicy,
}

impl FabricationExportOptions {
    /// Explicit millimetre-authored design policy.
    pub const fn millimeters() -> Self {
        Self {
            source_length_unit: FabricationLengthUnit::Millimeter,
            contour_projection: FabricationContourProjectionPolicy::RejectCubicBezier,
        }
    }

    /// Request cubic subdivision in source units. The projector checks the
    /// target only when it encounters a cubic. Subdivision can stall and
    /// the CAM grid can collapse a chord even if the cubic endpoints differ.
    pub fn with_cubic_contour_chord_error(mut self, chord_error: f64) -> Self {
        self.contour_projection =
            FabricationContourProjectionPolicy::CubicBezierPolyline { chord_error };
        self
    }
}

impl Default for FabricationExportOptions {
    /// Assume millimetres and require explicit approval for cubic subdivision.
    fn default() -> Self {
        Self::millimeters()
    }
}

/// Integrity record for one non-manifest fabrication file.
#[derive(Clone, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
pub struct FabricationManifestFile {
    /// Archive-relative deterministic filename.
    pub name: String,
    /// Manufacturing format/role.
    pub kind: FabricationFileKind,
    /// Exact byte length of the emitted artifact.
    pub byte_len: u64,
    /// Lowercase SHA-256 of the complete artifact bytes.
    pub sha256: String,
}

/// Electrical-test feature class retained in the fabrication manifest.
#[derive(Clone, Copy, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum FabricationTestPointKind {
    /// Component land-pattern pad.
    Pad,
    /// Plated or non-plated via land.
    Via,
}

/// Expected IPC-D-356 record derived from a typed semantic copper owner.
#[derive(Clone, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
pub struct FabricationTestPoint {
    /// Stable hypercircuit source identity.
    pub source: String,
    /// Logical net identity.
    pub net: String,
    /// Component or synthetic via reference field.
    pub reference: String,
    /// Logical pin or via identity.
    pub pin: String,
    /// Projected millimetre X coordinate encoded in the sidecar.
    pub x_mm: String,
    /// Projected millimetre Y coordinate encoded in the sidecar.
    pub y_mm: String,
    /// Electrical-test feature class.
    pub kind: FabricationTestPointKind,
}

/// Versioned deterministic inventory for one emitted board package.
///
/// Direct construction and Serde decoding permit arbitrary schema fields.
/// Use [`Self::from_json`] for checked input and [`Self::verify_files`] to
/// recheck the header and compare supplied payloads after public edits.
#[derive(Clone, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
pub struct FabricationManifest {
    /// Stable schema identity.
    pub schema: String,
    /// Schema revision.
    pub version: u32,
    /// Stable board identity used for output filenames.
    pub board: String,
    /// Generator crate and version.
    pub generated_by: String,
    /// Ucamco Gerber Layer Format revision targeted by emitted files.
    pub gerber_layer_format_revision: String,
    /// Ucamco Gerber Job Format specification revision targeted by the sidecar.
    pub gerber_job_format_revision: String,
    /// Ucamco public Gerber Job JSON Schema revision targeted by the sidecar.
    pub gerber_job_schema_revision: String,
    /// Unit declared for retained source geometry.
    pub source_length_unit: FabricationLengthUnit,
    /// CAM output unit; currently always millimetres.
    pub output_length_unit: FabricationLengthUnit,
    /// Non-manifest files in package order.
    pub files: Vec<FabricationManifestFile>,
    /// Source-addressable copper features represented in the package.
    pub represented_copper_features: usize,
    /// Source-addressable mask, paste, and legend features represented.
    pub represented_process_features: usize,
    /// Drill hits represented in the package.
    pub represented_drills: usize,
    /// Connected pad/via test points represented by IPC-D-356.
    pub represented_test_points: usize,
    /// Expected source-addressable IPC-D-356 connectivity records.
    pub test_points: Vec<FabricationTestPoint>,
    /// Pad sources omitted because they carry no logical net or pin.
    pub connectivity_omissions: Vec<String>,
    /// Known production details that still require review.
    pub production_omissions: Vec<ProcessMaterializationOmission>,
    /// Exact font-byte identity used for production text, when selected.
    pub production_text: Option<ProductionTextEvidence>,
    /// Audited finite geometry projections used before CAM serialization.
    pub geometry_projections: Vec<MaterializationProjection>,
    /// Audited copper-zone fill, clearance, connection, and keepout realizations.
    pub zone_realizations: Vec<crate::ZoneMaterializationEvidence>,
    /// Deterministic generated stitching-via realization evidence.
    pub stitching_realizations: Vec<crate::ZoneStitchingEvidence>,
}

/// Failure while decoding or checking the family and revision of a fabrication manifest.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum FabricationManifestError {
    /// JSON syntax or data shape is invalid.
    Json(
        /// Decoder diagnostic including any available location.
        String,
    ),
    /// The document belongs to another manifest family.
    UnsupportedSchema(
        /// Unrecognized schema string from the document.
        String,
    ),
    /// The manifest revision is newer or otherwise unsupported.
    UnsupportedVersion(
        /// Revision that differs from the current manifest version.
        u32,
    ),
}

impl Display for FabricationManifestError {
    /// Report the decoder message or unsupported schema identifier.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Json(error) => {
                write!(formatter, "invalid fabrication manifest JSON: {error}")
            }
            Self::UnsupportedSchema(schema) => {
                write!(
                    formatter,
                    "unsupported fabrication manifest schema: {schema}"
                )
            }
            Self::UnsupportedVersion(version) => {
                write!(
                    formatter,
                    "unsupported fabrication manifest version: {version}"
                )
            }
        }
    }
}

impl std::error::Error for FabricationManifestError {}

impl FabricationManifest {
    /// Decode one current manifest. A malformed or incomplete payload
    /// fails during deserialization, before checking its family and version.
    /// Require explicit Gerber revisions, test-point records and omissions.
    /// File contents, revision strings and totals still need separate checks.
    pub fn from_json(bytes: &[u8]) -> Result<Self, FabricationManifestError> {
        let manifest = serde_json::from_slice::<Self>(bytes)
            .map_err(|error| FabricationManifestError::Json(error.to_string()))?;
        manifest.check_header()?;
        Ok(manifest)
    }

    /// Check the family before interpreting its revision. A matching digest
    /// or a previously valid decode cannot authorize edited public fields.
    fn check_header(&self) -> Result<(), FabricationManifestError> {
        if self.schema != FABRICATION_MANIFEST_SCHEMA {
            return Err(FabricationManifestError::UnsupportedSchema(
                self.schema.clone(),
            ));
        }
        if self.version != FABRICATION_MANIFEST_VERSION {
            return Err(FabricationManifestError::UnsupportedVersion(self.version));
        }
        Ok(())
    }

    /// Compare the canonical output, including its final line feed, with
    /// one packaged copy. Retain any encoding error separately from unequal bytes.
    fn check_bytes(&self, bytes: &[u8]) -> Result<(), FabricationIntegrityIssue> {
        let expected = serialize_manifest(self)
            .map_err(|error| FabricationIntegrityIssue::ManifestEncoding(error.to_string()))?;
        if expected != bytes {
            return Err(FabricationIntegrityIssue::ManifestBytesMismatch);
        }
        Ok(())
    }

    /// Check this inventory's family and revision, then compare payloads by
    /// unique case-sensitive name, kind, length and SHA-256. Preserve payload
    /// discrepancies even when the retained header is unsupported.
    /// Accept an optional manifest file without checking its contents here.
    /// Use [`FabricationPackage::verify_integrity`] for canonical JSON and
    /// retained summary checks. Paths are compared as strings.
    pub fn verify_files(&self, files: &[FabricationFile]) -> Vec<FabricationIntegrityIssue> {
        let mut issues = Vec::new();
        if let Err(error) = self.check_header() {
            issues.push(FabricationIntegrityIssue::Manifest(error));
        }
        let mut payloads = BTreeMap::new();
        let mut manifest = None;
        for file in files {
            if file.kind == FabricationFileKind::Manifest {
                if manifest.replace(&file.name).is_some() {
                    issues.push(FabricationIntegrityIssue::DuplicateManifest);
                }
            } else if payloads.insert(&file.name, file).is_some() {
                issues.push(FabricationIntegrityIssue::DuplicateFile(file.name.clone()));
            }
        }
        if let Some(name) = manifest
            && payloads.contains_key(name)
        {
            issues.push(FabricationIntegrityIssue::DuplicateFile(name.clone()));
        }
        let mut declared = BTreeSet::new();
        for entry in &self.files {
            if !declared.insert(&entry.name) {
                issues.push(FabricationIntegrityIssue::DuplicateEntry(
                    entry.name.clone(),
                ));
                continue;
            }
            let Some(file) = payloads.get(&entry.name) else {
                issues.push(FabricationIntegrityIssue::MissingFile(entry.name.clone()));
                continue;
            };
            if file.kind != entry.kind {
                issues.push(FabricationIntegrityIssue::KindMismatch(entry.name.clone()));
            }
            if file.bytes.len() as u64 != entry.byte_len {
                issues.push(FabricationIntegrityIssue::ByteLengthMismatch(
                    entry.name.clone(),
                ));
            }
            if sha256(&file.bytes) != entry.sha256 {
                issues.push(FabricationIntegrityIssue::DigestMismatch(
                    entry.name.clone(),
                ));
            }
        }
        for file in files
            .iter()
            .filter(|file| file.kind != FabricationFileKind::Manifest)
        {
            if !declared.contains(&file.name) {
                issues.push(FabricationIntegrityIssue::UnexpectedFile(file.name.clone()));
            }
        }
        issues
    }
}

/// One mismatch found while replaying package integrity evidence.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum FabricationIntegrityIssue {
    /// The required package or CAM manifest is absent. Payload-only
    /// [`FabricationManifest::verify_files`] accepts a missing copy.
    MissingManifest,
    /// The inventory cannot be admitted under the supported schema.
    Manifest(
        /// Header failure or, during file replay, the original JSON diagnostic.
        FabricationManifestError,
    ),
    /// More than one manifest was supplied, possibly at different paths.
    DuplicateManifest,
    /// Two archive members share this exact path.
    DuplicateFile(
        /// Repeated archive member name.
        String,
    ),
    /// Multiple inventory rows claim this payload.
    DuplicateEntry(
        /// Repeated path in the inventory.
        String,
    ),
    /// Retained feature totals or production omissions disagree with the manifest.
    PackageSummaryMismatch,
    /// A manifest entry has no corresponding package file.
    MissingFile(
        /// Declared path absent from the extracted payloads.
        String,
    ),
    /// A non-manifest package file is absent from the manifest.
    UnexpectedFile(
        /// Unlisted path found in the extracted payloads.
        String,
    ),
    /// The retained file kind differs from the manifest role.
    KindMismatch(
        /// Path whose supplied format differs from its declared role.
        String,
    ),
    /// The exact byte count differs.
    ByteLengthMismatch(
        /// Path whose byte count changed.
        String,
    ),
    /// Recomputed SHA-256 differs.
    DigestMismatch(
        /// Path whose content digest changed.
        String,
    ),
    /// Encoding the retained inventory failed before byte comparison.
    ManifestEncoding(
        /// Original JSON encoder diagnostic.
        String,
    ),
    /// The packaged JSON manifest differs from deterministic serialization.
    ManifestBytesMismatch,
}

/// Re-import evidence for one emitted Gerber image.
#[cfg(feature = "drc")]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FabricationGerberRoundTripEvidence {
    /// Archive-relative source filename.
    pub file: String,
    /// X2 file-function attribute recovered independently by HyperDRC.
    pub file_function: String,
    /// Operations retained by HyperDRC, even if geometry import failed.
    pub coordinate_operations: usize,
    /// Definitions retained by HyperDRC. Metadata can describe custom
    /// templates and unsigned tool numbers beyond the geometry reader's
    /// signed 32-bit range. This count alone cannot establish usability.
    pub aperture_definitions: usize,
    /// True when the strict csgrs reader recovered nonempty geometry.
    /// False covers both empty output and a failed import. Consult
    /// [`FabricationCamRoundTripIssue::GerberGeometry`] for the file.
    /// This flag gives no comparison with the original layout.
    pub geometry_nonempty: bool,
}

/// Re-import evidence for one emitted Excellon program.
#[cfg(feature = "drc")]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FabricationExcellonRoundTripEvidence {
    /// Archive-relative source filename.
    pub file: String,
    /// Filename-derived plating intent retained by HyperDRC.
    pub plated: bool,
    /// Number of parsed round drill hits.
    pub round_hits: usize,
    /// Number of complete linear routed-slot spans.
    pub routed_slots: usize,
    /// Number of defined tools.
    pub defined_tools: usize,
    /// Non-blocking diagnostics retained for review.
    pub warnings: Vec<String>,
}

/// Independently recovered IPC-D-356 connectivity evidence.
#[cfg(feature = "drc")]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FabricationIpc356RoundTripEvidence {
    /// Archive-relative source filename.
    pub file: String,
    /// Parsed electrical-test point count.
    pub points: usize,
    /// Parsed records carrying named nets.
    pub named_net_records: usize,
    /// Distinct recovered net names.
    pub unique_nets: usize,
    /// Parsed records carrying both reference and pin fields.
    pub reference_pin_records: usize,
}

/// A typed failure found while independently parsing an emitted CAM package.
#[cfg(feature = "drc")]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum FabricationCamRoundTripIssue {
    /// Manifest admission, multiplicity, inventory or canonical bytes failed.
    Integrity(
        /// Preserve the same issue as package verification, including the
        /// precise manifest decoding or schema error.
        FabricationIntegrityIssue,
    ),
    /// Replay requires exactly one Gerber Job and one board profile.
    ProfileInventory {
        /// Files supplied as Gerber Jobs.
        jobs: usize,
        /// Recovered Gerber images carrying the Profile,NP function.
        profiles: usize,
    },
    /// CAM output must be in millimetres regardless of the source unit.
    OutputUnit(
        /// Conflicting unit declared by the manifest.
        FabricationLengthUnit,
    ),
    /// Declared and tabulated point counts must agree. A nonempty point
    /// table requires one IPC-D-356 file and an empty one requires none.
    TestPointInventory {
        /// Number of points claimed by the manifest.
        declared: usize,
        /// Records retained in the test-point table.
        rows: usize,
        /// Files supplied as IPC-D-356 netlists.
        netlists: usize,
    },
    /// Gerber metadata contained a parser diagnostic.
    GerberMetadata {
        /// Source filename.
        file: String,
        /// One-based source line.
        line: usize,
        /// Typed HyperDRC diagnostic rendered for retained review.
        detail: String,
    },
    /// Required Gerber image setup or X2 identity is missing or inconsistent.
    GerberSetup {
        /// Source filename.
        file: String,
        /// Setup failure.
        detail: String,
    },
    /// The strict csgrs reader failed or recovered empty Gerber geometry.
    GerberGeometry {
        /// Source filename.
        file: String,
        /// Rendered import error, including a source line when available,
        /// or an explicit empty-image message. The underlying error type
        /// is lost when the audit formats this text.
        detail: String,
    },
    /// Gerber Job JSON or semantic inventory validation failed.
    GerberJob {
        /// Source filename.
        file: String,
        /// Schema/inventory failure.
        detail: String,
    },
    /// Excellon bytes were not valid UTF-8.
    ExcellonText(
        /// Path of the undecodable drill program.
        String,
    ),
    /// Excellon structure, units, coordinate format, or parser evidence failed.
    Excellon {
        /// Source filename.
        file: String,
        /// Parse/readiness failure.
        detail: String,
    },
    /// IPC-D-356 syntax or semantic reconciliation failed.
    Ipc356 {
        /// Source filename.
        file: String,
        /// Connectivity failure.
        detail: String,
    },
    /// Parsed round-hit plus routed-slot count differs from the manifest.
    DrillCount {
        /// Manifest-declared drill count.
        expected: usize,
        /// Independently recovered count.
        parsed: usize,
    },
    /// Parsed IPC-D-356 point count differs from the manifest.
    TestPointCount {
        /// Manifest-declared point count.
        expected: usize,
        /// Independently recovered point count.
        parsed: usize,
    },
}

/// Independent geometry/metadata re-import audit for a fabrication package.
#[cfg(feature = "drc")]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FabricationCamRoundTripReport {
    /// First decoded manifest with a supported header. Consult [`Self::issues`]
    /// before relying on the inventory or the recovered geometry.
    pub manifest: Option<FabricationManifest>,
    /// Per-Gerber parse evidence.
    pub gerbers: Vec<FabricationGerberRoundTripEvidence>,
    /// Per-Excellon parse evidence.
    pub excellons: Vec<FabricationExcellonRoundTripEvidence>,
    /// IPC-D-356 connectivity parse evidence.
    pub ipc356: Option<FabricationIpc356RoundTripEvidence>,
    /// Release-blocking re-import findings.
    pub issues: Vec<FabricationCamRoundTripIssue>,
}

#[cfg(feature = "drc")]
impl FabricationCamRoundTripReport {
    /// Decode the first supplied manifest and require exactly one canonical
    /// copy. Check inventory, job metadata, profile presence, Gerber setup
    /// and nonempty geometry, drill accounting and ordered IPC-D-356 records.
    /// Missing or undecodable manifests end replay early. Otherwise retain
    /// partial evidence alongside issues, using the first electrical netlist.
    /// For X2 and X3, collect HyperDRC metadata and read geometry independently.
    /// A valid file digest and complete metadata can accompany a geometry
    /// error, for example when an aperture uses an undeclared macro.
    pub fn from_files(files: &[FabricationFile]) -> Self {
        let mut report = Self {
            manifest: None,
            gerbers: Vec::new(),
            excellons: Vec::new(),
            ipc356: None,
            issues: Vec::new(),
        };
        let mut manifests = files
            .iter()
            .filter(|file| file.kind == FabricationFileKind::Manifest);
        let Some(manifest_file) = manifests.next() else {
            report.issues.push(FabricationCamRoundTripIssue::Integrity(
                FabricationIntegrityIssue::MissingManifest,
            ));
            return report;
        };
        let manifest = match FabricationManifest::from_json(&manifest_file.bytes) {
            Ok(manifest) => manifest,
            Err(error) => {
                // Decoding stopped before verify_files could count extra copies.
                report.issues.extend(manifests.map(|_| {
                    FabricationCamRoundTripIssue::Integrity(
                        FabricationIntegrityIssue::DuplicateManifest,
                    )
                }));
                report.issues.push(FabricationCamRoundTripIssue::Integrity(
                    FabricationIntegrityIssue::Manifest(error),
                ));
                return report;
            }
        };
        report.issues.extend(
            manifest
                .verify_files(files)
                .into_iter()
                .map(FabricationCamRoundTripIssue::Integrity),
        );
        if let Err(issue) = manifest.check_bytes(&manifest_file.bytes) {
            report
                .issues
                .push(FabricationCamRoundTripIssue::Integrity(issue));
        }

        let mut parsed_drills = 0;
        let mut jobs = 0;
        let mut netlists = 0;
        for file in files {
            match file.kind {
                FabricationFileKind::GerberX2 | FabricationFileKind::GerberX3 => {
                    audit_gerber(file, &mut report)
                }
                FabricationFileKind::GerberJob => {
                    jobs += 1;
                    audit_gerber_job(file, files, &manifest.board, &mut report);
                }
                FabricationFileKind::Excellon => {
                    parsed_drills += audit_excellon(file, &mut report);
                }
                FabricationFileKind::Ipc356 => {
                    netlists += 1;
                    if netlists == 1 {
                        audit_ipc356(file, &manifest, &mut report);
                    }
                }
                FabricationFileKind::Manifest => {}
            }
        }
        let profiles = report
            .gerbers
            .iter()
            .filter(|g| g.file_function == "Profile,NP")
            .count();
        if jobs != 1 || profiles != 1 {
            report
                .issues
                .push(FabricationCamRoundTripIssue::ProfileInventory { jobs, profiles });
        }
        if manifest.output_length_unit != FabricationLengthUnit::Millimeter {
            report.issues.push(FabricationCamRoundTripIssue::OutputUnit(
                manifest.output_length_unit,
            ));
        }
        if manifest.test_points.len() != manifest.represented_test_points
            || netlists != usize::from(manifest.represented_test_points != 0)
        {
            report
                .issues
                .push(FabricationCamRoundTripIssue::TestPointInventory {
                    declared: manifest.represented_test_points,
                    rows: manifest.test_points.len(),
                    netlists,
                });
        }
        if parsed_drills != manifest.represented_drills {
            report
                .issues
                .push(FabricationCamRoundTripIssue::DrillCount {
                    expected: manifest.represented_drills,
                    parsed: parsed_drills,
                });
        }
        let parsed_test_points = report
            .ipc356
            .as_ref()
            .map(|evidence| evidence.points)
            .unwrap_or(0);
        if parsed_test_points != manifest.represented_test_points {
            report
                .issues
                .push(FabricationCamRoundTripIssue::TestPointCount {
                    expected: manifest.represented_test_points,
                    parsed: parsed_test_points,
                });
        }
        report.manifest = Some(manifest);
        report
    }

    /// True for a decoded manifest with no recorded replay issues. Review
    /// projection and omission evidence and board-level DRC separately.
    pub fn is_release_clean(&self) -> bool {
        self.manifest.is_some() && self.issues.is_empty()
    }
}

/// Reviewable fabrication package plus source-feature accounting.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FabricationPackage {
    /// Manufacturing files in deterministic stackup/plating/identity order.
    pub files: Vec<FabricationFile>,
    /// Total source-addressable copper features represented by Gerber images.
    pub represented_copper_features: usize,
    /// Total mask, paste, and legend source features represented by Gerber images.
    pub represented_process_features: usize,
    /// Total round drill hits and routed slots represented by Excellon programs.
    pub represented_drills: usize,
    /// Known production details that still require review.
    pub production_omissions: Vec<ProcessMaterializationOmission>,
    /// Versioned file inventory and content digests.
    pub manifest: FabricationManifest,
}

/// Failure before a projected package can be returned.
#[derive(Debug)]
pub enum FabricationPackageError {
    /// A model transform failed before a fabrication file could be published.
    Construction(
        /// Validation failure from scaling the layer union.
        csgrs::errors::ValidationError,
    ),
    /// Materialization intentionally skipped CAM-oriented layer aggregation.
    LayerImagesNotAggregated,
    /// Source counts, stackup membership or aggregate layer identities disagree.
    LayerInventory(
        /// Missing or inconsistent layer or source count.
        String,
    ),
    /// Two generated archive members would have the same sanitized path.
    DuplicateFile(
        /// Path after replacing unsafe filename characters.
        String,
    ),
    /// A cubic contour failed during subdivision or chord classification.
    ContourProjection(
        /// Original materialization failure, including any undecided predicate.
        Box<crate::GeometryMaterializationError>,
    ),
    /// A CAM decimal, cubic control or Job scalar could not be projected.
    Projection {
        /// Source feature or coordinate being projected.
        field: String,
        /// Scalar decision or resource failure.
        source: hyperreal::Problem,
    },
    /// A linear profile needs a strict order to establish its bounding box.
    UndecidedJobExtent {
        /// Job dimension affected by the unresolved coordinate order.
        field: &'static str,
        /// Zero-based index in the ordered exterior vertices.
        vertex: usize,
        /// Additional refinement or capability requested by the predicate.
        needed: hyperlimit::RefinementNeed,
        /// Last comparison stage reached under the circuit policy.
        stage: hyperlimit::Escalation,
    },
    /// The rounded endpoint and signed center offset no longer define
    /// a single circle from the current pen position.
    ArcRadiusMismatch {
        /// Board contour and zero-based segment index.
        field: Box<str>,
        /// End radius squared minus start radius squared in square
        /// grid units. One grid step is one millionth of a millimetre.
        squared_delta: i128,
    },
    /// A partial arc changed between minor, half and major turns on the grid.
    ArcSweepChanged {
        /// Board contour and zero-based segment index.
        field: Box<str>,
        /// Strict sign of the cross product of source start and end radii.
        original: hyperlimit::Sign,
        /// Corresponding sign computed on the integer grid.
        encoded: hyperlimit::Sign,
    },
    /// The strict radial comparison could not certify the source sweep.
    UndecidedArcSweep {
        /// Board contour and zero-based segment index.
        field: Box<str>,
        /// Missing proof or resource and the last predicate stage reached.
        refinement: hyperlimit::PredicateRefinement,
    },
    /// A coordinate exceeds the 4.6 field, a slot or profile edge collapses,
    /// or a radius, tool or Job dimension is nonpositive after projection.
    InvalidDimension(
        /// Affected feature and failed dimension.
        String,
    ),
    /// A copper image is absent or blocked despite a matching inventory.
    BlockedCopperLayer {
        /// Routing layer index in the layout.
        layer: u16,
        /// Original composition failure or [missing union](crate::LayerImageError::MissingUnion).
        blocker: crate::LayerImageError,
    },
    /// A mask, paste or legend union is unavailable.
    BlockedProcessLayer {
        /// Side and manufacturing operation of the affected image.
        role: ProcessLayerRole,
        /// Original composition failure or [missing union](crate::LayerImageError::MissingUnion).
        blocker: crate::LayerImageError,
    },
    /// The scaled copper image failed during Gerber export.
    CopperExport {
        /// Routing layer index in the layout.
        layer: u16,
        /// Original projection, coordinate encoding or serialization failure.
        source: Box<csgrs::io::IoError>,
    },
    /// The scaled mask, paste or legend image failed during Gerber export.
    ProcessExport {
        /// Side and manufacturing operation of the affected image.
        role: ProcessLayerRole,
        /// Original projection, coordinate encoding or serialization failure.
        source: Box<csgrs::io::IoError>,
    },
    /// The local component or profile writer rejected an input.
    Gerber(
        /// Placement or contour diagnostic.
        String,
    ),
    /// Drill plating must be explicit before file separation.
    UnspecifiedPlating(
        /// Source of the unclassified drill.
        String,
    ),
    /// Connected pad/via identity cannot be represented faithfully in IPC-D-356.
    Connectivity(
        /// Source or unsupported electrical-test token.
        String,
    ),
    /// A Gerber attribute field contains a forbidden separator/control character.
    UnrepresentableAttribute(
        /// Rejected component or pin attribute value.
        String,
    ),
    /// A JSON document could not be encoded.
    Manifest(
        /// Job or manifest serialization diagnostic.
        String,
    ),
}

impl Display for FabricationPackageError {
    /// Describe the failed export stage and the affected feature when available.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::LayerInventory(detail) => {
                write!(formatter, "inconsistent fabrication layers: {detail}")
            }
            Self::DuplicateFile(name) => write!(formatter, "duplicate fabrication path: {name}"),
            Self::ContourProjection(error) => write!(formatter, "board contour: {error}"),
            Self::Projection { field, source } => {
                write!(formatter, "cannot project {field}: {source}")
            }
            Self::UndecidedJobExtent {
                field,
                vertex,
                needed,
                stage,
            } => {
                write!(
                    formatter,
                    "cannot order {field} at vertex {vertex} after {stage:?}: {needed:?}"
                )
            }
            Self::ArcRadiusMismatch {
                field,
                squared_delta,
            } => write!(
                formatter,
                "{field} arc squared radii differ by {squared_delta} square grid units (end minus start)"
            ),
            Self::ArcSweepChanged {
                field,
                original,
                encoded,
            } => write!(
                formatter,
                "{field} arc radial cross sign changed from {original:?} to {encoded:?}"
            ),
            Self::UndecidedArcSweep { field, refinement } => {
                write!(formatter, "{field} arc sweep needs {refinement}")
            }
            Self::InvalidDimension(field) => {
                write!(formatter, "unrepresentable CAM dimension: {field}")
            }
            Self::LayerImagesNotAggregated => {
                formatter.write_str("materialization did not aggregate fabrication layer images")
            }
            Self::BlockedCopperLayer { layer, blocker } => {
                write!(
                    formatter,
                    "copper layer {layer} has an unresolved union: {blocker}"
                )
            }
            Self::BlockedProcessLayer { role, blocker } => {
                write!(
                    formatter,
                    "{role:?} has an unresolved production-image union: {blocker}"
                )
            }
            Self::Construction(error) => {
                write!(formatter, "fabrication transform failed: {error}")
            }
            Self::CopperExport { layer, source } => {
                write!(
                    formatter,
                    "copper layer {layer} Gerber export failed: {source}"
                )
            }
            Self::ProcessExport { role, source } => {
                write!(formatter, "{role:?} Gerber export failed: {source}")
            }
            Self::Gerber(error) => write!(formatter, "Gerber serialization failed: {error}"),
            Self::UnspecifiedPlating(source) => {
                write!(formatter, "drill plating is unspecified: {source}")
            }
            Self::Connectivity(source) => {
                write!(
                    formatter,
                    "electrical-test identity cannot be represented: {source}"
                )
            }
            Self::UnrepresentableAttribute(value) => {
                write!(
                    formatter,
                    "Gerber attribute field cannot be represented: {value}"
                )
            }
            Self::Manifest(error) => {
                write!(formatter, "manifest serialization failed: {error}")
            }
        }
    }
}

impl std::error::Error for FabricationPackageError {
    /// Expose layer, transform, contour and scalar failures for downcasting.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::BlockedCopperLayer { blocker, .. }
            | Self::BlockedProcessLayer { blocker, .. } => Some(blocker),
            Self::CopperExport { source, .. } | Self::ProcessExport { source, .. } => {
                Some(source.as_ref())
            }
            Self::Construction(error) => Some(error),
            Self::UndecidedArcSweep { refinement, .. } => Some(refinement),
            Self::ContourProjection(error) => Some(error.as_ref()),
            Self::Projection { source, .. } => Some(source),
            _ => None,
        }
    }
}

impl FabricationPackage {
    /// Export a millimetre-authored layout with cubic profile projection disabled.
    pub fn from_materialization(
        layout: &PcbLayout,
        materialized: &PcbMaterializationReport,
    ) -> Result<Self, FabricationPackageError> {
        Self::from_materialization_with_options(
            layout,
            materialized,
            FabricationExportOptions::millimeters(),
        )
    }

    /// Export the layout and its corresponding aggregated report in millimetres.
    ///
    /// Reject missing or blocked images, ambiguous file paths, unspecified
    /// plating, unencodable fields and failed projections. Unconnected pads
    /// and vias are listed as omissions. For arcs, check both radii on the
    /// metric grid and require a strict radial cross sign for a partial
    /// turn. An unrepresentable arc stops export before any package is
    /// returned. Keep the input report to interpret
    /// certainty and check the [projection limits](crate::fabrication).
    pub fn from_materialization_with_options(
        layout: &PcbLayout,
        materialized: &PcbMaterializationReport,
        options: FabricationExportOptions,
    ) -> Result<Self, FabricationPackageError> {
        if !materialized.layer_images_aggregated {
            return Err(FabricationPackageError::LayerImagesNotAggregated);
        }
        let mut files = Vec::new();
        let millimeter_factor = options.source_length_unit.millimeter_factor();
        let conductor_layers = layout
            .stackup
            .layers
            .iter()
            .filter_map(|layer| match layer.kind {
                StackupLayerKind::Conductor(index) => Some((index, layer.name.clone())),
                _ => None,
            })
            .collect::<Vec<_>>();
        let conductors = conductor_layers
            .iter()
            .map(|(layer, _)| *layer)
            .collect::<BTreeSet<_>>();
        if conductors.is_empty()
            || conductors.len() != conductor_layers.len()
            || materialized
                .copper_layers
                .iter()
                .any(|image| !conductors.contains(&image.layer))
        {
            return Err(FabricationPackageError::LayerInventory(
                "missing or ambiguous conductor".into(),
            ));
        }
        if let Some(detail) = materialized
            .copper_image_issues()
            .into_values()
            .next()
            .or_else(|| materialized.process_image_issues().into_values().next())
        {
            return Err(FabricationPackageError::LayerInventory(detail.to_string()));
        }
        for (position, (layer, name)) in conductor_layers.iter().enumerate() {
            let Some(image) = materialized
                .copper_layers
                .iter()
                .find(|image| image.layer == *layer)
            else {
                continue;
            };
            let (Some(profile), None) = (&image.copper, &image.blocker) else {
                return Err(FabricationPackageError::BlockedCopperLayer {
                    layer: layer.0,
                    blocker: image
                        .blocker
                        .clone()
                        .unwrap_or(crate::LayerImageError::MissingUnion),
                });
            };
            let profile = scale_profile(profile, &millimeter_factor)?;
            let gerber = csgrs::io::gerber::export_gerber(&profile).map_err(|source| {
                FabricationPackageError::CopperExport {
                    layer: layer.0,
                    source: Box::new(source),
                }
            })?;
            let function = if position == 0 {
                format!("Copper,L{},Top", position + 1)
            } else if position + 1 == conductor_layers.len() {
                format!("Copper,L{},Bot", position + 1)
            } else {
                format!("Copper,L{},Inr", position + 1)
            };
            files.push(FabricationFile {
                name: format!("{}-{}.gbr", sanitize(layout.id.as_str()), sanitize(name)),
                kind: FabricationFileKind::GerberX2,
                bytes: add_x2_attributes(gerber, &function, "Positive"),
            });
        }

        for image in &materialized.process_layers {
            let (Some(profile), None) = (&image.image, &image.blocker) else {
                return Err(FabricationPackageError::BlockedProcessLayer {
                    role: image.role,
                    blocker: image
                        .blocker
                        .clone()
                        .unwrap_or(crate::LayerImageError::MissingUnion),
                });
            };
            let profile = scale_profile(profile, &millimeter_factor)?;
            let gerber = csgrs::io::gerber::export_gerber(&profile).map_err(|source| {
                FabricationPackageError::ProcessExport {
                    role: image.role,
                    source: Box::new(source),
                }
            })?;
            let (suffix, function, polarity) = process_file_role(image.role);
            files.push(FabricationFile {
                name: format!("{}-{suffix}.gbr", sanitize(layout.id.as_str())),
                kind: FabricationFileKind::GerberX2,
                bytes: add_x2_attributes(gerber, function, polarity),
            });
        }

        let (profile, contour_projections) =
            profile_gerber(layout, &millimeter_factor, options.contour_projection)?;
        files.push(FabricationFile {
            name: format!("{}-Profile.gbr", sanitize(layout.id.as_str())),
            kind: FabricationFileKind::GerberX2,
            bytes: profile,
        });

        let bottom_layer = conductor_layers.len().max(1);
        for (side, layer, suffix) in [
            (BoardSide::Front, 1, "F_Components"),
            (BoardSide::Back, bottom_layer, "B_Components"),
        ] {
            if let Some(bytes) = component_gerber(layout, side, layer, &millimeter_factor)? {
                files.push(FabricationFile {
                    name: format!("{}-{suffix}.gbr", sanitize(layout.id.as_str())),
                    kind: FabricationFileKind::GerberX3,
                    bytes,
                });
            }
        }

        let plated = materialized
            .drills
            .iter()
            .filter(|drill| drill.plating == Plating::Plated)
            .collect::<Vec<_>>();
        let non_plated = materialized
            .drills
            .iter()
            .filter(|drill| drill.plating == Plating::NonPlated)
            .collect::<Vec<_>>();
        if let Some(drill) = materialized
            .drills
            .iter()
            .find(|drill| drill.plating == Plating::Unspecified)
        {
            return Err(FabricationPackageError::UnspecifiedPlating(
                drill.source.clone(),
            ));
        }
        if !plated.is_empty() {
            files.push(FabricationFile {
                name: format!("{}-PTH.drl", sanitize(layout.id.as_str())),
                kind: FabricationFileKind::Excellon,
                bytes: excellon(
                    &plated,
                    true,
                    conductor_layers.len().max(1),
                    &millimeter_factor,
                )?
                .into_bytes(),
            });
        }
        if !non_plated.is_empty() {
            files.push(FabricationFile {
                name: format!("{}-NPTH.drl", sanitize(layout.id.as_str())),
                kind: FabricationFileKind::Excellon,
                bytes: excellon(
                    &non_plated,
                    false,
                    conductor_layers.len().max(1),
                    &millimeter_factor,
                )?
                .into_bytes(),
            });
        }
        let (test_points, connectivity_omissions) =
            fabrication_test_points(materialized, &millimeter_factor)?;
        if !test_points.is_empty() {
            files.push(FabricationFile {
                name: format!("{}-netlist.ipc", sanitize(layout.id.as_str())),
                kind: FabricationFileKind::Ipc356,
                bytes: ipc356(&test_points).into_bytes(),
            });
        }
        let mut names = BTreeSet::new();
        for file in &files {
            if !names.insert(&file.name) {
                return Err(FabricationPackageError::DuplicateFile(file.name.clone()));
            }
        }
        let job = gerber_job(layout, &files, &millimeter_factor)?;
        files.push(FabricationFile {
            name: format!("{}.gbrjob", sanitize(layout.id.as_str())),
            kind: FabricationFileKind::GerberJob,
            bytes: job,
        });
        let represented_copper_features = materialized.copper_features.len();
        let represented_process_features = materialized.process_features.len();
        let represented_drills = materialized.drills.len();
        let production_omissions = materialized.process_omissions.clone();
        let manifest = FabricationManifest {
            schema: FABRICATION_MANIFEST_SCHEMA.into(),
            version: FABRICATION_MANIFEST_VERSION,
            board: layout.id.as_str().into(),
            generated_by: format!("hypercircuit/{}", env!("CARGO_PKG_VERSION")),
            gerber_layer_format_revision: GERBER_LAYER_FORMAT_REVISION.into(),
            gerber_job_format_revision: GERBER_JOB_FORMAT_REVISION.into(),
            gerber_job_schema_revision: GERBER_JOB_SCHEMA_REVISION.into(),
            source_length_unit: options.source_length_unit,
            output_length_unit: FabricationLengthUnit::Millimeter,
            files: files.iter().map(manifest_file).collect(),
            represented_copper_features,
            represented_process_features,
            represented_drills,
            represented_test_points: test_points.len(),
            test_points,
            connectivity_omissions,
            production_omissions: production_omissions.clone(),
            production_text: materialized.production_text.clone(),
            geometry_projections: materialized
                .projections
                .iter()
                .cloned()
                .chain(contour_projections)
                .collect(),
            zone_realizations: materialized.zone_realizations.clone(),
            stitching_realizations: materialized.stitching_realizations.clone(),
        };
        let manifest_bytes = serialize_manifest(&manifest)
            .map_err(|error| FabricationPackageError::Manifest(error.to_string()))?;
        files.push(FabricationFile {
            name: format!("{}-manifest.json", sanitize(layout.id.as_str())),
            kind: FabricationFileKind::Manifest,
            bytes: manifest_bytes,
        });
        Ok(Self {
            files,
            represented_copper_features,
            represented_process_features,
            represented_drills,
            production_omissions,
            manifest,
        })
    }

    /// Recheck the retained schema, unique inventory, byte counts, digests,
    /// roles, summary counts, production omissions and canonical manifest bytes.
    /// Require exactly one copy. A byte mismatch alone does not diagnose the
    /// packaged JSON. CAM replay independently decodes that copy and checks
    /// the manufacturing records.
    pub fn verify_integrity(&self) -> Vec<FabricationIntegrityIssue> {
        let mut issues = self.manifest.verify_files(&self.files);
        let packaged = self
            .files
            .iter()
            .find(|file| file.kind == FabricationFileKind::Manifest)
            .map(|file| file.bytes.as_slice());
        if self.represented_copper_features != self.manifest.represented_copper_features
            || self.represented_process_features != self.manifest.represented_process_features
            || self.represented_drills != self.manifest.represented_drills
            || self.production_omissions != self.manifest.production_omissions
        {
            issues.push(FabricationIntegrityIssue::PackageSummaryMismatch);
        }
        if let Err(issue) = packaged
            .ok_or(FabricationIntegrityIssue::MissingManifest)
            .and_then(|bytes| self.manifest.check_bytes(bytes))
        {
            issues.push(issue);
        }
        issues
    }

    /// Audit extracted files independently of the in-memory summary. Also call
    /// [`Self::verify_integrity`] to compare the retained package fields.
    #[cfg(feature = "drc")]
    pub fn audit_cam_round_trip(&self) -> FabricationCamRoundTripReport {
        FabricationCamRoundTripReport::from_files(&self.files)
    }
}

/// Check the generator, project, dimensions, stackup and one row per payload.
/// Compare format, function and polarity without requiring a particular row order.
#[cfg(feature = "drc")]
fn audit_gerber_job(
    file: &FabricationFile,
    files: &[FabricationFile],
    board: &str,
    audit: &mut FabricationCamRoundTripReport,
) {
    let fail = |audit: &mut FabricationCamRoundTripReport, detail: String| {
        audit.issues.push(FabricationCamRoundTripIssue::GerberJob {
            file: file.name.clone(),
            detail,
        });
    };
    let value: serde_json::Value = match serde_json::from_slice(&file.bytes) {
        Ok(value) => value,
        Err(error) => {
            fail(audit, format!("invalid JSON: {error}"));
            return;
        }
    };
    let Some(root) = value.as_object() else {
        fail(audit, "root must be an object".into());
        return;
    };
    let allowed = [
        "Header",
        "GeneralSpecs",
        "MaterialStackup",
        "DesignRules",
        "FilesAttributes",
    ];
    if let Some(name) = root.keys().find(|name| !allowed.contains(&name.as_str())) {
        fail(audit, format!("unsupported root property {name}"));
    }
    if value["Header"]["GenerationSoftware"]["Application"] != "hypercircuit" {
        fail(
            audit,
            "Header.GenerationSoftware.Application is not hypercircuit".into(),
        );
    }
    // Serde also accepts positional tuples for structs. The Job requires
    // named fields, including for each individual material layer.
    if value["GeneralSpecs"]
        .get("Size")
        .is_some_and(|size| !size.is_object())
        || value["MaterialStackup"]
            .as_array()
            .is_some_and(|layers| layers.iter().any(|layer| !layer.is_object()))
    {
        fail(
            audit,
            "Size and MaterialStackup entries must be objects".into(),
        );
    } else if let Err(detail) = job::JobDimensions::read(&file.bytes) {
        fail(audit, detail);
    }
    if value["GeneralSpecs"]["ProjectId"]["Name"] != board {
        fail(audit, "project name disagrees with manifest board".into());
    }
    let Some(rows) = value["FilesAttributes"].as_array() else {
        fail(audit, "FilesAttributes must be an array".into());
        return;
    };
    let mut expected = files
        .iter()
        .filter(|f| {
            !matches!(
                f.kind,
                FabricationFileKind::Manifest | FabricationFileKind::GerberJob
            )
        })
        .map(|f| (f.name.as_str(), f))
        .collect::<BTreeMap<_, _>>();
    for row in rows {
        let Some(path) = row["Path"].as_str() else {
            fail(audit, "missing FilesAttributes path".into());
            continue;
        };
        let Some(payload) = expected.remove(path) else {
            fail(
                audit,
                format!("unexpected or repeated FilesAttributes path {path}"),
            );
            continue;
        };
        let attributes = job_attributes(payload);
        for field in ["FileFormat", "FileFunction", "FilePolarity"] {
            if row.get(field) != attributes.get(field) {
                fail(audit, format!("{field} disagrees with {path}"));
            }
        }
    }
    for path in expected.keys() {
        fail(audit, format!("missing FilesAttributes path {path}"));
    }
}

/// Record HyperDRC metadata even if strict geometry import fails. Report
/// the filename and rendered failure or empty image separately from setup
/// issues. This does not compare the reconstructed set with the layout.
#[cfg(feature = "drc")]
fn audit_gerber(file: &FabricationFile, audit: &mut FabricationCamRoundTripReport) {
    let metadata = hyperdrc::gerber_metadata::parse_gerber_metadata_report(&file.bytes);
    for issue in &metadata.issues {
        audit
            .issues
            .push(FabricationCamRoundTripIssue::GerberMetadata {
                file: file.name.clone(),
                line: issue.line,
                detail: format!("{:?}", issue.kind),
            });
    }
    let file_function = match metadata.metadata.file_function.clone() {
        Some(function) => function,
        None => {
            audit
                .issues
                .push(FabricationCamRoundTripIssue::GerberSetup {
                    file: file.name.clone(),
                    detail: "missing TF.FileFunction".into(),
                });
            String::new()
        }
    };
    if metadata.metadata.part.as_deref() != Some("Single") {
        audit
            .issues
            .push(FabricationCamRoundTripIssue::GerberSetup {
                file: file.name.clone(),
                detail: "TF.Part is not Single".into(),
            });
    }
    if metadata.metadata.file_polarity.is_none() {
        audit
            .issues
            .push(FabricationCamRoundTripIssue::GerberSetup {
                file: file.name.clone(),
                detail: "missing TF.FilePolarity".into(),
            });
    }
    if metadata.metadata.same_coordinates.is_none() {
        audit
            .issues
            .push(FabricationCamRoundTripIssue::GerberSetup {
                file: file.name.clone(),
                detail: "missing TF.SameCoordinates".into(),
            });
    }
    if metadata.image_setup.units != Some(hyperdrc::gerber_metadata::GerberUnits::Millimeters) {
        audit
            .issues
            .push(FabricationCamRoundTripIssue::GerberSetup {
                file: file.name.clone(),
                detail: "Gerber output is not explicitly millimetres".into(),
            });
    }
    if metadata.image_setup.coordinate_format.is_none() {
        audit
            .issues
            .push(FabricationCamRoundTripIssue::GerberSetup {
                file: file.name.clone(),
                detail: "Gerber coordinate format is missing".into(),
            });
    }
    let geometry_nonempty = match csgrs::io::gerber::import_gerber(&file.bytes) {
        Ok((region, strings, paths))
            if !region.is_empty() || !strings.is_empty() || !paths.is_empty() =>
        {
            true
        }
        Ok(_) => {
            audit
                .issues
                .push(FabricationCamRoundTripIssue::GerberGeometry {
                    file: file.name.clone(),
                    detail: "parsed geometry is empty".into(),
                });
            false
        }
        Err(error) => {
            audit
                .issues
                .push(FabricationCamRoundTripIssue::GerberGeometry {
                    file: file.name.clone(),
                    detail: error.to_string(),
                });
            false
        }
    };
    audit.gerbers.push(FabricationGerberRoundTripEvidence {
        file: file.name.clone(),
        file_function,
        coordinate_operations: metadata.coordinate_operations.len(),
        aperture_definitions: metadata.aperture_definitions.len(),
        geometry_nonempty,
    });
}

/// Count parsed hits and linear slot moves. Check metric 4.6 headers and
/// balanced command totals. Keep suppression and routing notices as warnings.
#[cfg(feature = "drc")]
fn audit_excellon(file: &FabricationFile, audit: &mut FabricationCamRoundTripReport) -> usize {
    let text = match std::str::from_utf8(&file.bytes) {
        Ok(text) => text,
        Err(error) => {
            audit
                .issues
                .push(FabricationCamRoundTripIssue::ExcellonText(
                    file.name.clone(),
                ));
            audit.issues.push(FabricationCamRoundTripIssue::Excellon {
                file: file.name.clone(),
                detail: error.to_string(),
            });
            return 0;
        }
    };
    let parsed = hyperdrc::excellon::parse_excellon_report(text, Path::new(&file.name));
    let mut warnings = Vec::new();
    for issue in &parsed.issues {
        match &issue.kind {
            hyperdrc::excellon::ExcellonIssueKind::ZeroSuppressionDeclaration { .. }
            | hyperdrc::excellon::ExcellonIssueKind::RoutedSlotCommand { .. } => {
                warnings.push(issue.message());
            }
            _ => audit.issues.push(FabricationCamRoundTripIssue::Excellon {
                file: file.name.clone(),
                detail: issue.message(),
            }),
        }
    }
    if parsed.declared_unit != Some(hyperdrc::excellon::ExcellonUnits::Metric) {
        audit.issues.push(FabricationCamRoundTripIssue::Excellon {
            file: file.name.clone(),
            detail: "output is not explicitly metric".into(),
        });
    }
    if parsed.unit_summary.coordinate_format
        != Some(hyperdrc::excellon::ExcellonCoordinateFormat {
            integer_digits: 4,
            decimal_digits: 6,
        })
    {
        audit.issues.push(FabricationCamRoundTripIssue::Excellon {
            file: file.name.clone(),
            detail: "missing or unexpected FILE_FORMAT; expected 4:6".into(),
        });
    }
    if parsed.program.header_start_line.is_none()
        || parsed.program.header_end_line.is_none()
        || parsed.program.end_of_program_line.is_none()
    {
        audit.issues.push(FabricationCamRoundTripIssue::Excellon {
            file: file.name.clone(),
            detail: "incomplete M48/%/M30 program structure".into(),
        });
    }
    let routed_slots = parsed.routing.linear_moves;
    if parsed.routing.rapid_moves != routed_slots
        || parsed.routing.tool_down_commands != routed_slots
        || parsed.routing.tool_up_commands != routed_slots
    {
        audit.issues.push(FabricationCamRoundTripIssue::Excellon {
            file: file.name.clone(),
            detail: "routed-slot rapid/down/linear/up command counts disagree".into(),
        });
    }
    let plated = hyperdrc::excellon::infer_excellon_plating_intent(Path::new(&file.name))
        == Some(hyperdrc::excellon::ExcellonPlatingIntent::Plated);
    audit.excellons.push(FabricationExcellonRoundTripEvidence {
        file: file.name.clone(),
        plated,
        round_hits: parsed.drill_summary.parsed_drills,
        routed_slots,
        defined_tools: parsed.tool_table.defined_tools,
        warnings,
    });
    parsed.drill_summary.parsed_drills + routed_slots
}

/// Reconcile paired rows in order, comparing projected coordinates by exact
/// predicate and recording undecided equality as disagreement. The caller checks totals.
#[cfg(feature = "drc")]
fn audit_ipc356(
    file: &FabricationFile,
    manifest: &FabricationManifest,
    audit: &mut FabricationCamRoundTripReport,
) {
    let text = match std::str::from_utf8(&file.bytes) {
        Ok(text) => text,
        Err(error) => {
            audit.issues.push(FabricationCamRoundTripIssue::Ipc356 {
                file: file.name.clone(),
                detail: error.to_string(),
            });
            return;
        }
    };
    let parsed = hyperdrc::ipc356::parse_ipc356_report(text, Path::new(&file.name));
    for issue in &parsed.issues {
        audit.issues.push(FabricationCamRoundTripIssue::Ipc356 {
            file: file.name.clone(),
            detail: issue.message(),
        });
    }
    for (index, (expected, point)) in manifest.test_points.iter().zip(&parsed.points).enumerate() {
        let expected_x = expected.x_mm.parse::<Real>().ok();
        let expected_y = expected.y_mm.parse::<Real>().ok();
        let expected_kind = match expected.kind {
            FabricationTestPointKind::Pad => Some(hyperdrc::ipc356::Ipc356FeatureType::Smd),
            FabricationTestPointKind::Via => Some(hyperdrc::ipc356::Ipc356FeatureType::Via),
        };
        if point.net != expected.net
            || point.reference.as_deref() != Some(expected.reference.as_str())
            || point.pin.as_deref() != Some(expected.pin.as_str())
            || expected_x
                .as_ref()
                .and_then(|expected| expected.predicate_eq(&point.location[0]))
                != Some(true)
            || expected_y
                .as_ref()
                .and_then(|expected| expected.predicate_eq(&point.location[1]))
                != Some(true)
            || point.feature_type != expected_kind
        {
            audit.issues.push(FabricationCamRoundTripIssue::Ipc356 {
                file: file.name.clone(),
                detail: format!(
                    "record {index} disagrees with manifest test point {}",
                    expected.source
                ),
            });
        }
    }
    audit.ipc356 = Some(FabricationIpc356RoundTripEvidence {
        file: file.name.clone(),
        points: parsed.points.len(),
        named_net_records: parsed.net_stats.named_records,
        unique_nets: parsed.net_stats.unique_nets,
        reference_pin_records: parsed.component_stats.reference_pin_records,
    });
}

/// Bind the current payload bytes and format to their suggested archive name.
fn manifest_file(file: &FabricationFile) -> FabricationManifestFile {
    FabricationManifestFile {
        name: file.name.clone(),
        kind: file.kind,
        byte_len: file.bytes.len() as u64,
        sha256: sha256(&file.bytes),
    }
}

/// Write deterministic pretty JSON with a single final line feed for byte replay.
fn serialize_manifest(manifest: &FabricationManifest) -> Result<Vec<u8>, serde_json::Error> {
    let mut bytes = serde_json::to_vec_pretty(manifest)?;
    bytes.push(b'\n');
    Ok(bytes)
}

/// Digest all supplied bytes and render the 32-byte hash as lowercase hex.
fn sha256(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}

/// Prepend role, polarity and common single-board registration metadata to a layer.
fn add_x2_attributes(gerber: Vec<u8>, function: &str, polarity: &str) -> Vec<u8> {
    let attributes = format!(
        "%TF.FileFunction,{function}*%\n%TF.FilePolarity,{polarity}*%\n%TF.SameCoordinates*%\n%TF.Part,Single*%\n%TF.GenerationSoftware,Hyper,hypercircuit,{}*%\n",
        env!("CARGO_PKG_VERSION")
    );
    let mut output = attributes.into_bytes();
    output.extend(gerber);
    output
}

/// Scale both axes by the same exact unit factor and retain validation failures.
fn scale_profile(
    profile: &CurveRegion2,
    factor: &Real,
) -> Result<CurveRegion2, FabricationPackageError> {
    curve::scaled(
        profile,
        factor.clone(),
        factor.clone(),
        csgrs::GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified)
    .map_err(FabricationPackageError::Construction)
}

/// Map side and operation to a filename suffix, X2 function and image polarity.
/// Only solder-mask openings use negative polarity.
fn process_file_role(role: ProcessLayerRole) -> (&'static str, &'static str, &'static str) {
    match role {
        ProcessLayerRole::FrontSolderMask => ("F_Mask", "Soldermask,Top", "Negative"),
        ProcessLayerRole::BackSolderMask => ("B_Mask", "Soldermask,Bot", "Negative"),
        ProcessLayerRole::FrontPaste => ("F_Paste", "Paste,Top", "Positive"),
        ProcessLayerRole::BackPaste => ("B_Paste", "Paste,Bot", "Positive"),
        ProcessLayerRole::FrontSilkscreen => ("F_Silkscreen", "Legend,Top", "Positive"),
        ProcessLayerRole::BackSilkscreen => ("B_Silkscreen", "Legend,Bot", "Positive"),
    }
}

/// Flash each placement and its mapped pads on one side, preserving component,
/// footprint and pin attributes. Skip empty sides and reject dangling references.
fn component_gerber(
    layout: &PcbLayout,
    side: BoardSide,
    layer: usize,
    millimeter_factor: &Real,
) -> Result<Option<Vec<u8>>, FabricationPackageError> {
    let placements = layout
        .placements
        .iter()
        .filter(|placement| placement.side == side)
        .collect::<Vec<_>>();
    if placements.is_empty() {
        return Ok(None);
    }
    let side_name = if side == BoardSide::Front {
        "Top"
    } else {
        "Bot"
    };
    let mut output = format!(
        "%TF.GenerationSoftware,Hyper,hypercircuit,{}*%\n%TF.SameCoordinates*%\n%TF.FileFunction,Component,L{layer},{side_name}*%\n%TF.FilePolarity,Positive*%\n%TF.Part,Single*%\n%FSLAX46Y46*%\n%MOMM*%\n%LPD*%\n%TA.AperFunction,ComponentMain*%\n%ADD10C,0.300000*%\n%TA.AperFunction,ComponentPin*%\n%ADD11C,0.100000*%\n%TD*%\nG01*\n",
        env!("CARGO_PKG_VERSION")
    );
    for placement in placements {
        let reference = gerber_attribute_field(placement.instance.as_str())?;
        let land_pattern = layout
            .land_patterns
            .iter()
            .find(|pattern| pattern.id == placement.land_pattern)
            .ok_or_else(|| {
                FabricationPackageError::Gerber(format!(
                    "placement {} references missing land pattern {}",
                    placement.instance.as_str(),
                    placement.land_pattern.as_str()
                ))
            })?;
        let footprint = gerber_attribute_field(land_pattern.id.as_str())?;
        let coordinate =
            |value: &Real| cam_coordinate(&(value.clone() * millimeter_factor.clone()), &reference);
        let x = coordinate(&placement.position.x)?;
        let y = coordinate(&placement.position.y)?;
        let rotation = cam_decimal(&placement.rotation_degrees, &reference)?;
        let drilled = land_pattern
            .pads
            .iter()
            .filter(|pad| pad.drill.is_some())
            .count();
        let mount = if drilled == 0 {
            "SMD"
        } else if drilled == land_pattern.pads.len() {
            "TH"
        } else {
            "Other"
        };
        writeln!(output, "D10*").expect("writing to String cannot fail");
        writeln!(output, "%TO.C,{reference}*%").expect("writing to String cannot fail");
        writeln!(output, "%TO.CFtp,{footprint}*%").expect("writing to String cannot fail");
        writeln!(output, "%TO.CMnt,{mount}*%").expect("writing to String cannot fail");
        writeln!(output, "%TO.CRot,{rotation}*%").expect("writing to String cannot fail");
        writeln!(output, "X{x}Y{y}D03*").expect("writing to String cannot fail");
        output.push_str("%TD*%\n");
        writeln!(output, "D11*").expect("writing to String cannot fail");
        for mapping in &land_pattern.pin_map {
            let pad = land_pattern
                .pads
                .iter()
                .find(|pad| pad.id == mapping.pad)
                .ok_or_else(|| {
                    FabricationPackageError::Gerber(format!(
                        "missing pad {} for {reference}",
                        mapping.pad.as_str()
                    ))
                })?;
            let pin = gerber_attribute_field(mapping.pin.as_str())?;
            let point = placement.transform_point(&pad.center);
            let x = coordinate(&point.x)?;
            let y = coordinate(&point.y)?;
            writeln!(output, "%TO.P,{reference},{pin}*%").expect("writing to String cannot fail");
            writeln!(output, "X{x}Y{y}D03*").expect("writing to String cannot fail");
        }
        output.push_str("%TD*%\n");
    }
    output.push_str("M02*\n");
    Ok(Some(output.into_bytes()))
}

/// Derive one job row from the payload role and its emitted file attributes.
fn job_attributes(file: &FabricationFile) -> serde_json::Value {
    let mut value = serde_json::json!({
        "Path": file.name,
        "FileFormat": match file.kind {
            FabricationFileKind::GerberX2 | FabricationFileKind::GerberX3 => "Gerber",
            FabricationFileKind::Excellon => "Excellon",
            FabricationFileKind::Ipc356 => "IPC-D-356",
            FabricationFileKind::GerberJob | FabricationFileKind::Manifest => "JSON",
        }
    });
    if let Some(function) = file_attribute(&file.bytes, "TF.FileFunction") {
        value["FileFunction"] = serde_json::json!(function);
    }
    if let Some(polarity) = file_attribute(&file.bytes, "TF.FilePolarity") {
        value["FilePolarity"] = serde_json::json!(polarity);
    }
    value
}

/// Describe conductor count, projected thickness, optional linear dimensions,
/// stack materials and payload metadata as newline-terminated job JSON.
fn gerber_job(
    layout: &PcbLayout,
    files: &[FabricationFile],
    millimeter_factor: &Real,
) -> Result<Vec<u8>, FabricationPackageError> {
    let dimensions = job::JobDimensions::project(layout, millimeter_factor)?;
    let mut general_specs = serde_json::json!(dimensions.general_specs);
    general_specs["ProjectId"] = serde_json::json!({ "Name": layout.id.as_str() });
    let file_attributes = files
        .iter()
        .filter(|file| file.kind != FabricationFileKind::Manifest)
        .map(job_attributes)
        .collect::<Vec<_>>();
    let job = serde_json::json!({
        "Header": {
            "GenerationSoftware": {
                "Vendor": "Hyper",
                "Application": "hypercircuit",
                "Version": env!("CARGO_PKG_VERSION")
            },
            "Comment": format!(
                "Gerber Job Format {}; public schema {}; Gerber Layer Format {}",
                GERBER_JOB_FORMAT_REVISION,
                GERBER_JOB_SCHEMA_REVISION,
                GERBER_LAYER_FORMAT_REVISION
            )
        },
        "GeneralSpecs": general_specs,
        "MaterialStackup": dimensions.material_stackup,
        "FilesAttributes": file_attributes
    });
    let mut bytes = serde_json::to_vec_pretty(&job)
        .map_err(|error| FabricationPackageError::Manifest(error.to_string()))?;
    bytes.push(b'\n');
    Ok(bytes)
}

/// Read the first named X2 command or drill comment from a UTF-8 payload.
fn file_attribute(bytes: &[u8], name: &str) -> Option<String> {
    let source = std::str::from_utf8(bytes).ok()?;
    let prefix = format!("%{name},");
    let comment_prefix = format!("; #@! {name},");
    source.lines().find_map(|line| {
        line.strip_prefix(&prefix)
            .and_then(|value| value.strip_suffix("*%"))
            .or_else(|| line.strip_prefix(&comment_prefix))
            .map(str::to_owned)
    })
}

/// Reject empty fields, command delimiters and line breaks before interpolation.
fn gerber_attribute_field(value: &str) -> Result<String, FabricationPackageError> {
    if value.is_empty()
        || value
            .bytes()
            .any(|byte| matches!(byte, b',' | b'*' | b'%' | b'\r' | b'\n'))
    {
        Err(FabricationPackageError::UnrepresentableAttribute(
            value.into(),
        ))
    } else {
        Ok(value.into())
    }
}

/// Deduplicate multilayer pads and vias by typed owner, checking projected
/// facts agree. Record unpinned or unconnected sources and skip other copper.
fn fabrication_test_points(
    materialized: &PcbMaterializationReport,
    millimeter_factor: &Real,
) -> Result<(Vec<FabricationTestPoint>, Vec<String>), FabricationPackageError> {
    let mut points = BTreeMap::<MaterializedCopperIdentity, FabricationTestPoint>::new();
    let mut omissions = BTreeSet::new();
    for feature in &materialized.copper_features {
        let (reference, pin, kind) = match &feature.identity {
            MaterializedCopperIdentity::Pad { instance, pin, .. } => {
                let Some(pin) = pin else {
                    omissions.insert(feature.source.clone());
                    continue;
                };
                (
                    instance.as_str(),
                    pin.as_str(),
                    FabricationTestPointKind::Pad,
                )
            }
            MaterializedCopperIdentity::Via(via) => {
                ("VIA", via.as_str(), FabricationTestPointKind::Via)
            }
            MaterializedCopperIdentity::Route(_)
            | MaterializedCopperIdentity::Zone(_)
            | MaterializedCopperIdentity::Artwork { .. } => continue,
        };
        let Some(net) = feature.net.as_ref() else {
            omissions.insert(feature.source.clone());
            continue;
        };
        for (field, value) in [
            ("net", net.as_str()),
            ("reference", reference),
            ("pin", pin),
        ] {
            if value.is_empty() || (field != "net" && value.chars().any(char::is_whitespace)) {
                return Err(FabricationPackageError::Connectivity(format!(
                    "{} has unsupported {field} token {value:?}",
                    feature.source
                )));
            }
        }
        let x_mm = cam_decimal(
            &(feature.anchor.x.clone() * millimeter_factor.clone()),
            &feature.source,
        )?;
        let y_mm = cam_decimal(
            &(feature.anchor.y.clone() * millimeter_factor.clone()),
            &feature.source,
        )?;
        let point = FabricationTestPoint {
            source: feature.source.clone(),
            net: net.as_str().into(),
            reference: reference.into(),
            pin: pin.into(),
            x_mm,
            y_mm,
            kind,
        };
        if let Some(previous) = points.insert(feature.identity.clone(), point.clone())
            && previous != point
        {
            return Err(FabricationPackageError::Connectivity(format!(
                "{} has inconsistent multilayer test-point facts",
                feature.source
            )));
        }
    }
    Ok((
        points.into_values().collect(),
        omissions.into_iter().collect(),
    ))
}

/// Emit a 327 record per projected point and terminate the text with 999.
fn ipc356(points: &[FabricationTestPoint]) -> String {
    let mut output =
        String::from("C IPC-D-356B electrical-test netlist generated by hypercircuit\n");
    for point in points {
        let net = ipc356_net_token(&point.net);
        writeln!(
            output,
            "327 /{} {} {} X{}Y{} FEATURE={}",
            net,
            point.reference,
            point.pin,
            point.x_mm,
            point.y_mm,
            match point.kind {
                FabricationTestPointKind::Pad => "SMD",
                FabricationTestPointKind::Via => "VIA",
            }
        )
        .expect("writing to String cannot fail");
    }
    output.push_str("999\n");
    output
}

/// Escape leading slashes, whitespace and reserved-prefix collisions as lowercase hexadecimal
/// UTF-8 bytes. Preserve other net names verbatim.
fn ipc356_net_token(net: &str) -> String {
    /// Marks tokens whose suffix encodes the entire original net name.
    const ESCAPE_PREFIX: &str = "HYPERHEX_";
    if !net.starts_with('/')
        && !net.starts_with(ESCAPE_PREFIX)
        && !net.chars().any(char::is_whitespace)
    {
        return net.to_owned();
    }
    let mut encoded = String::with_capacity(ESCAPE_PREFIX.len() + net.len() * 2);
    encoded.push_str(ESCAPE_PREFIX);
    for byte in net.as_bytes() {
        write!(encoded, "{byte:02x}").expect("writing to String cannot fail");
    }
    encoded
}

/// Write a positive nonplated profile in millimetres, exterior first, followed
/// by cutouts. Return the subdivision receipts in traversal order.
fn profile_gerber(
    layout: &PcbLayout,
    millimeter_factor: &Real,
    projection: FabricationContourProjectionPolicy,
) -> Result<(Vec<u8>, Vec<MaterializationProjection>), FabricationPackageError> {
    let mut output = format!(
        concat!(
            "%TF.FileFunction,Profile,NP*%\n",
            "%TF.FilePolarity,Positive*%\n",
            "%TF.SameCoordinates*%\n",
            "%TF.Part,Single*%\n",
            "%TF.GenerationSoftware,Hyper,hypercircuit,{}*%\n",
            "G04 Generated by hypercircuit*\n",
            "%MOMM*%\n",
            "%FSLAX46Y46*%\n",
            "%LPD*%\n",
            "%ADD10C,0.010000*%\n",
            "D10*\n",
            "G75*\n",
            "G01*\n"
        ),
        env!("CARGO_PKG_VERSION")
    );
    let mut projections = Vec::new();
    write_profile_contour(
        &mut output,
        &layout.outline.exterior,
        millimeter_factor,
        "board.exterior",
        projection,
        &mut projections,
    )?;
    for (index, cutout) in layout.outline.cutouts.iter().enumerate() {
        write_profile_contour(
            &mut output,
            cutout,
            millimeter_factor,
            &format!("board.cutout[{index}]"),
            projection,
            &mut projections,
        )?;
    }
    output.push_str("M02*\n");
    Ok((output.into_bytes(), projections))
}

/// Check the actual 4.6 command. Relative to the encoded center, the
/// radii are `(-i, -j)` and `(dx - i, dy - j)`. Equal nonzero lengths
/// and distinct endpoints make a zero cross product a half turn.
/// With traversal unchanged, preserving its sign keeps the sweep
/// on the same side of a half turn. Coincident ends require the
/// original full-circle decision instead.
///
/// Each coordinate and center offset has at most ten decimal digits.
/// Differences of coordinates fit in i64. Products and their sums
/// require widening before multiplication and fit in i128.
fn check_profile_arc(
    arc: &hyperpath::ExplicitCircularArc,
    offset: [i64; 2],
    displacement: [i64; 2],
    source: &str,
    index: usize,
) -> Result<(), FabricationPackageError> {
    let field = || format!("{source}[{index}]").into_boxed_str();
    if offset == [0, 0] || displacement == offset {
        return Err(FabricationPackageError::InvalidDimension(format!(
            "{} collapsed arc radius",
            field()
        )));
    }
    let full = displacement == [0, 0];
    if full != arc.facts().known_full_circle {
        return Err(FabricationPackageError::InvalidDimension(format!(
            "{} arc endpoints changed full-turn status",
            field()
        )));
    }
    if full {
        return Ok(());
    }
    let [i, j] = offset.map(i128::from);
    let [dx, dy] = displacement.map(i128::from);
    let squared_delta = dx * (dx - 2 * i) + dy * (dy - 2 * j);
    if squared_delta != 0 {
        return Err(FabricationPackageError::ArcRadiusMismatch {
            field: field(),
            squared_delta,
        });
    }
    let original = crate::predicate::required_sign(&arc.facts().radial_cross).map_err(|why| {
        FabricationPackageError::UndecidedArcSweep {
            field: field(),
            refinement: hyperlimit::PredicateRefinement {
                needed: why.needed,
                stage: why.stage,
            },
        }
    })?;
    let encoded = match (j * dx - i * dy).cmp(&0) {
        std::cmp::Ordering::Less => hyperlimit::Sign::Negative,
        std::cmp::Ordering::Equal => hyperlimit::Sign::Zero,
        std::cmp::Ordering::Greater => hyperlimit::Sign::Positive,
    };
    if original != encoded {
        return Err(FabricationPackageError::ArcSweepChanged {
            field: field(),
            original,
            encoded,
        });
    }
    Ok(())
}

/// Move to the first point and emit lines and circular arcs with signed center
/// offsets. Reject empty contours and require opt-in subdivision for cubic edges.
/// Compare each encoded endpoint to the current pen position after unit
/// conversion and rounding. Equal endpoints are valid only for a full
/// circle with nonzero radius. Check both radial vectors against the
/// encoded center, which is relative to the current pen position.
/// Require a common radius and preserve the directed sweep class
/// before emitting the interpolation command.
/// Record the leaf count only after encoding every chord. The caller
/// discards the partial buffer on failure.
fn write_profile_contour(
    output: &mut String,
    contour: &crate::BoardContour,
    factor: &Real,
    source: &str,
    projection: FabricationContourProjectionPolicy,
    projections: &mut Vec<MaterializationProjection>,
) -> Result<(), FabricationPackageError> {
    let Some(first) = contour.segments().first() else {
        return Err(FabricationPackageError::Gerber(format!(
            "empty board profile {source}"
        )));
    };
    let coordinate = |value: &Real| cam_coordinate(&(value * factor), source);
    let point = |p: &hyperlattice::Point2| -> Result<_, FabricationPackageError> {
        Ok([coordinate(&p.x)?, coordinate(&p.y)?])
    };
    let mut pen = point(first.start())?;
    writeln!(output, "X{}Y{}D02*", pen[0], pen[1]).expect("writing to String cannot fail");
    for (index, segment) in contour.segments().iter().enumerate() {
        let mut line = |end, chord: Option<usize>| {
            let next = point(end)?;
            if next == pen {
                let edge = match chord {
                    Some(leaf) => format!("chord[{leaf}]"),
                    None => "line".into(),
                };
                return Err(FabricationPackageError::InvalidDimension(format!(
                    "{source}[{index}] collapsed {edge}"
                )));
            }
            writeln!(output, "G01*X{}Y{}D01*", next[0], next[1])
                .expect("writing to String cannot fail");
            pen = next;
            Ok(())
        };
        match segment {
            crate::BoardContourSegment::Line(segment) => line(segment.end(), None)?,
            crate::BoardContourSegment::CircularArc(arc) => {
                let next = point(arc.end())?;
                let i = coordinate(&(&arc.center().x - &arc.start().x))?;
                let j = coordinate(&(&arc.center().y - &arc.start().y))?;
                // Signed ten-digit grid values and their sums fit in i64.
                let grid = |value: &str| value.parse::<i64>().expect("checked 4.6 coordinate");
                let offset = [grid(&i), grid(&j)];
                let displacement = [
                    grid(&next[0]) - grid(&pen[0]),
                    grid(&next[1]) - grid(&pen[1]),
                ];
                check_profile_arc(arc, offset, displacement, source, index)?;
                let mode = if arc.direction() == hyperpath::ArcDirection::Cw {
                    "G02"
                } else {
                    "G03"
                };
                writeln!(output, "{mode}*X{}Y{}I{i}J{j}D01*", next[0], next[1])
                    .expect("writing to String cannot fail");
                pen = next;
            }
            crate::BoardContourSegment::CubicBezier(bezier) => {
                let FabricationContourProjectionPolicy::CubicBezierPolyline { chord_error } =
                    projection
                else {
                    return Err(FabricationPackageError::Gerber(format!(
                        "cubic board profile {source}[{index}] requires an explicit fabrication projection policy"
                    )));
                };
                let points = crate::materialize::projection::project_cubic_bezier(
                    bezier,
                    chord_error,
                    &format!("{source}[{index}]"),
                )
                .map_err(|error| match error {
                    crate::GeometryMaterializationError::Projection { field, source } => {
                        FabricationPackageError::Projection { field, source }
                    }
                    other => FabricationPackageError::ContourProjection(Box::new(other)),
                })?;
                for (leaf, endpoint) in points.iter().enumerate() {
                    line(endpoint, Some(leaf))?;
                }
                projections.push(MaterializationProjection::CubicBezierBoardContourPolyline {
                    source: source.to_owned(),
                    segment: index,
                    chord_error: chord_error.to_string(),
                    generated_segments: points.len(),
                });
            }
        }
    }
    Ok(())
}

/// Group one plating class by projected tool width. Emit absolute metric hits
/// and straight routed slots, rejecting a zero tool or collapsed slot.
fn excellon(
    drills: &[&crate::DrillHit],
    plated: bool,
    conductor_layers: usize,
    millimeter_factor: &Real,
) -> Result<String, FabricationPackageError> {
    let mut tools = BTreeMap::<String, Vec<&crate::DrillHit>>::new();
    for drill in drills {
        let diameter = match &drill.shape {
            DrillShape::Round { diameter } => diameter,
            DrillShape::Slot { width, .. } => width,
        };
        let diameter = cam_decimal(
            &(diameter.clone() * millimeter_factor.clone()),
            &drill.source,
        )?;
        if diameter.starts_with('-') || diameter == "0.000000" {
            return Err(FabricationPackageError::InvalidDimension(format!(
                "{} tool diameter {diameter}",
                drill.source
            )));
        }
        tools.entry(diameter).or_default().push(drill);
    }
    let mut output = String::from("M48\n;FILE_FORMAT=4:6\nMETRIC,TZ\n");
    writeln!(
        output,
        "; #@! TF.FileFunction,{},{},{},{},Drill",
        if plated { "Plated" } else { "NonPlated" },
        1,
        conductor_layers,
        if plated { "PTH" } else { "NPTH" },
    )
    .expect("writing to String cannot fail");
    for (index, diameter) in tools.keys().enumerate() {
        writeln!(output, "T{:02}C{diameter}", index + 1).expect("writing to String cannot fail");
    }
    output.push_str("%\nG90\nG05\n");
    for (index, hits) in tools.values().enumerate() {
        writeln!(output, "T{:02}", index + 1).expect("writing to String cannot fail");
        for hit in hits {
            let coordinate = |value: &Real| {
                cam_coordinate(&(value.clone() * millimeter_factor.clone()), &hit.source)
            };
            match &hit.shape {
                DrillShape::Round { .. } => {
                    let x = coordinate(&hit.center.x)?;
                    let y = coordinate(&hit.center.y)?;
                    writeln!(output, "X{x}Y{y}").expect("writing to String cannot fail");
                }
                DrillShape::Slot { start, end, .. } => {
                    let start_x = coordinate(&start.x)?;
                    let start_y = coordinate(&start.y)?;
                    let end_x = coordinate(&end.x)?;
                    let end_y = coordinate(&end.y)?;
                    if start_x == end_x && start_y == end_y {
                        return Err(FabricationPackageError::InvalidDimension(format!(
                            "{} collapsed slot",
                            hit.source
                        )));
                    }
                    writeln!(output, "G00X{start_x}Y{start_y}")
                        .expect("writing to String cannot fail");
                    output.push_str("M15\n");
                    writeln!(output, "G01X{end_x}Y{end_y}").expect("writing to String cannot fail");
                    output.push_str("M16\nG05\n");
                }
            }
        }
    }
    output.push_str("M30\n");
    Ok(output)
}

/// Round directly to six decimal places, ties to even. Propagate a failed
/// enclosure decision at the −4096 refinement floor with its source identity.
fn cam_decimal(value: &Real, field: &str) -> Result<String, FabricationPackageError> {
    value
        .try_fixed_decimal(6, -4096)
        .map_err(|source| FabricationPackageError::Projection {
            field: field.into(),
            source,
        })
}

/// Encode an absolute coordinate or signed arc offset in ten unsigned digits
/// plus an optional minus sign. Check width after rounding, including carry.
fn cam_coordinate(value: &Real, field: &str) -> Result<String, FabricationPackageError> {
    let decimal = cam_decimal(value, field)?;
    let magnitude = decimal.trim_start_matches('-');
    if magnitude.len() > 11 {
        return Err(FabricationPackageError::InvalidDimension(format!(
            "{field} coordinate {decimal}"
        )));
    }
    let mut encoded = String::with_capacity(11);
    if decimal.starts_with('-') && magnitude != "0.000000" {
        encoded.push('-');
    }
    encoded.extend(std::iter::repeat_n('0', 11 - magnitude.len()));
    encoded.extend(magnitude.chars().filter(|&c| c != '.'));
    Ok(encoded)
}

/// Replace each character outside ASCII letters, digits, hyphen and underscore
/// with one underscore. The caller checks the resulting paths for collisions.
fn sanitize(value: &str) -> String {
    value
        .chars()
        .map(|character| {
            if character.is_ascii_alphanumeric() || matches!(character, '-' | '_') {
                character
            } else {
                '_'
            }
        })
        .collect()
}

/// Check IPC-356 net identity and Gerber contour projection failures.
#[cfg(test)]
mod tests {
    use super::ipc356_net_token;

    /// Keep GND readable and distinguish an escaped slash-prefixed name from an authored name
    /// beginning with the escape marker.
    #[test]
    fn ipc356_net_tokens_escape_delimiters_without_identity_loss() {
        assert_eq!(ipc356_net_token("GND"), "GND");
        assert_eq!(ipc356_net_token("/XTAL1"), "HYPERHEX_2f5854414c31");
        assert_eq!(
            ipc356_net_token("HYPERHEX_authored"),
            "HYPERHEX_48595045524845585f617574686f726564"
        );
    }

    /// An oversized control cannot be converted to a finite display point.
    /// Preserve its scalar failure before attempting to encode a CAM chord.
    #[test]
    fn projected_cubic_gerber_keeps_scalar_failure() {
        use hyperlattice::Point2;
        use hyperreal::{Problem, Real};
        let curve = hyperpath::CubicBezier::new(
            Point2::origin(),
            Point2::new(Real::zero(), "1e400".parse().unwrap()),
            Point2::new(Real::one(), Real::one()),
            Point2::new(Real::one(), Real::zero()),
        );
        let contour = crate::BoardContour::from_segments(vec![curve.into()]);
        let mut projections = Vec::new();
        let error = super::write_profile_contour(
            &mut String::new(),
            &contour,
            &Real::one(),
            "board.exterior",
            super::FabricationContourProjectionPolicy::CubicBezierPolyline { chord_error: 0.01 },
            &mut projections,
        )
        .unwrap_err();
        assert!(matches!(
            &error,
            super::FabricationPackageError::Projection { field, source: Problem::OutOfRange }
                if field == "board.exterior[0].control0.y"
        ));
        assert_eq!(
            std::error::Error::source(&error)
                .unwrap()
                .downcast_ref::<Problem>(),
            Some(&Problem::OutOfRange)
        );
        assert!(projections.is_empty());
    }

    /// Exact metric point for 4.6 grid boundary cases.
    fn metric(x: &str, y: &str) -> hyperlattice::Point2 {
        hyperlattice::Point2::new(x.parse().unwrap(), y.parse().unwrap())
    }

    /// Encode one edge to isolate the interpolation command from layout
    /// validation. A failed cubic must never receive a success receipt.
    fn encode_edge(
        edge: crate::BoardContourSegment,
    ) -> Result<String, super::FabricationPackageError> {
        let mut output = String::new();
        let mut projections = Vec::new();
        let result = super::write_profile_contour(
            &mut output,
            &crate::BoardContour::from_segments(vec![edge]),
            &hyperreal::Real::one(),
            "board.cutout[1]",
            super::FabricationContourProjectionPolicy::CubicBezierPolyline { chord_error: 5e-8 },
            &mut projections,
        );
        if result.is_err() {
            assert!(projections.is_empty());
        }
        result.map(|()| output)
    }

    /// A refused subdivision stack must reach the Gerber caller with
    /// the cutout index and reservation cause. The same straight cubic
    /// must encode as one exact grid chord on retry.
    #[test]
    fn cubic_storage_failure_survives_gerber_export() {
        use std::error::Error;
        let edge = crate::BoardContourSegment::from(hyperpath::CubicBezier::new(
            metric("0", "0"),
            metric("1e-6", "0"),
            metric("2e-6", "0"),
            metric("3e-6", "0"),
        ));
        let stack = std::alloc::Layout::array::<[[f64; 2]; 4]>(4).unwrap();
        let error = crate::test_allocation::refuse(Some(stack), 0, || encode_edge(edge.clone()))
            .unwrap_err();
        assert!(matches!(
            &error,
            super::FabricationPackageError::ContourProjection(_)
        ));
        let projection = error.source().unwrap();
        assert!(
            matches!(projection.downcast_ref::<crate::GeometryMaterializationError>(),
            Some(crate::GeometryMaterializationError::ProjectionStorage {field, ..})
            if field == "board.cutout[1][0] cubic subdivision")
        );
        assert_eq!(
            projection
                .source()
                .unwrap()
                .downcast_ref::<csgrs::errors::ValidationError>(),
            Some(&csgrs::errors::ValidationError::AllocationFailed { elements: 1 })
        );
        assert_eq!(
            encode_edge(edge).unwrap(),
            "X0000000000Y0000000000D02*\nG01*X0000000003Y0000000000D01*\n"
        );
    }

    /// The midpoint rounds to (1,0) in grid units, just like the end.
    /// Checking the original endpoints alone would miss this collapsed leaf.
    #[test]
    fn profile_grid_checks_every_generated_chord() {
        let curve = hyperpath::CubicBezier::new(
            metric("0", "0"),
            metric("1e-6", "0"),
            metric("1e-6", "0"),
            metric("1e-6", "1e-7"),
        );
        let error = encode_edge(curve.into()).unwrap_err();
        assert!(
            matches!(error, super::FabricationPackageError::InvalidDimension(detail)
            if detail.contains("board.cutout[1][0]") && detail.contains("chord[1]"))
        );
    }

    /// Construct a certified CCW edge and exercise its two radial vectors
    /// after independent rounding of the initial point and center offsets.
    fn profile_arc(
        center: hyperlattice::Point2,
        radius: &str,
        start: hyperlattice::Point2,
        end: hyperlattice::Point2,
    ) -> crate::BoardContourSegment {
        hyperpath::ExplicitCircularArc::new(
            center,
            radius.parse().unwrap(),
            start,
            end,
            hyperpath::ArcDirection::Ccw,
            hyperlimit::PredicatePolicy::STRICT,
        )
        .unwrap()
        .into()
    }

    /// The rational pair (24/25,7/25) lies on the unit circle. Both
    /// endpoints round to the same grid point for a one-step radius.
    #[test]
    fn profile_grid_distinguishes_a_partial_arc_from_a_circle() {
        let start = metric("1e-6", "0");
        let circle = profile_arc(metric("0", "0"), "1e-6", start.clone(), start.clone());
        assert_eq!(
            encode_edge(circle).unwrap(),
            "X0000000001Y0000000000D02*\nG03*X0000000001Y0000000000I-0000000001J0000000000D01*\n"
        );
        let partial = profile_arc(metric("0", "0"), "1e-6", start, metric("9.6e-7", "2.8e-7"));
        let error = encode_edge(partial).unwrap_err();
        assert!(
            matches!(error, super::FabricationPackageError::InvalidDimension(detail)
            if detail.contains("board.cutout[1][0]") && detail.contains("arc"))
        );
    }

    /// A sub-grid full turn with no encoded displacement has no radius.
    #[test]
    fn profile_grid_requires_a_nonzero_center_offset() {
        let start = metric("4e-7", "0");
        let circle = profile_arc(metric("0", "0"), "4e-7", start.clone(), start);
        let error = encode_edge(circle).unwrap_err();
        assert!(
            matches!(error, super::FabricationPackageError::InvalidDimension(detail)
            if detail.contains("board.cutout[1][0]") && detail.contains("radius"))
        );
    }

    /// In grid units the start rounds from 0.4 to 0 and I from 0.6 to 1.
    /// The endpoint (1.36,0.48) rounds onto that encoded center.
    #[test]
    fn profile_grid_requires_a_nonzero_final_radius() {
        let arc = profile_arc(
            metric("1e-6", "0"),
            "6e-7",
            metric("4e-7", "0"),
            metric("1.36e-6", "4.8e-7"),
        );
        let error = encode_edge(arc).unwrap_err();
        assert!(
            matches!(error, super::FabricationPackageError::InvalidDimension(detail)
            if detail.contains("board.cutout[1][0]") && detail.contains("radius"))
        );
    }

    /// A 3-4-5 direction rounds from (600000.6, 800000.8) to
    /// (600001, 800001). Its radius no longer equals 1000001.
    #[test]
    fn profile_grid_refuses_mismatched_radii() {
        let edge = profile_arc(
            metric("0", "0"),
            "1.000001",
            metric("1.000001", "0"),
            metric("0.6000006", "0.8000008"),
        );
        assert!(matches!(
            encode_edge(edge).unwrap_err(),
            super::FabricationPackageError::ArcRadiusMismatch { field, squared_delta: 800001 }
                if &*field == "board.cutout[1][0]"
        ));
    }

    /// Both radii survive as one grid unit, but unequal rays on either
    /// side of the negative x axis both encode a semicircle.
    #[test]
    fn profile_grid_preserves_the_directed_sweep() {
        use hyperlimit::Sign;
        for (y, original) in [("2.8e-7", Sign::Positive), ("-2.8e-7", Sign::Negative)] {
            let edge = profile_arc(
                metric("0", "0"),
                "1e-6",
                metric("1e-6", "0"),
                metric("-9.6e-7", y),
            );
            assert!(matches!(
                encode_edge(edge).unwrap_err(),
                super::FabricationPackageError::ArcSweepChanged {
                    field, original: actual, encoded: Sign::Zero
                } if &*field == "board.cutout[1][0]" && actual == original
            ));
        }
    }

    /// Products of ten-digit coordinates exceed i64. Each half turn
    /// has a signed displacement spanning both sides of the origin.
    #[test]
    fn profile_grid_widens_before_multiplying() {
        let edge = profile_arc(
            metric("0", "0"),
            "9999.999999",
            metric("9999.999999", "0"),
            metric("-9999.999999", "0"),
        );
        assert_eq!(
            encode_edge(edge).unwrap(),
            "X9999999999Y0000000000D02*\nG03*X-9999999999Y0000000000I-9999999999J0000000000D01*\n"
        );
        let quarter = profile_arc(
            metric("0", "0"),
            "9999.999999",
            metric("9999.999999", "0"),
            metric("0", "9999.999999"),
        );
        assert!(
            encode_edge(quarter)
                .unwrap()
                .contains("G03*X0000000000Y9999999999")
        );
    }

    /// Swapping the algebraic coordinates leaves the same squared
    /// radius on the grid. The source sign selects the same rays for
    /// both the short clockwise and long counterclockwise traversal.
    #[test]
    fn profile_grid_resolves_an_algebraic_sweep() {
        use hyperpath::{ArcDirection, ExplicitCircularArc};
        let x = "0.4".parse::<hyperreal::Real>().unwrap().sqrt().unwrap();
        let y = "0.6".parse::<hyperreal::Real>().unwrap().sqrt().unwrap();
        for (direction, mode) in [(ArcDirection::Cw, "G02"), (ArcDirection::Ccw, "G03")] {
            let arc = ExplicitCircularArc::new(
                metric("0", "0"),
                hyperreal::Real::one(),
                hyperlattice::Point2::new(x.clone(), y.clone()),
                hyperlattice::Point2::new(y.clone(), x.clone()),
                direction,
                hyperlimit::PredicatePolicy::STRICT,
            )
            .unwrap();
            let command = encode_edge(arc.into()).unwrap();
            assert_eq!(
                command,
                format!(
                    "X0000632456Y0000774597D02*\n{mode}*X0000774597Y0000632456I-0000632456J-0000774597D01*\n"
                )
            );
        }
    }

    /// The same projection grid accepts an axis-aligned quarter of the
    /// circle whose 3-4-5 direction was rejected. Exercise the reader
    /// independently of the manufacturing package's inventory audit.
    #[test]
    fn profile_grid_round_trips_equal_radii() {
        let edge = profile_arc(
            metric("0", "0"),
            "1.000001",
            metric("1.000001", "0"),
            metric("0", "1.000001"),
        );
        let command = encode_edge(edge).unwrap();
        let file = format!(
            "%MOMM*%\n%FSLAX46Y46*%\n%LPD*%\n%ADD10C,0.010000*%\nD10*\nG75*\nG01*\n{command}M02*\n"
        );
        let (stroke, _, _) = csgrs::io::gerber::import_gerber(file.as_bytes()).unwrap();
        assert!(!stroke.is_empty());
    }

    /// A strict incidence proof on the unit circle can coexist with an
    /// unresolved radial sign. An antipodal grid cannot settle that sign.
    #[test]
    fn profile_grid_keeps_an_unresolved_sweep() {
        let zero = crate::materialize::tests::terminally_unresolved_zero();
        let end = hyperlattice::Point2::new(-zero.clone().cos(), zero.sin());
        let edge = profile_arc(metric("0", "0"), "1", metric("1", "0"), end.clone());
        assert!(matches!(
            encode_edge(edge),
            Err(super::FabricationPackageError::Projection {
                source: hyperreal::Problem::UnknownZero,
                ..
            })
        ));
        // Translating above the axis lets the coordinate round without
        // needing to determine the sign of a vanishing ordinate.
        let end = hyperlattice::Point2::new(end.x, hyperreal::Real::from(2) + end.y);
        let edge = profile_arc(metric("0", "2"), "1", metric("1", "2"), end);
        let error = encode_edge(edge).unwrap_err();
        let super::FabricationPackageError::UndecidedArcSweep { field, refinement } = &error else {
            panic!("{error:?}")
        };
        assert_eq!(field.as_ref(), "board.cutout[1][0]");
        assert_eq!(
            refinement.needed,
            hyperlimit::RefinementNeed::RealRefinement
        );
        assert_eq!(
            std::error::Error::source(&error)
                .unwrap()
                .downcast_ref::<hyperlimit::PredicateRefinement>(),
            Some(refinement)
        );
    }
}
