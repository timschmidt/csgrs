//! Deterministic, self-verifying manufacturing release bundles.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter};
use std::fs;
use std::io::{Cursor, Read, Write};
use std::path::{Path, PathBuf};

use ring::signature::{ED25519, Ed25519KeyPair, KeyPair, UnparsedPublicKey};
use serde::{Deserialize, Serialize};

use crate::{
    ArtifactCatalog, ArtifactCatalogError, AssemblyCsvDocument, CoordinateFrame2,
    FabricationCamRoundTripIssue, FabricationCamRoundTripReport, FabricationFile,
    FabricationFileKind, FabricationIntegrityIssue, FabricationManifest, PackageDigest,
    PortableArtifactPath, ReleaseArtifactDescriptor, ReleaseArtifactRole, ReleaseError,
    ReleaseOptions, ReleaseReport, SemanticDocument,
};

/// Stable manufacturing-release manifest schema.
pub const MANUFACTURING_RELEASE_SCHEMA: &str = "hypercircuit.manufacturing-release";
/// Current manufacturing-release manifest version.
pub const MANUFACTURING_RELEASE_VERSION: u32 = 1;
/// Deterministic manifest path inside a release bundle.
pub const MANUFACTURING_RELEASE_MANIFEST_PATH: &str = "manufacturing-release.json";
/// Bundled JSON Schema path for the manufacturing-release envelope.
pub const MANUFACTURING_RELEASE_JSON_SCHEMA_PATH: &str =
    "metadata/manufacturing-release-v1.schema.json";
/// Canonical semantic document used for independent release verification.
pub const MANUFACTURING_RELEASE_SEMANTIC_DOCUMENT_PATH: &str = "source/design.hypercircuit.json";

/// Returns the committed JSON Schema for the manufacturing-release envelope.
pub fn manufacturing_release_json_schema() -> serde_json::Value {
    serde_json::from_str(include_str!(
        "../schemas/manufacturing-release-v1.schema.json"
    ))
    .expect("committed manufacturing-release JSON Schema is valid JSON")
}

/// Typed disposition for optional evidence.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OptionalEvidenceStatus {
    /// The design declares no requirement for this evidence.
    NotRequired {
        /// Design rationale retained in the release core.
        reason: String,
    },
    /// The evidence is absent and the release records why.
    NotProvided {
        /// Explanation supplied by the release author.
        reason: String,
    },
    /// The bundle carries an artifact at the given portable path.
    Provided {
        /// Relative path checked during evidence replay.
        artifact: String,
    },
}

/// Factory-facing operation required by the released design.
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd, Serialize, Deserialize)]
pub struct ManufacturingRequirement {
    /// Requirement category without prescribing factory execution machinery.
    pub kind: ManufacturingRequirementKind,
    /// Human- and machine-stable requirement name.
    pub name: String,
    /// Optional contract or standard revision governing the requirement.
    pub standard: Option<String>,
}

/// Design-owned manufacturing requirement category.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ManufacturingRequirementKind {
    /// Inspection such as AOI, AXI, dimensional, or visual review.
    Inspection,
    /// Electrical, structural, programming, or functional test.
    Test,
    /// Special process such as controlled impedance, coating, or edge plating.
    SpecialProcess,
}

/// Detached signature metadata. Empty by default; signing never changes core identity.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct SignatureEnvelope {
    /// Identifier dispatched to the verification policy, such as `ed25519`.
    pub algorithm: String,
    /// Signer-chosen key label used with the algorithm to replace an earlier signature.
    pub key_id: String,
    /// Canonical textual digest of the release core included in the signed payload.
    pub signed_digest: String,
    /// Embedded verification key for self-contained algorithms; not a trust assertion.
    #[serde(default)]
    pub public_key: Option<String>,
    /// Hexadecimal signature bytes returned by the signer.
    pub signature: String,
}

/// Pluggable signer seam suitable for local keys, HSMs, or remote signing services.
pub trait ReleaseSigner {
    /// Stable signature algorithm identifier.
    fn algorithm(&self) -> &str;
    /// Stable operator-controlled key identity.
    fn key_id(&self) -> &str;
    /// Optional public verification material encoded into the envelope.
    fn public_key(&self) -> Option<Vec<u8>>;
    /// Signs the domain-separated release payload.
    fn sign(&self, payload: &[u8]) -> Result<Vec<u8>, String>;
}

/// Pluggable verifier seam for externally managed signature algorithms and trust policy.
pub trait ReleaseSignatureVerifier {
    /// Verifies one envelope over the supplied domain-separated payload.
    fn verify(&self, envelope: &SignatureEnvelope, payload: &[u8]) -> Result<(), String>;
}

/// Built-in Ed25519 signing key constructed from an explicit 32-byte seed.
pub struct Ed25519ReleaseSigner {
    /// Nonblank operator label returned with each signature.
    key_id: String,
    /// Seed-derived signing key and corresponding public verification key.
    key_pair: Ed25519KeyPair,
}

impl Ed25519ReleaseSigner {
    /// Constructs a deterministic signing key without introducing key-generation policy.
    pub fn from_seed(key_id: impl Into<String>, seed: &[u8]) -> Result<Self, String> {
        let key_id = key_id.into();
        if key_id.trim().is_empty() {
            return Err("Ed25519 key id must not be empty".into());
        }
        let key_pair = Ed25519KeyPair::from_seed_unchecked(seed)
            .map_err(|_| "Ed25519 seed must contain exactly 32 bytes".to_owned())?;
        Ok(Self { key_id, key_pair })
    }

    /// Constructs a key from a 64-character hexadecimal seed.
    pub fn from_seed_hex(key_id: impl Into<String>, seed: &str) -> Result<Self, String> {
        let seed = decode_hex(seed.trim())?;
        Self::from_seed(key_id, &seed)
    }
}

impl ReleaseSigner for Ed25519ReleaseSigner {
    /// Return the built-in Ed25519 algorithm identifier.
    fn algorithm(&self) -> &str {
        "ed25519"
    }

    /// Borrow the label supplied when the signing key was constructed.
    fn key_id(&self) -> &str {
        &self.key_id
    }

    /// Copy the raw Ed25519 public key bytes for the envelope.
    fn public_key(&self) -> Option<Vec<u8>> {
        Some(self.key_pair.public_key().as_ref().to_vec())
    }

    /// Sign the supplied payload and return the raw Ed25519 signature.
    fn sign(&self, payload: &[u8]) -> Result<Vec<u8>, String> {
        Ok(self.key_pair.sign(payload).as_ref().to_vec())
    }
}

/// Built-in verifier for self-contained Ed25519 signature envelopes.
#[derive(Clone, Copy, Debug, Default)]
pub struct Ed25519ReleaseVerifier;

impl ReleaseSignatureVerifier for Ed25519ReleaseVerifier {
    /// Decode the embedded key and signature and check the payload under Ed25519.
    /// The caller supplies any trust decision about the key owner.
    fn verify(&self, envelope: &SignatureEnvelope, payload: &[u8]) -> Result<(), String> {
        if envelope.algorithm != "ed25519" {
            return Err(format!(
                "unsupported signature algorithm {}",
                envelope.algorithm
            ));
        }
        let public_key = envelope
            .public_key
            .as_deref()
            .ok_or_else(|| "Ed25519 envelope has no public key".to_owned())
            .and_then(decode_hex)?;
        let signature = decode_hex(&envelope.signature)?;
        UnparsedPublicKey::new(&ED25519, public_key)
            .verify(payload, &signature)
            .map_err(|_| format!("invalid Ed25519 signature from {}", envelope.key_id))
    }
}

/// Resource bounds applied while reading a release ZIP.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ReleaseArchiveLimits {
    /// Maximum byte length of the entire ZIP container, including headers and metadata.
    pub maximum_archive_bytes: u64,
    /// Maximum declared directory entry count, checked before loading individual files.
    pub maximum_entries: usize,
    /// Maximum uncompressed size of any one file.
    pub maximum_file_bytes: u64,
    /// Maximum aggregate uncompressed size of all files.
    pub maximum_total_bytes: u64,
    /// Maximum uncompressed-to-compressed ratio accepted for a nonempty file.
    pub maximum_compression_ratio: u64,
}

impl Default for ReleaseArchiveLimits {
    /// Permit 4,096 entries, 64 MiB per file, 1 GiB each for the container and expanded
    /// total, and up to 100 expanded bytes per compressed byte.
    fn default() -> Self {
        Self {
            maximum_archive_bytes: 1024 * 1024 * 1024,
            maximum_entries: 4_096,
            maximum_file_bytes: 64 * 1024 * 1024,
            maximum_total_bytes: 1024 * 1024 * 1024,
            maximum_compression_ratio: 100,
        }
    }
}

/// Low-friction release identity and policy choices.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ManufacturingReleaseOptions {
    /// Product label trimmed during construction and required to be nonempty.
    pub product: String,
    /// Release revision used with the product to identify the canonical assembly data.
    pub revision: String,
    /// Nonblank label identifying the manufacturing configuration.
    pub variant: String,
    /// Optional source-control reference. Blank values become absent.
    pub source_revision: Option<String>,
    /// Validated coordinate convention retained in the core and used for single-board assembly.
    pub coordinate_frame: CoordinateFrame2,
    /// Standard identifiers trimmed, sorted and deduplicated during construction.
    pub standards: Vec<String>,
    /// Factory-facing requirements sorted and deduplicated after trimming their names and standards.
    pub requirements: Vec<ManufacturingRequirement>,
    /// Caller declaration. A provided artifact must resolve in the bundle.
    pub mixed_signal_evidence: OptionalEvidenceStatus,
}

impl ManufacturingReleaseOptions {
    /// Opinionated defaults requiring only an existing semantic document.
    pub fn for_document(document: &SemanticDocument) -> Self {
        Self {
            product: document.circuit.id.as_str().into(),
            revision: format!("design-{}", document.design_revision.value()),
            variant: "default".into(),
            source_revision: None,
            coordinate_frame: CoordinateFrame2::board_default(),
            standards: Vec::new(),
            requirements: Vec::new(),
            mixed_signal_evidence: OptionalEvidenceStatus::NotRequired {
                reason: "no release-specific mixed-signal certification requirement declared"
                    .into(),
            },
        }
    }
}

/// Unsigned release metadata and artifact identities. Detached signatures are stored in the envelope.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ManufacturingReleaseCore {
    /// Manifest family checked against [`MANUFACTURING_RELEASE_SCHEMA`] during replay.
    pub schema: String,
    /// Manifest revision checked against [`MANUFACTURING_RELEASE_VERSION`].
    pub version: u32,
    /// Trimmed product label from the release options.
    pub product: String,
    /// Trimmed manufacturing revision, independent of the schema revision.
    pub revision: String,
    /// Trimmed manufacturing configuration label.
    pub variant: String,
    /// HyperCircuit package name and version of the writer.
    pub generated_by: String,
    /// Optional revision of the authored source.
    pub source_revision: Option<String>,
    /// Coordinate convention declared for this release.
    pub coordinate_frame: CoordinateFrame2,
    /// Sorted, unique, nonblank standard identifiers emitted by the writer.
    pub standards: Vec<String>,
    /// Normalized factory requirements supplied by the design owner.
    pub requirements: Vec<ManufacturingRequirement>,
    /// Identifier of the profile reported by HyperDRC.
    pub capability_profile_id: String,
    /// Revision of the HyperDRC profile used for readiness checks.
    pub capability_profile_revision: String,
    /// Lowercase SHA-256 profile digest replayed against DRC evidence and each
    /// coverage record. The bundle does not contain the original profile bytes.
    pub capability_profile_digest: String,
    /// SHA-256 of the packaged fabrication manifest bytes.
    pub fabrication_manifest_digest: PackageDigest,
    /// SHA-256 over assembly entries in lexical path order, framing each path with its big-endian u64 length.
    pub assembly_digest: PackageDigest,
    /// SHA-256 of the compact JSON DRC evidence file.
    pub drc_report_digest: PackageDigest,
    /// SHA-256 of compact JSON for the semantic document’s design-intent field alone.
    pub design_intent_digest: PackageDigest,
    /// Declared status and optional file for mixed-signal certification.
    pub mixed_signal_evidence: OptionalEvidenceStatus,
    /// Status of the design-for-test intent file emitted from the document.
    pub test_evidence: OptionalEvidenceStatus,
    /// Portable path of the optional panel JSON.
    pub panel_definition: Option<String>,
    /// True when the report supplied no release blockers.
    pub release_clean: bool,
    /// Rendered blocker kinds and counts from the originating release report.
    /// The CAM entry counts issues across files. To recover file-specific
    /// diagnostics, replay the packaged fabrication files with
    /// [`FabricationCamRoundTripReport::from_files`].
    pub release_blockers: Vec<String>,
    /// Ordered descriptors of the payload files. The manifest is stored separately.
    pub artifacts: ArtifactCatalog,
}

impl ManufacturingReleaseCore {
    /// Check the artifact catalog and encode compact JSON in the stored order.
    /// An invalid public digest can fail serialization. This operation leaves
    /// payload and evidence checks to [`ManufacturingReleaseBundle::verify`].
    pub fn canonical_bytes(&self) -> Result<Vec<u8>, ManufacturingReleaseError> {
        self.artifacts.validate()?;
        serde_json::to_vec(self).map_err(ManufacturingReleaseError::ManifestJson)
    }

    /// Hash the canonical core bytes, excluding detached signatures. Propagate any
    /// catalog or serialization error before issuing a release identity.
    pub fn digest(&self) -> Result<PackageDigest, ManufacturingReleaseError> {
        Ok(PackageDigest::sha256(&self.canonical_bytes()?))
    }
}

/// Serialized manifest envelope with optional detached signatures.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ManufacturingReleaseManifest {
    /// Unsigned content whose compact serialized bytes determine the release identity.
    pub core: ManufacturingReleaseCore,
    /// Digest checked before signatures and evidence are verified.
    pub core_digest: PackageDigest,
    /// Detached envelopes, empty for the default unsigned release.
    pub signatures: Vec<SignatureEnvelope>,
}

/// Exact bundle files and their verified manifest.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ManufacturingReleaseBundle {
    /// Decoded envelope. After public mutation, call [`Self::verify`] to replay its checks.
    pub manifest: ManufacturingReleaseManifest,
    /// Exact payload and manifest bytes keyed by portable path.
    pub files: BTreeMap<String, Vec<u8>>,
}

/// High-level deterministic release comparison.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ManufacturingReleaseDifference {
    /// Manifest envelopes and all exact artifact bytes are identical.
    Identical,
    /// The immutable core is identical; only detached signature envelopes differ.
    SignatureOnly,
    /// Artifact bytes and design intent match; release metadata differs.
    MetadataOnly,
    /// Design intent matches, but one or more produced artifact bytes differ.
    ArtifactOnly,
    /// Canonical design intent differs.
    Semantic,
}

/// Failure to construct, verify, or write a release.
#[derive(Debug)]
pub enum ManufacturingReleaseError {
    /// Building the design release report failed.
    Release(
        /// Source stage and its original evidence.
        ReleaseError,
    ),
    /// The artifact inventory violates a naming, ordering or digest rule.
    Catalog(
        /// Catalog diagnostic identifying the path.
        ArtifactCatalogError,
    ),
    /// A file required by the release is missing.
    MissingArtifact(
        /// Required artifact path.
        String,
    ),
    /// The bundle contains an unlisted file.
    UnexpectedArtifact(
        /// Unexpected artifact path.
        String,
    ),
    /// File length or digest disagrees with its descriptor.
    ArtifactMismatch(
        /// Path of the mismatched file.
        String,
    ),
    /// The core digest or manifest bytes disagree with the retained manifest.
    ManifestMismatch,
    /// Release input, configuration or filesystem processing failed.
    Io(
        /// Diagnostic from the failing operation.
        String,
    ),
    /// An operating-system operation failed on a release path.
    Filesystem {
        /// Attempted operation, such as reading or inspecting a file.
        operation: &'static str,
        /// Path supplied to the filesystem operation.
        path: PathBuf,
        /// Original error, including the platform error code when available.
        source: std::io::Error,
    },
    /// The source design failed semantic serialization or validated re-import.
    SemanticDocument(
        /// Interchange failure from the canonical semantic document.
        crate::SemanticInterchangeError,
    ),
    /// The packaged fabrication manifest failed decoding or version admission.
    FabricationManifest(
        /// Failure reported by the fabrication manifest reader.
        crate::FabricationManifestError,
    ),
    /// Panel assembly, test access expansion or drawing output failed.
    Panel(
        /// Owning panel diagnostic, including its original geometry or projection cause.
        crate::PanelIssue,
    ),
    /// The manufacturing frame is inconsistent.
    CoordinateFrame(
        /// Geometry convention rejected during release construction or replay.
        crate::CoordinateTransformError,
    ),
    /// Manifest encoding or decoding failed.
    ManifestJson(
        /// JSON codec diagnostic with an input location when available.
        serde_json::Error,
    ),
    /// HyperDRC evidence could not be encoded for the bundle.
    DrcEvidenceJson(
        /// Source diagnostic, including a nonfinite finding coordinate or area.
        serde_json::Error,
    ),
    /// The release uses an unrecognized schema or version.
    UnsupportedManifest,
    /// Packaged evidence could not be constructed or reconciled.
    Evidence(
        /// Evidence check and its observed failure.
        String,
    ),
    /// Signing or verification of a signature envelope failed.
    Signature(
        /// Signature diagnostic.
        String,
    ),
    /// The ZIP codec failed while opening, reading or writing the container or an entry.
    Zip {
        /// Failed operation, including the entry name or index when known.
        context: String,
        /// Original codec error, including I/O and checksum failures.
        source: zip::result::ZipError,
    },
    /// The archive violates a release format rule.
    Archive(
        /// Archive diagnostic.
        String,
    ),
    /// An archive exceeds a configured read limit.
    ArchiveLimit(
        /// Limit diagnostic.
        String,
    ),
}

impl Display for ManufacturingReleaseError {
    /// Show the failing path or document and its underlying diagnostic when available.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Filesystem {
                operation,
                path,
                source,
            } => write!(formatter, "cannot {operation} {}: {source}", path.display()),
            Self::Zip { context, source } => write!(formatter, "{context}: {source}"),
            Self::ManifestJson(error) => {
                write!(formatter, "invalid manufacturing release manifest: {error}")
            }
            Self::DrcEvidenceJson(error) => {
                write!(
                    formatter,
                    "cannot encode HyperDRC release evidence: {error}"
                )
            }
            Self::Panel(error) => write!(formatter, "release panel: {error}"),
            Self::CoordinateFrame(error) => {
                write!(formatter, "invalid release coordinate frame: {error}")
            }
            Self::SemanticDocument(error) => {
                write!(formatter, "invalid release semantic document: {error}")
            }
            Self::FabricationManifest(error) => {
                write!(formatter, "invalid release fabrication manifest: {error}")
            }
            _ => write!(formatter, "{self:?}"),
        }
    }
}

impl std::error::Error for ManufacturingReleaseError {
    /// Expose the original typed failure for filesystem, parser, frame and release-stage errors.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Release(error) => Some(error),
            Self::Catalog(error) => Some(error),
            Self::Zip { source, .. } => Some(source),
            Self::ManifestJson(error) | Self::DrcEvidenceJson(error) => Some(error),
            Self::Filesystem { source, .. } => Some(source),
            Self::SemanticDocument(error) => Some(error),
            Self::FabricationManifest(error) => Some(error),
            Self::CoordinateFrame(error) => Some(error),
            Self::Panel(error) => Some(error),
            _ => None,
        }
    }
}

impl ManufacturingReleaseError {
    /// Attach an entry or container operation to the original codec failure.
    fn zip(context: String, source: impl Into<zip::result::ZipError>) -> Self {
        Self::Zip {
            context,
            source: source.into(),
        }
    }

    /// Retain the failed operation and its path alongside the native I/O error.
    fn filesystem(operation: &'static str, path: &Path, source: std::io::Error) -> Self {
        Self::Filesystem {
            operation,
            path: path.to_owned(),
            source,
        }
    }
}

impl From<ReleaseError> for ManufacturingReleaseError {
    /// Keep the stage error when reporting a bundle construction failure.
    fn from(value: ReleaseError) -> Self {
        Self::Release(value)
    }
}

impl From<ArtifactCatalogError> for ManufacturingReleaseError {
    /// Keep the catalog admission error and its offending path.
    fn from(value: ArtifactCatalogError) -> Self {
        Self::Catalog(value)
    }
}

impl SemanticDocument {
    /// Builds a complete unsigned-by-default release solely through library APIs.
    pub fn build_manufacturing_release(
        &self,
        release: ManufacturingReleaseOptions,
        reporting: ReleaseOptions,
    ) -> Result<ManufacturingReleaseBundle, ManufacturingReleaseError> {
        let report = self.release_report(reporting)?;
        ManufacturingReleaseBundle::from_report(self, &report, release)
    }
}

/// Map the native file kind to the catalog role used for writing and replay.
/// The fabrication inventory retains the X2 versus X3 distinction.
fn fabrication_role(kind: FabricationFileKind) -> ReleaseArtifactRole {
    match kind {
        FabricationFileKind::GerberX2 | FabricationFileKind::GerberX3 => {
            ReleaseArtifactRole::Gerber
        }
        FabricationFileKind::GerberJob => ReleaseArtifactRole::GerberJob,
        FabricationFileKind::Excellon => ReleaseArtifactRole::Drill,
        FabricationFileKind::Ipc356 => ReleaseArtifactRole::Netlist,
        FabricationFileKind::Manifest => ReleaseArtifactRole::FabricationManifest,
    }
}

impl ManufacturingReleaseBundle {
    /// Verify a release using the built-in signature verifier. A final `zip`
    /// extension (ASCII case insensitive) selects [`Self::read_zip`] with
    /// default archive limits. All other names, including the bare filename
    /// `.zip`, select [`Self::read_directory`] and its catalog-only reads.
    /// A verified bundle may still have release blockers. Check
    /// `manifest.core.release_clean` before treating the design as ready.
    pub fn read_path(path: &Path) -> Result<Self, ManufacturingReleaseError> {
        if path
            .extension()
            .is_some_and(|extension| extension.eq_ignore_ascii_case("zip"))
        {
            Self::read_zip(path)
        } else {
            Self::read_directory(path)
        }
    }

    /// Use the same transport selection and limits as [`Self::read_path`].
    /// Check integrity and evidence, then ask the supplied verifier to
    /// validate each signature. An unsigned bundle makes no verifier calls.
    pub fn read_path_with_signature_verifier(
        path: &Path,
        verifier: &dyn ReleaseSignatureVerifier,
    ) -> Result<Self, ManufacturingReleaseError> {
        if path
            .extension()
            .is_some_and(|extension| extension.eq_ignore_ascii_case("zip"))
        {
            Self::read_zip_with_signature_verifier(path, verifier)
        } else {
            Self::read_directory_with_signature_verifier(path, verifier)
        }
    }

    /// Write a deterministic ZIP for a final `zip` extension (ASCII case
    /// insensitive), otherwise write the bundle files to a directory.
    /// As in [`Self::read_path`], the name alone selects the transport.
    /// Both writers check integrity and evidence. A write error may leave
    /// partial output. Directory writes preserve unrelated files.
    pub fn write_path(&self, path: &Path) -> Result<(), ManufacturingReleaseError> {
        if path
            .extension()
            .is_some_and(|extension| extension.eq_ignore_ascii_case("zip"))
        {
            self.write_zip(path)
        } else {
            self.write_directory(path)
        }
    }

    /// Package an existing report for its board-bearing source document.
    /// Reject an unsupported retained fabrication header or stale integrity
    /// findings before copying fabrication files. Replay checks the board ID,
    /// projected Job dimensions, catalog roles and selected blocker counts.
    /// Supply the complete default HyperDRC plan in execution order. Subset
    /// runs are suitable for investigation outside a manufacturing release.
    /// Nonfinite finding geometry prevents packaging and returns
    /// [`ManufacturingReleaseError::DrcEvidenceJson`] with the codec error.
    /// Supply the matching report. Two designs can share an identifier
    /// and projected dimensions while differing in copper geometry.
    /// Regenerate the report after editing the design.
    pub fn from_report(
        document: &SemanticDocument,
        report: &ReleaseReport,
        mut options: ManufacturingReleaseOptions,
    ) -> Result<Self, ManufacturingReleaseError> {
        let pcb = document.pcb.as_ref().ok_or(ReleaseError::MissingPcb)?;
        options
            .coordinate_frame
            .validate()
            .map_err(ManufacturingReleaseError::CoordinateFrame)?;
        options.product = options.product.trim().to_owned();
        options.revision = options.revision.trim().to_owned();
        options.variant = options.variant.trim().to_owned();
        if options.product.is_empty() || options.revision.is_empty() || options.variant.is_empty() {
            return Err(ManufacturingReleaseError::Io(
                "release product, revision, and variant must not be empty".into(),
            ));
        }
        options.source_revision = options
            .source_revision
            .map(|revision| revision.trim().to_owned())
            .filter(|revision| !revision.is_empty());
        options.standards = options
            .standards
            .into_iter()
            .map(|standard| standard.trim().to_owned())
            .filter(|standard| !standard.is_empty())
            .collect();
        options.standards.sort();
        options.standards.dedup();
        for requirement in &mut options.requirements {
            requirement.name = requirement.name.trim().to_owned();
            requirement.standard = requirement
                .standard
                .take()
                .map(|standard| standard.trim().to_owned())
                .filter(|standard| !standard.is_empty());
            if requirement.name.trim().is_empty() {
                return Err(ManufacturingReleaseError::Io(
                    "manufacturing requirement names must not be empty".into(),
                ));
            }
        }
        options.requirements.sort();
        options.requirements.dedup();
        let mut files = BTreeMap::new();
        let mut descriptors = Vec::new();
        let semantic_document = document
            .to_json_pretty()
            .map_err(ManufacturingReleaseError::SemanticDocument)?
            .into_bytes();
        descriptors.push(ReleaseArtifactDescriptor::from_bytes(
            MANUFACTURING_RELEASE_SEMANTIC_DOCUMENT_PATH,
            ReleaseArtifactRole::SemanticDocument,
            &semantic_document,
        )?);
        files.insert(
            MANUFACTURING_RELEASE_SEMANTIC_DOCUMENT_PATH.into(),
            semantic_document,
        );
        let integrity = report.fabrication.verify_integrity();
        if let Some(error) = integrity.iter().find_map(|issue| match issue {
            FabricationIntegrityIssue::Manifest(error) => Some(error),
            _ => None,
        }) {
            return Err(ManufacturingReleaseError::FabricationManifest(
                error.clone(),
            ));
        }
        if integrity != report.fabrication_integrity {
            return Err(ManufacturingReleaseError::Evidence(
                "fabrication integrity findings differ from the retained report".into(),
            ));
        }
        for file in &report.fabrication.files {
            let path = format!("fabrication/{}", file.name);
            let role = fabrication_role(file.kind);
            descriptors.push(ReleaseArtifactDescriptor::from_bytes(
                path.clone(),
                role,
                &file.bytes,
            )?);
            files.insert(path, file.bytes.clone());
        }
        let assembly_files = [
            (
                "assembly/bom.csv",
                ReleaseArtifactRole::Bom,
                report.assembly.bom_csv().into_bytes(),
            ),
            (
                "assembly/pick-and-place.csv",
                ReleaseArtifactRole::PickAndPlace,
                report.assembly.pick_and_place_csv().into_bytes(),
            ),
            (
                "assembly/dnp.csv",
                ReleaseArtifactRole::AssemblyData,
                report.assembly.dnp_csv().into_bytes(),
            ),
        ];
        for (path, role, bytes) in assembly_files {
            descriptors.push(ReleaseArtifactDescriptor::from_bytes(path, role, &bytes)?);
            files.insert(path.into(), bytes);
        }
        let release_identity = format!("{}@{}", options.product, options.revision);
        let canonical_assembly_data = if let Some(panel) = &document.panel {
            report
                .assembly
                .canonical_v2_for_panel(release_identity, panel, &pcb.id)
                .map_err(ManufacturingReleaseError::Panel)?
        } else {
            report.assembly.canonical_v2(
                release_identity,
                options.coordinate_frame.clone(),
                None,
                None,
            )
        };
        let canonical_assembly = serde_json::to_string_pretty(&canonical_assembly_data)
            .expect("canonical assembly data is infallibly serializable");
        let canonical_assembly_path = "assembly/assembly-v2.json";
        descriptors.push(ReleaseArtifactDescriptor::from_bytes(
            canonical_assembly_path,
            ReleaseArtifactRole::AssemblyData,
            canonical_assembly.as_bytes(),
        )?);
        files.insert(
            canonical_assembly_path.into(),
            canonical_assembly.into_bytes(),
        );
        let canonical_schema_path = "assembly/assembly-v2.schema.json";
        let canonical_schema =
            serde_json::to_vec_pretty(&crate::AssemblyOutputs::canonical_v2_json_schema())
                .expect("assembly JSON Schema is infallibly serializable");
        descriptors.push(ReleaseArtifactDescriptor::from_bytes(
            canonical_schema_path,
            ReleaseArtifactRole::Other("json-schema".into()),
            &canonical_schema,
        )?);
        files.insert(canonical_schema_path.into(), canonical_schema);
        for (document_kind, path) in [
            (AssemblyCsvDocument::Bom, "assembly/bom.csv.dialect.json"),
            (
                AssemblyCsvDocument::PickAndPlace,
                "assembly/pick-and-place.csv.dialect.json",
            ),
            (AssemblyCsvDocument::Dnp, "assembly/dnp.csv.dialect.json"),
        ] {
            let bytes =
                serde_json::to_vec_pretty(&crate::AssemblyOutputs::csv_dialect(document_kind))
                    .expect("assembly CSV dialect is infallibly serializable");
            descriptors.push(ReleaseArtifactDescriptor::from_bytes(
                path,
                ReleaseArtifactRole::AssemblyData,
                &bytes,
            )?);
            files.insert(path.into(), bytes);
        }
        /// Borrow the report fields written to the release’s DRC evidence artifact.
        #[derive(Serialize)]
        struct DrcEvidence<'a> {
            /// Name of the profile selected for the report.
            capability_profile_id: &'a str,
            /// Revision reported by the selected profile.
            capability_profile_revision: &'a str,
            /// Digest that each coverage record must cite.
            capability_profile_digest: &'a str,
            /// Per-check execution disposition and policy evidence.
            coverage: &'a hyperdrc::CheckCoverage,
            /// Native design-for-test coverage from the report.
            test_coverage: &'a hyperdrc::NativeTestCoverageReport,
            /// Findings in report order, including their severity and subjects.
            violations: &'a [hyperdrc::Violation],
        }
        let drc_bytes = serde_json::to_vec(&DrcEvidence {
            capability_profile_id: &report.drc.capability_profile_id,
            capability_profile_revision: &report.drc.capability_profile_revision,
            capability_profile_digest: &report.drc.capability_profile_digest,
            coverage: &report.drc.coverage,
            test_coverage: &report.drc.test_coverage,
            violations: &report.drc.violations,
        })
        .map_err(ManufacturingReleaseError::DrcEvidenceJson)?;
        descriptors.push(ReleaseArtifactDescriptor::from_bytes(
            "evidence/hyperdrc.json",
            ReleaseArtifactRole::DrcReport,
            &drc_bytes,
        )?);
        files.insert("evidence/hyperdrc.json".into(), drc_bytes.clone());

        let fabrication_manifest_bytes = report
            .fabrication
            .files
            .iter()
            .find(|file| file.kind == FabricationFileKind::Manifest)
            .map(|file| file.bytes.as_slice())
            .ok_or_else(|| {
                ManufacturingReleaseError::MissingArtifact("fabrication manifest".into())
            })?;
        let assembly_digest = {
            let mut bytes = Vec::new();
            for (path, file) in files
                .iter()
                .filter(|(path, _)| path.starts_with("assembly/"))
            {
                bytes.extend_from_slice(&(path.len() as u64).to_be_bytes());
                bytes.extend_from_slice(path.as_bytes());
                bytes.extend_from_slice(file);
            }
            PackageDigest::sha256(&bytes)
        };
        let design_intent_bytes = serde_json::to_vec(&document.design_intent)
            .expect("design intent is infallibly serializable");
        let test_evidence = if document.test_intent == Default::default() {
            OptionalEvidenceStatus::NotRequired {
                reason: "no design-for-test requirements declared".into(),
            }
        } else {
            let path = "test/test-intent.json";
            let bytes = serde_json::to_vec_pretty(&document.test_intent)
                .expect("test intent is infallibly serializable");
            descriptors.push(ReleaseArtifactDescriptor::from_bytes(
                path,
                ReleaseArtifactRole::TestIntent,
                &bytes,
            )?);
            files.insert(path.into(), bytes);
            if let Some(panel) = &document.panel {
                let panel_access = panel
                    .panelize_test_access(&pcb.id, &document.test_intent)
                    .map_err(ManufacturingReleaseError::Panel)?;
                let panel_path = "test/panel-test-access.json";
                let panel_bytes = serde_json::to_vec_pretty(&panel_access)
                    .expect("panel test access is infallibly serializable");
                descriptors.push(ReleaseArtifactDescriptor::from_bytes(
                    panel_path,
                    ReleaseArtifactRole::TestIntent,
                    &panel_bytes,
                )?);
                files.insert(panel_path.into(), panel_bytes);
            }
            OptionalEvidenceStatus::Provided {
                artifact: path.into(),
            }
        };
        let panel_definition = if let Some(panel) = &document.panel {
            let json_path = "panel/panel.json";
            let json =
                serde_json::to_vec_pretty(panel).expect("panel intent is infallibly serializable");
            descriptors.push(ReleaseArtifactDescriptor::from_bytes(
                json_path,
                ReleaseArtifactRole::PanelDefinition,
                &json,
            )?);
            files.insert(json_path.into(), json);
            let svg_path = "panel/panel.svg";
            let svg = panel.to_svg().map_err(ManufacturingReleaseError::Panel)?;
            descriptors.push(ReleaseArtifactDescriptor::from_bytes(
                svg_path,
                ReleaseArtifactRole::Drawing,
                svg.as_bytes(),
            )?);
            files.insert(svg_path.into(), svg.into_bytes());
            Some(json_path.into())
        } else {
            None
        };
        let release_schema = include_bytes!("../schemas/manufacturing-release-v1.schema.json");
        descriptors.push(ReleaseArtifactDescriptor::from_bytes(
            MANUFACTURING_RELEASE_JSON_SCHEMA_PATH,
            ReleaseArtifactRole::Other("json-schema".into()),
            release_schema,
        )?);
        files.insert(
            MANUFACTURING_RELEASE_JSON_SCHEMA_PATH.into(),
            release_schema.to_vec(),
        );
        let artifacts = ArtifactCatalog::new(descriptors)?;
        let release_blockers = report
            .release_blockers()
            .into_iter()
            .map(|blocker| format!("{blocker:?}"))
            .collect::<Vec<_>>();
        let core = ManufacturingReleaseCore {
            schema: MANUFACTURING_RELEASE_SCHEMA.into(),
            version: MANUFACTURING_RELEASE_VERSION,
            product: options.product,
            revision: options.revision,
            variant: options.variant,
            generated_by: format!("hypercircuit/{}", env!("CARGO_PKG_VERSION")),
            source_revision: options.source_revision,
            coordinate_frame: options.coordinate_frame,
            standards: options.standards,
            requirements: options.requirements,
            capability_profile_id: report.drc.capability_profile_id.clone(),
            capability_profile_revision: report.drc.capability_profile_revision.clone(),
            capability_profile_digest: report.drc.capability_profile_digest.clone(),
            fabrication_manifest_digest: PackageDigest::sha256(fabrication_manifest_bytes),
            assembly_digest,
            drc_report_digest: PackageDigest::sha256(&drc_bytes),
            design_intent_digest: PackageDigest::sha256(&design_intent_bytes),
            mixed_signal_evidence: options.mixed_signal_evidence,
            test_evidence,
            panel_definition,
            release_clean: release_blockers.is_empty(),
            release_blockers,
            artifacts,
        };
        let manifest = ManufacturingReleaseManifest {
            core_digest: core.digest()?,
            core,
            signatures: Vec::new(),
        };
        let manifest_bytes = serde_json::to_vec_pretty(&manifest)
            .map_err(ManufacturingReleaseError::ManifestJson)?;
        files.insert(MANUFACTURING_RELEASE_MANIFEST_PATH.into(), manifest_bytes);
        let bundle = Self { manifest, files };
        bundle.verify()?;
        Ok(bundle)
    }

    /// Check integrity, sign the domain-separated digest, and replace an envelope with
    /// the same algorithm and key ID. Signing does not replay evidence or establish trust.
    pub fn sign_with(
        &mut self,
        signer: &dyn ReleaseSigner,
    ) -> Result<(), ManufacturingReleaseError> {
        self.verify_integrity()?;
        let algorithm = signer.algorithm().trim();
        let key_id = signer.key_id().trim();
        if algorithm.is_empty() || key_id.is_empty() {
            return Err(ManufacturingReleaseError::Signature(
                "signature algorithm and key id must not be empty".into(),
            ));
        }
        let signed_digest = self.manifest.core_digest.canonical_text();
        let payload = signature_payload(&signed_digest);
        let envelope = SignatureEnvelope {
            algorithm: algorithm.into(),
            key_id: key_id.into(),
            signed_digest,
            public_key: signer.public_key().map(|bytes| encode_hex(&bytes)),
            signature: encode_hex(
                &signer
                    .sign(&payload)
                    .map_err(ManufacturingReleaseError::Signature)?,
            ),
        };
        self.manifest.signatures.retain(|existing| {
            existing.algorithm != envelope.algorithm || existing.key_id != envelope.key_id
        });
        self.manifest.signatures.push(envelope);
        self.manifest.signatures.sort_by(|left, right| {
            (&left.algorithm, &left.key_id).cmp(&(&right.algorithm, &right.key_id))
        });
        self.refresh_manifest_file()?;
        self.verify_integrity()
    }

    /// Verifies manifest, artifact bytes, and built-in Ed25519 signatures.
    pub fn verify(&self) -> Result<(), ManufacturingReleaseError> {
        self.verify_with_signature_verifier(&Ed25519ReleaseVerifier)
    }

    /// Verifies all integrity rules and delegates every signature to a caller policy.
    pub fn verify_with_signature_verifier(
        &self,
        verifier: &dyn ReleaseSignatureVerifier,
    ) -> Result<(), ManufacturingReleaseError> {
        self.verify_integrity()?;
        self.verify_evidence()?;
        for envelope in &self.manifest.signatures {
            let expected_digest = self.manifest.core_digest.canonical_text();
            if envelope.signed_digest != expected_digest {
                return Err(ManufacturingReleaseError::Signature(format!(
                    "signature {}:{} names digest {} instead of {}",
                    envelope.algorithm, envelope.key_id, envelope.signed_digest, expected_digest
                )));
            }
            verifier
                .verify(envelope, &signature_payload(&expected_digest))
                .map_err(ManufacturingReleaseError::Signature)?;
        }
        Ok(())
    }

    /// Check schema identities, replay the semantic document and require one
    /// fabrication manifest for its PCB. Match the fabrication directory to
    /// the inventory and catalog roles. Compare Job dimensions and layer
    /// materials to the semantic PCB in the declared source unit.
    /// Reconcile fabrication integrity,
    /// production and connectivity omissions, CAM and selected DRC counts.
    /// Check assembly and optional files. A consistent release can still
    /// have blockers. Use [`Self::verify`] for catalog integrity and signatures.
    pub fn verify_evidence(&self) -> Result<(), ManufacturingReleaseError> {
        if self.manifest.core.schema != MANUFACTURING_RELEASE_SCHEMA
            || self.manifest.core.version != MANUFACTURING_RELEASE_VERSION
        {
            return Err(ManufacturingReleaseError::UnsupportedManifest);
        }
        self.manifest
            .core
            .coordinate_frame
            .validate()
            .map_err(ManufacturingReleaseError::CoordinateFrame)?;
        if self.manifest.core.release_clean != self.manifest.core.release_blockers.is_empty() {
            return Err(ManufacturingReleaseError::Evidence(
                "release_clean must exactly reflect whether release_blockers is empty".into(),
            ));
        }

        let release_schema = required_file(&self.files, MANUFACTURING_RELEASE_JSON_SCHEMA_PATH)?;
        if release_schema != include_bytes!("../schemas/manufacturing-release-v1.schema.json") {
            return Err(ManufacturingReleaseError::Evidence(
                "packaged manufacturing-release JSON Schema differs from the committed schema"
                    .into(),
            ));
        }
        let schema: serde_json::Value =
            serde_json::from_slice(release_schema).map_err(|error| {
                ManufacturingReleaseError::Evidence(format!(
                    "packaged manufacturing-release JSON Schema is invalid JSON: {error}"
                ))
            })?;
        if schema["properties"]["core"]["properties"]["version"]["const"]
            != MANUFACTURING_RELEASE_VERSION
            || schema["properties"]["core"]["properties"]["schema"]["const"]
                != MANUFACTURING_RELEASE_SCHEMA
        {
            return Err(ManufacturingReleaseError::Evidence(
                "packaged manufacturing-release JSON Schema targets another schema/version".into(),
            ));
        }

        let semantic_bytes =
            required_file(&self.files, MANUFACTURING_RELEASE_SEMANTIC_DOCUMENT_PATH)?;
        let semantic_text = std::str::from_utf8(semantic_bytes).map_err(|error| {
            ManufacturingReleaseError::Evidence(format!(
                "canonical semantic document is not UTF-8: {error}"
            ))
        })?;
        let semantic = SemanticDocument::from_json(semantic_text)
            .map_err(ManufacturingReleaseError::SemanticDocument)?;
        let pcb = semantic.pcb.as_ref().ok_or(ReleaseError::MissingPcb)?;
        let intent = serde_json::to_vec(&semantic.design_intent)
            .expect("design intent is infallibly serializable");
        if PackageDigest::sha256(&intent) != self.manifest.core.design_intent_digest {
            return Err(ManufacturingReleaseError::Evidence(
                "semantic re-import design-intent digest differs from the release core".into(),
            ));
        }

        self.verify_drc_evidence()?;
        self.verify_fabrication_evidence(pcb)?;
        self.verify_assembly_evidence()?;
        self.verify_optional_evidence_references()?;
        Ok(())
    }

    /// Check the profile identity, default plan and contiguous finding batches.
    /// Verify each reported total and profile-bound quantized finding digest.
    /// Reconcile uncertain or unexplained skipped checks and errors with the core.
    /// The bundle lacks the original profile bytes needed to recompute its digest.
    fn verify_drc_evidence(&self) -> Result<(), ManufacturingReleaseError> {
        let core = &self.manifest.core;
        let context = crate::workflow::release_finding_context(
            &core.capability_profile_id,
            &core.capability_profile_revision,
            &core.capability_profile_digest,
        )
        .map_err(ManufacturingReleaseError::Evidence)?;
        let bytes = required_file(&self.files, "evidence/hyperdrc.json")?;
        if PackageDigest::sha256(bytes) != self.manifest.core.drc_report_digest {
            return Err(ManufacturingReleaseError::Evidence(
                "HyperDRC evidence digest differs from the release core".into(),
            ));
        }
        // Keep decimals in the original finding tokens until HyperDRC
        // can round them directly. A generic JSON tree can lose one ULP.
        let text = std::str::from_utf8(bytes).map_err(|error| {
            ManufacturingReleaseError::Evidence(format!("invalid HyperDRC text: {error}"))
        })?;
        let mut evidence =
            crate::json::parse_with_tokens(text, &[], &["violations"]).map_err(|error| {
                ManufacturingReleaseError::Evidence(format!("invalid HyperDRC evidence: {error}"))
            })?;
        for (field, expected) in [
            (
                "capability_profile_id",
                self.manifest.core.capability_profile_id.as_str(),
            ),
            (
                "capability_profile_revision",
                self.manifest.core.capability_profile_revision.as_str(),
            ),
            (
                "capability_profile_digest",
                self.manifest.core.capability_profile_digest.as_str(),
            ),
        ] {
            if evidence[field].as_str() != Some(expected) {
                return Err(ManufacturingReleaseError::Evidence(format!(
                    "HyperDRC evidence field {field} differs from the release core"
                )));
            }
        }
        // Serde can also decode structs from sequences and unit variants
        // from single-key maps. Release records are objects with string tags.
        let checks = evidence["coverage"]["checks"].as_array().ok_or_else(|| {
            ManufacturingReleaseError::Evidence("HyperDRC evidence has no coverage array".into())
        })?;
        if !checks.iter().all(|row| row["status"].is_string()) {
            return Err(ManufacturingReleaseError::Evidence(
                "HyperDRC coverage requires a string status on each record".into(),
            ));
        }
        let coverage: hyperdrc::CheckCoverage = serde_json::from_value(evidence["coverage"].take())
            .map_err(|error| {
                ManufacturingReleaseError::Evidence(format!("invalid HyperDRC coverage: {error}"))
            })?;
        let raw = evidence["violations"].as_str().ok_or_else(|| {
            ManufacturingReleaseError::Evidence("HyperDRC evidence has no violation array".into())
        })?;
        let findings: Vec<&serde_json::value::RawValue> =
            serde_json::from_str(raw).map_err(|error| {
                ManufacturingReleaseError::Evidence(format!("invalid HyperDRC findings: {error}"))
            })?;
        let drc_errors = crate::workflow::validate_release_coverage(
            &coverage,
            &core.capability_profile_digest,
            findings.into_iter().map(|token| {
                hyperdrc::Violation::from_json(token.get(), &context).map_err(|e| e.to_string())
            }),
        )
        .map_err(ManufacturingReleaseError::Evidence)?;
        self.verify_blocker_count("DrcCoverage", coverage.blocking_count())?;
        self.verify_blocker_count("DrcErrors", drc_errors)?;
        Ok(())
    }

    /// Match one board inventory to its complete fabrication directory.
    /// Require unique roles by path and reproduce Job projections from
    /// the semantic layout before interpreting CAM blocker counts.
    /// Recompute the integrity subset and total CAM issue count from
    /// payload bytes. The manifest omits individual CAM diagnostics, so
    /// matching counts cannot establish identical findings.
    /// The catalog digest and any signatures are checked separately.
    fn verify_fabrication_evidence(
        &self,
        pcb: &crate::PcbLayout,
    ) -> Result<(), ManufacturingReleaseError> {
        let board = pcb.id.as_str();
        let mut roles = BTreeMap::new();
        let mut manifest_descriptor = None;
        for descriptor in &self.manifest.core.artifacts.artifacts {
            if descriptor.role == ReleaseArtifactRole::FabricationManifest
                && manifest_descriptor.replace(descriptor).is_some()
            {
                return Err(ManufacturingReleaseError::Evidence(
                    "release has multiple fabrication manifest artifacts".into(),
                ));
            }
            if let Some(name) = descriptor.path.as_str().strip_prefix("fabrication/")
                && roles.insert(name, &descriptor.role).is_some()
            {
                return Err(
                    ArtifactCatalogError::DuplicatePath(descriptor.path.as_str().into()).into(),
                );
            }
        }
        let manifest_descriptor = manifest_descriptor.ok_or_else(|| {
            ManufacturingReleaseError::Evidence(
                "release has no fabrication manifest artifact".into(),
            )
        })?;
        let manifest_bytes = required_file(&self.files, manifest_descriptor.path.as_str())?;
        if PackageDigest::sha256(manifest_bytes) != self.manifest.core.fabrication_manifest_digest {
            return Err(ManufacturingReleaseError::Evidence(
                "fabrication manifest digest differs from the release core".into(),
            ));
        }
        let manifest = FabricationManifest::from_json(manifest_bytes)
            .map_err(ManufacturingReleaseError::FabricationManifest)?;
        if manifest.board != board {
            return Err(ManufacturingReleaseError::Evidence(format!(
                "fabrication board {:?} differs from semantic PCB {board:?}",
                manifest.board
            )));
        }
        let manifest_name = manifest_descriptor
            .path
            .as_str()
            .strip_prefix("fabrication/")
            .ok_or_else(|| {
                ManufacturingReleaseError::Evidence(
                    "fabrication manifest is outside fabrication/".into(),
                )
            })?;
        roles.remove(manifest_name);
        let mut files = vec![FabricationFile {
            name: manifest_name.into(),
            kind: FabricationFileKind::Manifest,
            bytes: manifest_bytes.to_vec(),
        }];
        for entry in &manifest.files {
            let path = format!("fabrication/{}", entry.name);
            if roles.remove(entry.name.as_str()) != Some(&fabrication_role(entry.kind)) {
                return Err(ManufacturingReleaseError::Evidence(format!(
                    "missing, repeated or conflicting fabrication role for {path}"
                )));
            }
            files.push(FabricationFile {
                name: entry.name.clone(),
                kind: entry.kind,
                bytes: required_file(&self.files, &path)?.to_vec(),
            });
        }
        if let Some((name, _)) = roles.first_key_value() {
            return Err(ManufacturingReleaseError::UnexpectedArtifact(format!(
                "fabrication/{name}"
            )));
        }
        // Direct evidence checks can run before outer catalog validation.
        // All declared paths above are distinct and present in self.files.
        if self
            .files
            .keys()
            .filter(|path| path.starts_with("fabrication/"))
            .count()
            != files.len()
        {
            return Err(ManufacturingReleaseError::Evidence(
                "fabrication directory has uncatalogued files".into(),
            ));
        }
        for file in &files {
            if file.kind == FabricationFileKind::GerberJob {
                crate::fabrication::verify_job_dimensions(
                    &file.bytes,
                    pcb,
                    manifest.source_length_unit,
                )?;
            }
        }
        let audit = FabricationCamRoundTripReport::from_files(&files);
        let integrity = audit
            .issues
            .iter()
            .filter(|issue| matches!(issue, FabricationCamRoundTripIssue::Integrity(_)))
            .count();
        self.verify_blocker_count("FabricationIntegrity", integrity)?;
        self.verify_blocker_count(
            "FabricationProductionOmissions",
            manifest.production_omissions.len(),
        )?;
        self.verify_blocker_count(
            "FabricationConnectivityOmissions",
            manifest.connectivity_omissions.len(),
        )?;
        self.verify_blocker_count("CamRoundTrip", audit.issues.len())?;
        Ok(())
    }

    /// Check the packaged schema bytes, assembly format revision and digest over all assembly paths and bytes.
    fn verify_assembly_evidence(&self) -> Result<(), ManufacturingReleaseError> {
        let schema = required_file(&self.files, "assembly/assembly-v2.schema.json")?;
        let expected =
            serde_json::to_vec_pretty(&crate::AssemblyOutputs::canonical_v2_json_schema())
                .expect("assembly JSON Schema is infallibly serializable");
        if schema != expected {
            return Err(ManufacturingReleaseError::Evidence(
                "packaged assembly JSON Schema differs from the library schema".into(),
            ));
        }
        let assembly = required_file(&self.files, "assembly/assembly-v2.json")?;
        let value: serde_json::Value = serde_json::from_slice(assembly).map_err(|error| {
            ManufacturingReleaseError::Evidence(format!(
                "canonical assembly evidence is invalid JSON: {error}"
            ))
        })?;
        if value["version"] != 2 {
            return Err(ManufacturingReleaseError::Evidence(
                "canonical assembly evidence is not schema version 2".into(),
            ));
        }
        let mut digest_bytes = Vec::new();
        for (path, file) in self
            .files
            .iter()
            .filter(|(path, _)| path.starts_with("assembly/"))
        {
            digest_bytes.extend_from_slice(&(path.len() as u64).to_be_bytes());
            digest_bytes.extend_from_slice(path.as_bytes());
            digest_bytes.extend_from_slice(file);
        }
        if PackageDigest::sha256(&digest_bytes) != self.manifest.core.assembly_digest {
            return Err(ManufacturingReleaseError::Evidence(
                "assembly evidence digest differs from the release core".into(),
            ));
        }
        Ok(())
    }

    /// Validate each provided evidence or panel path and require its file to exist.
    fn verify_optional_evidence_references(&self) -> Result<(), ManufacturingReleaseError> {
        for evidence in [
            &self.manifest.core.mixed_signal_evidence,
            &self.manifest.core.test_evidence,
        ] {
            if let OptionalEvidenceStatus::Provided { artifact } = evidence {
                let path = PortableArtifactPath::new(artifact.clone())?;
                required_file(&self.files, path.as_str())?;
            }
        }
        if let Some(panel) = &self.manifest.core.panel_definition {
            let path = PortableArtifactPath::new(panel.clone())?;
            required_file(&self.files, path.as_str())?;
        }
        Ok(())
    }

    /// Require one matching report entry for a positive replayed count, or no entry of that kind for zero.
    fn verify_blocker_count(
        &self,
        kind: &str,
        count: usize,
    ) -> Result<(), ManufacturingReleaseError> {
        let expected = format!("{kind}({count})");
        let retained = self
            .manifest
            .core
            .release_blockers
            .iter()
            .filter(|blocker| blocker.starts_with(&format!("{kind}(")))
            .collect::<Vec<_>>();
        if (count == 0 && !retained.is_empty())
            || (count != 0 && (retained.len() != 1 || retained[0].as_str() != expected.as_str()))
        {
            return Err(ManufacturingReleaseError::Evidence(format!(
                "release blocker {kind} does not match independently verified count {count}"
            )));
        }
        Ok(())
    }

    /// Check the core digest, catalog ordering, file contents and serialized manifest.
    fn verify_integrity(&self) -> Result<(), ManufacturingReleaseError> {
        if self.manifest.core.digest()? != self.manifest.core_digest {
            return Err(ManufacturingReleaseError::ManifestMismatch);
        }
        let expected = self
            .manifest
            .core
            .artifacts
            .artifacts
            .iter()
            .map(|artifact| artifact.path.as_str())
            .collect::<BTreeSet<_>>();
        for artifact in &self.manifest.core.artifacts.artifacts {
            let bytes = self.files.get(artifact.path.as_str()).ok_or_else(|| {
                ManufacturingReleaseError::MissingArtifact(artifact.path.as_str().into())
            })?;
            if !artifact.verifies(bytes) {
                return Err(ManufacturingReleaseError::ArtifactMismatch(
                    artifact.path.as_str().into(),
                ));
            }
        }
        for path in self.files.keys() {
            if path != MANUFACTURING_RELEASE_MANIFEST_PATH && !expected.contains(path.as_str()) {
                return Err(ManufacturingReleaseError::UnexpectedArtifact(path.clone()));
            }
        }
        let expected_manifest = serde_json::to_vec_pretty(&self.manifest)
            .map_err(ManufacturingReleaseError::ManifestJson)?;
        let actual_manifest = self
            .files
            .get(MANUFACTURING_RELEASE_MANIFEST_PATH)
            .ok_or_else(|| {
                ManufacturingReleaseError::MissingArtifact(
                    MANUFACTURING_RELEASE_MANIFEST_PATH.into(),
                )
            })?;
        if actual_manifest != &expected_manifest {
            return Err(ManufacturingReleaseError::ManifestMismatch);
        }
        Ok(())
    }

    /// Replace only the manifest file with pretty JSON for the current envelope.
    fn refresh_manifest_file(&mut self) -> Result<(), ManufacturingReleaseError> {
        let manifest_bytes = serde_json::to_vec_pretty(&self.manifest)
            .map_err(ManufacturingReleaseError::ManifestJson)?;
        self.files
            .insert(MANUFACTURING_RELEASE_MANIFEST_PATH.into(), manifest_bytes);
        Ok(())
    }

    /// Compare verified bundles by exact contents, retained core digest, design-intent
    /// digest, then artifact catalog. Verify publicly edited bundles before comparing.
    pub fn compare(&self, other: &Self) -> ManufacturingReleaseDifference {
        if self == other {
            ManufacturingReleaseDifference::Identical
        } else if self.manifest.core_digest == other.manifest.core_digest {
            ManufacturingReleaseDifference::SignatureOnly
        } else if self.manifest.core.design_intent_digest
            != other.manifest.core.design_intent_digest
        {
            ManufacturingReleaseDifference::Semantic
        } else if self.manifest.core.artifacts == other.manifest.core.artifacts {
            ManufacturingReleaseDifference::MetadataOnly
        } else {
            ManufacturingReleaseDifference::ArtifactOnly
        }
    }

    /// Render the current envelope for inspection without verifying payloads.
    /// Return the JSON error if a public edit prevents serialization.
    pub fn manifest_json_pretty(&self) -> Result<String, ManufacturingReleaseError> {
        serde_json::to_string_pretty(&self.manifest)
            .map_err(ManufacturingReleaseError::ManifestJson)
    }

    /// Serializes a byte-identical ZIP after verifying core and artifact integrity.
    ///
    /// Signature trust is deliberately caller-owned so externally signed
    /// envelopes can be transported without teaching HyperCircuit the trust store.
    pub fn zip_bytes(&self) -> Result<Vec<u8>, ManufacturingReleaseError> {
        self.verify_integrity()?;
        self.verify_evidence()?;
        let cursor = Cursor::new(Vec::new());
        let mut writer = zip::ZipWriter::new(cursor);
        let options = zip::write::SimpleFileOptions::default()
            .compression_method(zip::CompressionMethod::Stored)
            .last_modified_time(zip::DateTime::default())
            .unix_permissions(0o644);
        for (path, bytes) in &self.files {
            writer.start_file(path, options).map_err(|error| {
                ManufacturingReleaseError::zip(format!("cannot start ZIP entry {path}"), error)
            })?;
            writer.write_all(bytes).map_err(|error| {
                ManufacturingReleaseError::zip(format!("cannot write ZIP entry {path}"), error)
            })?;
        }
        writer
            .finish()
            .map(|cursor| cursor.into_inner())
            .map_err(|error| ManufacturingReleaseError::zip("cannot finish ZIP".into(), error))
    }

    /// Writes one deterministic verified ZIP release.
    pub fn write_zip(&self, path: &Path) -> Result<(), ManufacturingReleaseError> {
        let bytes = self.zip_bytes()?;
        if let Some(parent) = path
            .parent()
            .filter(|parent| !parent.as_os_str().is_empty())
        {
            ensure_safe_directory(parent)?;
        }
        if fs::symlink_metadata(path)
            .ok()
            .is_some_and(|metadata| !metadata.file_type().is_file())
        {
            return Err(ManufacturingReleaseError::Io(format!(
                "{} is not a regular file",
                path.display()
            )));
        }
        fs::write(path, bytes)
            .map_err(|error| ManufacturingReleaseError::filesystem("write", path, error))
    }

    /// Reads a ZIP release under opinionated safe resource limits.
    pub fn read_zip(path: &Path) -> Result<Self, ManufacturingReleaseError> {
        Self::read_zip_with_limits(path, ReleaseArchiveLimits::default())
    }

    /// Reads a ZIP and applies a caller-supplied signature trust policy.
    pub fn read_zip_with_signature_verifier(
        path: &Path,
        verifier: &dyn ReleaseSignatureVerifier,
    ) -> Result<Self, ManufacturingReleaseError> {
        let limits = ReleaseArchiveLimits::default();
        let bytes = read_archive_bytes(path, limits)?;
        let bundle = Self::from_zip_bytes_integrity(&bytes, limits)?;
        bundle.verify_with_signature_verifier(verifier)?;
        Ok(bundle)
    }

    /// Reads a ZIP release under caller-selected safe resource limits.
    pub fn read_zip_with_limits(
        path: &Path,
        limits: ReleaseArchiveLimits,
    ) -> Result<Self, ManufacturingReleaseError> {
        let bytes = read_archive_bytes(path, limits)?;
        Self::from_zip_bytes_with_limits(&bytes, limits)
    }

    /// Parses an in-memory ZIP release under opinionated safe resource limits.
    pub fn from_zip_bytes(bytes: &[u8]) -> Result<Self, ManufacturingReleaseError> {
        Self::from_zip_bytes_with_limits(bytes, ReleaseArchiveLimits::default())
    }

    /// Parses an in-memory ZIP and applies a caller-supplied signature policy.
    pub fn from_zip_bytes_with_signature_verifier(
        bytes: &[u8],
        verifier: &dyn ReleaseSignatureVerifier,
    ) -> Result<Self, ManufacturingReleaseError> {
        let bundle = Self::from_zip_bytes_integrity(bytes, ReleaseArchiveLimits::default())?;
        bundle.verify_with_signature_verifier(verifier)?;
        Ok(bundle)
    }

    /// Parses an in-memory ZIP release under caller-selected safe resource limits.
    pub fn from_zip_bytes_with_limits(
        bytes: &[u8],
        limits: ReleaseArchiveLimits,
    ) -> Result<Self, ManufacturingReleaseError> {
        let bundle = Self::from_zip_bytes_integrity(bytes, limits)?;
        bundle.verify()?;
        Ok(bundle)
    }

    /// Apply ZIP entry and size limits, load the manifest and verify catalog and file integrity before evidence and signature replay.
    fn from_zip_bytes_integrity(
        bytes: &[u8],
        limits: ReleaseArchiveLimits,
    ) -> Result<Self, ManufacturingReleaseError> {
        limits.check_archive_size(bytes.len() as u64)?;
        let declared_entries = declared_zip_entries(bytes)?;
        if declared_entries > limits.maximum_entries {
            return Err(ManufacturingReleaseError::ArchiveLimit(format!(
                "{declared_entries} entries exceed limit {}",
                limits.maximum_entries
            )));
        }
        let mut archive = zip::ZipArchive::new(Cursor::new(bytes))
            .map_err(|error| ManufacturingReleaseError::zip("cannot open ZIP".into(), error))?;
        if archive.len() != declared_entries {
            return Err(ManufacturingReleaseError::Archive(
                "duplicate ZIP entry names are forbidden".into(),
            ));
        }
        let mut files = BTreeMap::new();
        let mut total = 0_u64;
        for index in 0..archive.len() {
            let mut entry = archive.by_index(index).map_err(|error| {
                ManufacturingReleaseError::zip(format!("cannot read ZIP entry {index}"), error)
            })?;
            if entry.is_dir() {
                return Err(ManufacturingReleaseError::Archive(format!(
                    "directory ZIP entry {} is not part of the canonical release form",
                    entry.name()
                )));
            }
            if entry
                .unix_mode()
                .is_some_and(|mode| mode & 0o170000 == 0o120000)
            {
                return Err(ManufacturingReleaseError::Archive(format!(
                    "symbolic-link ZIP entry {} is forbidden",
                    entry.name()
                )));
            }
            let path = PortableArtifactPath::new(entry.name().to_owned())
                .map_err(ManufacturingReleaseError::Catalog)?;
            if entry.size() > limits.maximum_file_bytes {
                return Err(ManufacturingReleaseError::ArchiveLimit(format!(
                    "{} exceeds per-file limit {}",
                    path.as_str(),
                    limits.maximum_file_bytes
                )));
            }
            let compressed = entry.compressed_size();
            if entry.size() > 0
                && (compressed == 0
                    || entry.size() > compressed.saturating_mul(limits.maximum_compression_ratio))
            {
                return Err(ManufacturingReleaseError::ArchiveLimit(format!(
                    "{} exceeds compression-ratio limit {}",
                    path.as_str(),
                    limits.maximum_compression_ratio
                )));
            }
            total = total.checked_add(entry.size()).ok_or_else(|| {
                ManufacturingReleaseError::ArchiveLimit("ZIP total size overflow".into())
            })?;
            if total > limits.maximum_total_bytes {
                return Err(ManufacturingReleaseError::ArchiveLimit(format!(
                    "ZIP content exceeds total limit {}",
                    limits.maximum_total_bytes
                )));
            }
            let read_limit = entry.size().saturating_add(1);
            let mut file = Vec::new();
            entry
                .by_ref()
                .take(read_limit)
                .read_to_end(&mut file)
                .map_err(|error| {
                    ManufacturingReleaseError::zip(
                        format!("cannot inflate {}", path.as_str()),
                        error,
                    )
                })?;
            if file.len() as u64 != entry.size() {
                return Err(ManufacturingReleaseError::Archive(format!(
                    "{} declared {} bytes but yielded {}",
                    path.as_str(),
                    entry.size(),
                    file.len()
                )));
            }
            if files.insert(path.as_str().into(), file).is_some() {
                return Err(ManufacturingReleaseError::Archive(format!(
                    "duplicate ZIP entry {}",
                    path.as_str()
                )));
            }
        }
        let manifest_bytes = files
            .get(MANUFACTURING_RELEASE_MANIFEST_PATH)
            .ok_or_else(|| {
                ManufacturingReleaseError::MissingArtifact(
                    MANUFACTURING_RELEASE_MANIFEST_PATH.into(),
                )
            })?;
        let manifest: ManufacturingReleaseManifest = serde_json::from_slice(manifest_bytes)
            .map_err(ManufacturingReleaseError::ManifestJson)?;
        if manifest.core.schema != MANUFACTURING_RELEASE_SCHEMA
            || manifest.core.version != MANUFACTURING_RELEASE_VERSION
        {
            return Err(ManufacturingReleaseError::UnsupportedManifest);
        }
        let bundle = Self { manifest, files };
        bundle.verify_integrity()?;
        Ok(bundle)
    }

    /// Write listed files in lexical order after verifying integrity and evidence. A write
    /// failure may leave earlier files in place. Other directory entries are retained.
    ///
    /// Signature trust is checked on read/verification, not while transporting
    /// an envelope that may use a caller-provided signing service.
    pub fn write_directory(&self, root: &Path) -> Result<(), ManufacturingReleaseError> {
        self.verify_integrity()?;
        self.verify_evidence()?;
        ensure_safe_directory(root)?;
        for (relative, bytes) in &self.files {
            let destination = root.join(relative);
            if let Some(parent) = destination.parent() {
                ensure_safe_descendant_directories(root, parent)?;
            }
            if fs::symlink_metadata(&destination)
                .ok()
                .is_some_and(|metadata| !metadata.file_type().is_file())
            {
                return Err(ManufacturingReleaseError::Io(format!(
                    "{} is not a regular file",
                    destination.display()
                )));
            }
            fs::write(&destination, bytes).map_err(|error| {
                ManufacturingReleaseError::filesystem("write", &destination, error)
            })?;
        }
        Ok(())
    }

    /// Load the manifest and its catalog-listed files, then verify evidence and signatures.
    /// Unlisted on-disk entries are ignored. ZIP resource limits apply only to ZIP readers.
    pub fn read_directory(root: &Path) -> Result<Self, ManufacturingReleaseError> {
        let bundle = Self::read_directory_integrity(root)?;
        bundle.verify()?;
        Ok(bundle)
    }

    /// Loads a release directory and applies a caller-supplied signature policy.
    pub fn read_directory_with_signature_verifier(
        root: &Path,
        verifier: &dyn ReleaseSignatureVerifier,
    ) -> Result<Self, ManufacturingReleaseError> {
        let bundle = Self::read_directory_integrity(root)?;
        bundle.verify_with_signature_verifier(verifier)?;
        Ok(bundle)
    }

    /// Read the manifest and its listed regular files, checking their exact bytes. Unlisted directory contents are ignored.
    fn read_directory_integrity(root: &Path) -> Result<Self, ManufacturingReleaseError> {
        let manifest_path = root.join(MANUFACTURING_RELEASE_MANIFEST_PATH);
        let manifest_metadata = fs::symlink_metadata(&manifest_path).map_err(|error| {
            ManufacturingReleaseError::filesystem("inspect", &manifest_path, error)
        })?;
        if !manifest_metadata.file_type().is_file() {
            return Err(ManufacturingReleaseError::Io(format!(
                "{} is not a regular file",
                manifest_path.display()
            )));
        }
        let manifest_bytes = fs::read(&manifest_path).map_err(|error| {
            ManufacturingReleaseError::filesystem("read", &manifest_path, error)
        })?;
        let manifest: ManufacturingReleaseManifest = serde_json::from_slice(&manifest_bytes)
            .map_err(ManufacturingReleaseError::ManifestJson)?;
        if manifest.core.schema != MANUFACTURING_RELEASE_SCHEMA
            || manifest.core.version != MANUFACTURING_RELEASE_VERSION
        {
            return Err(ManufacturingReleaseError::UnsupportedManifest);
        }
        let mut files =
            BTreeMap::from([(MANUFACTURING_RELEASE_MANIFEST_PATH.into(), manifest_bytes)]);
        for artifact in &manifest.core.artifacts.artifacts {
            let path = root.join(artifact.path.as_str());
            let metadata = fs::symlink_metadata(&path)
                .map_err(|error| ManufacturingReleaseError::filesystem("inspect", &path, error))?;
            if !metadata.file_type().is_file() {
                return Err(ManufacturingReleaseError::Io(format!(
                    "{} is not a regular file",
                    path.display()
                )));
            }
            let bytes = fs::read(&path)
                .map_err(|error| ManufacturingReleaseError::filesystem("read", &path, error))?;
            files.insert(artifact.path.as_str().into(), bytes);
        }
        let bundle = Self { manifest, files };
        bundle.verify_integrity()?;
        Ok(bundle)
    }
}

/// Borrow the exact bytes at a required bundle path or report that path as missing.
fn required_file<'a>(
    files: &'a BTreeMap<String, Vec<u8>>,
    path: &str,
) -> Result<&'a [u8], ManufacturingReleaseError> {
    files
        .get(path)
        .map(Vec::as_slice)
        .ok_or_else(|| ManufacturingReleaseError::MissingArtifact(path.into()))
}

/// Read the ZIP container from the filesystem under the configured archive-byte bound.
fn read_archive_bytes(
    path: &Path,
    limits: ReleaseArchiveLimits,
) -> Result<Vec<u8>, ManufacturingReleaseError> {
    let file = fs::File::open(path)
        .map_err(|error| ManufacturingReleaseError::filesystem("open", path, error))?;
    let metadata = file
        .metadata()
        .map_err(|error| ManufacturingReleaseError::filesystem("inspect", path, error))?;
    limits.check_archive_size(metadata.len())?;
    let mut bytes = Vec::new();
    file.take(limits.maximum_archive_bytes.saturating_add(1))
        .read_to_end(&mut bytes)
        .map_err(|error| ManufacturingReleaseError::filesystem("read", path, error))?;
    limits.check_archive_size(bytes.len() as u64)?;
    Ok(bytes)
}

impl ReleaseArchiveLimits {
    /// Refuse a container larger than the inclusive limit, including growth after the metadata check.
    fn check_archive_size(self, size: u64) -> Result<(), ManufacturingReleaseError> {
        if size > self.maximum_archive_bytes {
            return Err(ManufacturingReleaseError::ArchiveLimit(format!(
                "ZIP container exceeds byte limit {}",
                self.maximum_archive_bytes
            )));
        }
        Ok(())
    }
}

/// Read the directory count from the end record, or from the ZIP64 locator and record when the short count is saturated.
fn declared_zip_entries(bytes: &[u8]) -> Result<usize, ManufacturingReleaseError> {
    /// Signature for the conventional ZIP end-of-central-directory record.
    const EOCD_SIGNATURE: &[u8; 4] = b"PK\x05\x06";
    /// Signature of the locator preceding the conventional end record in ZIP64.
    const ZIP64_LOCATOR_SIGNATURE: &[u8; 4] = b"PK\x06\x07";
    /// Signature of the ZIP64 record that carries the full entry count.
    const ZIP64_EOCD_SIGNATURE: &[u8; 4] = b"PK\x06\x06";
    /// Fixed 22-byte end record plus the largest 16-bit comment.
    const MAX_EOCD_SEARCH: usize = 65_557;

    let search_start = bytes.len().saturating_sub(MAX_EOCD_SEARCH);
    let eocd = (search_start..bytes.len().saturating_sub(3))
        .rev()
        .find(|offset| &bytes[*offset..*offset + 4] == EOCD_SIGNATURE)
        .ok_or_else(|| ManufacturingReleaseError::Archive("missing ZIP end record".into()))?;
    if eocd + 22 > bytes.len() {
        return Err(ManufacturingReleaseError::Archive(
            "truncated ZIP end record".into(),
        ));
    }
    let comment_length = u16::from_le_bytes([bytes[eocd + 20], bytes[eocd + 21]]) as usize;
    if eocd + 22 + comment_length != bytes.len() {
        return Err(ManufacturingReleaseError::Archive(
            "ZIP end-record comment length is inconsistent".into(),
        ));
    }
    let entries = u16::from_le_bytes([bytes[eocd + 10], bytes[eocd + 11]]);
    if entries != u16::MAX {
        return Ok(entries as usize);
    }
    let locator = eocd
        .checked_sub(20)
        .ok_or_else(|| ManufacturingReleaseError::Archive("missing ZIP64 end locator".into()))?;
    if &bytes[locator..locator + 4] != ZIP64_LOCATOR_SIGNATURE {
        return Err(ManufacturingReleaseError::Archive(
            "missing ZIP64 end locator".into(),
        ));
    }
    let record_offset = u64::from_le_bytes(
        bytes[locator + 8..locator + 16]
            .try_into()
            .expect("fixed ZIP64 locator slice"),
    );
    let record_offset = usize::try_from(record_offset).map_err(|_| {
        ManufacturingReleaseError::Archive("ZIP64 end record offset exceeds platform".into())
    })?;
    let record = bytes
        .get(record_offset..)
        .and_then(|tail| tail.first_chunk::<40>())
        .filter(|record| record.starts_with(ZIP64_EOCD_SIGNATURE))
        .ok_or_else(|| ManufacturingReleaseError::Archive("invalid ZIP64 end record".into()))?;
    usize::try_from(u64::from_le_bytes(
        record[32..40]
            .try_into()
            .expect("fixed ZIP64 end-record slice"),
    ))
    .map_err(|_| ManufacturingReleaseError::Archive("ZIP64 entry count exceeds platform".into()))
}

/// Accept an existing directory or create it and check the resulting file type.
fn ensure_safe_directory(path: &Path) -> Result<(), ManufacturingReleaseError> {
    if let Ok(metadata) = fs::symlink_metadata(path) {
        if !metadata.file_type().is_dir() {
            return Err(ManufacturingReleaseError::Io(format!(
                "{} is not a directory",
                path.display()
            )));
        }
        return Ok(());
    }
    fs::create_dir_all(path)
        .map_err(|error| ManufacturingReleaseError::filesystem("create", path, error))?;
    let metadata = fs::symlink_metadata(path)
        .map_err(|error| ManufacturingReleaseError::filesystem("inspect", path, error))?;
    if !metadata.file_type().is_dir() {
        return Err(ManufacturingReleaseError::Io(format!(
            "{} is not a directory",
            path.display()
        )));
    }
    Ok(())
}

/// Walk the relative parent components beneath the release root, creating missing directories and checking each observed type.
fn ensure_safe_descendant_directories(
    root: &Path,
    directory: &Path,
) -> Result<(), ManufacturingReleaseError> {
    let relative = directory.strip_prefix(root).map_err(|_| {
        ManufacturingReleaseError::Io(format!(
            "{} is outside release root {}",
            directory.display(),
            root.display()
        ))
    })?;
    let mut current = root.to_path_buf();
    for component in relative.components() {
        current.push(component.as_os_str());
        match fs::symlink_metadata(&current) {
            Ok(metadata) if metadata.file_type().is_dir() => {}
            Ok(_) => {
                return Err(ManufacturingReleaseError::Io(format!(
                    "{} is not a directory",
                    current.display()
                )));
            }
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
                fs::create_dir(&current).map_err(|error| {
                    ManufacturingReleaseError::filesystem("create", &current, error)
                })?;
            }
            Err(error) => {
                return Err(ManufacturingReleaseError::filesystem(
                    "inspect", &current, error,
                ));
            }
        }
    }
    Ok(())
}

/// Prefix the textual core digest with the v1 signature domain and a NUL separator.
fn signature_payload(digest: &str) -> Vec<u8> {
    let mut payload = b"hypercircuit.manufacturing-release-signature.v1\0".to_vec();
    payload.extend_from_slice(digest.as_bytes());
    payload
}

/// Encode each byte as two lowercase hexadecimal digits, preserving leading zeroes.
fn encode_hex(bytes: &[u8]) -> String {
    /// Lowercase ASCII digit for each nibble value.
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut encoded = String::with_capacity(bytes.len() * 2);
    for byte in bytes {
        encoded.push(HEX[(byte >> 4) as usize] as char);
        encoded.push(HEX[(byte & 0x0f) as usize] as char);
    }
    encoded
}

/// Decode pairs of ASCII hex digits, rejecting odd lengths and invalid digits.
fn decode_hex(encoded: &str) -> Result<Vec<u8>, String> {
    if !encoded.len().is_multiple_of(2) {
        return Err("hex value has odd length".into());
    }
    encoded
        .as_bytes()
        .as_chunks::<2>()
        .0
        .iter()
        .map(|&[high, low]| {
            let high = decode_hex_digit(high)?;
            let low = decode_hex_digit(low)?;
            Ok((high << 4) | low)
        })
        .collect()
}

/// Decode one upper- or lowercase ASCII hex digit to a nibble.
fn decode_hex_digit(value: u8) -> Result<u8, String> {
    match value {
        b'0'..=b'9' => Ok(value - b'0'),
        b'a'..=b'f' => Ok(value - b'a' + 10),
        b'A'..=b'F' => Ok(value - b'A' + 10),
        _ => Err(format!("invalid hex digit {:?}", value as char)),
    }
}

#[cfg(test)]
/// Release transport, diagnostic propagation and evidence replay fixtures.
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// Manifest decoding retains the parser's category and position inside the release error.
    #[test]
    fn release_manifest_retains_json_location() {
        use std::error::Error;
        let mut zip = zip::ZipWriter::new(Cursor::new(Vec::new()));
        zip.start_file(
            MANUFACTURING_RELEASE_MANIFEST_PATH,
            zip::write::SimpleFileOptions::default(),
        )
        .unwrap();
        zip.write_all(b"{\n").unwrap();
        let bytes = zip.finish().unwrap().into_inner();
        let error = ManufacturingReleaseBundle::from_zip_bytes(&bytes).unwrap_err();
        assert!(matches!(error, ManufacturingReleaseError::ManifestJson(_)));
        let parser = error
            .source()
            .unwrap()
            .downcast_ref::<serde_json::Error>()
            .unwrap();
        assert!(parser.is_eof());
        assert_eq!(parser.line(), 2);
    }

    /// A damaged stored entry reports its path and the native checksum error.
    #[test]
    fn zip_checksum_failure_preserves_entry_and_cause() {
        use std::error::Error;
        let mut writer = zip::ZipWriter::new(Cursor::new(Vec::new()));
        writer
            .start_file(
                "readme.txt",
                zip::write::SimpleFileOptions::default()
                    .compression_method(zip::CompressionMethod::Stored),
            )
            .unwrap();
        writer.write_all(b"board release").unwrap();
        let mut bytes = writer.finish().unwrap().into_inner();
        let offset = zip::ZipArchive::new(Cursor::new(&bytes))
            .unwrap()
            .by_name("readme.txt")
            .unwrap()
            .data_start() as usize;
        bytes[offset] ^= 1;
        let error = ManufacturingReleaseBundle::from_zip_bytes(&bytes).unwrap_err();
        assert!(error.to_string().contains("readme.txt"));
        let cause = error
            .source()
            .and_then(|e| e.downcast_ref::<zip::result::ZipError>());
        assert!(
            matches!(cause, Some(zip::result::ZipError::Io(io)) if io.kind() == std::io::ErrorKind::InvalidData)
        );
    }

    /// Both path readers preserve the operating system's failure while opening a missing input.
    #[test]
    fn missing_release_path_retains_io_error_kind() {
        use std::error::Error;
        let fixture =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/manufacturing-release");
        for name in ["absent-release.zip", "absent-release"] {
            let path = fixture.join(name);
            let error = ManufacturingReleaseBundle::read_path(&path).unwrap_err();
            assert!(error.to_string().contains(name));
            assert_eq!(
                error
                    .source()
                    .unwrap()
                    .downcast_ref::<std::io::Error>()
                    .unwrap()
                    .kind(),
                std::io::ErrorKind::NotFound
            );
        }
    }

    /// Read the count of a valid ZIP64 directory even when the short count uses its sentinel.
    #[test]
    fn zip64_directory_count_agrees_with_the_codec() {
        let mut writer = zip::ZipWriter::new(Cursor::new(Vec::new()));
        writer.set_zip64_comment(Some("release fixture"));
        writer
            .start_file("board.txt", zip::write::SimpleFileOptions::default())
            .unwrap();
        let mut bytes = writer.finish().unwrap().into_inner();
        // The writer emits both end records. Select its 64-bit counts in the short record.
        let end = bytes.len() - 22;
        assert_eq!(&bytes[end..end + 4], b"PK\x05\x06");
        bytes[end + 8..end + 12].fill(0xff);
        let directory = zip::ZipArchive::new(Cursor::new(&bytes)).unwrap();
        assert_eq!(directory.len(), 1);
        assert_eq!(declared_zip_entries(&bytes).unwrap(), directory.len());
    }

    /// The checked-in container fits an inclusive byte budget and fails with one byte less on either reader.
    #[test]
    fn archive_byte_limit_matches_disk_and_memory() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests/fixtures/manufacturing-release/release-board-v1.zip");
        let bytes = include_bytes!("../tests/fixtures/manufacturing-release/release-board-v1.zip");
        let mut limits = ReleaseArchiveLimits {
            maximum_archive_bytes: bytes.len() as u64 - 1,
            ..Default::default()
        };
        assert!(matches!(
            ManufacturingReleaseBundle::read_zip_with_limits(&path, limits),
            Err(ManufacturingReleaseError::ArchiveLimit(_))
        ));
        assert!(matches!(
            ManufacturingReleaseBundle::from_zip_bytes_with_limits(bytes, limits),
            Err(ManufacturingReleaseError::ArchiveLimit(_))
        ));
        limits.maximum_archive_bytes += 1;
        let bundle = ManufacturingReleaseBundle::read_zip_with_limits(&path, limits).unwrap();
        assert_eq!(
            ManufacturingReleaseBundle::from_zip_bytes_with_limits(bytes, limits).unwrap(),
            bundle
        );
    }

    /// Load the unsigned release through the full ZIP verifier before
    /// deliberately changing one layer of its evidence.
    fn verified_board() -> ManufacturingReleaseBundle {
        ManufacturingReleaseBundle::from_zip_bytes(include_bytes!(
            "../tests/fixtures/manufacturing-release/release-board-v1.zip"
        ))
        .unwrap()
    }

    /// An inconsistent frame or circuit-only source cannot substantiate manufacturing evidence.
    #[test]
    fn evidence_replay_requires_a_valid_frame_and_board() {
        use std::error::Error;
        let mut bundle = verified_board();
        let frame = bundle.manifest.core.coordinate_frame.clone();
        bundle.manifest.core.coordinate_frame.id.clear();
        let error = bundle.verify_evidence().unwrap_err();
        assert_eq!(
            error.source().and_then(|e| e.downcast_ref()),
            Some(&crate::CoordinateTransformError::EmptyFrameId)
        );
        bundle.manifest.core.coordinate_frame = frame;
        let file = bundle
            .files
            .get_mut(MANUFACTURING_RELEASE_SEMANTIC_DOCUMENT_PATH)
            .unwrap();
        let mut document = SemanticDocument::from_json(std::str::from_utf8(file).unwrap()).unwrap();
        document.pcb = None;
        *file = document.to_json_pretty().unwrap().into_bytes();
        assert!(matches!(
            bundle.verify_evidence(),
            Err(ManufacturingReleaseError::Release(ReleaseError::MissingPcb))
        ));
    }

    /// Update only the unsigned outer inventory after a test edit. A failure of
    /// full verification must be attributable to replay of the packaged evidence.
    fn recatalog(bundle: &mut ManufacturingReleaseBundle) {
        assert!(bundle.manifest.signatures.is_empty());
        let core = &mut bundle.manifest.core;
        for descriptor in &mut core.artifacts.artifacts {
            let bytes = &bundle.files[descriptor.path.as_str()];
            *descriptor = ReleaseArtifactDescriptor::from_bytes(
                descriptor.path.as_str(),
                descriptor.role.clone(),
                bytes,
            )
            .unwrap();
        }
        core.artifacts =
            ArtifactCatalog::new(std::mem::take(&mut core.artifacts.artifacts)).unwrap();
        bundle.manifest.core_digest = core.digest().unwrap();
        bundle.refresh_manifest_file().unwrap();
        bundle.verify_integrity().unwrap();
    }

    /// Change only the DRC evidence of an unsigned fixture. Refresh its digest
    /// and catalog so replay must decide whether the records are consistent.
    fn replace_drc_evidence(bundle: &mut ManufacturingReleaseBundle, evidence: &serde_json::Value) {
        let bytes = serde_json::to_vec(evidence).unwrap();
        bundle.manifest.core.drc_report_digest = PackageDigest::sha256(&bytes);
        bundle.files.insert("evidence/hyperdrc.json".into(), bytes);
        recatalog(bundle);
    }

    /// Rebuilding the unsigned catalog cannot repair stale finding evidence.
    /// A different profile can agree with every coverage record and still
    /// disagree with the policy used to bind the individual findings.
    #[test]
    fn drc_replay_checks_finding_bindings() {
        use serde_json::{Value, json};

        let mut bundle = verified_board();
        let original: Value =
            serde_json::from_slice(&bundle.files["evidence/hyperdrc.json"]).unwrap();
        // A valid digest alone cannot authorize an anonymous finding
        // or turn a refused geometry check into an ordinary warning.
        let context = crate::drc::finding_context(&bundle.manifest.core.capability_profile_digest);
        for label in [" ", "geometry-uncertainty"] {
            let mut changed = original.clone();
            let row = hyperdrc::Violation::new(
                label,
                hyperdrc::Severity::Warning,
                vec![],
                None,
                vec![],
                vec![],
                None,
            )
            .with_evidence_context(&context);
            changed["violations"][0] = json!(row);
            replace_drc_evidence(&mut bundle, &changed);
            assert!(matches!(
                bundle.verify_drc_evidence(),
                Err(ManufacturingReleaseError::Evidence(_))
            ));
        }
        let mut accepted = Vec::new();
        for (field, replacement) in [
            ("evidence_id", Value::Null),
            ("check", json!("other-readiness")),
            ("layers", json!(["stackup:other"])),
            ("total_area", json!(1.0)),
            ("locations", json!([[0.25, 0.0]])),
            ("subjects", json!([{"kind":"net","id":"changed"}])),
            ("island_index", json!(0)),
        ] {
            let mut changed = original.clone();
            changed["violations"][0][field] = replacement;
            replace_drc_evidence(&mut bundle, &changed);
            match bundle.verify_drc_evidence() {
                Err(ManufacturingReleaseError::Evidence(_)) => {}
                Ok(()) => accepted.push(field),
                Err(error) => panic!("{field}: {error}"),
            }
        }
        let mut changed = original.clone();
        let digest = format!("sha256:{}", "ab".repeat(32));
        assert_ne!(bundle.manifest.core.capability_profile_digest, digest);
        bundle
            .manifest
            .core
            .capability_profile_digest
            .clone_from(&digest);
        changed["capability_profile_digest"] = json!(digest);
        for row in changed["coverage"]["checks"].as_array_mut().unwrap() {
            row["policy_digest"] = json!(digest);
        }
        replace_drc_evidence(&mut bundle, &changed);
        match bundle.verify() {
            Err(ManufacturingReleaseError::Evidence(_)) => {}
            Ok(()) => accepted.push("profile"),
            Err(error) => panic!("{error}"),
        }
        assert!(accepted.is_empty(), "accepted stale bindings: {accepted:?}");
    }

    /// A complete inventory of files can still contain the wrong plan, a
    /// contradictory disposition or an unaccounted native finding.
    #[test]
    fn drc_replay_checks_plan_identity_and_finding_partition() {
        use serde_json::{Value, json};

        let mut bundle = verified_board();
        let original: Value =
            serde_json::from_slice(&bundle.files["evidence/hyperdrc.json"]).unwrap();
        let checks = original["coverage"]["checks"].as_array().unwrap();
        let failed = checks.iter().position(|c| c["status"] == "failed").unwrap();
        let passed = checks.iter().position(|c| c["status"] == "passed").unwrap();
        let skipped = checks
            .iter()
            .position(|c| c["status"] == "skipped")
            .unwrap();
        let mut accepted = Vec::new();
        let mut reject = |case: &'static str, evidence: Value| {
            replace_drc_evidence(&mut bundle, &evidence);
            match bundle.verify_drc_evidence() {
                Err(ManufacturingReleaseError::Evidence(_)) => {}
                Ok(()) => accepted.push(case),
                Err(error) => panic!("{case}: {error}"),
            }
        };
        for (case, path, replacement) in [
            ("registry", "/coverage/registry_version", json!(0)),
            (
                "implementation",
                "/coverage/checks/0/check_version",
                json!(0),
            ),
            (
                "unregistered",
                "/coverage/checks/0/check",
                json!("unregistered"),
            ),
            (
                "unknown severity",
                "/violations/0/severity",
                json!("unknown"),
            ),
            (
                "object severity",
                "/violations/0/severity",
                json!({"warning":null}),
            ),
            (
                "object status",
                "/coverage/checks/0/status",
                json!({"skipped":null}),
            ),
            ("missing severity", "/violations/0/severity", Value::Null),
            (
                "unreported uncertainty",
                "/violations/0/check",
                json!("geometry-uncertainty"),
            ),
            (
                "unknown disposition",
                "/coverage/checks/0/status",
                json!("unknown"),
            ),
            (
                "wrong policy",
                "/coverage/checks/0/policy_digest",
                json!("wrong"),
            ),
        ] {
            let mut changed = original.clone();
            *changed.pointer_mut(path).unwrap() = replacement;
            reject(case, changed);
        }
        for (case, index, field, replacement) in [
            ("failed without rows", failed, "finding_count", json!(0)),
            ("passed with rows", failed, "status", json!("passed")),
            ("invented failure", passed, "status", json!("failed")),
            ("omitted reason", skipped, "reason", Value::Null),
            ("blank reason", skipped, "reason", json!("  ")),
            ("oversized batch", failed, "finding_count", json!(u64::MAX)),
        ] {
            let mut changed = original.clone();
            changed["coverage"]["checks"][index][field] = replacement;
            reject(case, changed);
        }
        let mut changed = original.clone();
        changed["coverage"]["checks"]
            .as_array_mut()
            .unwrap()
            .swap(0, 1);
        reject("reordered", changed);
        let mut changed = original.clone();
        changed["coverage"]["checks"]
            .as_array_mut()
            .unwrap()
            .remove(passed);
        reject("omitted check", changed);
        let mut changed = original.clone();
        changed["violations"]
            .as_array_mut()
            .unwrap()
            .push(original["violations"][0].clone());
        reject("unclaimed finding", changed);
        assert!(
            accepted.is_empty(),
            "accepted inconsistent evidence: {accepted:?}"
        );
    }

    /// Empty uncertain batches and unexplained skips still block a release.
    /// An explained skip contributes no blocker, even though it is inconclusive.
    #[test]
    fn drc_replay_retains_blockers_without_error_findings() {
        use serde_json::json;

        let mut bundle = verified_board();
        let mut evidence: serde_json::Value =
            serde_json::from_slice(&bundle.files["evidence/hyperdrc.json"]).unwrap();
        let rows = evidence["coverage"]["checks"].as_array_mut().unwrap();
        let mut skipped = rows.iter_mut().filter(|row| row["status"] == "skipped");
        let unresolved = skipped.next().unwrap();
        unresolved["status"] = json!("uncertain");
        unresolved["reason"] = json!("required layer unavailable");
        skipped.next().unwrap()["reason"] = json!("  ");
        skipped
            .next()
            .unwrap()
            .as_object_mut()
            .unwrap()
            .remove("reason");
        replace_drc_evidence(&mut bundle, &evidence);
        assert!(matches!(
            bundle.verify(),
            Err(ManufacturingReleaseError::Evidence(_))
        ));
        bundle.manifest.core.release_clean = false;
        bundle.manifest.core.release_blockers = vec!["DrcCoverage(3)".into()];
        recatalog(&mut bundle);
        bundle.verify().unwrap();
    }

    /// The first valid manifest cannot hide a second or make unlisted
    /// manufacturing data part of the verified board.
    #[test]
    fn fabrication_replay_rejects_unclaimed_files() {
        let original = verified_board();
        for role in [
            ReleaseArtifactRole::FabricationManifest,
            ReleaseArtifactRole::Gerber,
            ReleaseArtifactRole::Readme,
        ] {
            let mut bundle = original.clone();
            let path = "fabrication/zz-extra";
            let descriptor = bundle
                .manifest
                .core
                .artifacts
                .artifacts
                .iter()
                .find(|entry| entry.role == ReleaseArtifactRole::FabricationManifest)
                .unwrap();
            let extra = bundle.files[descriptor.path.as_str()].clone();
            bundle
                .manifest
                .core
                .artifacts
                .artifacts
                .push(ReleaseArtifactDescriptor::from_bytes(path, role.clone(), &extra).unwrap());
            bundle.files.insert(path.into(), extra);
            recatalog(&mut bundle);
            match role {
                ReleaseArtifactRole::FabricationManifest => assert!(matches!(bundle.verify(),
                    Err(ManufacturingReleaseError::Evidence(detail)) if detail.contains("multiple fabrication manifest"))),
                _ => assert!(matches!(bundle.verify(),
                    Err(ManufacturingReleaseError::UnexpectedArtifact(unclaimed)) if unclaimed == path)),
            }
        }
    }

    /// Byte integrity alone cannot establish whether a Gerber image
    /// is the drill program named by its release descriptor.
    #[test]
    fn fabrication_replay_checks_payload_roles() {
        let mut bundle = verified_board();
        let descriptor = bundle
            .manifest
            .core
            .artifacts
            .artifacts
            .iter_mut()
            .find(|entry| entry.role == ReleaseArtifactRole::Gerber)
            .unwrap();
        descriptor.role = ReleaseArtifactRole::Drill;
        recatalog(&mut bundle);
        assert!(
            matches!(bundle.verify(), Err(ManufacturingReleaseError::Evidence(detail))
            if detail.contains("fabrication role"))
        );
    }

    /// Both identities parse individually and the original Gerber job
    /// still matches its manifest. The semantic PCB belongs to another board.
    #[test]
    fn fabrication_replay_checks_semantic_board_identity() {
        let mut bundle = verified_board();
        let file = bundle
            .files
            .get_mut(MANUFACTURING_RELEASE_SEMANTIC_DOCUMENT_PATH)
            .unwrap();
        let mut design = SemanticDocument::from_json(std::str::from_utf8(file).unwrap()).unwrap();
        design.pcb.as_mut().unwrap().id = crate::BoardId::new("another-board").unwrap();
        *file = design.to_json_pretty().unwrap().into_bytes();
        recatalog(&mut bundle);
        assert!(
            matches!(bundle.verify(), Err(ManufacturingReleaseError::Evidence(detail))
            if detail.contains("another-board") && detail.contains("fluent-release"))
        );
    }

    /// A valid board ID and consistent catalog cannot establish the
    /// thickness of the actual board carried by the semantic document.
    #[test]
    fn job_release_checks_semantic_dimensions() {
        for keep_total in [false, true] {
            let mut bundle = verified_board();
            let file = bundle
                .files
                .get_mut(MANUFACTURING_RELEASE_SEMANTIC_DOCUMENT_PATH)
                .unwrap();
            let mut design =
                SemanticDocument::from_json(std::str::from_utf8(file).unwrap()).unwrap();
            let layers = &mut design.pcb.as_mut().unwrap().stackup.layers;
            if keep_total {
                // Preserve the 1.6 mm total while transferring 0.005 mm of copper.
                layers[0].thickness = "0.04".parse().unwrap();
                layers[2].thickness = "0.03".parse().unwrap();
            } else {
                layers[0].thickness = crate::Real::one();
            }
            *file = design.to_json_pretty().unwrap().into_bytes();
            recatalog(&mut bundle);
            assert!(
                matches!(bundle.verify(), Err(ManufacturingReleaseError::Evidence(detail))
            if detail.contains("Gerber Job dimensions"))
            );
        }
    }

    /// External evidence must carry the actual fabrication blockers, even
    /// when a retained nonzero count already marks the release unclean.
    #[test]
    fn fabrication_replay_checks_blocker_counts() {
        let original = verified_board();
        for kind in [
            "FabricationProductionOmissions",
            "FabricationConnectivityOmissions",
            "FabricationIntegrity",
        ] {
            let mut bundle = original.clone();
            bundle.manifest.core.release_clean = false;
            bundle
                .manifest
                .core
                .release_blockers
                .push(format!("{kind}(1)"));
            recatalog(&mut bundle);
            assert!(
                matches!(bundle.verify(), Err(ManufacturingReleaseError::Evidence(detail))
                if detail.contains(kind) && detail.contains("count 0")),
                "{kind}"
            );
        }
    }

    /// One declared connectivity omission blocks production but remains a
    /// consistent, portable release. Removing its blocker must fail replay.
    #[test]
    fn fabrication_replay_retains_reviewable_omissions() {
        let mut bundle = verified_board();
        let core = &mut bundle.manifest.core;
        let descriptor = core
            .artifacts
            .artifacts
            .iter()
            .find(|entry| entry.role == ReleaseArtifactRole::FabricationManifest)
            .unwrap();
        let bytes = bundle.files.get_mut(descriptor.path.as_str()).unwrap();
        let mut manifest = FabricationManifest::from_json(bytes).unwrap();
        assert!(manifest.connectivity_omissions.is_empty());
        manifest
            .connectivity_omissions
            .push("unassigned-test-pad".into());
        *bytes = serde_json::to_vec_pretty(&manifest).unwrap();
        bytes.push(b'\n');
        core.fabrication_manifest_digest = PackageDigest::sha256(bytes);
        recatalog(&mut bundle);
        assert!(
            matches!(bundle.verify(), Err(ManufacturingReleaseError::Evidence(detail))
            if detail.contains("FabricationConnectivityOmissions") && detail.contains("count 1"))
        );
        bundle.manifest.core.release_clean = false;
        bundle
            .manifest
            .core
            .release_blockers
            .push("FabricationConnectivityOmissions(1)".into());
        recatalog(&mut bundle);
        let bytes = bundle.zip_bytes().unwrap();
        let restored = ManufacturingReleaseBundle::from_zip_bytes(&bytes).unwrap();
        assert_eq!(restored, bundle);
        assert!(!restored.manifest.core.release_clean);
    }

    /// Replaying a retained document or fabrication manifest exposes the rejected revision.
    #[test]
    fn evidence_replay_retains_schema_failures() {
        use std::error::Error;
        let bundle = verified_board();
        let mut semantic = bundle.clone();
        let file = semantic
            .files
            .get_mut(MANUFACTURING_RELEASE_SEMANTIC_DOCUMENT_PATH)
            .unwrap();
        let mut value: serde_json::Value = serde_json::from_slice(file).unwrap();
        value["version"] = u32::MAX.into();
        *file = serde_json::to_vec(&value).unwrap();
        let error = semantic.verify_evidence().unwrap_err();
        assert!(matches!(
            error
                .source()
                .and_then(|e| e.downcast_ref::<crate::SemanticInterchangeError>()),
            Some(crate::SemanticInterchangeError::UnsupportedSchema {
                version: u32::MAX,
                ..
            })
        ));

        let mut fabrication = bundle;
        let core = &mut fabrication.manifest.core;
        let descriptor = core
            .artifacts
            .artifacts
            .iter()
            .find(|d| d.role == ReleaseArtifactRole::FabricationManifest)
            .unwrap();
        let file = fabrication.files.get_mut(descriptor.path.as_str()).unwrap();
        let mut value: serde_json::Value = serde_json::from_slice(file).unwrap();
        value["version"] = u32::MAX.into();
        *file = serde_json::to_vec(&value).unwrap();
        core.fabrication_manifest_digest = PackageDigest::sha256(file);
        recatalog(&mut fabrication);
        let error = fabrication.verify_evidence().unwrap_err();
        assert!(matches!(
            fabrication.verify(),
            Err(ManufacturingReleaseError::FabricationManifest(
                crate::FabricationManifestError::UnsupportedVersion(u32::MAX)
            ))
        ));
        assert!(matches!(
            error
                .source()
                .and_then(|e| e.downcast_ref::<crate::FabricationManifestError>()),
            Some(crate::FabricationManifestError::UnsupportedVersion(
                u32::MAX
            ))
        ));
    }

    /// Require archive admission to reject duplicate names and symbolic links before looking for the manifest.
    #[test]
    fn archive_reader_rejects_duplicate_names_and_symbolic_links_before_manifest_loading() {
        let options = zip::write::SimpleFileOptions::default();
        let mut duplicate = zip::ZipWriter::new(Cursor::new(Vec::new()));
        duplicate.start_file("same", options).unwrap();
        duplicate.write_all(b"one").unwrap();
        duplicate.start_file("samo", options).unwrap();
        duplicate.write_all(b"two").unwrap();
        let mut duplicate = duplicate.finish().unwrap().into_inner();
        for index in 0..duplicate.len().saturating_sub(3) {
            if &duplicate[index..index + 4] == b"samo" {
                duplicate[index..index + 4].copy_from_slice(b"same");
            }
        }
        assert!(matches!(
            ManufacturingReleaseBundle::from_zip_bytes(&duplicate),
            Err(ManufacturingReleaseError::Archive(detail)) if detail.contains("duplicate")
        ));

        let mut symlink = zip::ZipWriter::new(Cursor::new(Vec::new()));
        symlink.start_file("link", options).unwrap();
        symlink.write_all(b"target").unwrap();
        let mut symlink = symlink.finish().unwrap().into_inner();
        let central = symlink
            .windows(4)
            .position(|window| window == b"PK\x01\x02")
            .unwrap();
        symlink[central + 5] = 3;
        symlink[central + 38..central + 42].copy_from_slice(&((0o120777_u32) << 16).to_le_bytes());
        assert!(matches!(
            ManufacturingReleaseBundle::from_zip_bytes(&symlink),
            Err(ManufacturingReleaseError::Archive(detail)) if detail.contains("symbolic-link")
        ));
    }

    proptest! {
        /// Exercise byte inputs shorter than 4 KiB with small entry and expansion limits.
        #[test]
        fn bounded_arbitrary_archive_bytes_never_panic(
            bytes in proptest::collection::vec(any::<u8>(), 0..4096)
        ) {
            let limits = ReleaseArchiveLimits {
                maximum_archive_bytes: 4096,
                maximum_entries: 64,
                maximum_file_bytes: 4096,
                maximum_total_bytes: 4096,
                maximum_compression_ratio: 16,
            };
            let _ = ManufacturingReleaseBundle::from_zip_bytes_with_limits(&bytes, limits);
        }
    }
}
