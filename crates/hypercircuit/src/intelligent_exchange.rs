//! Licensing-safe intelligent PCB exchange and external-adapter contracts.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::{Display, Formatter};
use std::path::{Path, PathBuf};
use std::time::Duration;

use quick_xml::Reader;
use quick_xml::events::Event;
use quick_xml::name::PrefixDeclaration;
use serde::{Deserialize, Serialize};

use crate::{PackageDigest, PortableArtifactPath};

mod subprocess;

/// Stable external-adapter wire protocol.
pub const INTELLIGENT_EXCHANGE_SCHEMA: &str = "hypercircuit.intelligent-pcb-exchange";
/// Current external-adapter wire revision.
pub const INTELLIGENT_EXCHANGE_VERSION: u32 = 1;

/// Intelligent manufacturing exchange family selected by a release.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum IntelligentPcbExchangeFormat {
    /// IPC-2581 revision C, validated only against caller-supplied official schemas.
    Ipc2581C,
    /// Siemens ODB++Design through a separately licensed adapter.
    OdbDesign,
    /// Deterministic non-production format used by adapter contract tests.
    ContractTest,
}

/// Versioned external adapter identity.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct IntelligentPcbExchangeAdapterIdentity {
    /// Producer name matched literally against the configured subprocess identity.
    pub name: String,
    /// Producer version string, independent of the integer protocol revision.
    pub version: String,
    /// Output family this adapter is configured to produce.
    pub format: IntelligentPcbExchangeFormat,
}

/// One content-addressed file inside an intelligent exchange package.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct IntelligentPcbExchangeFile {
    /// Portable relative name used to retrieve the payload.
    pub path: PortableArtifactPath,
    /// Nonblank producer label. Verification leaves content-type interpretation to the
    /// consumer.
    pub media_type: String,
    /// Length of the payload in bytes before JSON encoding.
    pub byte_len: u64,
    /// SHA-256 of exactly those bytes.
    pub digest: PackageDigest,
}

/// Canonical manifest for an adapter-produced package.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct IntelligentPcbExchangeManifest {
    /// Wire protocol name, required to match [`INTELLIGENT_EXCHANGE_SCHEMA`].
    pub schema: String,
    /// Wire revision, required to match [`INTELLIGENT_EXCHANGE_VERSION`].
    pub version: u32,
    /// Exchange family shared by the package and its producer.
    pub format: IntelligentPcbExchangeFormat,
    /// Producer declaration checked against the selected adapter during subprocess export.
    pub adapter: IntelligentPcbExchangeAdapterIdentity,
    /// Caller-supplied identity of the original release, preserved across format changes.
    pub source_release_digest: PackageDigest,
    /// One descriptor per payload in strictly increasing portable path order.
    pub files: Vec<IntelligentPcbExchangeFile>,
    /// Producer statements in digest order. Verification does not substantiate these claims.
    pub evidence: Vec<String>,
}

/// Exact adapter package bytes plus their canonical content-addressed manifest.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct IntelligentPcbExchangePackage {
    /// Declared identity and inventory. Call [`Self::verify`] after decoding or editing.
    pub manifest: IntelligentPcbExchangeManifest,
    /// Raw contents keyed by the exact portable path spelling, with no unlisted entries.
    pub files: BTreeMap<String, Vec<u8>>,
}

/// Keep media labels byte-for-byte, requiring at least one non-whitespace character.
fn validate_media_type(media_type: &str) -> Result<(), IntelligentPcbExchangeError> {
    if media_type.trim().is_empty() {
        return Err(IntelligentPcbExchangeError::InvalidManifest(
            "empty media type".into(),
        ));
    }
    Ok(())
}

impl IntelligentPcbExchangePackage {
    /// Build a package from path, media type and byte triples. Reject duplicate or
    /// invalid paths, blank labels, malformed release digests and format conflicts.
    /// Sort the descriptors by path and retain the supplied evidence order.
    pub fn new(
        format: IntelligentPcbExchangeFormat,
        adapter: IntelligentPcbExchangeAdapterIdentity,
        source_release_digest: PackageDigest,
        files: impl IntoIterator<Item = (String, String, Vec<u8>)>,
        evidence: Vec<String>,
    ) -> Result<Self, IntelligentPcbExchangeError> {
        if adapter.format != format {
            return Err(IntelligentPcbExchangeError::FormatMismatch);
        }
        let mut bytes_by_path = BTreeMap::new();
        let mut descriptors = Vec::new();
        for (path, media_type, bytes) in files {
            let path = PortableArtifactPath::new(path)?;
            validate_media_type(&media_type)?;
            descriptors.push(IntelligentPcbExchangeFile {
                path: path.clone(),
                media_type,
                byte_len: bytes.len() as u64,
                digest: PackageDigest::sha256(&bytes),
            });
            if bytes_by_path.insert(path.as_str().into(), bytes).is_some() {
                return Err(IntelligentPcbExchangeError::DuplicateFile(
                    path.as_str().into(),
                ));
            }
        }
        descriptors.sort_by(|left, right| left.path.cmp(&right.path));
        let package = Self {
            manifest: IntelligentPcbExchangeManifest {
                schema: INTELLIGENT_EXCHANGE_SCHEMA.into(),
                version: INTELLIGENT_EXCHANGE_VERSION,
                format,
                adapter,
                source_release_digest,
                files: descriptors,
                evidence,
            },
            files: bytes_by_path,
        };
        package.verify()?;
        Ok(package)
    }

    /// Check the protocol, format agreement, source digest syntax, canonical file
    /// inventory and each payload’s length and SHA-256. An empty inventory is valid.
    /// The caller remains responsible for authenticating the producer and release.
    pub fn verify(&self) -> Result<(), IntelligentPcbExchangeError> {
        if self.manifest.schema != INTELLIGENT_EXCHANGE_SCHEMA
            || self.manifest.version != INTELLIGENT_EXCHANGE_VERSION
        {
            return Err(IntelligentPcbExchangeError::ProtocolVersion);
        }
        if self.manifest.adapter.format != self.manifest.format {
            return Err(IntelligentPcbExchangeError::FormatMismatch);
        }
        self.manifest
            .source_release_digest
            .validate()
            .map_err(|_| {
                IntelligentPcbExchangeError::InvalidManifest("invalid source release digest".into())
            })?;
        let mut expected = BTreeSet::new();
        for descriptor in &self.manifest.files {
            if !expected.insert(descriptor.path.as_str()) {
                return Err(IntelligentPcbExchangeError::DuplicateFile(
                    descriptor.path.as_str().into(),
                ));
            }
            validate_media_type(&descriptor.media_type)?;
            let bytes = self.files.get(descriptor.path.as_str()).ok_or_else(|| {
                IntelligentPcbExchangeError::MissingFile(descriptor.path.as_str().into())
            })?;
            if bytes.len() as u64 != descriptor.byte_len
                || PackageDigest::sha256(bytes) != descriptor.digest
            {
                return Err(IntelligentPcbExchangeError::DigestMismatch(
                    descriptor.path.as_str().into(),
                ));
            }
        }
        if !self
            .manifest
            .files
            .is_sorted_by(|left, right| left.path < right.path)
        {
            return Err(IntelligentPcbExchangeError::InvalidManifest(
                "file paths out of order".into(),
            ));
        }
        if let Some(path) = self
            .files
            .keys()
            .find(|path| !expected.contains(path.as_str()))
        {
            return Err(IntelligentPcbExchangeError::UnexpectedFile(path.clone()));
        }
        Ok(())
    }

    /// Verify every file and return SHA-256 of the compact JSON manifest.
    ///
    /// Recheck the public fields on every call. Invalid metadata or changed payloads
    /// fail verification before hashing. JSON encoding errors return a protocol error.
    pub fn digest(&self) -> Result<PackageDigest, IntelligentPcbExchangeError> {
        self.verify()?;
        let bytes = serde_json::to_vec(&self.manifest)
            .map_err(|error| IntelligentPcbExchangeError::Protocol(error.to_string()))?;
        Ok(PackageDigest::sha256(&bytes))
    }
}

/// Request sent to an intelligent PCB exchange adapter.
#[derive(Clone, Debug, Eq, PartialEq, Serialize, Deserialize)]
pub struct IntelligentPcbExchangeRequest {
    /// Protocol name checked before launching the adapter.
    pub schema: String,
    /// Protocol revision checked independently of the source manifest.
    pub version: u32,
    /// Desired output family, which may differ from the source format.
    pub requested_format: IntelligentPcbExchangeFormat,
    /// Input bytes and provenance reverified before subprocess export.
    pub source: IntelligentPcbExchangePackage,
    /// Opaque adapter settings serialized in key order. The caller supplies their semantics.
    pub options: BTreeMap<String, String>,
}

impl IntelligentPcbExchangeRequest {
    /// Verify the source and request the selected output with an empty option map.
    pub fn new(
        requested_format: IntelligentPcbExchangeFormat,
        source: IntelligentPcbExchangePackage,
    ) -> Result<Self, IntelligentPcbExchangeError> {
        source.verify()?;
        Ok(Self {
            schema: INTELLIGENT_EXCHANGE_SCHEMA.into(),
            version: INTELLIGENT_EXCHANGE_VERSION,
            requested_format,
            source,
            options: BTreeMap::new(),
        })
    }
}

/// Exchange contract for implementations that can run outside the library process.
pub trait IntelligentPcbExchangeAdapter {
    /// Versioned adapter identity.
    fn identity(&self) -> &IntelligentPcbExchangeAdapterIdentity;
    /// Produces a verified content-addressed exchange package.
    fn export(
        &self,
        request: &IntelligentPcbExchangeRequest,
    ) -> Result<IntelligentPcbExchangePackage, IntelligentPcbExchangeError>;
}

/// Run a trusted external program with piped JSON input and output.
///
/// The timeout covers request and response pipes and the direct child's exit.
/// The caller provides process isolation and manages any descendants. On Unix
/// timeout closes the local pipe ends. Elsewhere an inherited pipe can keep a
/// detached I/O worker alive until the peer closes it.
pub struct SubprocessIntelligentPcbExchangeAdapter {
    /// Producer and output family required in a successful reply.
    identity: IntelligentPcbExchangeAdapterIdentity,
    /// Executable passed to the operating system with the caller’s privileges.
    program: PathBuf,
    /// Fixed argument vector passed directly to the program.
    arguments: Vec<String>,
    /// Shared time allowance for pipe transfer and child exit after spawn.
    timeout: Duration,
    /// Inclusive stdout byte limit before JSON decoding.
    maximum_response_bytes: u64,
}

impl SubprocessIntelligentPcbExchangeAdapter {
    /// Start with no arguments, a 120-second deadline and a 512 MiB reply limit.
    pub fn new(
        identity: IntelligentPcbExchangeAdapterIdentity,
        program: impl Into<PathBuf>,
    ) -> Self {
        Self {
            identity,
            program: program.into(),
            arguments: Vec::new(),
            timeout: Duration::from_secs(120),
            maximum_response_bytes: 512 * 1024 * 1024,
        }
    }

    /// Replace all fixed arguments in their invocation order.
    pub fn with_arguments(mut self, arguments: Vec<String>) -> Self {
        self.arguments = arguments;
        self
    }

    /// Set the time allowed after spawn for pipe I/O and child exit. Zero
    /// expires immediately. Validation, serialization, spawning, OS cleanup
    /// and reply decoding are outside this limit.
    pub fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    /// Overrides the maximum JSON response size.
    pub fn with_maximum_response_bytes(mut self, maximum: u64) -> Self {
        self.maximum_response_bytes = maximum;
        self
    }
}

impl IntelligentPcbExchangeAdapter for SubprocessIntelligentPcbExchangeAdapter {
    /// Return the configured identity without launching the program.
    fn identity(&self) -> &IntelligentPcbExchangeAdapterIdentity {
        &self.identity
    }

    /// Validate the request, send one JSON document and verify the returned package against
    /// the requested format, adapter identity and source release. On timeout,
    /// attempt to kill and reap the direct child. Even a syntactically complete
    /// reply needs EOF within the deadline to rule out additional bytes.
    fn export(
        &self,
        request: &IntelligentPcbExchangeRequest,
    ) -> Result<IntelligentPcbExchangePackage, IntelligentPcbExchangeError> {
        validate_request(request, &self.identity)?;
        let request_bytes = serde_json::to_vec(request)
            .map_err(|error| IntelligentPcbExchangeError::Protocol(error.to_string()))?;
        let output = self.run(request_bytes)?;
        let package: IntelligentPcbExchangePackage = serde_json::from_slice(&output)
            .map_err(|error| IntelligentPcbExchangeError::Protocol(error.to_string()))?;
        package.verify()?;
        if package.manifest.format != request.requested_format
            || package.manifest.adapter != self.identity
            || package.manifest.source_release_digest
                != request.source.manifest.source_release_digest
        {
            return Err(IntelligentPcbExchangeError::FormatMismatch);
        }
        Ok(package)
    }
}

/// Check the envelope, source package and requested output family before creating a child.
fn validate_request(
    request: &IntelligentPcbExchangeRequest,
    identity: &IntelligentPcbExchangeAdapterIdentity,
) -> Result<(), IntelligentPcbExchangeError> {
    if request.schema != INTELLIGENT_EXCHANGE_SCHEMA
        || request.version != INTELLIGENT_EXCHANGE_VERSION
    {
        return Err(IntelligentPcbExchangeError::ProtocolVersion);
    }
    request.source.verify()?;
    if request.requested_format != identity.format {
        return Err(IntelligentPcbExchangeError::FormatMismatch);
    }
    Ok(())
}

/// Caller-supplied official IPC-2581 schema identity and root policy.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Ipc2581XmlPolicy {
    /// Caller’s schema locator copied to the inspection record without retrieval.
    pub schema_uri: String,
    /// Caller’s schema identity copied without hashing any schema bytes.
    pub schema_digest: PackageDigest,
    /// Expected name of the single outer element excluding its optional prefix.
    pub root_local_name: String,
    /// Exact declaration spelling, either `xmlns` or `xmlns:prefix` for that root.
    pub namespace_attribute: String,
    /// Namespace value required on the declaration binding the root.
    pub namespace: String,
    /// Exact attribute name carrying the exchange revision on the root.
    pub revision_attribute: String,
    /// Required literal revision value.
    pub revision: String,
    /// Inclusive input size limit checked before parsing.
    pub maximum_bytes: usize,
    /// Inclusive element depth limit, counting the root as one and including empty tags.
    pub maximum_depth: usize,
    /// Inclusive reader event limit including the final end-of-file event.
    pub maximum_events: usize,
}

/// Security-focused inspection evidence produced before XSD validation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Ipc2581XmlInspection {
    /// Schema locator supplied by the caller for later validation.
    pub schema_uri: String,
    /// Local name read from the matched document root.
    pub root_local_name: String,
    /// Namespace bound to the inspected root.
    pub namespace: String,
    /// Revision value read from the root attribute.
    pub revision: String,
    /// Number of reader events through end of file, including comments and whitespace events.
    pub events: usize,
    /// Deepest element encountered, including empty elements and the root at depth one.
    pub maximum_depth: usize,
    /// Schema digest asserted by the caller, independent of the document contents.
    pub schema_digest: PackageDigest,
}

/// Inspect one XML root under the byte, event and depth limits. Reject DTDs,
/// references in text or attributes, and CDATA outside the root. Require the
/// selected namespace declaration to bind the root and match the revision literally.
///
/// This is deliberately not a substitute for validation against the official
/// XSD named by `policy`.
pub fn inspect_ipc2581_xml(
    bytes: &[u8],
    policy: &Ipc2581XmlPolicy,
) -> Result<Ipc2581XmlInspection, IntelligentPcbExchangeError> {
    if bytes.len() > policy.maximum_bytes {
        return Err(IntelligentPcbExchangeError::XmlLimit(
            "document byte limit exceeded".into(),
        ));
    }
    let mut reader = Reader::from_reader(bytes);
    reader.config_mut().check_end_names = true;
    let mut depth = 0_usize;
    let mut maximum_depth = 0_usize;
    let mut events = 0_usize;
    let mut root = None;
    let mut root_closed = false;
    loop {
        let event = reader
            .read_event()
            .map_err(|error| IntelligentPcbExchangeError::Xml(error.to_string()))?;
        events += 1;
        if events > policy.maximum_events {
            return Err(IntelligentPcbExchangeError::XmlLimit(
                "XML event limit exceeded".into(),
            ));
        }
        let starts_container = matches!(&event, Event::Start(_));
        match event {
            Event::DocType(_) | Event::GeneralRef(_) => {
                return Err(IntelligentPcbExchangeError::Xml(
                    "DTD and entity references are forbidden".into(),
                ));
            }
            Event::Start(element) | Event::Empty(element) => {
                if depth == 0 && root.is_some() {
                    return Err(IntelligentPcbExchangeError::Xml(
                        "XML document has multiple root elements".into(),
                    ));
                }
                let mut namespace = None;
                let mut revision = None;
                for attribute in element.attributes().with_checks(true) {
                    let attribute = attribute
                        .map_err(|error| IntelligentPcbExchangeError::Xml(error.to_string()))?;
                    let value: &str = attribute.value.as_ref();
                    // Attribute references do not produce GeneralRef events.
                    if value.contains('&') {
                        return Err(IntelligentPcbExchangeError::Xml(
                            "entity references are forbidden in attributes".into(),
                        ));
                    }
                    if root.is_none() {
                        let name: &str = attribute.key.as_ref();
                        if name == policy.namespace_attribute {
                            let binding = match element.name().prefix() {
                                None => PrefixDeclaration::Default,
                                Some(prefix) if !prefix.into_inner().is_empty() => {
                                    PrefixDeclaration::Named(prefix.into_inner())
                                }
                                Some(_) => {
                                    return Err(IntelligentPcbExchangeError::Xml(
                                        "empty root prefix".into(),
                                    ));
                                }
                            };
                            if attribute.key.as_namespace_binding() != Some(binding) {
                                return Err(IntelligentPcbExchangeError::Xml(
                                    "namespace declaration does not bind the root".into(),
                                ));
                            }
                            namespace = Some(value.to_owned());
                        }
                        if name == policy.revision_attribute {
                            revision = Some(value.to_owned());
                        }
                    }
                }
                if root.is_none() {
                    let local = element.local_name().as_ref().to_owned();
                    let namespace = namespace.ok_or_else(|| {
                        IntelligentPcbExchangeError::Xml(
                            "root namespace attribute is missing".into(),
                        )
                    })?;
                    let revision = revision.ok_or_else(|| {
                        IntelligentPcbExchangeError::Xml(
                            "root revision attribute is missing".into(),
                        )
                    })?;
                    if local != policy.root_local_name
                        || namespace != policy.namespace
                        || revision != policy.revision
                    {
                        return Err(IntelligentPcbExchangeError::Xml(
                            "root, namespace, or revision does not match supplied schema policy"
                                .into(),
                        ));
                    }
                    root = Some((local, namespace, revision));
                }
                if starts_container {
                    depth += 1;
                    maximum_depth = maximum_depth.max(depth);
                    if depth > policy.maximum_depth {
                        return Err(IntelligentPcbExchangeError::XmlLimit(
                            "XML nesting depth exceeded".into(),
                        ));
                    }
                } else {
                    maximum_depth = maximum_depth.max(depth.saturating_add(1));
                    if depth.saturating_add(1) > policy.maximum_depth {
                        return Err(IntelligentPcbExchangeError::XmlLimit(
                            "XML nesting depth exceeded".into(),
                        ));
                    }
                    if depth == 0 {
                        root_closed = true;
                    }
                }
            }
            Event::End(_) => {
                depth = depth.checked_sub(1).ok_or_else(|| {
                    IntelligentPcbExchangeError::Xml("unbalanced XML end tag".into())
                })?;
                if depth == 0 {
                    root_closed = true;
                }
            }
            Event::CData(_) if depth == 0 => {
                return Err(IntelligentPcbExchangeError::Xml(
                    "CDATA outside the root element".into(),
                ));
            }
            Event::Text(text) => {
                let text: &str = text.as_ref();
                let bytes = text.as_bytes();
                if depth == 0 && bytes.iter().any(|byte| !byte.is_ascii_whitespace()) {
                    return Err(IntelligentPcbExchangeError::Xml(
                        "non-whitespace content outside the root element".into(),
                    ));
                }
            }
            Event::Eof => break,
            _ => {}
        }
    }
    if depth != 0 || !root_closed {
        return Err(IntelligentPcbExchangeError::Xml(
            "unbalanced XML document".into(),
        ));
    }
    let (root_local_name, namespace, revision) =
        root.ok_or_else(|| IntelligentPcbExchangeError::Xml("XML document has no root".into()))?;
    Ok(Ipc2581XmlInspection {
        schema_uri: policy.schema_uri.clone(),
        root_local_name,
        namespace,
        revision,
        events,
        maximum_depth,
        schema_digest: policy.schema_digest.clone(),
    })
}

/// Typed adapter, protocol, process, or secure-XML failure.
#[derive(Debug)]
pub enum IntelligentPcbExchangeError {
    /// A file name failed portable path admission.
    ArtifactPath(
        /// Underlying catalog diagnostic including the rejected spelling.
        crate::ArtifactCatalogError,
    ),
    /// The schema name or wire revision is unsupported.
    ProtocolVersion,
    /// A JSON message could not be encoded or decoded.
    Protocol(
        /// JSON codec diagnostic.
        String,
    ),
    /// Manifest metadata violates the package construction rules.
    InvalidManifest(
        /// Metadata rule that failed.
        String,
    ),
    /// Format, producer identity or source release differs from the required value.
    FormatMismatch,
    /// Two descriptors claim one path.
    DuplicateFile(
        /// Repeated portable path.
        String,
    ),
    /// A listed file has no payload.
    MissingFile(
        /// Path named by the manifest.
        String,
    ),
    /// A payload has no corresponding descriptor.
    UnexpectedFile(
        /// Unlisted payload key.
        String,
    ),
    /// A payload differs from its descriptor in length or SHA-256.
    DigestMismatch(
        /// Path of the changed file.
        String,
    ),
    /// Launching the child, polling its status or communicating over a pipe failed.
    Process(
        /// Operating system or pipe worker diagnostic.
        String,
    ),
    /// The child exited unsuccessfully.
    Crashed {
        /// Exit code when the operating system supplies one.
        status: Option<i32>,
        /// Lossy UTF-8 from at most the first 65,537 standard error bytes.
        stderr: String,
    },
    /// The time allowance expired before pipe transfer and child exit were confirmed.
    Timeout,
    /// Standard output exceeded the configured JSON byte allowance.
    ResponseLimit,
    /// XML parsing or a document policy check failed.
    Xml(
        /// Parser or inspection diagnostic.
        String,
    ),
    /// A byte, depth or event allowance was exceeded.
    XmlLimit(
        /// Resource that exceeded its limit.
        String,
    ),
}

impl From<crate::ArtifactCatalogError> for IntelligentPcbExchangeError {
    /// Retain the typed portable-path refusal at the exchange boundary.
    fn from(value: crate::ArtifactCatalogError) -> Self {
        Self::ArtifactPath(value)
    }
}

impl Display for IntelligentPcbExchangeError {
    /// Display the variant and its diagnostic fields using their debug representation.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        write!(formatter, "{self:?}")
    }
}

impl std::error::Error for IntelligentPcbExchangeError {
    /// Preserve the catalog error returned by portable path admission.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::ArtifactPath(error) => Some(error),
            _ => None,
        }
    }
}

/// Check whether the path resolves to a regular file. This neither searches
/// the command path nor checks execution permissions or protocol compatibility.
pub fn intelligent_exchange_adapter_available(program: &Path) -> bool {
    program.is_file()
}

/// Exercise byte integrity, adapter failures and bounded XML inspection on synthetic inputs.
#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// Use version one of the fixture producer for the requested output family.
    fn identity(format: IntelligentPcbExchangeFormat) -> IntelligentPcbExchangeAdapterIdentity {
        IntelligentPcbExchangeAdapterIdentity {
            name: "fixture-adapter".into(),
            version: "1".into(),
            format,
        }
    }

    /// Wrap an empty JSON object with a stable release identity for adapter requests.
    fn source_package() -> IntelligentPcbExchangePackage {
        IntelligentPcbExchangePackage::new(
            IntelligentPcbExchangeFormat::ContractTest,
            identity(IntelligentPcbExchangeFormat::ContractTest),
            PackageDigest::sha256(b"release"),
            [(
                "source/release.json".into(),
                "application/json".into(),
                b"{}".to_vec(),
            )],
            Vec::new(),
        )
        .unwrap()
    }

    /// Flip one payload byte without changing its length, restore it and independently reject
    /// a newer protocol revision.
    #[test]
    fn content_addressed_package_rejects_tampering_and_version_drift() {
        let mut package = IntelligentPcbExchangePackage::new(
            IntelligentPcbExchangeFormat::ContractTest,
            identity(IntelligentPcbExchangeFormat::ContractTest),
            PackageDigest::sha256(b"release"),
            [(
                "output/package.bin".into(),
                "application/octet-stream".into(),
                b"fixture".to_vec(),
            )],
            vec!["not a production exchange format".into()],
        )
        .unwrap();
        package.verify().unwrap();
        package.files.get_mut("output/package.bin").unwrap()[0] ^= 1;
        assert!(matches!(
            package.digest(),
            Err(IntelligentPcbExchangeError::DigestMismatch(_))
        ));
        assert!(matches!(
            package.verify(),
            Err(IntelligentPcbExchangeError::DigestMismatch(_))
        ));
        package.files.get_mut("output/package.bin").unwrap()[0] ^= 1;
        package.manifest.version += 1;
        assert!(matches!(
            package.verify(),
            Err(IntelligentPcbExchangeError::ProtocolVersion)
        ));
    }

    /// Bind the fixture root to revision C with room for a single layer of children.
    fn xml_policy() -> Ipc2581XmlPolicy {
        Ipc2581XmlPolicy {
            schema_uri: "fixture://licensed-schema.xsd".into(),
            schema_digest: PackageDigest::sha256(b"schema"),
            root_local_name: "IPC-2581".into(),
            namespace_attribute: "xmlns".into(),
            namespace: "urn:fixture:ipc2581".into(),
            revision_attribute: "revision".into(),
            revision: "C".into(),
            maximum_bytes: 1024,
            maximum_depth: 2,
            maximum_events: 32,
        }
    }

    /// Require replay to enforce the same media rule as construction even after a JSON trip.
    #[test]
    fn exchange_replay_rejects_blank_media() {
        let mut package = source_package();
        package.manifest.files[0].media_type = " \t".into();
        let bytes = serde_json::to_vec(&package).unwrap();
        let replay: IntelligentPcbExchangePackage = serde_json::from_slice(&bytes).unwrap();
        assert!(matches!(
            IntelligentPcbExchangeRequest::new(IntelligentPcbExchangeFormat::OdbDesign, replay),
            Err(IntelligentPcbExchangeError::InvalidManifest(_))
        ));
    }

    /// Construction orders paths independently of insertion. A reordered manifest would
    /// identify the same payloads by a second digest, so refuse it on replay.
    #[test]
    fn exchange_replay_requires_canonical_path_order() {
        let mut package = IntelligentPcbExchangePackage::new(
            IntelligentPcbExchangeFormat::ContractTest,
            identity(IntelligentPcbExchangeFormat::ContractTest),
            PackageDigest::sha256(b"release"),
            ["z", "a"].map(|path| (path.into(), "text/plain".into(), path.as_bytes().to_vec())),
            vec![],
        )
        .unwrap();
        assert_eq!(package.manifest.files[0].path.as_str(), "a");
        package.verify().unwrap();
        assert_eq!(
            package.digest().unwrap(),
            PackageDigest::sha256(&serde_json::to_vec(&package.manifest).unwrap())
        );
        package.manifest.files.reverse();
        assert!(matches!(
            package.verify(),
            Err(IntelligentPcbExchangeError::InvalidManifest(_))
        ));
    }

    /// Keep the catalog's original invalid path available to error-chain consumers.
    #[test]
    fn exchange_error_exposes_path_source() {
        let error = IntelligentPcbExchangePackage::new(
            IntelligentPcbExchangeFormat::ContractTest,
            identity(IntelligentPcbExchangeFormat::ContractTest),
            PackageDigest::sha256(b"release"),
            [("../a".into(), "text/plain".into(), vec![])],
            vec![],
        )
        .unwrap_err();
        assert!(matches!(
            std::error::Error::source(&error).and_then(|cause| cause.downcast_ref::<crate::ArtifactCatalogError>()),
            Some(crate::ArtifactCatalogError::InvalidPath(path)) if path == "../a"
        ));
    }

    /// A public field edit can invalidate a release identity before manifest serialization.
    #[test]
    fn exchange_digest_refuses_invalid_release_identity() {
        let mut package = source_package();
        package.manifest.source_release_digest.value.clear();
        assert!(matches!(
            package.digest(),
            Err(IntelligentPcbExchangeError::InvalidManifest(_))
        ));
        assert!(matches!(
            package.verify(),
            Err(IntelligentPcbExchangeError::InvalidManifest(_))
        ));
    }

    /// Only the declaration for the root's actual prefix supplies its namespace.
    #[test]
    fn ipc_namespace_belongs_to_the_root() {
        let mut policy = xml_policy();
        let wrong =
            br#"<p:IPC-2581 xmlns="urn:fixture:ipc2581" xmlns:p="urn:other" revision="C"/>"#;
        assert!(matches!(
            inspect_ipc2581_xml(wrong, &policy),
            Err(IntelligentPcbExchangeError::Xml(_))
        ));
        policy.namespace_attribute = "xmlns:p".into();
        let valid = br#"<p:IPC-2581 xmlns:p="urn:fixture:ipc2581" revision="C"/>"#;
        let result = inspect_ipc2581_xml(valid, &policy).unwrap();
        assert_eq!(result.namespace, policy.namespace);
        assert_eq!(result.maximum_depth, 1);
        assert_eq!(result.events, 2);
        let unused = br#"<IPC-2581 xmlns:p="urn:fixture:ipc2581" revision="C"/>"#;
        assert!(matches!(
            inspect_ipc2581_xml(unused, &policy),
            Err(IntelligentPcbExchangeError::Xml(_))
        ));
    }

    /// References in attributes must meet the same restriction as references in text.
    #[test]
    fn ipc_attributes_refuse_references_at_every_depth() {
        for xml in [
            r#"<IPC-2581 xmlns="urn:fixture:ipc2581" revision="C" label="&amp;"/>"#,
            r#"<IPC-2581 xmlns="urn:fixture:ipc2581" revision="C"><a label="&#65;"/></IPC-2581>"#,
            r#"<IPC-2581 xmlns="urn:fixture:ipc2581" revision="C"><a label="&name;"/></IPC-2581>"#,
        ] {
            assert!(
                matches!(
                    inspect_ipc2581_xml(xml.as_bytes(), &xml_policy()),
                    Err(IntelligentPcbExchangeError::Xml(_))
                ),
                "{xml}"
            );
        }
    }

    /// Literal ampersands in character data are harmless inside the root only.
    #[test]
    fn ipc_cdata_stays_inside_the_root() {
        let valid =
            br#"<IPC-2581 xmlns="urn:fixture:ipc2581" revision="C"><![CDATA[&]]></IPC-2581>"#;
        inspect_ipc2581_xml(valid, &xml_policy()).unwrap();
        let trailing = br#"<IPC-2581 xmlns="urn:fixture:ipc2581" revision="C"/><![CDATA[extra]]>"#;
        assert!(matches!(
            inspect_ipc2581_xml(trailing, &xml_policy()),
            Err(IntelligentPcbExchangeError::Xml(_))
        ));
    }

    /// Accept the fixture revision and schema locator, then reject a DTD, an over-depth empty
    /// element, multiple roots and invalid UTF-8 in names or attributes.
    #[test]
    fn ipc_xml_inspection_rejects_entities_and_depth_bombs() {
        let policy = xml_policy();
        let valid = br#"<IPC-2581 xmlns="urn:fixture:ipc2581" revision="C"><Content/></IPC-2581>"#;
        let inspection = inspect_ipc2581_xml(valid, &policy).unwrap();
        assert_eq!(inspection.revision, "C");
        assert_eq!(inspection.schema_uri, policy.schema_uri);
        assert!(inspect_ipc2581_xml(
            br#"<!DOCTYPE x [<!ENTITY e SYSTEM "file:///etc/passwd">]><IPC-2581 xmlns="urn:fixture:ipc2581" revision="C"/>"#,
            &policy
        )
        .is_err());
        assert!(
            inspect_ipc2581_xml(
                br#"<IPC-2581 xmlns="urn:fixture:ipc2581" revision="C"><a><b/></a></IPC-2581>"#,
                &policy
            )
            .is_err()
        );
        assert!(
            inspect_ipc2581_xml(
                br#"<IPC-2581 xmlns="urn:fixture:ipc2581" revision="C"/><second/>"#,
                &policy
            )
            .is_err()
        );
        // Invalid UTF-8 in a name or an attribute value is an XML error, not
        // a lossy decode.
        for invalid in [
            &b"<IPC-2581\xff xmlns=\"urn:fixture:ipc2581\" revision=\"C\"/>"[..],
            &b"<IPC-2581 xmlns=\"urn:fixture:ipc2581\" revision=\"C\xff\"/>"[..],
        ] {
            assert!(matches!(
                inspect_ipc2581_xml(invalid, &policy),
                Err(IntelligentPcbExchangeError::Xml(_))
            ));
        }
    }

    proptest! {
        /// Exercise arbitrary inputs shorter than 2048 bytes with bounded depth and event
        /// counts. Both inspection and typed rejection are valid outcomes.
        #[test]
        fn bounded_arbitrary_ipc2581_xml_never_panics(
            bytes in proptest::collection::vec(any::<u8>(), 0..2048)
        ) {
            let policy = Ipc2581XmlPolicy {
                maximum_bytes: 2048,
                maximum_depth: 16,
                maximum_events: 256,
                ..xml_policy()
            };
            let _ = inspect_ipc2581_xml(&bytes, &policy);
        }
    }

    /// A complete, valid response still requires EOF on both output streams.
    /// The shell finishes immediately and a short-lived worker inherits just one.
    #[cfg(unix)]
    #[test]
    fn subprocess_deadline_covers_inherited_stdout_and_stderr() {
        let source = source_package();
        let request =
            IntelligentPcbExchangeRequest::new(source.manifest.format, source.clone()).unwrap();
        let reply = serde_json::to_string(&source).unwrap();
        for redirect in ["2>/dev/null", ">/dev/null"] {
            let adapter = SubprocessIntelligentPcbExchangeAdapter::new(
                source.manifest.adapter.clone(),
                "/bin/sh",
            )
            .with_arguments(vec![
                "-c".into(),
                format!(r#"cat >/dev/null && printf %s "$1"; sleep 3 {redirect} &"#),
                "adapter".into(),
                reply.clone(),
            ])
            .with_timeout(Duration::from_millis(100));
            let start = std::time::Instant::now();
            let result = adapter.export(&request);
            assert!(
                matches!(result, Err(IntelligentPcbExchangeError::Timeout)),
                "{redirect}: {result:?}"
            );
            assert!(start.elapsed() < Duration::from_secs(3), "waited for EOF");
        }
    }

    /// Keep only the read end of stdin open across shell exit. A request larger
    /// than the pipe capacity cannot complete while the worker sleeps.
    #[cfg(unix)]
    #[test]
    fn subprocess_deadline_covers_inherited_stdin() {
        let source = source_package();
        let adapter = SubprocessIntelligentPcbExchangeAdapter::new(
            source.manifest.adapter.clone(),
            "/bin/sh",
        )
        .with_arguments(vec![
            "-c".into(),
            "exec 3<&0; sleep 3 <&3 >/dev/null 2>&1 &".into(),
        ])
        .with_timeout(Duration::from_millis(100));
        let mut request =
            IntelligentPcbExchangeRequest::new(source.manifest.format, source).unwrap();
        request
            .options
            .insert("large".into(), "x".repeat(2 * 1024 * 1024));
        let start = std::time::Instant::now();
        let result = adapter.export(&request);
        assert!(
            matches!(result, Err(IntelligentPcbExchangeError::Timeout)),
            "{result:?}"
        );
        assert!(start.elapsed() < Duration::from_secs(3), "waited for stdin");
    }

    /// EOF on every pipe still leaves the exit status to be checked.
    #[cfg(unix)]
    #[test]
    fn subprocess_deadline_covers_exit_after_pipes_close() {
        let source = source_package();
        let adapter = SubprocessIntelligentPcbExchangeAdapter::new(
            source.manifest.adapter.clone(),
            "/bin/sh",
        )
        .with_arguments(vec![
            "-c".into(),
            "cat >/dev/null; exec sleep 3 </dev/null >/dev/null 2>&1".into(),
        ])
        .with_timeout(Duration::from_millis(100));
        let request = IntelligentPcbExchangeRequest::new(source.manifest.format, source).unwrap();
        let start = std::time::Instant::now();
        assert!(matches!(
            adapter.export(&request),
            Err(IntelligentPcbExchangeError::Timeout)
        ));
        assert!(start.elapsed() < Duration::from_secs(3), "waited for exit");
    }

    /// The producer fills stdout before consuming the large request. Both
    /// directions must progress, including the final byte of an exact-limit reply.
    #[cfg(unix)]
    #[test]
    fn subprocess_transfers_large_request_and_reply_at_exact_limit() {
        let source = source_package();
        let mut request =
            IntelligentPcbExchangeRequest::new(source.manifest.format, source.clone()).unwrap();
        request
            .options
            .insert("large".into(), "x".repeat(256 * 1024));
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("reply");
        let mut reply = vec![b' '; 256 * 1024];
        serde_json::to_writer(&mut reply, &source).unwrap();
        std::fs::write(&path, &reply).unwrap();
        let adapter = SubprocessIntelligentPcbExchangeAdapter::new(
            source.manifest.adapter.clone(),
            "/bin/sh",
        )
        .with_arguments(vec![
            "-c".into(),
            r#"cat "$1" && cat >/dev/null"#.into(),
            "adapter".into(),
            path.to_str().unwrap().into(),
        ])
        .with_maximum_response_bytes(reply.len() as u64)
        .with_timeout(Duration::from_secs(5));
        assert_eq!(adapter.export(&request).unwrap(), source);
    }

    /// Distinguish a shell exiting with status seven, a busy child exceeding its deadline,
    /// invalid JSON, a six-byte reply under a three-byte limit and a stale request.
    #[cfg(unix)]
    #[test]
    fn subprocess_boundary_reports_crash_timeout_malformed_output_and_version_drift() {
        let adapter_identity = identity(IntelligentPcbExchangeFormat::OdbDesign);
        let request = IntelligentPcbExchangeRequest::new(
            IntelligentPcbExchangeFormat::OdbDesign,
            source_package(),
        )
        .unwrap();
        let crashed =
            SubprocessIntelligentPcbExchangeAdapter::new(adapter_identity.clone(), "/bin/sh")
                .with_arguments(vec!["-c".into(), "exit 7".into()]);
        assert!(matches!(
            crashed.export(&request),
            Err(IntelligentPcbExchangeError::Crashed {
                status: Some(7),
                ..
            })
        ));

        let timed_out =
            SubprocessIntelligentPcbExchangeAdapter::new(adapter_identity.clone(), "/bin/sh")
                .with_arguments(vec!["-c".into(), "while :; do :; done".into()])
                .with_timeout(Duration::from_millis(20));
        assert!(matches!(
            timed_out.export(&request),
            Err(IntelligentPcbExchangeError::Timeout)
        ));

        let malformed =
            SubprocessIntelligentPcbExchangeAdapter::new(adapter_identity.clone(), "/bin/sh")
                .with_arguments(vec![
                    "-c".into(),
                    "cat >/dev/null && printf not-json".into(),
                ]);
        assert!(matches!(
            malformed.export(&request),
            Err(IntelligentPcbExchangeError::Protocol(_))
        ));

        let oversized =
            SubprocessIntelligentPcbExchangeAdapter::new(adapter_identity.clone(), "/bin/sh")
                .with_arguments(vec!["-c".into(), "cat >/dev/null && printf 123456".into()])
                .with_maximum_response_bytes(3);
        assert!(matches!(
            oversized.export(&request),
            Err(IntelligentPcbExchangeError::ResponseLimit)
        ));

        let mut stale = request;
        stale.version += 1;
        assert!(matches!(
            validate_request(&stale, &adapter_identity),
            Err(IntelligentPcbExchangeError::ProtocolVersion)
        ));
    }
}
