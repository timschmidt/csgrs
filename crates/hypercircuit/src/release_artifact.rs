//! Canonical manufacturing-release artifact identity and catalogs.

use std::cmp::Ordering;
use std::fmt::{Display, Formatter};

use serde::{Deserialize, Serialize};
use unicode_normalization::UnicodeNormalization;

use crate::PackageDigest;

/// Typed role of one file in a manufacturing release.
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReleaseArtifactRole {
    /// Inventory of manufacturing outputs and their fabrication metadata.
    FabricationManifest,
    /// Gerber artwork for a physical board layer.
    Gerber,
    /// Gerber job file describing the fabrication layer set.
    GerberJob,
    /// Drill or routed-hole manufacturing data.
    Drill,
    /// Connectivity data for electrical test or fabrication.
    Netlist,
    /// Assembly bill of materials.
    Bom,
    /// Component placement data for assembly.
    PickAndPlace,
    /// Assembly records or their format descriptions.
    AssemblyData,
    /// Design-rule coverage and findings for the board.
    DrcReport,
    /// Native circuit and layout intent used to produce this release.
    SemanticDocument,
    /// Static Analysis Results Interchange Format findings.
    Sarif,
    /// Retained manufacturing panel intent.
    PanelDefinition,
    /// Electrical test intent or associated coverage evidence.
    TestIntent,
    /// Human-readable drawing, such as the panel SVG.
    Drawing,
    /// Instructions accompanying the release files.
    Readme,
    /// Caller-defined role, such as a JSON schema.
    Other(
        /// Role label retained in the manifest.
        String,
    ),
}

/// Rejected portable artifact path or catalog.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ArtifactCatalogError {
    /// The supplied UTF-8 path violates the catalog naming rules.
    InvalidPath(
        /// Original input.
        String,
    ),
    /// The same path occurs twice, regardless of artifact role.
    DuplicatePath(
        /// Repeated path.
        String,
    ),
    /// An entry precedes its predecessor in lexical path order.
    OutOfOrderPath(
        /// First path encountered that sorts before the preceding entry.
        String,
    ),
}

impl Display for ArtifactCatalogError {
    /// Include the offending path in the diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidPath(path) => write!(formatter, "invalid portable artifact path {path:?}"),
            Self::OutOfOrderPath(path) => {
                write!(formatter, "artifact path {path:?} is out of order")
            }
            Self::DuplicatePath(path) => write!(formatter, "duplicate artifact path {path:?}"),
        }
    }
}

impl std::error::Error for ArtifactCatalogError {}

/// Portable normalized relative UTF-8 path.
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd, Serialize)]
#[serde(transparent)]
pub struct PortableArtifactPath(
    /// Validated spelling retained verbatim as the manifest key.
    String,
);

impl<'de> Deserialize<'de> for PortableArtifactPath {
    /// Apply the same path admission rules when decoding a manifest string.
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        let path = String::deserialize(deserializer)?;
        Self::new(path).map_err(serde::de::Error::custom)
    }
}

impl PortableArtifactPath {
    /// Require a nonempty NFC string of slash-separated components. Reject empty,
    /// dot and parent components, backslashes, NUL, surrounding component
    /// whitespace, and standalone ASCII drive designators such as `C:`.
    /// Equality and ordering use the retained case-sensitive spelling.
    pub fn new(path: impl Into<String>) -> Result<Self, ArtifactCatalogError> {
        let path = path.into();
        let normalized = path.nfc().collect::<String>();
        let invalid = path.is_empty()
            || normalized != path
            || path.starts_with('/')
            || path.starts_with('\\')
            || path.contains('\\')
            || path.contains('\0')
            || path.split('/').any(|part| {
                part.is_empty()
                    || part == "."
                    || part == ".."
                    || part.trim() != part
                    || (part.len() == 2
                        && part.as_bytes()[0].is_ascii_alphabetic()
                        && part.as_bytes()[1] == b':')
            });
        if invalid {
            return Err(ArtifactCatalogError::InvalidPath(path));
        }
        Ok(Self(path))
    }

    /// Returns the normalized portable display form.
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

/// Immutable identity of one exact artifact byte stream.
#[derive(Clone, Debug, Eq, Ord, PartialEq, PartialOrd, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReleaseArtifactDescriptor {
    /// Relative name under which the release publishes these bytes.
    pub path: PortableArtifactPath,
    /// Intended manufacturing or evidence use of the file.
    pub role: ReleaseArtifactRole,
    /// Expected number of bytes before archive compression.
    pub byte_length: u64,
    /// Expected content digest. Verification recomputes SHA-256 over the exact file bytes.
    pub digest: PackageDigest,
}

impl ReleaseArtifactDescriptor {
    /// Describes exact bytes with canonical SHA-256 identity.
    pub fn from_bytes(
        path: impl Into<String>,
        role: ReleaseArtifactRole,
        bytes: &[u8],
    ) -> Result<Self, ArtifactCatalogError> {
        Ok(Self {
            path: PortableArtifactPath::new(path)?,
            role,
            byte_length: bytes.len() as u64,
            digest: PackageDigest::sha256(bytes),
        })
    }

    /// True when size and exact-byte digest still match this descriptor.
    pub fn verifies(&self, bytes: &[u8]) -> bool {
        self.byte_length == bytes.len() as u64 && self.digest == PackageDigest::sha256(bytes)
    }
}

/// Deterministically ordered complete release artifact inventory.
#[derive(Clone, Debug, Default, Eq, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ArtifactCatalog {
    /// Entries in ascending path order. Call [`Self::validate`] after editing this list.
    #[serde(deserialize_with = "ArtifactCatalog::deserialize_entries")]
    pub artifacts: Vec<ReleaseArtifactDescriptor>,
}

impl ArtifactCatalog {
    /// Sorts descriptors by path/role and rejects duplicate paths.
    pub fn new(
        mut artifacts: Vec<ReleaseArtifactDescriptor>,
    ) -> Result<Self, ArtifactCatalogError> {
        artifacts.sort_by(|left, right| (&left.path, &left.role).cmp(&(&right.path, &right.role)));
        let catalog = Self { artifacts };
        catalog.validate()?;
        Ok(catalog)
    }

    /// Require strictly increasing paths. An empty or singleton catalog is valid.
    /// File contents are verified separately by [`ReleaseArtifactDescriptor::verifies`].
    pub fn validate(&self) -> Result<(), ArtifactCatalogError> {
        for pair in self.artifacts.windows(2) {
            let path = &pair[1].path;
            match pair[0].path.cmp(path) {
                Ordering::Less => {}
                Ordering::Equal => {
                    return Err(ArtifactCatalogError::DuplicatePath(path.as_str().into()));
                }
                Ordering::Greater => {
                    return Err(ArtifactCatalogError::OutOfOrderPath(path.as_str().into()));
                }
            }
        }
        Ok(())
    }

    /// Validate the received order before returning the decoded entries to Serde.
    fn deserialize_entries<'de, D>(
        deserializer: D,
    ) -> Result<Vec<ReleaseArtifactDescriptor>, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        let catalog = Self {
            artifacts: Vec::deserialize(deserializer)?,
        };
        catalog.validate().map_err(serde::de::Error::custom)?;
        Ok(catalog.artifacts)
    }

    /// Encode compact manifest JSON in the current entry order. After direct mutation
    /// the caller must validate the list to establish that these bytes are canonical.
    pub fn canonical_bytes(&self) -> Vec<u8> {
        serde_json::to_vec(self).expect("artifact catalogs are infallibly serializable")
    }

    /// Hash the current serialized descriptor list with SHA-256.
    pub fn digest(&self) -> PackageDigest {
        PackageDigest::sha256(&self.canonical_bytes())
    }
}

/// Path admission, byte verification and ordering at both catalog entry points.
#[cfg(test)]
mod tests {
    use super::*;

    /// Decode the constructor's catalog unchanged. Reordered or repeated entries
    /// must fail so an imported inventory has the same ordering and uniqueness.
    #[test]
    fn decoding_requires_unique_paths_in_canonical_order() {
        let first =
            ReleaseArtifactDescriptor::from_bytes("a.csv", ReleaseArtifactRole::Bom, b"a").unwrap();
        let second =
            ReleaseArtifactDescriptor::from_bytes("b.csv", ReleaseArtifactRole::PickAndPlace, b"b")
                .unwrap();
        let catalog = ArtifactCatalog::new(vec![second.clone(), first.clone()]).unwrap();
        assert_eq!(
            serde_json::from_slice::<ArtifactCatalog>(&catalog.canonical_bytes()).unwrap(),
            catalog
        );
        for entries in [[&second, &first], [&first, &first]] {
            let json = serde_json::json!({"artifacts": entries});
            assert!(serde_json::from_value::<ArtifactCatalog>(json).is_err());
        }
    }

    /// Opposite insertion orders must yield identical canonical bytes and digest.
    #[test]
    fn insertion_order_does_not_change_catalog_bytes_or_digest() {
        let left = ReleaseArtifactDescriptor::from_bytes(
            "fab/top.gbr",
            ReleaseArtifactRole::Gerber,
            b"top",
        )
        .unwrap();
        let right = ReleaseArtifactDescriptor::from_bytes(
            "assembly/bom.csv",
            ReleaseArtifactRole::Bom,
            b"bom",
        )
        .unwrap();
        let a = ArtifactCatalog::new(vec![left.clone(), right.clone()]).unwrap();
        let b = ArtifactCatalog::new(vec![right, left]).unwrap();

        assert_eq!(a.canonical_bytes(), b.canonical_bytes());
        assert_eq!(a.digest(), b.digest());
    }

    /// Exercise path admission, normalized Unicode spelling, changed bytes and repeated names.
    #[test]
    fn path_traversal_duplicates_and_byte_mutation_are_rejected_or_detected() {
        assert!(PortableArtifactPath::new("../secret").is_err());
        assert!(serde_json::from_str::<PortableArtifactPath>("\"../secret\"").is_err());
        assert!(PortableArtifactPath::new("C:/secret").is_err());
        assert!(PortableArtifactPath::new("fab\\top.gbr").is_err());
        assert!(PortableArtifactPath::new("fab/cafe\u{301}.gbr").is_err());
        assert!(PortableArtifactPath::new("fab/caf\u{e9}.gbr").is_ok());
        let descriptor = ReleaseArtifactDescriptor::from_bytes(
            "fab/top.gbr",
            ReleaseArtifactRole::Gerber,
            b"top",
        )
        .unwrap();
        assert!(!descriptor.verifies(b"Top"));
        assert!(ArtifactCatalog::new(vec![descriptor.clone(), descriptor]).is_err());
    }
}
