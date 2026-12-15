//! Versioned reader for retired csgrs electronics-migration handoffs.
//!
//! Live electronics markers have been removed from csgrs. This module retains
//! the hypercircuit-owned persisted schema so previously captured claims remain
//! readable without reintroducing electrical meaning into geometry metadata.
//!
//! Use [`LegacyCsgrsElectronicsImport::from_json`] and
//! [`LegacyCsgrsElectronicsImport::to_json`] for checked exchange. Direct
//! Serde access only describes the wire format. The checked paths verify
//! coverage of the captured claims, not the truth or completeness of the
//! original capture. Both retain the entire report in memory.

use std::collections::BTreeSet;
use std::fmt::{Display, Formatter};

/// Schema family for captured csgrs compatibility metadata.
pub const LEGACY_CSGRS_ELECTRONICS_SCHEMA: &str = "hypercircuit.legacy-csgrs-electronics";

/// Current schema version for captured csgrs compatibility metadata.
pub const LEGACY_CSGRS_ELECTRONICS_VERSION: u32 = 1;

/// HyperCircuit release that removes this migration-only reader.
///
/// Callers must replace every reported omission with explicit HyperCircuit
/// authoring and persist the ordinary semantic document before this release.
pub const LEGACY_CSGRS_ELECTRONICS_REMOVAL_VERSION: &str = "0.4.0";

/// A free-form terminal claim copied from legacy geometry metadata.
///
/// The role is retained verbatim. In particular, `pin` and `pad` do not become
/// a [`crate::DevicePin`] or [`crate::LandPatternPad`] without explicit caller
/// authoring.
#[derive(Clone, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
pub struct LegacyCsgrsTerminalClaim {
    /// Stable geometry-side terminal handle.
    pub handle: String,
    /// Human-readable legacy terminal name.
    pub name: String,
    /// Uninterpreted legacy role text.
    pub role: String,
}

/// Semantic information that cannot safely be recovered from csgrs metadata.
#[derive(Clone, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
pub enum LegacyCsgrsElectronicsOmission {
    /// A package marker does not describe pad geometry or a pin-to-pad map.
    LandPatternRequiresAuthoring {
        /// Package aspect handle whose land pattern is unknown.
        aspect: String,
    },
    /// An electrical marker does not describe a typed device interface.
    DeviceModelRequiresAuthoring {
        /// Electrical aspect handle awaiting an explicit model.
        aspect: String,
    },
    /// A free-form terminal role cannot establish electrical identity.
    TerminalRequiresExplicitMapping {
        /// Terminal handle from the original claim.
        terminal: String,
        /// Verbatim role to disambiguate claims on one terminal.
        role: String,
    },
}

/// Versioned, loss-audited capture of retired csgrs electronics metadata.
///
/// Every distinct package or electrical aspect and every terminal
/// handle and role pair needs an explicit omission. Additional warnings
/// and duplicate claims retain their original order. Version 1 carries
/// no proof of subsequent authoring.
#[derive(Clone, Debug, Eq, PartialEq, serde::Deserialize, serde::Serialize)]
pub struct LegacyCsgrsElectronicsImport {
    /// Schema family.
    pub schema: String,
    /// Schema revision.
    pub version: u32,
    /// Geometry metadata handle.
    pub source_handle: String,
    /// Original part family.
    pub family_id: String,
    /// Original part variant.
    pub variant_id: String,
    /// Handles of deprecated package aspects.
    pub package_aspects: Vec<String>,
    /// Handles of deprecated electrical aspects.
    pub electrical_aspects: Vec<String>,
    /// Verbatim compatibility terminal claims.
    pub terminal_claims: Vec<LegacyCsgrsTerminalClaim>,
    /// Facts requiring explicit circuit/PCB authoring.
    pub omissions: Vec<LegacyCsgrsElectronicsOmission>,
}

/// Invalid persisted legacy-metadata handoff.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum LegacyCsgrsElectronicsImportError {
    /// The document is not the hypercircuit legacy-csgrs schema.
    Schema(
        /// Actual family in the rejected capture.
        String,
    ),
    /// The document uses a newer or otherwise unsupported revision.
    Version(
        /// Actual revision from a recognized family.
        u32,
    ),
    /// The JSON document is malformed or structurally invalid.
    Json(
        /// Decoder or encoder diagnostic with location when available.
        String,
    ),
    /// A captured claim lost its mandatory review entry.
    MissingOmission(
        /// First missing entry in package, electrical, then terminal order.
        LegacyCsgrsElectronicsOmission,
    ),
}

impl Display for LegacyCsgrsElectronicsImportError {
    /// Identify the unsupported header, malformed input or missing review item.
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Schema(name) => write!(f, "unrecognized legacy electronics schema {name:?}"),
            Self::Version(version) => {
                write!(f, "unsupported legacy electronics revision {version}")
            }
            Self::Json(reason) => write!(f, "legacy electronics JSON failure ({reason})"),
            Self::MissingOmission(entry) => write!(f, "missing legacy review entry {entry:?}"),
        }
    }
}

impl std::error::Error for LegacyCsgrsElectronicsImportError {}

impl LegacyCsgrsElectronicsImport {
    /// Return true while claims or review entries remain in this capture.
    /// Clearing the list of omissions alone cannot certify a migration.
    /// Even an empty capture says nothing about an external design.
    pub fn requires_review(&self) -> bool {
        !self.omissions.is_empty()
            || !self.package_aspects.is_empty()
            || !self.electrical_aspects.is_empty()
            || !self.terminal_claims.is_empty()
    }

    /// Check the header and omission coverage before serializing the
    /// capture in its original order. Retain claims until their explicit
    /// replacements are persisted in the new semantic document.
    pub fn to_json(&self) -> Result<String, LegacyCsgrsElectronicsImportError> {
        self.validate()?;
        serde_json::to_string_pretty(self)
            .map_err(|error| LegacyCsgrsElectronicsImportError::Json(error.to_string()))
    }

    /// Read one version 1 report. Reject unsupported headers or missing
    /// review entries without synthesizing replacements for lost evidence.
    pub fn from_json(json: &str) -> Result<Self, LegacyCsgrsElectronicsImportError> {
        let imported: Self = serde_json::from_str(json)
            .map_err(|error| LegacyCsgrsElectronicsImportError::Json(error.to_string()))?;
        imported.validate()?;
        Ok(imported)
    }

    /// Index borrowed omission keys once. An entry covers every occurrence
    /// of its exact key and cannot substitute for an entry of another kind.
    fn validate(&self) -> Result<(), LegacyCsgrsElectronicsImportError> {
        use LegacyCsgrsElectronicsImportError::{MissingOmission, Schema, Version};
        use LegacyCsgrsElectronicsOmission::{
            DeviceModelRequiresAuthoring, LandPatternRequiresAuthoring,
            TerminalRequiresExplicitMapping,
        };
        if self.schema != LEGACY_CSGRS_ELECTRONICS_SCHEMA {
            return Err(Schema(self.schema.clone()));
        }
        if self.version != LEGACY_CSGRS_ELECTRONICS_VERSION {
            return Err(Version(self.version));
        }
        let mut packages = BTreeSet::new();
        let mut devices = BTreeSet::new();
        let mut terminals = BTreeSet::new();
        for entry in &self.omissions {
            match entry {
                LandPatternRequiresAuthoring { aspect } => packages.insert(aspect),
                DeviceModelRequiresAuthoring { aspect } => devices.insert(aspect),
                TerminalRequiresExplicitMapping { terminal, role } => {
                    terminals.insert((terminal, role))
                }
            };
        }
        for aspect in &self.package_aspects {
            if !packages.contains(aspect) {
                return Err(MissingOmission(LandPatternRequiresAuthoring {
                    aspect: aspect.clone(),
                }));
            }
        }
        for aspect in &self.electrical_aspects {
            if !devices.contains(aspect) {
                return Err(MissingOmission(DeviceModelRequiresAuthoring {
                    aspect: aspect.clone(),
                }));
            }
        }
        for claim in &self.terminal_claims {
            if !terminals.contains(&(&claim.handle, &claim.role)) {
                return Err(MissingOmission(TerminalRequiresExplicitMapping {
                    terminal: claim.handle.clone(),
                    role: claim.role.clone(),
                }));
            }
        }
        Ok(())
    }
}
