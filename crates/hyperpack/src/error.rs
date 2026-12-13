//! Error types for packing models and replay.

/// A packing result or the typed input diagnostic that prevented replay.
pub type PackResult<T> = Result<T, PackError>;

/// Errors surfaced by exact packing carriers.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PackError {
    /// The v1 binary field count or a UTF-8 field length exceeds the unsigned 32-bit prefix.
    SnapshotFrameLimit,
    /// The fixture header, record layout or field encoding was malformed.
    InvalidSnapshot(
        /// Field or framing condition that failed admission.
        &'static str,
    ),
    /// Hyperreal could not admit a rational or structural scalar in the fixture.
    SnapshotScalar(
        /// Original arithmetic, parsing or certificate diagnostic.
        hyperreal::Problem,
    ),
    /// A stable id was empty.
    EmptyIdentifier,
    /// A required extent was proved zero or negative.
    NonPositiveDimension,
    /// A support area-ratio policy had an invalid denominator.
    InvalidSupportRatio,
    /// A load, weight or cost was proved negative.
    NegativeLoadValue,
    /// The requested clearance was proved negative.
    NegativeClearance,
    /// Strict sign classification stopped before a model constraint could be decided.
    UndecidedSign {
        /// Additional refinement or capability requested by the scalar predicate.
        needed: hyperlimit::RefinementNeed,
        /// Last predicate stage reached.
        stage: hyperlimit::Escalation,
    },
    /// More than one declared item used the same stable id.
    DuplicateItem,
    /// More than one declared bin used the same stable id.
    DuplicateBin,
    /// More than one weight claim was supplied for an item.
    DuplicateItemWeight,
    /// More than one load limit was supplied for an item.
    DuplicateLoadLimit,
    /// A placement referenced an unknown item.
    MissingItem,
    /// A placement referenced an unknown bin.
    MissingBin,
}

impl std::fmt::Display for PackError {
    /// Describe the failed admission condition, including the predicate stage on uncertainty.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::SnapshotFrameLimit => "snapshot exceeds a 32-bit framing limit",
            Self::InvalidSnapshot(reason) => {
                return write!(f, "invalid packing snapshot: {reason}");
            }
            Self::SnapshotScalar(problem) => {
                return write!(f, "packing snapshot scalar: {problem}");
            }
            Self::EmptyIdentifier => "empty packing identifier",
            Self::NonPositiveDimension => "packing extent must be positive",
            Self::InvalidSupportRatio => "support area ratio has a zero denominator",
            Self::NegativeLoadValue => "load or cost must be nonnegative",
            Self::NegativeClearance => "clearance must be nonnegative",
            Self::UndecidedSign { needed, stage } => {
                return write!(
                    f,
                    "packing input sign undecided at {stage:?}, needs {needed:?}"
                );
            }
            Self::DuplicateItem => "duplicate inventory item",
            Self::DuplicateBin => "duplicate bin identifier",
            Self::DuplicateItemWeight => "duplicate weight claim",
            Self::DuplicateLoadLimit => "duplicate load limit",
            Self::MissingItem => "unknown item identifier",
            Self::MissingBin => "unknown bin identifier",
        })
    }
}

impl std::error::Error for PackError {
    /// Expose a rejected snapshot scalar's original diagnostic for downcasting.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::SnapshotScalar(problem) => Some(problem),
            _ => None,
        }
    }
}
