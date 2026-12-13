//! Error types for part graph construction and queries.

/// Result alias used by `hyperparts`.
pub type PartsResult<T> = Result<T, PartsError>;

/// Errors surfaced by the source-attributed part graph.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PartsError {
    /// A stable id field was empty.
    EmptyIdentifier,
    /// A source authority or locator was empty.
    EmptySource,
    /// Strict comparison proved that the lower voltage exceeds the upper voltage.
    InvalidVoltageEnvelope,
    /// Strict comparison proved that the lower assertion endpoint exceeds the upper endpoint.
    InvalidAssertionRange,
    /// The strict scalar predicate could not establish the order of two closed endpoints.
    UndecidedIntervalOrder {
        /// Additional capability requested by the scalar predicate.
        needed: hyperlimit::RefinementNeed,
        /// Stage reported by the unsuccessful comparison.
        stage: hyperlimit::Escalation,
    },
    /// A requested part family was not present.
    MissingPart,
    /// A requested variant was not present.
    MissingVariant,
    /// A requested terminal was not present.
    MissingTerminal,
}
