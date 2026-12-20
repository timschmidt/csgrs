//! Source locations, import failures and fallible collection accounting for STEP decoding.

use std::fmt;

/// Resource units charged by typed STEP decoding and geometry mapping.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Resource {
    /// Entity lookups, including cache hits and failed references. A refusal points
    /// to the referring instance and its reference token. For a direct selection
    /// it reports the requested ID and byte zero, before checking for a definition.
    EntityVisits,
    /// Numeric materialization attempts, including invalid attribute types.
    /// A refusal points to the first byte of the attempted value.
    Scalars,
    /// UTF-8 bytes emitted by text decoding, across an operation.
    DecodedTextBytes,
    /// Directed polygon segments or explicit edge uses admitted before construction.
    EdgeUses,
    /// Entries in expanded spline knot vectors, including repeated decoding.
    SplineKnots,
    /// Conservative numerator/denominator bit bound for a unit scale/product.
    UnitScaleBits,
}

/// A typed failure; no variant authorizes approximate geometry.
#[derive(Debug)]
pub enum ErrorKind {
    /// Invalid Part 21 syntax or numeric admission.
    Syntax(
        /// Original Part 21 diagnostic with its own byte offset.
        crate::part21::Error,
    ),
    /// No definition for the selected ID. A consumed reference reports the owning instance and token offset.
    /// A direct numeric selection without a source token reports no owning instance and byte zero.
    MissingEntity(
        /// Referenced instance number absent from the input.
        u64,
    ),
    /// An attribute/component does not have the required type or arity.
    Expected(
        /// Required schema component or attribute description.
        &'static str,
    ),
    /// A schema or geometric invariant is violated.
    Invalid(
        /// Violated mapping or geometric invariant.
        &'static str,
    ),
    /// A construct is retained in the source but cannot be mapped yet.
    Unsupported(
        /// Recognized construct for which mapping is unavailable.
        &'static str,
    ),
    /// A conversion-based unit depends on itself.
    UnitCycle(
        /// Unit entity revisited on its active conversion path.
        u64,
    ),
    /// A caller-selected allowance was exceeded.
    Limit {
        /// Charged resource.
        resource: Resource,
        /// Inclusive allowance.
        limit: usize,
        /// Requested cumulative count, saturating on overflow.
        observed: usize,
    },
    /// A fallible collection reservation failed.
    Allocation,
    /// Exact scalar or vector arithmetic failed.
    Numeric(
        /// Native arithmetic failure during decoding or conversion.
        hyperreal::Problem,
    ),
    /// A native geometric construction failed.
    Geometry(
        /// Native geometry failure while constructing or checking the selected shape.
        hyperbrep::GeometryError,
    ),
    /// A native topology construction failed.
    Build(
        /// Topology construction failure at the mapped source site.
        hyperbrep::BuildError,
    ),
    /// Complete native model validation failed.
    Validation(
        /// Complete report of blockers from native model validation.
        hyperbrep::ValidationReport,
    ),
}

/// A source-addressable STEP error.
#[derive(Debug)]
pub struct Error {
    /// Source entity when available. Header decoding and missing direct selections
    /// have no owning instance. A schema refusal during import retains the requested ID.
    pub entity: Option<u64>,
    /// Byte offset in the original exchange; zero when no closer site is available.
    pub offset: usize,
    /// Failure category and details.
    pub kind: ErrorKind,
}
impl Error {
    /// Associate a mapping failure with its entity and byte offset.
    pub(super) fn at(entity: Option<u64>, offset: usize, kind: ErrorKind) -> Self {
        Self {
            entity,
            offset,
            kind,
        }
    }
}
impl fmt::Display for Error {
    /// Display the optional entity ID, byte offset and typed failure details.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "STEP entity {:?} at byte {}: {:?}",
            self.entity, self.offset, self.kind
        )
    }
}
impl std::error::Error for Error {
    /// Borrow the stored lower-layer cause, if this diagnostic wraps one.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match &self.kind {
            ErrorKind::Syntax(error) => Some(error),
            ErrorKind::Numeric(problem) => Some(problem),
            ErrorKind::Geometry(error) => Some(error),
            ErrorKind::Build(error) => Some(error),
            ErrorKind::Validation(report) => Some(report),
            ErrorKind::MissingEntity(_)
            | ErrorKind::Expected(_)
            | ErrorKind::Invalid(_)
            | ErrorKind::Unsupported(_)
            | ErrorKind::UnitCycle(_)
            | ErrorKind::Limit { .. }
            | ErrorKind::Allocation => None,
        }
    }
}

/// Charge a cumulative count only when its exact sum fits the inclusive limit. On overflow
/// report a saturated request and leave the original count intact.
pub(super) fn charge(
    total: &mut usize,
    count: usize,
    limit: usize,
    resource: Resource,
) -> Result<(), ErrorKind> {
    let observed = total.saturating_add(count);
    if observed > limit || count > usize::MAX - *total {
        return Err(ErrorKind::Limit {
            resource,
            limit,
            observed,
        });
    }
    *total = observed;
    Ok(())
}
/// Reserve room for one item before appending. Map a failed reservation to the STEP allocation
/// error.
pub(super) fn push<T>(items: &mut Vec<T>, item: T) -> Result<(), ErrorKind> {
    items.try_reserve(1).map_err(|_| ErrorKind::Allocation)?;
    items.push(item);
    Ok(())
}

/// Reserve capacity before inserting the value. Return whether the set gained a member. The
/// reservation can fail even for an existing value.
pub(super) fn insert<T: Eq + std::hash::Hash>(
    set: &mut std::collections::HashSet<T>,
    value: T,
) -> Result<bool, ErrorKind> {
    set.try_reserve(1).map_err(|_| ErrorKind::Allocation)?;
    Ok(set.insert(value))
}
