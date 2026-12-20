//! Allocation-free admission of archive input syntax.

use std::fmt;

use super::PersistenceError;

/// Caller-selected bounds checked before exact scalar/geometry deserialization.
///
/// Syntax limits count the borrowed input, including unknown fields. Record
/// limits inspect the supported archive schema before decoding coordinate values.
/// They do not bound scalar arithmetic, allocations during scalar
/// reconstruction, geometry validation, elapsed time, or native stack usage.
/// Increasing a limit permits retry without changing exact geometry semantics.
/// No limit silently simplifies or truncates input.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ArchiveLimits {
    /// Maximum UTF-8 input bytes, including whitespace.
    pub input_bytes: usize,
    /// Maximum simultaneous open JSON objects and arrays; the root counts as one.
    pub nesting_depth: usize,
    /// Maximum logical dependency depth in the selected-definition graph
    /// and in embedded native parallel fidelity graphs. Leaves have depth
    /// zero. References reuse the earlier depth. Point constructions, queries
    /// and chords add one to the deepest input. For a location on a chord,
    /// both the oriented segment and the query point contribute.
    /// This limit is independent of JSON nesting.
    pub dependency_depth: usize,
    /// Maximum opening containers, strings (including keys), and primitive values.
    ///
    /// Closing brackets, commas, colons and whitespace do not count. A quoted
    /// string or a number/boolean/null lexeme counts once, regardless of length.
    pub tokens: usize,
    /// Total topology/geometry records, selected parameters and source records.
    /// Each point or chord recipe counts even when encoded as a reference.
    /// For a location on a chord the query point is a separate record.
    /// The chord index is a fixed field of the location record.
    /// Inline profiles, sweep origins, embedded curve and surface definitions
    /// and analytic-parallel sources also consume this allowance.
    /// Each rational image in a polynomial branch’s map chain counts as a record.
    /// Native fidelity graph definitions and each encoded reference also count.
    pub records: usize,
    /// Largest admitted spline or polynomial degree (Bézier control count minus one).
    /// Tensor Bezier and bivariate fiber extents use row count and maximum row
    /// width. Trailing zero coefficients are not simplified to reduce degree.
    /// Declared polynomial construction axis/projection degree limits also count.
    pub degree: usize,
    /// Maximum individual declared polynomial construction/evaluation control:
    /// subdivision depth, refinement rounds, or fiber refinement steps.
    /// Native fidelity proof-replay subdivision depth also counts; its historical
    /// generation request grants no work.
    /// This does not bound their combined work, arithmetic, or allocation.
    pub solver_steps: usize,
    /// Total variable geometry-array entries: controls, weights, knots, root
    /// coefficients, analytic-parallel source controls, and tensor/fiber row headers.
    /// A control point counts once, including polynomial parallel controls.
    /// Bivariate equations and rational image maps count coefficients and row headers.
    /// Native fidelity supports/arrays are inspected before exact scalar decoding.
    /// Empty tensor rows still count; fixed analytic coordinate fields do not.
    pub geometry_elements: usize,
    /// Total entries in variable topology lists: wire uses, face inner wires,
    /// shell faces and solid void shells. Fixed record references are not counted.
    pub topology_references: usize,
}

impl Default for ArchiveLimits {
    /// Allows 16 MiB, 1,024 nested containers, selected dependency depth 64,
    /// 1,000,000 syntax tokens,
    /// 250,000 records, degree 256, individual solver controls of 1,024,
    /// and 1,000,000 geometry elements and
    /// variable topology references each.
    /// These are input-admission defaults, not a safe stack or runtime guarantee.
    fn default() -> Self {
        Self {
            input_bytes: 16 * 1024 * 1024,
            nesting_depth: 1024,
            dependency_depth: 64,
            tokens: 1_000_000,
            records: 250_000,
            degree: 256,
            solver_steps: 1024,
            geometry_elements: 1_000_000,
            topology_references: 1_000_000,
        }
    }
}

/// Input resource whose configured archive limit was exceeded.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ArchiveResource {
    /// UTF-8 input length, including whitespace.
    InputBytes,
    /// Simultaneously open JSON containers.
    NestingDepth,
    /// Logical depth in a selected definition or native parallel fidelity graph.
    DependencyDepth,
    /// JSON containers, strings and primitive lexemes.
    Tokens,
    /// Topology/geometry and selected-graph records, including inline profiles.
    Records,
    /// Authored degree, stored axis power or declared construction degree limit.
    Degree,
    /// An individual solver refinement, subdivision or fidelity verification limit.
    SolverSteps,
    /// Variable geometry storage, including controls, polynomial coefficients
    /// and row headers. See [`ArchiveLimits::geometry_elements`].
    GeometryElements,
    /// Variable topology-list entries.
    TopologyReferences,
}

/// A failed archive admission, distinct from malformed data or invalid topology.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ArchiveLimitExceeded {
    /// Resource that exceeded its allowance.
    pub resource: ArchiveResource,
    /// Caller-selected allowance.
    pub limit: usize,
    /// Observed length, depth, token or record count, degree, solver control
    /// or aggregate entry count at the first failed check. A record summary
    /// can increase an aggregate by more than one.
    pub observed: usize,
}

impl fmt::Display for ArchiveLimitExceeded {
    /// Report the resource and the observed count alongside its inclusive cap.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "archive {:?} limit exceeded: {} > {}",
            self.resource, self.observed, self.limit
        )
    }
}

impl std::error::Error for ArchiveLimitExceeded {}

/// Accept the boundary itself and retain both counts in a typed refusal above it.
fn check(resource: ArchiveResource, observed: usize, limit: usize) -> Result<(), PersistenceError> {
    if observed > limit {
        Err(PersistenceError::ResourceLimit(ArchiveLimitExceeded {
            resource,
            limit,
            observed,
        }))
    } else {
        Ok(())
    }
}

impl ArchiveLimits {
    /// Check byte length first, then token count and open-container depth in one
    /// allocation-free scan. Skip escaped bytes inside quoted strings. Structural
    /// and scalar decoding follow this scan and can still reject malformed JSON.
    pub(super) fn admit_json(&self, json: &str) -> Result<(), PersistenceError> {
        check(ArchiveResource::InputBytes, json.len(), self.input_bytes)?;
        let bytes = json.as_bytes();
        let mut index = 0;
        let mut depth = 0usize;
        let mut tokens = 0;
        // This is a syntax resource scan, not a second JSON validator. Serde
        // subsequently rejects malformed strings, primitives and delimiters.
        // Valid input cannot hide structural characters except inside strings.
        // Counters are bounded by the borrowed slice length, so cannot overflow.
        while index < bytes.len() {
            match bytes[index] {
                b' ' | b'\n' | b'\r' | b'\t' | b',' | b':' => index += 1,
                b'}' | b']' => {
                    depth = depth.saturating_sub(1);
                    index += 1;
                }
                byte => {
                    tokens += 1;
                    check(ArchiveResource::Tokens, tokens, self.tokens)?;
                    match byte {
                        b'{' | b'[' => {
                            depth += 1;
                            check(ArchiveResource::NestingDepth, depth, self.nesting_depth)?;
                            index += 1;
                        }
                        b'"' => {
                            index += 1;
                            while index < bytes.len() {
                                match bytes[index] {
                                    b'\\' => index += 2,
                                    b'"' => {
                                        index += 1;
                                        break;
                                    }
                                    _ => index += 1,
                                }
                            }
                        }
                        _ => {
                            index += 1;
                            while index < bytes.len()
                                && !matches!(
                                    bytes[index],
                                    b' ' | b'\n'
                                        | b'\r'
                                        | b'\t'
                                        | b','
                                        | b':'
                                        | b'{'
                                        | b'}'
                                        | b'['
                                        | b']'
                                        | b'"'
                                )
                            {
                                index += 1;
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }
}
