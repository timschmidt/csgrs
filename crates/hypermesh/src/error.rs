//! Error types for hypermesh operations.

use std::error::Error;
use std::fmt;

/// Result alias used by fallible hypermesh APIs.
pub type HypermeshResult<T> = Result<T, HypermeshError>;

/// Add an element count and require its inline bytes to fit the Vec isize bound.
///
/// Checked addition and multiplication distinguish overflow from a valid length;
/// failures retain the caller's operation label. This neither reserves memory
/// nor accounts for allocations owned by individual elements or later buffers.
pub(crate) fn add_capacity<T>(
    total: usize,
    additional: usize,
    operation: &'static str,
) -> HypermeshResult<usize> {
    total
        .checked_add(additional)
        .filter(|length| {
            length
                .checked_mul(std::mem::size_of::<T>())
                .is_some_and(|bytes| bytes <= isize::MAX as usize)
        })
        .ok_or(HypermeshError::CapacityOverflow { operation })
}

/// Recover the native distinction after a vector refuses to grow. An impossible
/// requested length or inline byte size has a count error; an addressable
/// request retains the collection's original reservation diagnostic.
#[cold]
fn reservation_error<T>(
    values: &[T],
    additional: usize,
    operation: &'static str,
    source: std::collections::TryReserveError,
) -> HypermeshError {
    match add_capacity::<T>(values.len(), additional, operation) {
        Err(error) => error,
        Ok(_) => HypermeshError::ReservationFailed { operation, source },
    }
}

/// Request amortized growth for additional rows, preserving the existing contents on refusal.
pub(crate) fn reserve_more<T>(
    values: &mut Vec<T>,
    additional: usize,
    operation: &'static str,
) -> HypermeshResult<()> {
    values
        .try_reserve(additional)
        .map_err(|source| reservation_error(values, additional, operation, source))
}

/// Request room for additional rows without asking for speculative growth.
/// A refused allocation leaves the vector and its initialized rows usable.
pub(crate) fn reserve_exact<T>(
    values: &mut Vec<T>,
    additional: usize,
    operation: &'static str,
) -> HypermeshResult<()> {
    values
        .try_reserve_exact(additional)
        .map_err(|source| reservation_error(values, additional, operation, source))
}

/// Start an empty vector with space for `count` mesh rows. An unaddressable
/// inline byte count returns [`HypermeshError::CapacityOverflow`]. An allocator
/// refusal returns [`HypermeshError::ReservationFailed`] with the supplied
/// operation label and original cause. Nested allocations owned by individual
/// rows are outside this reservation.
pub fn reserved<T>(count: usize, operation: &'static str) -> HypermeshResult<Vec<T>> {
    let mut values = Vec::new();
    reserve_exact(&mut values, count, operation)?;
    Ok(values)
}

/// Decided geometric violation in an authored planar polygon.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PolygonInputError {
    /// The vertices collapse a face or repeat a corner of its boundary.
    Degenerate,
    /// A supplied corner lies outside the supporting plane.
    NonCoplanar,
    /// Successive turns disagree with the orientation of the supporting plane.
    NonConvex,
}

/// First structural defect in a Boolean expression program with operands.
/// All positions are zero-based. Validation checks the presence of roots,
/// then every node in order, then the requested outputs in order.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BooleanProgramError {
    /// The program requests no outputs.
    EmptyRoots,
    /// A node selects a mesh outside the ordered input slice.
    OperandOutOfBounds {
        /// Instruction containing the reference.
        node: usize,
        /// Supplied mesh index.
        operand: u32,
        /// Number of input meshes.
        operand_count: usize,
    },
    /// An instruction refers to itself or a later or absent instruction.
    NonEarlierDependency {
        /// Instruction requiring a previously computed value.
        node: usize,
        /// First invalid node reference in argument order.
        dependency: u32,
    },
    /// A requested result refers outside the node table.
    RootOutOfBounds {
        /// Position in the requested output order.
        output: usize,
        /// Supplied node index.
        root: u32,
        /// Number of instructions.
        node_count: usize,
    },
}

/// Errors reported by exact geometric routines.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum HypermeshError {
    /// Arithmetic failed while constructing a mesh coordinate, normal or angle.
    Scalar {
        /// Construction consuming the failed scalar operation.
        operation: &'static str,
        /// Original arithmetic, certification or resource failure.
        source: hyperreal::Problem,
    },
    /// The projected triangulator rejected its input, lacks a required
    /// recovery step or could not find an ear. Follow the source for index
    /// and shape details. Predicate and storage failures use the mesh variants.
    Triangulation(
        /// Original triangulation failure in the projected point table.
        hypertri::Error,
    ),
    /// A projected triangulation's exact coordinate construction failed.
    TriangulationScalar(
        /// Scalar failure propagated by the projected triangulation.
        hyperreal::Problem,
    ),
    /// Interpolation of a retained segment crossing with a plane failed.
    SegmentPlaneScalar(
        /// Original Hyperreal failure while forming the parameter or coordinates.
        hyperreal::Problem,
    ),
    /// Scalar construction of a transverse section edge's parameter failed.
    SectionEdgeScalar {
        /// Source position indices in the parameter's increasing-index order.
        vertices: [usize; 2],
        /// Arithmetic failure from constructing the reciprocal height difference.
        source: hyperreal::Problem,
    },
    /// A triangle or polygon references a vertex index outside the input slice.
    VertexIndexOutOfBounds {
        /// Requested vertex index.
        index: usize,
        /// Number of vertices in the input slice.
        vertex_count: usize,
    },
    /// An operation requiring a nonempty collection received no elements.
    EmptyInput,
    /// The selected policy classified a lower box endpoint above its upper endpoint.
    InvertedBounds {
        /// Coordinate index, with x, y and z numbered from zero.
        axis: usize,
        /// Weakest decision consumed while validating endpoints up to this axis.
        certainty: crate::MeshCertainty,
    },
    /// The supplied positions violate a geometric construction precondition.
    InvalidPolygon {
        /// Geometric test that rejected the input.
        reason: PolygonInputError,
        /// Weakest decision consumed up to the rejecting test.
        certainty: crate::MeshCertainty,
    },
    /// A point query, approximate key table or coordinate identity table
    /// has the wrong length. This check alone cannot detect reordered points.
    PointCountMismatch {
        /// Number of indexed points or input points requiring a row.
        expected: usize,
        /// Number of supplied query points, keys or identity rows.
        actual: usize,
    },
    /// Boolean output triangles and their provenance rows are not parallel.
    TriangleSourceCountMismatch {
        /// Number of output triangles.
        triangles: usize,
        /// Number of source-provenance rows.
        sources: usize,
    },
    /// A Boolean truth program has no outputs or contains an invalid operand,
    /// dependency, or root reference.
    InvalidBooleanProgram {
        /// First defect found before mesh construction.
        reason: BooleanProgramError,
    },
    /// A single-mesh conversion received a batch with zero or multiple result rows.
    ExpectedSingleBooleanOutput {
        /// Number of requested Boolean roots in the supplied batch.
        actual: usize,
    },
    /// A finite triangle mesh was requested for a Boolean result whose
    /// exterior cell is inside the result.
    UnboundedBooleanOutput {
        /// Index of the unbounded result in the requested output batch.
        output: usize,
    },
    /// A collection size required by an operation cannot be represented.
    CapacityOverflow {
        /// Operation whose output size overflowed.
        operation: &'static str,
    },
    /// A collection could not reserve its backing storage.
    ReservationFailed {
        /// Construction that requested the storage.
        operation: &'static str,
        /// Reservation failure reported by the collection, including size or allocator refusal.
        source: std::collections::TryReserveError,
    },
    /// A caller-selected collection limit was reached before completion.
    ResourceLimitExceeded {
        /// Counted resource; this does not imply a heap-byte or time bound.
        resource: &'static str,
        /// Caller-selected maximum count.
        limit: usize,
        /// Count required for the next construction step.
        required: usize,
    },
    /// Cooperative cancellation was observed before complete output publication.
    OperationCancelled {
        /// Operation that observed the cancellation request.
        operation: &'static str,
    },
    /// Winding vectors with different dimensions were combined.
    WindingDimensionMismatch {
        /// Required component count.
        expected: usize,
        /// Supplied component count.
        actual: usize,
    },
    /// Checked winding arithmetic exceeded the `i32` representation.
    WindingOverflow,
    /// The points do not span a three-dimensional hull, or the required
    /// plane or triangle normal has certified zero length.
    DegeneratePointSet,
    /// The selected policy could not settle a required decision.
    PredicateUndecided {
        /// Predicate or construction whose result the operation required.
        predicate: &'static str,
        /// One unresolved Hyperlimit request, if available. A composite
        /// decision can lack a single request, for example when a qualified
        /// zero cannot justify division. This field carries no work budget.
        refinement: Option<hyperlimit::PredicateRefinement>,
    },
    /// Convex hull construction could not certify a required predicate.
    ConvexHullPredicate {
        /// Hull stage that required the undecidable predicate.
        stage: &'static str,
        /// Underlying predicate or composite decision used by this stage.
        predicate: &'static str,
        /// Outstanding request, when the failing decision supplied one.
        refinement: Option<hyperlimit::PredicateRefinement>,
    },
    /// An individual input mesh has no positions or no triangles.
    EmptyMesh {
        /// Index of the empty mesh in the input slice.
        mesh_index: usize,
    },
    /// A source triangle is degenerate and cannot bound a PWN surface.
    DegenerateTriangle {
        /// Index of the mesh containing the triangle.
        mesh_index: usize,
        /// Index of the triangle within that mesh.
        triangle_index: usize,
    },
    /// An input mesh has boundary edges and is not closed.
    OpenInput {
        /// Index of the open mesh in the input slice.
        mesh_index: usize,
        /// Number of undirected edges used by exactly one triangle.
        boundary_edges: usize,
    },
    /// An input mesh has nonzero signed boundary and therefore does not define
    /// a closed piecewise-winding-number surface.
    NonPwnInput {
        /// Index of the mesh with inconsistent directed edge multiplicities.
        mesh_index: usize,
        /// Number of geometric edge classes whose forward and reverse uses do
        /// not cancel.
        unbalanced_edges: usize,
    },
    /// A mesh presented for convex certification has a vertex outside one of
    /// its outward-oriented supporting half-spaces.
    NonConvexInput,
    /// A sign cannot justify the required classification, for example a
    /// negative squared norm. Unresolved named predicates use
    /// [`Self::PredicateUndecided`]. Inspect [`Self::Scalar`] for arithmetic
    /// failures and [`Self::SurfaceArrangementFailed`] for inconsistent incidence.
    UnknownClassification,
    /// Certified output extraction found singleton or directionally
    /// unbalanced edges.
    OpenOutput {
        /// Number of undirected edges used by exactly one triangle.
        boundary_edges: usize,
        /// Number of geometric edge classes whose forward and reverse uses do
        /// not cancel.
        unbalanced_edges: usize,
        /// Number of undirected edges used by more than two triangles.
        non_manifold_edges: usize,
    },
    /// Construction of face contacts, section segments or bounded cells
    /// encountered missing or inconsistent geometry or a triangulation failure.
    SurfaceArrangementFailed {
        /// Arrangement invariant or triangulation stage that failed.
        reason: &'static str,
    },
    /// Affine coordinate or reciprocal construction failed after selecting the weight.
    ProjectiveScalar(
        /// Original Hyperreal failure while materializing finite coordinates.
        hyperreal::Problem,
    ),
    /// All four homogeneous coordinates are certified zero.
    InvalidHomogeneousPoint,
    /// A nonzero spatial direction has certified zero homogeneous scale.
    PointAtInfinity,
    /// A transformed triangle crosses the plane at infinity between finite vertices.
    UnboundedProjectiveTriangle {
        /// Index of the triangle whose homogeneous scale changes sign.
        triangle_index: usize,
    },
}

impl fmt::Display for HypermeshError {
    /// Describe the failed mesh operation, including the native cause when supplied.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Scalar { operation, source } => write!(f, "{operation} failed: {source}"),
            Self::Triangulation(source) => write!(f, "projected triangulation failed: {source}"),
            Self::TriangulationScalar(problem) => {
                write!(f, "triangulation coordinate construction failed: {problem}")
            }
            Self::SegmentPlaneScalar(problem) => {
                write!(f, "segment-plane interpolation failed: {problem}")
            }
            Self::SectionEdgeScalar { vertices, source } => {
                write!(
                    f,
                    "section edge {vertices:?} parameter construction failed: {source}"
                )
            }
            Self::VertexIndexOutOfBounds {
                index,
                vertex_count,
            } => write!(
                f,
                "vertex index {index} is out of bounds for {vertex_count} vertices"
            ),
            Self::InvertedBounds { axis, certainty } => write!(
                f,
                "box minimum exceeds maximum on axis {axis} ({certainty:?})"
            ),
            Self::InvalidPolygon { reason, certainty } => {
                let message = match reason {
                    PolygonInputError::Degenerate => "polygon boundary is degenerate",
                    PolygonInputError::NonCoplanar => "polygon vertices are not coplanar",
                    PolygonInputError::NonConvex => "polygon boundary is not convex",
                };
                write!(f, "{message} ({certainty:?})")
            }
            Self::EmptyInput => f.write_str("mesh operation received empty input"),
            Self::PointCountMismatch { expected, actual } => write!(
                f,
                "point count mismatch (expected {expected}, received {actual})"
            ),
            Self::TriangleSourceCountMismatch { triangles, sources } => write!(
                f,
                "Boolean output contains {triangles} triangles but {sources} provenance rows"
            ),
            Self::InvalidBooleanProgram { reason } => {
                f.write_str("invalid Boolean truth program: ")?;
                match reason {
                    BooleanProgramError::EmptyRoots => {
                        f.write_str("at least one output root is required")
                    }
                    BooleanProgramError::OperandOutOfBounds {
                        node,
                        operand,
                        operand_count,
                    } => write!(
                        f,
                        "node {node} references operand {operand} outside 0..{operand_count}"
                    ),
                    BooleanProgramError::NonEarlierDependency { node, dependency } => write!(
                        f,
                        "node {node} requires an earlier dependency, received {dependency}"
                    ),
                    BooleanProgramError::RootOutOfBounds {
                        output,
                        root,
                        node_count,
                    } => write!(
                        f,
                        "output {output} references root {root} outside 0..{node_count}"
                    ),
                }
            }
            Self::ExpectedSingleBooleanOutput { actual } => {
                write!(f, "expected one Boolean output row, received {actual}")
            }
            Self::UnboundedBooleanOutput { output } => write!(
                f,
                "Boolean output {output} contains the exterior cell and cannot become a finite triangle solid"
            ),
            Self::ReservationFailed { operation, source } => {
                write!(f, "{operation} could not reserve storage: {source}")
            }
            Self::CapacityOverflow { operation } => {
                write!(f, "{operation} output size exceeds addressable capacity")
            }
            Self::ResourceLimitExceeded {
                resource,
                limit,
                required,
            } => {
                write!(
                    f,
                    "{resource} requires {required} entries; limit is {limit}"
                )
            }
            Self::OperationCancelled { operation } => write!(f, "{operation} was cancelled"),
            Self::WindingDimensionMismatch { expected, actual } => write!(
                f,
                "winding vector has {actual} components; expected {expected}"
            ),
            Self::WindingOverflow => f.write_str("winding arithmetic overflow"),
            Self::DegeneratePointSet => f.write_str("degenerate point set or zero normal"),
            Self::PredicateUndecided {
                predicate,
                refinement,
            } => {
                write!(f, "predicate could not be decided: {predicate}")?;
                if let Some(request) = refinement {
                    write!(f, " ({request})")?;
                }
                Ok(())
            }
            Self::ConvexHullPredicate {
                stage,
                predicate,
                refinement,
            } => {
                write!(
                    f,
                    "convex hull could not certify {predicate} during {stage}"
                )?;
                if let Some(request) = refinement {
                    write!(f, " ({request})")?;
                }
                Ok(())
            }
            Self::EmptyMesh { mesh_index } => {
                write!(f, "input mesh {mesh_index} has no positions or triangles")
            }
            Self::DegenerateTriangle {
                mesh_index,
                triangle_index,
            } => write!(
                f,
                "input mesh {mesh_index} triangle {triangle_index} is degenerate"
            ),
            Self::OpenInput {
                mesh_index,
                boundary_edges,
            } => write!(
                f,
                "input mesh {mesh_index} has {boundary_edges} boundary edges"
            ),
            Self::NonPwnInput {
                mesh_index,
                unbalanced_edges,
            } => write!(
                f,
                "input mesh {mesh_index} has {unbalanced_edges} directed edge imbalances"
            ),
            Self::NonConvexInput => f.write_str("input mesh is not convex"),
            Self::UnknownClassification => {
                f.write_str("could not establish a consistent geometric classification")
            }
            Self::OpenOutput {
                boundary_edges,
                unbalanced_edges,
                non_manifold_edges,
            } => write!(
                f,
                "output has boundary: {boundary_edges} singleton edges, {unbalanced_edges} directed edge imbalances, {non_manifold_edges} non-manifold edges"
            ),
            Self::SurfaceArrangementFailed { reason } => {
                write!(f, "could not construct exact surface arrangement: {reason}")
            }
            Self::ProjectiveScalar(source) => {
                write!(f, "projective coordinate construction failed: {source}")
            }
            Self::InvalidHomogeneousPoint => {
                f.write_str("all four homogeneous point coordinates are zero")
            }
            Self::PointAtInfinity => f.write_str("homogeneous point is at infinity"),
            Self::UnboundedProjectiveTriangle { triangle_index } => {
                write!(f, "transformed triangle {triangle_index} crosses infinity")
            }
        }
    }
}

impl Error for HypermeshError {
    /// Return the originating scalar, predicate, triangulation or reservation diagnostic when supplied.
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Scalar {
                source: problem, ..
            }
            | Self::TriangulationScalar(problem)
            | Self::SegmentPlaneScalar(problem)
            | Self::ProjectiveScalar(problem)
            | Self::SectionEdgeScalar {
                source: problem, ..
            } => Some(problem),
            Self::PredicateUndecided {
                refinement: Some(request),
                ..
            }
            | Self::ConvexHullPredicate {
                refinement: Some(request),
                ..
            } => Some(request),
            Self::Triangulation(source) => Some(source),
            Self::ReservationFailed { source, .. } => Some(source),
            _ => None,
        }
    }
}

#[cfg(test)]
/// Addressable element counts, inline byte limits and retry behavior for mesh buffers.
mod tests {
    use super::*;

    /// Count and byte overflow in either growth mode must preserve initialized rows.
    /// Zero-sized rows require only a representable count.
    #[test]
    fn checked_growth_preserves_rows_and_distinguishes_zero_sized_elements() {
        for grow in [reserve_more::<u32>, reserve_exact::<u32>] {
            let mut values = vec![37];
            for additional in [usize::MAX, isize::MAX as usize / size_of::<u32>()] {
                assert_eq!(
                    grow(&mut values, additional, "test rows"),
                    Err(HypermeshError::CapacityOverflow {
                        operation: "test rows"
                    })
                );
                assert_eq!(values, [37]);
            }
            grow(&mut values, 1, "test rows").unwrap();
            values.push(5);
            assert_eq!(values, [37, 5]);
        }
        assert!(reserved::<()>(usize::MAX, "empty rows").unwrap().is_empty());
    }
}
