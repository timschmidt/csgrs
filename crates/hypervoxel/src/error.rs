//! Error and result types for exact voxel-grid construction.

use std::fmt;

/// Result alias used by `hypervoxel`.
pub type HypervoxelResult<T> = Result<T, HypervoxelError>;

/// Validation failures surfaced before a grid can be treated as exact.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum HypervoxelError {
    /// Hypermesh rejected the source during validation or triangle lookup.
    #[cfg(feature = "hypermesh-adapter")]
    Hypermesh(
        /// Original error, including the source predicate or invalid indices.
        hypermesh::HypermeshError,
    ),
    /// Native transformed-box enclosure failure with the original scalar cause.
    #[cfg(feature = "interval-enclosure")]
    IntervalEnclosure(
        /// Source lattice-enclosure error.
        hyperlattice::IntervalLatticeError,
    ),
    /// A grid depth exceeded the current bounded integer address model.
    DepthTooLarge {
        /// Requested level or full child-path length, even when it exceeds 255.
        depth: usize,
        /// Maximum depth whose Morton code fits the address representation.
        max_supported: u8,
    },
    /// A grid cell axis was structurally non-positive.
    NonPositiveCellAxis {
        /// Zero-based coordinate axis of the failed predicate.
        axis: usize,
    },
    /// A grid cell axis could not be proved positive from scalar facts.
    UnknownCellAxisSign {
        /// Zero-based coordinate axis of the failed predicate.
        axis: usize,
    },
    /// Integer address conversion would overflow the current exact bounds API.
    AddressOverflow,
    /// A child index was outside the octree child range `0..8`.
    InvalidChildIndex(
        /// Rejected octant index.
        u8,
    ),
    /// The caller requested an operation at a depth outside the grid frame.
    DepthOutsideFrame {
        /// Requested address depth.
        depth: u8,
        /// Finest level admitted by the owning frame.
        frame_depth: u8,
    },
    /// Exact ordering was required but could not be certified.
    UnknownOrdering {
        /// Zero-based coordinate axis of the failed predicate.
        axis: usize,
    },
    /// An authored preview vertex cannot be written as finite OBJ coordinates.
    NonFinitePreviewVertex {
        /// Position in the submitted vertex list.
        vertex_index: usize,
        /// Coordinate within that vertex, in X, Y, Z order.
        axis: usize,
    },
    /// A preview triangle refers outside its submitted vertex list.
    InvalidPreviewIndex {
        /// Position in the submitted triangle list.
        triangle_index: usize,
        /// Rejected zero-based vertex reference.
        vertex_index: u32,
        /// Number of vertices supplied with the mesh.
        vertex_count: usize,
    },
    /// A lossy adapter could not represent an exact scalar as a primitive float.
    LossyExportUnavailable {
        /// Name of the scalar or bound whose conversion or comparison failed.
        field: &'static str,
    },
    /// A query requires all addresses to live at one grid depth.
    MismatchedAddressDepth {
        /// Depth of the first address.
        left: u8,
        /// Depth of the second address.
        right: u8,
    },
    /// A certified scalar ordering was required for aggregate bounds.
    UnknownScalarOrdering {
        /// Name of the scalar or bound whose conversion or comparison failed.
        field: &'static str,
    },
    /// Field-envelope storage has inverted bounds or an invalid tensor shape.
    InvalidFieldEnvelope {
        /// Human-readable validation failure.
        reason: &'static str,
    },
    /// An axis transform does not form a valid signed permutation.
    InvalidAxisPermutation,
    /// A support-mask direction must use axis `0..3` and sign `-1` or `1`.
    InvalidSupportDirection,
    /// The interned node arena exhausted its 32-bit physical identifiers.
    SvoNodeLimit,
    /// Summed logical cell multiplicity exceeds the largest representable aggregate.
    AggregateCountOverflow,
    /// The dense triangle scheduler could not reserve a classification, flag or vote array.
    TriangleScheduleAllocation {
        /// Required entries in the single array whose reservation failed.
        cells: usize,
    },
    /// The host could not reserve a dense distance work or sample buffer.
    DistanceFieldAllocation {
        /// Number of requested entries in that buffer.
        samples: usize,
    },
    /// A child packet disagrees with its occupancy interval about its represented volume.
    InconsistentAggregateCount {
        /// Logical cells declared by the packet.
        child_count: u64,
        /// Denominator declared by its interval.
        total_cells: u64,
    },
    /// Occupancy counts violated the containment of definite in possible in total cells.
    InvalidOccupancyCounts {
        /// Logical volume being summarized.
        total_cells: u64,
        /// Lower occupied-cell count.
        definite_filled_cells: u64,
        /// Upper occupied-cell count.
        possible_occupied_cells: u64,
    },
    /// Explicit aggregate cells exceeded the finite frame they were summarized into.
    InvalidAggregateSummary {
        /// Total cells in the finite frame or region.
        total_cells: usize,
        /// Explicit cells supplied to the summary.
        explicit_cells: usize,
    },
    /// Strict classification of a source triangle stopped before deciding degeneracy.
    TrianglePreflightUndecided {
        /// Zero-based row in the submitted triangle list, independent of its optional face ID.
        triangle_index: usize,
        /// Capability requested by the underlying predicate.
        needed: hyperlimit::RefinementNeed,
        /// Last stage reported by the predicate.
        stage: hyperlimit::Escalation,
    },
    /// Source geometry failed a structural preflight check.
    InvalidSourceGeometry {
        /// Human-readable validation failure.
        reason: &'static str,
    },
    /// Continuous-field rows failed exact storage-admission checks.
    InvalidContinuousFieldMaterialization {
        /// Human-readable validation failure.
        reason: &'static str,
    },
}

impl fmt::Display for HypervoxelError {
    /// Formats the failed bound, axis, source, or resource limit for diagnostics.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            #[cfg(feature = "hypermesh-adapter")]
            Self::Hypermesh(error) => write!(f, "hypermesh source: {error}"),
            #[cfg(feature = "interval-enclosure")]
            Self::IntervalEnclosure(error) => write!(f, "affine enclosure: {error}"),
            Self::DepthTooLarge {
                depth,
                max_supported,
            } => write!(
                f,
                "grid depth {depth} exceeds supported exact address depth {max_supported}"
            ),
            Self::NonPositiveCellAxis { axis } => {
                write!(f, "cell axis {axis} is structurally non-positive")
            }
            Self::UnknownCellAxisSign { axis } => {
                write!(f, "cell axis {axis} is not structurally known positive")
            }
            Self::AddressOverflow => write!(f, "voxel address arithmetic overflowed"),
            Self::InvalidChildIndex(index) => write!(f, "invalid octree child index {index}"),
            Self::DepthOutsideFrame { depth, frame_depth } => write!(
                f,
                "address depth {depth} is outside frame depth {frame_depth}"
            ),
            Self::UnknownOrdering { axis } => {
                write!(f, "axis {axis} ordering could not be certified")
            }
            Self::NonFinitePreviewVertex { vertex_index, axis } => write!(
                f,
                "preview vertex {vertex_index} has a nonfinite coordinate on axis {axis}"
            ),
            Self::InvalidPreviewIndex {
                triangle_index,
                vertex_index,
                vertex_count,
            } => write!(
                f,
                "preview triangle {triangle_index} references vertex {vertex_index} in a mesh with {vertex_count} vertices"
            ),
            Self::LossyExportUnavailable { field } => {
                write!(f, "lossy export could not represent exact field {field}")
            }
            Self::MismatchedAddressDepth { left, right } => {
                write!(f, "address depths differ: {left} vs {right}")
            }
            Self::UnknownScalarOrdering { field } => {
                write!(f, "scalar ordering for {field} could not be certified")
            }
            Self::InvalidFieldEnvelope { reason } => {
                write!(f, "invalid field envelope: {reason}")
            }
            Self::InvalidAxisPermutation => {
                write!(f, "axis transform is not a valid signed permutation")
            }
            Self::InvalidSupportDirection => {
                write!(f, "support direction must use axis 0..3 and sign -1 or 1")
            }
            Self::SvoNodeLimit => f.write_str("interned octree node index exceeds u32::MAX"),
            Self::TriangleScheduleAllocation { cells } => {
                write!(
                    f,
                    "cannot reserve a triangle schedule buffer of {cells} cells"
                )
            }
            Self::DistanceFieldAllocation { samples } => write!(
                f,
                "cannot reserve a distance field buffer of {samples} entries"
            ),
            Self::AggregateCountOverflow => {
                f.write_str("aggregate logical cell count exceeds u64::MAX")
            }
            Self::InconsistentAggregateCount {
                child_count,
                total_cells,
            } => write!(
                f,
                "aggregate has {child_count} logical cells but interval denominator is {total_cells}"
            ),
            Self::InvalidOccupancyCounts {
                total_cells,
                definite_filled_cells,
                possible_occupied_cells,
            } => write!(
                f,
                "expected definite ({definite_filled_cells}) <= possible ({possible_occupied_cells}) <= total ({total_cells})"
            ),
            Self::InvalidAggregateSummary {
                total_cells,
                explicit_cells,
            } => write!(
                f,
                "aggregate summary has {explicit_cells} explicit cells for {total_cells} total cells"
            ),
            Self::TrianglePreflightUndecided {
                triangle_index,
                needed,
                stage,
            } => write!(
                f,
                "triangle {triangle_index} preflight stopped at {stage:?}, needs {needed:?}"
            ),
            Self::InvalidSourceGeometry { reason } => {
                write!(f, "invalid exact source geometry: {reason}")
            }
            Self::InvalidContinuousFieldMaterialization { reason } => {
                write!(
                    f,
                    "invalid exact continuous-field materialization: {reason}"
                )
            }
        }
    }
}

impl std::error::Error for HypervoxelError {
    /// Expose the owning kernel’s diagnostic for mesh intake or enclosure failures.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        #[cfg(feature = "hypermesh-adapter")]
        if let Self::Hypermesh(error) = self {
            return Some(error);
        }
        #[cfg(feature = "interval-enclosure")]
        if let Self::IntervalEnclosure(error) = self {
            return Some(error);
        }
        None
    }
}

#[cfg(feature = "interval-enclosure")]
impl From<hyperlattice::IntervalLatticeError> for HypervoxelError {
    /// Retains the enclosure failure with its lattice-level details.
    fn from(error: hyperlattice::IntervalLatticeError) -> Self {
        Self::IntervalEnclosure(error)
    }
}

#[cfg(feature = "interval-enclosure")]
impl From<hyperlattice::interval::hyperinterval::IntervalError> for HypervoxelError {
    /// Wraps an interval failure through the same lattice-enclosure error chain.
    fn from(error: hyperlattice::interval::hyperinterval::IntervalError) -> Self {
        Self::IntervalEnclosure(error.into())
    }
}
