//! Retained topology changes from splitting and partitioning.
//!
//! Read identifiers against the revision that produced the edit. A
//! later cut can retain the same identifier for only part of an edge.
//! Each member of an atomic path shares the topology record and keeps
//! its own source position. Failure to allocate that record stops the
//! partition before any member can escape.

use crate::topology::*;

/// Stable identifiers produced by one exact edge split.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ArenaEdgeSplit {
    /// Newly inserted vertex at the split point.
    pub vertex: VertexId,
    /// First canonical edge half; this retains the source edge ID.
    pub first: EdgeId,
    /// Newly appended second canonical edge half.
    pub second: EdgeId,
    /// Existing edge-use IDs and their newly appended continuation uses.
    pub edge_uses: Vec<(EdgeUseId, EdgeUseId)>,
}

/// Stable identifiers produced by one exact planar face split.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ArenaFaceSplit {
    /// Newly appended chord edge shared by the two resulting faces.
    pub edge: EdgeId,
    /// Oppositely directed chord uses, in first-face then second-face order.
    pub edge_uses: [EdgeUseId; 2],
    /// First boundary wire; this retains the source face's outer-wire ID.
    pub first_wire: WireId,
    /// Newly appended second boundary wire.
    pub second_wire: WireId,
    /// First face; this retains the source face ID.
    pub first_face: FaceId,
    /// Newly appended second face.
    pub second_face: FaceId,
}

/// Stable identifiers produced by one exact curve-driven planar face split.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ArenaCurveFaceSplit {
    /// Optional canonical edge split that attached the curve start.
    pub start_edge: Option<ArenaEdgeSplit>,
    /// Optional canonical edge split that attached the curve end.
    pub end_edge: Option<ArenaEdgeSplit>,
    /// The resulting identity-stitched face split.
    pub face: ArenaFaceSplit,
}

/// Identifiers produced by an exact boundary-component bridge cycle.
///
/// Two bridges connect one inner wire to the outer wire. More generally, one
/// support threading several holes produces one bridge per retained material
/// fragment. The crossed boundary wires form a cycle and are compacted into
/// the two descendant outer wires.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ArenaBoundaryBridgeFaceSplit {
    /// Newly appended bridge edges in canonical trace order.
    pub edges: Vec<EdgeId>,
    /// Oppositely directed uses of each bridge, in first-face then second-face
    /// order.
    pub edge_uses: Vec<[EdgeUseId; 2]>,
    /// First descendant boundary wire after compaction.
    pub first_wire: WireId,
    /// Second descendant boundary wire after compaction.
    pub second_wire: WireId,
    /// Complete pre-edit wire-ID map after compaction.
    ///
    /// Each index is an old [`WireId`]. Surviving records name their new ID;
    /// crossed components retired into the descendant loops map to `None`.
    pub wire_remap: Vec<Option<WireId>>,
    /// First descendant retaining the source face ID.
    pub first_face: FaceId,
    /// Newly appended second descendant.
    pub second_face: FaceId,
}

/// Per-trace evidence for one member of a boundary-component bridge cycle.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ArenaBoundaryBridgeCurveSplit {
    /// Optional canonical edge split that attached the curve start.
    pub start_edge: Option<ArenaEdgeSplit>,
    /// Optional canonical edge split that attached the curve end.
    pub end_edge: Option<ArenaEdgeSplit>,
    /// Index of this trace's bridge in [`ArenaBoundaryBridgeFaceSplit::edges`].
    pub bridge_index: usize,
    /// Shared bridge-cycle topology result.
    pub face: triomphe::Arc<ArenaBoundaryBridgeFaceSplit>,
}

/// Stable result of one exact retained surface-curve split.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ArenaSurfaceCurveFaceSplit {
    /// An open trace attached to the source face's outer boundary.
    Open(
        /// Endpoint attachments and the shared cut between the two descendants.
        ArenaCurveFaceSplit,
    ),
    /// One member of a bridge cycle joining crossed boundary components.
    Bridge(
        /// This bridge’s position and the topology of its whole boundary cycle.
        ArenaBoundaryBridgeCurveSplit,
    ),
    /// A closed trace wholly inside the source face's material region.
    Closed(
        /// Seam, two edge halves and their paired descendant boundaries.
        ArenaClosedSurfaceCurveFaceSplit,
    ),
    /// One piece of a closed chain of traces inside the source face.
    LoopMember(
        /// Position of this source piece and the shared enclosed-face edit.
        ArenaLoopMemberCurveSplit,
    ),
    /// One piece of an open chain split atomically between boundary points.
    ChainMember(
        /// Position of this source piece and the shared boundary-to-boundary edit.
        ArenaChainMemberCurveSplit,
    ),
}

/// One piece of an open chain split as one face edit.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ArenaChainMemberCurveSplit {
    /// Position of this piece in the oriented chain.
    pub chain_index: usize,
    /// The complete atomic chain edit, shared by every member.
    pub chain: triomphe::Arc<ArenaSurfaceCurveChainFaceSplit>,
}

/// One piece of a closed chain of traces split as a single loop.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ArenaLoopMemberCurveSplit {
    /// Position of this piece in the oriented loop.
    pub loop_index: usize,
    /// The complete loop split shared by every piece.
    pub face: triomphe::Arc<ArenaSurfaceCurveLoopFaceSplit>,
}

impl ArenaSurfaceCurveFaceSplit {
    /// Returns the outer-boundary chord result when this trace is open.
    pub const fn open(&self) -> Option<&ArenaCurveFaceSplit> {
        match self {
            Self::Open(split) => Some(split),
            Self::Bridge(_) | Self::Closed(_) | Self::LoopMember(_) | Self::ChainMember(_) => None,
        }
    }

    /// Returns boundary-component bridge evidence for this trace.
    pub const fn bridge(&self) -> Option<&ArenaBoundaryBridgeCurveSplit> {
        match self {
            Self::Bridge(split) => Some(split),
            Self::Open(_) | Self::Closed(_) | Self::LoopMember(_) | Self::ChainMember(_) => None,
        }
    }

    /// Returns the outer/inner-wire result when this trace is closed.
    pub const fn closed(&self) -> Option<&ArenaClosedSurfaceCurveFaceSplit> {
        match self {
            Self::Open(_) | Self::Bridge(_) | Self::LoopMember(_) | Self::ChainMember(_) => None,
            Self::Closed(split) => Some(split),
        }
    }

    /// Returns the source face retained by the first descendant.
    pub fn first_face(&self) -> FaceId {
        match self {
            Self::Open(split) => split.face.first_face,
            Self::Bridge(split) => split.face.first_face,
            Self::Closed(split) => split.first_face,
            Self::LoopMember(split) => split.face.first_face,
            Self::ChainMember(split) => split.chain.face.first_face,
        }
    }

    /// Returns the newly appended enclosed or second descendant.
    pub fn second_face(&self) -> FaceId {
        match self {
            Self::Open(split) => split.face.second_face,
            Self::Bridge(split) => split.face.second_face,
            Self::Closed(split) => split.second_face,
            Self::LoopMember(split) => split.face.second_face,
            Self::ChainMember(split) => split.chain.face.second_face,
        }
    }
}

/// Stable identifiers produced by one closed surface curve.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ArenaClosedSurfaceCurveFaceSplit {
    /// Newly inserted vertex at the retained curve's public-domain seam.
    pub seam_vertex: VertexId,
    /// Newly inserted vertex at the exact midpoint used to avoid a loop edge.
    pub midpoint_vertex: VertexId,
    /// Two canonical curve halves shared by both descendants.
    pub edges: [EdgeId; 2],
    /// Uses on the retained first descendant's new boundary wire.
    pub first_edge_uses: [EdgeUseId; 2],
    /// Uses on the appended second descendant's new boundary wire.
    pub second_edge_uses: [EdgeUseId; 2],
    /// New boundary wire on the retained first descendant.
    pub first_wire: WireId,
    /// New boundary wire on the appended second descendant.
    pub second_wire: WireId,
    /// First descendant retaining the source face ID.
    pub first_face: FaceId,
    /// Newly appended second descendant.
    pub second_face: FaceId,
}

/// Stable identifiers produced by one closed chain of surface curves.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ArenaSurfaceCurveLoopFaceSplit {
    /// New vertices at the chain's junctions, starting at the first piece.
    pub vertices: Vec<VertexId>,
    /// One canonical edge per piece, shared by both descendants.
    pub edges: Vec<EdgeId>,
    /// New inner wire of the retained first descendant.
    pub first_wire: WireId,
    /// Outer wire of the appended enclosed descendant.
    pub second_wire: WireId,
    /// First descendant retaining the source face ID.
    pub first_face: FaceId,
    /// Newly appended enclosed descendant.
    pub second_face: FaceId,
}

/// Stable identifiers produced by one open chain of surface curves.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ArenaSurfaceCurveChainFaceSplit {
    /// Optional canonical edge split that attached the chain start.
    pub start_edge: Option<ArenaEdgeSplit>,
    /// Optional canonical edge split that attached the chain end.
    pub end_edge: Option<ArenaEdgeSplit>,
    /// The resulting face split; its edge fields describe the first piece.
    pub face: ArenaFaceSplit,
    /// One canonical edge per piece, in chain order.
    pub edges: Vec<EdgeId>,
}

/// Stable result of deterministic exact multi-trace face partitioning.
#[derive(Clone, Debug)]
pub struct ArenaFacePartition {
    /// Original face ID; this remains the first descendant.
    pub source_face: FaceId,
    /// Final descendants. Ordinary and open chain cuts insert the new
    /// face beside its source. Deferred loops append the enclosed face.
    pub faces: Vec<FaceId>,
    /// Interior records in execution order, followed by covered traces
    /// in discovery order. The planar adapter can sort before discovery.
    pub traces: Vec<ArenaFaceTracePartition>,
}

/// Exact arrangement segments and topology edits for one source trace.
#[derive(Clone, Debug)]
pub struct ArenaFaceTracePartition {
    /// Index in the caller's trace slice before sorting or reversal.
    pub source_index: usize,
    /// Arranged spatial segments, or the original unsplit boundary trace.
    /// A chain member retains its ordered curve even if the path builder
    /// reverses that piece to connect it to its neighbor.
    pub segments: Vec<Curve3>,
    /// Identity-stitched splits for interior segments; empty for boundary traces.
    pub splits: Vec<ArenaSurfaceCurveFaceSplit>,
    /// Complete overlap proof when the trace already belongs to the source boundary.
    pub boundary: Option<ArenaBoundarySurfaceTrace>,
    /// Input and output revision for each retained split step, aligned
    /// with the split records. Covered traces carry their own source.
    pub(crate) snapshots: Vec<(ArenaModel, ArenaModel)>,
}

/// An unchanged source boundary covering one complete retained surface trace.
#[derive(Clone, Debug)]
pub struct ArenaBoundarySurfaceTrace {
    /// Revision owning every boundary use in the overlap proof.
    pub source: ArenaModel,
    /// Original spatial trace with the parameter curves of both operands.
    pub intersection: SurfaceIntersectionCurve,
    /// Operand whose chart was compared with the face boundary.
    pub operand: SurfaceIntersectionOperand,
    /// Paired parameter intervals whose union covers the complete trace.
    pub overlaps: Vec<ArenaBoundaryTraceOverlap>,
}

/// Native boundary overlap in the two original public pcurve charts.
#[derive(Clone, Debug)]
pub struct ArenaBoundaryTraceOverlap {
    /// Directed occurrence in the proof revision.
    pub edge_use: EdgeUseId,
    /// Covered interval in the materialized trace chart.
    pub trace_range: hypercurve::ParamRange,
    /// Corresponding interval in the boundary pcurve chart.
    pub boundary_range: hypercurve::ParamRange,
    /// Span witness for circular or supported polynomial-branch overlap.
    /// Line-line overlaps retain their paired affine ranges directly.
    pub native_overlap: Option<hypercurve::CurveIntersectionOverlap2>,
}
