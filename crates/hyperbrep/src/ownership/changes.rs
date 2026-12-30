//! Model revisions and incidence records retained by validated topology edits.
//!
//! A standalone split owns its input and output models. In a partition,
//! [`FacePartitionRef::faces`] borrows the final descendants, while each item
//! from [`FaceTracePartitionRef::splits`] borrows the input and output of the
//! edit that produced it. Several traces can belong to one atomic edit.
//! Later cuts can change a face or edge at the same arena position.

use super::*;

/// An exact interior subdivision of a canonical edge and every incident use.
#[derive(Clone, Debug)]
pub struct EdgeSplit {
    /// Output revision that owns the returned topology.
    model: Model,
    /// Input revision of the enclosing edit.
    source: Model,
    /// Split vertex, canonical halves and continuation uses for each source occurrence.
    data: ArenaEdgeSplit,
}

impl EdgeSplit {
    /// Bind the validated edit records to the input snapshot and the arena that owns the output.
    pub(super) fn from_parts(source: &Model, model: ArenaModel, data: ArenaEdgeSplit) -> Self {
        Self {
            model: Model::from_arena(model),
            source: source.clone(),
            data,
        }
    }
    /// Borrows the resulting immutable revision.
    pub fn model(&self) -> &Model {
        &self.model
    }
    /// Borrows the immutable input revision.
    pub fn source_model(&self) -> &Model {
        &self.source
    }
    /// Borrows operation details with references bound to their revisions.
    pub fn details(&self) -> EdgeSplitRef<'_> {
        EdgeSplitRef {
            model: &self.model,
            source: &self.source,
            data: &self.data,
        }
    }
    /// Consumes the operation result and returns the resulting model.
    pub fn into_model(self) -> Model {
        self.model
    }
}

/// Vertex and edge occurrences from an edge subdivision, viewed in its enclosing edit.
#[derive(Clone, Copy, Debug)]
pub struct EdgeSplitRef<'a> {
    /// Output revision that owns the returned topology.
    pub(super) model: &'a Model,
    /// Input revision of the enclosing edit.
    pub(super) source: &'a Model,
    /// Slots allocated or reused for this subdivision. A later attachment in the edit can subdivide one half again.
    pub(super) data: &'a ArenaEdgeSplit,
}
impl<'a> EdgeSplitRef<'a> {
    /// Returns the resulting revision.
    pub fn model(self) -> &'a Model {
        self.model
    }
    /// Returns the immutable operation input revision.
    pub fn source_model(self) -> &'a Model {
        self.source
    }

    /// The inserted vertex at the exact split parameter.
    pub fn vertex(self) -> VertexRef<'a> {
        VertexRef {
            model: self.model,
            id: self.data.vertex,
        }
    }

    /// Canonical half retaining the source edge slot and its start vertex.
    pub fn first(self) -> EdgeRef<'a> {
        EdgeRef {
            model: self.model,
            id: self.data.first,
        }
    }

    /// Appended canonical half starting at the split vertex.
    pub fn second(self) -> EdgeRef<'a> {
        EdgeRef {
            model: self.model,
            id: self.data.second,
        }
    }

    /// Pairs the retained use with its appended continuation in wire traversal
    /// order. A reversed use traverses the second canonical half first.
    pub fn edge_uses(self) -> impl ExactSizeIterator<Item = (EdgeUseRef<'a>, EdgeUseRef<'a>)> {
        self.data.edge_uses.iter().map(move |&(first, second)| {
            (
                EdgeUseRef {
                    model: self.model,
                    id: first,
                },
                EdgeUseRef {
                    model: self.model,
                    id: second,
                },
            )
        })
    }
}

/// A straight chord and the two descendants of a trimmed planar face.
#[derive(Clone, Debug)]
pub struct FaceSplit {
    /// Output revision that owns the returned topology.
    model: Model,
    /// Input revision of the enclosing edit.
    source: Model,
    /// Shared chord, opposite uses and the outer wire of each descendant.
    data: ArenaFaceSplit,
}

impl FaceSplit {
    /// Bind the validated edit records to the input snapshot and the arena that owns the output.
    pub(super) fn from_parts(source: &Model, model: ArenaModel, data: ArenaFaceSplit) -> Self {
        Self {
            model: Model::from_arena(model),
            source: source.clone(),
            data,
        }
    }
    /// Borrows the resulting immutable revision.
    pub fn model(&self) -> &Model {
        &self.model
    }
    /// Borrows the immutable input revision.
    pub fn source_model(&self) -> &Model {
        &self.source
    }
    /// Borrows operation details with references bound to their revisions.
    pub fn details(&self) -> FaceSplitRef<'_> {
        FaceSplitRef {
            model: &self.model,
            source: &self.source,
            data: &self.data,
        }
    }
    /// Consumes the operation result and returns the resulting model.
    pub fn into_model(self) -> Model {
        self.model
    }
}

/// The shared cutting edge, its opposite uses and both descendant faces.
#[derive(Clone, Copy, Debug)]
pub struct FaceSplitRef<'a> {
    /// Output revision that owns the returned topology.
    pub(super) model: &'a Model,
    /// Input revision of the enclosing edit.
    pub(super) source: &'a Model,
    /// Canonical edge and directed boundary slots in the resulting revision.
    pub(super) data: &'a ArenaFaceSplit,
}
impl<'a> FaceSplitRef<'a> {
    /// Returns the resulting revision.
    pub fn model(self) -> &'a Model {
        self.model
    }
    /// Returns the immutable operation input revision.
    pub fn source_model(self) -> &'a Model {
        self.source
    }

    /// Returns the edge in the output revision.
    pub fn edge(self) -> EdgeRef<'a> {
        EdgeRef {
            model: self.model,
            id: self.data.edge,
        }
    }

    /// Returns the first wire in the output revision.
    pub fn first_wire(self) -> WireRef<'a> {
        WireRef {
            model: self.model,
            id: self.data.first_wire,
        }
    }

    /// Returns the second wire in the output revision.
    pub fn second_wire(self) -> WireRef<'a> {
        WireRef {
            model: self.model,
            id: self.data.second_wire,
        }
    }

    /// Returns the first face in the output revision.
    pub fn first_face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.model,
            id: self.data.first_face,
        }
    }

    /// Returns the second face in the output revision.
    pub fn second_face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.model,
            id: self.data.second_face,
        }
    }

    /// Opposite occurrences of the cutting edge, in first-face then second-face order.
    pub fn edge_uses(self) -> [EdgeUseRef<'a>; 2] {
        self.data.edge_uses.map(|id| EdgeUseRef {
            model: self.model,
            id,
        })
    }
}

/// An exact spatial line attached to a planar face and used to divide it.
#[derive(Clone, Debug)]
pub struct CurveFaceSplit {
    /// Output revision that owns the returned topology.
    model: Model,
    /// Input revision of the enclosing edit.
    source: Model,
    /// Any endpoint subdivisions together with the face cut they enable.
    data: ArenaCurveFaceSplit,
}

impl CurveFaceSplit {
    /// Bind the validated edit records to the input snapshot and the arena that owns the output.
    pub(super) fn from_parts(source: &Model, model: ArenaModel, data: ArenaCurveFaceSplit) -> Self {
        Self {
            model: Model::from_arena(model),
            source: source.clone(),
            data,
        }
    }
    /// Borrows the resulting immutable revision.
    pub fn model(&self) -> &Model {
        &self.model
    }
    /// Borrows the immutable input revision.
    pub fn source_model(&self) -> &Model {
        &self.source
    }
    /// Borrows operation details with references bound to their revisions.
    pub fn details(&self) -> CurveFaceSplitRef<'_> {
        CurveFaceSplitRef {
            model: &self.model,
            source: &self.source,
            data: &self.data,
        }
    }
    /// Consumes the operation result and returns the resulting model.
    pub fn into_model(self) -> Model {
        self.model
    }
}

/// Boundary attachments and the resulting cut along one open trace.
#[derive(Clone, Copy, Debug)]
pub struct CurveFaceSplitRef<'a> {
    /// Output revision that owns the returned topology.
    pub(super) model: &'a Model,
    /// Input revision of the enclosing edit.
    pub(super) source: &'a Model,
    /// Optional edge subdivisions at the two ends and their common face edit.
    pub(super) data: &'a ArenaCurveFaceSplit,
}
impl<'a> CurveFaceSplitRef<'a> {
    /// Returns the resulting revision.
    pub fn model(self) -> &'a Model {
        self.model
    }
    /// Returns the immutable operation input revision.
    pub fn source_model(self) -> &'a Model {
        self.source
    }

    /// Start attachment in the output topology. An existing vertex needs no edge split.
    pub fn start_edge(self) -> Option<EdgeSplitRef<'a>> {
        self.data.start_edge.as_ref().map(|data| EdgeSplitRef {
            model: self.model,
            source: self.source,
            data,
        })
    }

    /// End attachment in the output topology. An existing vertex needs no edge split.
    pub fn end_edge(self) -> Option<EdgeSplitRef<'a>> {
        self.data.end_edge.as_ref().map(|data| EdgeSplitRef {
            model: self.model,
            source: self.source,
            data,
        })
    }

    /// Borrows the resulting face split.
    pub fn face(self) -> FaceSplitRef<'a> {
        FaceSplitRef {
            model: self.model,
            source: self.source,
            data: &self.data.face,
        }
    }
}

/// Two descendants formed by cutting across a cycle of boundary components.
#[derive(Clone, Copy, Debug)]
pub struct BoundaryBridgeFaceSplitRef<'a> {
    /// Output revision that owns the returned topology.
    pub(super) model: &'a Model,
    /// Input revision of the enclosing edit.
    pub(super) source: &'a Model,
    /// Shared bridge edges, paired uses and the wire compaction for this cycle.
    pub(super) data: &'a ArenaBoundaryBridgeFaceSplit,
}
impl<'a> BoundaryBridgeFaceSplitRef<'a> {
    /// Returns the resulting revision.
    pub fn model(self) -> &'a Model {
        self.model
    }
    /// Returns the immutable operation input revision.
    pub fn source_model(self) -> &'a Model {
        self.source
    }

    /// Returns the first wire in the output revision.
    pub fn first_wire(self) -> WireRef<'a> {
        WireRef {
            model: self.model,
            id: self.data.first_wire,
        }
    }

    /// Returns the second wire in the output revision.
    pub fn second_wire(self) -> WireRef<'a> {
        WireRef {
            model: self.model,
            id: self.data.second_wire,
        }
    }

    /// Returns the first face in the output revision.
    pub fn first_face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.model,
            id: self.data.first_face,
        }
    }

    /// Returns the second face in the output revision.
    pub fn second_face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.model,
            id: self.data.second_face,
        }
    }

    /// Iterates over bridge edges in canonical trace order.
    pub fn edges(self) -> impl ExactSizeIterator<Item = EdgeRef<'a>> {
        self.data.edges.iter().map(move |&id| EdgeRef {
            model: self.model,
            id,
        })
    }
    /// Iterates over the two directed uses of each bridge.
    pub fn edge_uses(self) -> impl ExactSizeIterator<Item = [EdgeUseRef<'a>; 2]> {
        self.data.edge_uses.iter().map(move |ids| {
            ids.map(|id| EdgeUseRef {
                model: self.model,
                id,
            })
        })
    }
    /// Iterates over the wire-compaction map in pre-step arena order.
    ///
    /// A retired component is `None`. This records one compaction step, not
    /// durable feature naming or a composed source-to-result history.
    pub fn wire_remap(self) -> impl ExactSizeIterator<Item = Option<WireRef<'a>>> {
        self.data.wire_remap.iter().map(move |id| {
            id.map(|id| WireRef {
                model: self.model,
                id,
            })
        })
    }
}

/// The contribution of one source trace to a boundary-component bridge cycle.
#[derive(Clone, Copy, Debug)]
pub struct BoundaryBridgeCurveSplitRef<'a> {
    /// Output revision that owns the returned topology.
    pub(super) model: &'a Model,
    /// Input revision of the enclosing edit.
    pub(super) source: &'a Model,
    /// Endpoint attachments and the position of this bridge in the shared cycle.
    pub(super) data: &'a ArenaBoundaryBridgeCurveSplit,
}
impl<'a> BoundaryBridgeCurveSplitRef<'a> {
    /// Returns the resulting revision.
    pub fn model(self) -> &'a Model {
        self.model
    }
    /// Returns the immutable operation input revision.
    pub fn source_model(self) -> &'a Model {
        self.source
    }

    /// Start attachment in the output topology. An existing vertex needs no edge split.
    pub fn start_edge(self) -> Option<EdgeSplitRef<'a>> {
        self.data.start_edge.as_ref().map(|data| EdgeSplitRef {
            model: self.model,
            source: self.source,
            data,
        })
    }

    /// End attachment in the output topology. An existing vertex needs no edge split.
    pub fn end_edge(self) -> Option<EdgeSplitRef<'a>> {
        self.data.end_edge.as_ref().map(|data| EdgeSplitRef {
            model: self.model,
            source: self.source,
            data,
        })
    }

    /// Borrows the resulting face split.
    pub fn face(self) -> BoundaryBridgeFaceSplitRef<'a> {
        BoundaryBridgeFaceSplitRef {
            model: self.model,
            source: self.source,
            data: &self.data.face,
        }
    }

    /// Returns this trace's bridge position in the retained cycle.
    pub fn bridge_index(self) -> usize {
        self.data.bridge_index
    }
}

/// A face cut along one spatial intersection with its retained operand pcurve.
#[derive(Clone, Debug)]
pub struct SurfaceCurveFaceSplit {
    /// Output revision that owns the returned topology.
    model: Model,
    /// Input revision of the enclosing edit.
    source: Model,
    /// The open or closed edit issued by the single-trace operation.
    data: ArenaSurfaceCurveFaceSplit,
}

impl SurfaceCurveFaceSplit {
    /// Bind the validated edit records to the input snapshot and the arena that owns the output.
    pub(super) fn from_parts(
        source: &Model,
        model: ArenaModel,
        data: ArenaSurfaceCurveFaceSplit,
    ) -> Self {
        Self {
            model: Model::from_arena(model),
            source: source.clone(),
            data,
        }
    }
    /// Borrows the resulting immutable revision.
    pub fn model(&self) -> &Model {
        &self.model
    }
    /// Borrows the immutable input revision.
    pub fn source_model(&self) -> &Model {
        &self.source
    }
    /// Borrows operation details with references bound to their revisions.
    pub fn details(&self) -> SurfaceCurveFaceSplitRef<'_> {
        SurfaceCurveFaceSplitRef {
            model: &self.model,
            source: &self.source,
            data: &self.data,
        }
    }
    /// Consumes the operation result and returns the resulting model.
    pub fn into_model(self) -> Model {
        self.model
    }
}

/// Two faces joined along an open chain of retained surface curves.
#[derive(Clone, Debug)]
pub struct SurfaceCurveChainFaceSplit {
    /// Output revision that owns the returned topology.
    model: Model,
    /// Input revision of the enclosing edit.
    source: Model,
    /// The boundary attachments, descendants and one canonical edge per oriented piece.
    data: ArenaSurfaceCurveChainFaceSplit,
}

impl SurfaceCurveChainFaceSplit {
    /// Borrows the resulting immutable revision.
    pub fn model(&self) -> &Model {
        &self.model
    }
    /// Borrows the immutable input revision.
    pub fn source_model(&self) -> &Model {
        &self.source
    }
    /// The first descendant, retaining the source face ID.
    pub fn first_face(&self) -> FaceRef<'_> {
        FaceRef {
            model: &self.model,
            id: self.data.face.first_face,
        }
    }
    /// The newly appended second descendant.
    pub fn second_face(&self) -> FaceRef<'_> {
        FaceRef {
            model: &self.model,
            id: self.data.face.second_face,
        }
    }
    /// The new edges, one per piece in chain order.
    pub fn edges(&self) -> impl ExactSizeIterator<Item = EdgeRef<'_>> {
        self.data.edges.iter().map(|id| EdgeRef {
            model: &self.model,
            id: *id,
        })
    }
    /// Consumes the operation result and returns the resulting model.
    pub fn into_model(self) -> Model {
        self.model
    }
}

/// Two faces joined along a closed loop of retained surface curves.
#[derive(Clone, Debug)]
pub struct SurfaceCurveLoopFaceSplit {
    /// Output revision that owns the returned topology.
    model: Model,
    /// Input revision of the enclosing edit.
    source: Model,
    /// Junction vertices, shared piece edges and the two oppositely traversed boundary wires.
    data: ArenaSurfaceCurveLoopFaceSplit,
}

impl SurfaceCurveLoopFaceSplit {
    /// Borrows the resulting immutable revision.
    pub fn model(&self) -> &Model {
        &self.model
    }
    /// Borrows the immutable input revision.
    pub fn source_model(&self) -> &Model {
        &self.source
    }
    /// The source face, now bounded by the loop as a hole.
    pub fn first_face(&self) -> FaceRef<'_> {
        FaceRef {
            model: &self.model,
            id: self.data.first_face,
        }
    }
    /// The new face enclosed by the loop.
    pub fn second_face(&self) -> FaceRef<'_> {
        FaceRef {
            model: &self.model,
            id: self.data.second_face,
        }
    }
    /// The new edges, one per piece in chain order.
    pub fn edges(&self) -> impl ExactSizeIterator<Item = EdgeRef<'_>> {
        self.data.edges.iter().map(|id| EdgeRef {
            model: &self.model,
            id: *id,
        })
    }
    /// Consumes the operation result and returns the resulting model.
    pub fn into_model(self) -> Model {
        self.model
    }
}

/// One surface-trace edit, including a single member of a grouped cut.
#[derive(Clone, Copy, Debug)]
pub struct SurfaceCurveFaceSplitRef<'a> {
    /// Output revision that owns the returned topology.
    pub(super) model: &'a Model,
    /// Input revision of the enclosing edit.
    pub(super) source: &'a Model,
    /// The split variant and the incidence records published by this step.
    pub(super) data: &'a ArenaSurfaceCurveFaceSplit,
}
impl<'a> SurfaceCurveFaceSplitRef<'a> {
    /// Returns the resulting revision.
    pub fn model(self) -> &'a Model {
        self.model
    }
    /// Returns the immutable operation input revision.
    pub fn source_model(self) -> &'a Model {
        self.source
    }

    /// Borrows the open trace result when applicable.
    pub fn open(self) -> Option<CurveFaceSplitRef<'a>> {
        self.data.open().map(|data| CurveFaceSplitRef {
            model: self.model,
            source: self.source,
            data,
        })
    }

    /// Borrows the bridge trace result when applicable.
    pub fn bridge(self) -> Option<BoundaryBridgeCurveSplitRef<'a>> {
        self.data.bridge().map(|data| BoundaryBridgeCurveSplitRef {
            model: self.model,
            source: self.source,
            data,
        })
    }

    /// Borrows the closed trace result when applicable.
    pub fn closed(self) -> Option<ClosedSurfaceCurveFaceSplitRef<'a>> {
        self.data
            .closed()
            .map(|data| ClosedSurfaceCurveFaceSplitRef {
                model: self.model,
                source: self.source,
                data,
            })
    }

    /// For a piece of an atomic open chain, return its zero-based position
    /// along the oriented chain and its canonical edge in this step's output.
    /// The caller's input position is available from the enclosing trace.
    pub fn chain_member(self) -> Option<(usize, EdgeRef<'a>)> {
        let ArenaSurfaceCurveFaceSplit::ChainMember(member) = self.data else {
            return None;
        };
        Some((
            member.chain_index,
            EdgeRef {
                model: self.model,
                id: member.chain.edges[member.chain_index],
            },
        ))
    }

    /// For a piece of an atomic closed loop, return its zero-based position
    /// around the oriented loop and its canonical edge in this step's output.
    /// The adjacent descendants traverse this edge in opposite directions.
    pub fn loop_member(self) -> Option<(usize, EdgeRef<'a>)> {
        let ArenaSurfaceCurveFaceSplit::LoopMember(member) = self.data else {
            return None;
        };
        Some((
            member.loop_index,
            EdgeRef {
                model: self.model,
                id: member.face.edges[member.loop_index],
            },
        ))
    }

    /// Returns the first face in the output revision.
    pub fn first_face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.model,
            id: self.data.first_face(),
        }
    }

    /// Returns the second face in the output revision.
    pub fn second_face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.model,
            id: self.data.second_face(),
        }
    }
}

/// The seam, two edge halves and adjacent faces produced by a single closed trace.
#[derive(Clone, Copy, Debug)]
pub struct ClosedSurfaceCurveFaceSplitRef<'a> {
    /// Output revision that owns the returned topology.
    pub(super) model: &'a Model,
    /// Input revision of the enclosing edit.
    pub(super) source: &'a Model,
    /// The two-vertex representation of the closed curve and its incidence on each face.
    pub(super) data: &'a ArenaClosedSurfaceCurveFaceSplit,
}
impl<'a> ClosedSurfaceCurveFaceSplitRef<'a> {
    /// Returns the resulting revision.
    pub fn model(self) -> &'a Model {
        self.model
    }
    /// Returns the immutable operation input revision.
    pub fn source_model(self) -> &'a Model {
        self.source
    }

    /// Returns the seam vertex in the output revision.
    pub fn seam_vertex(self) -> VertexRef<'a> {
        VertexRef {
            model: self.model,
            id: self.data.seam_vertex,
        }
    }

    /// Vertex at the parameter midpoint used to represent the closed trace by two edges.
    pub fn midpoint_vertex(self) -> VertexRef<'a> {
        VertexRef {
            model: self.model,
            id: self.data.midpoint_vertex,
        }
    }

    /// Returns the first wire in the output revision.
    pub fn first_wire(self) -> WireRef<'a> {
        WireRef {
            model: self.model,
            id: self.data.first_wire,
        }
    }

    /// Returns the second wire in the output revision.
    pub fn second_wire(self) -> WireRef<'a> {
        WireRef {
            model: self.model,
            id: self.data.second_wire,
        }
    }

    /// Returns the first face in the output revision.
    pub fn first_face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.model,
            id: self.data.first_face,
        }
    }

    /// Returns the second face in the output revision.
    pub fn second_face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.model,
            id: self.data.second_face,
        }
    }

    /// Canonical trace halves in curve traversal order, beginning at the seam.
    pub fn edges(self) -> [EdgeRef<'a>; 2] {
        self.data.edges.map(|id| EdgeRef {
            model: self.model,
            id,
        })
    }

    /// Directed uses in the traversal order of the first descendant’s new wire.
    pub fn first_edge_uses(self) -> [EdgeUseRef<'a>; 2] {
        self.data.first_edge_uses.map(|id| EdgeUseRef {
            model: self.model,
            id,
        })
    }

    /// Directed uses in the traversal order of the second descendant’s new wire.
    pub fn second_edge_uses(self) -> [EdgeUseRef<'a>; 2] {
        self.data.second_edge_uses.map(|id| EdgeUseRef {
            model: self.model,
            id,
        })
    }
}

/// Revisions that own one input trace's evidence. A covered trace
/// borrows its wire uses from the proof revision. An interior trace
/// can span multiple edits with distinct before and after revisions.
#[derive(Clone, Debug)]
struct TraceRevisions {
    /// One pair in the same order as the trace's split records.
    snapshots: Vec<(Model, Model)>,
    /// Owner of the overlap records for a boundary-covered trace.
    boundary: Option<Model>,
}

/// A face partition with its final descendants and the history of individual trace edits.
#[derive(Clone, Debug)]
pub struct FacePartition {
    /// Final revision containing the descendant faces.
    model: Model,
    /// Original operand revision owning the source face.
    source: Model,
    /// Source face, final face slots and ordered trace records with their spatial pieces.
    data: ArenaFacePartition,
    /// One entry per input trace in partition order.
    revisions: Vec<TraceRevisions>,
}

impl FacePartition {
    /// Bind each validated record to the revision that owns it. Refused
    /// history storage stops publication of the complete partition.
    pub(super) fn from_parts(
        source: &Model,
        model: ArenaModel,
        mut data: ArenaFacePartition,
    ) -> GeometryResult<Self> {
        let mut revisions = crate::reservation::reserved_geometry_buffer(data.traces.len())?;
        for trace in &mut data.traces {
            assert_eq!(
                trace.splits.len(),
                trace.snapshots.len(),
                "each split retains its revisions"
            );
            let mut snapshots =
                crate::reservation::reserved_geometry_buffer(trace.snapshots.len())?;
            for (before, after) in std::mem::take(&mut trace.snapshots) {
                snapshots.push((Model::from_arena(before), Model::from_arena(after)));
            }
            let boundary = trace
                .boundary
                .as_ref()
                .map(|proof| Model::from_arena(proof.source.clone()));
            revisions.push(TraceRevisions {
                snapshots,
                boundary,
            });
        }
        Ok(Self {
            model: Model::from_arena(model),
            source: source.clone(),
            data,
            revisions,
        })
    }
    /// Borrows the resulting immutable revision.
    pub fn model(&self) -> &Model {
        &self.model
    }
    /// Borrows the immutable input revision.
    pub fn source_model(&self) -> &Model {
        &self.source
    }
    /// Borrows operation details with references bound to their revisions.
    pub fn details(&self) -> FacePartitionRef<'_> {
        FacePartitionRef {
            model: &self.model,
            source: &self.source,
            data: &self.data,
            revisions: &self.revisions,
        }
    }
    /// Consumes the operation result and returns the resulting model.
    pub fn into_model(self) -> Model {
        self.model
    }
}

/// The original face, final descendants and retained trace histories for a partition.
#[derive(Clone, Copy, Debug)]
pub struct FacePartitionRef<'a> {
    /// Final revision containing the descendant faces.
    model: &'a Model,
    /// Original operand revision owning the source face.
    source: &'a Model,
    /// Source and descendant slots and the trace records aligned with the revision tables.
    data: &'a ArenaFacePartition,
    /// Edit and coverage revisions aligned with the partition records.
    revisions: &'a [TraceRevisions],
}
impl<'a> FacePartitionRef<'a> {
    /// Returns the resulting revision.
    pub fn model(self) -> &'a Model {
        self.model
    }
    /// Returns the immutable operation input revision.
    pub fn source_model(self) -> &'a Model {
        self.source
    }

    /// Returns the original face in the input revision.
    pub fn source_face(self) -> FaceRef<'a> {
        FaceRef {
            model: self.source,
            id: self.data.source_face,
        }
    }
    /// Iterates over final descendant faces in deterministic order.
    pub fn faces(self) -> impl ExactSizeIterator<Item = FaceRef<'a>> {
        self.data.faces.iter().map(move |&id| FaceRef {
            model: self.model,
            id,
        })
    }
    /// Iterates over retained trace arrangements.
    pub fn traces(self) -> impl ExactSizeIterator<Item = FaceTracePartitionRef<'a>> {
        self.data
            .traces
            .iter()
            .zip(self.revisions)
            .map(move |(data, revisions)| FaceTracePartitionRef {
                model: self.model,
                source: self.source,
                data,
                snapshots: &revisions.snapshots,
                boundary_source: revisions.boundary.as_ref(),
            })
    }
}

/// Arranged pieces and boundary or split evidence for one face-local trace.
#[derive(Clone, Copy, Debug)]
pub struct FaceTracePartitionRef<'a> {
    /// Final revision containing the descendant faces.
    model: &'a Model,
    /// Original operand revision owning the source face.
    source: &'a Model,
    /// Input position, spatial pieces, and boundary coverage or per-step topology.
    data: &'a ArenaFaceTracePartition,
    /// Before and after revisions aligned with this trace’s split records.
    snapshots: &'a [(Model, Model)],
    /// Revision whose boundary uses cover this trace, when coverage was proved.
    boundary_source: Option<&'a Model>,
}
impl<'a> FaceTracePartitionRef<'a> {
    /// Returns the resulting revision.
    pub fn model(self) -> &'a Model {
        self.model
    }
    /// Returns the immutable operation input revision.
    pub fn source_model(self) -> &'a Model {
        self.source
    }

    /// Index before the face edit orders the cuts. For a direct split this
    /// addresses the caller's input slice. A Boolean graph prepares its own
    /// list per face, extending or combining supports as needed. This index
    /// cannot identify an intersection pair in that graph.
    pub fn source_index(self) -> usize {
        self.data.source_index
    }
    /// Borrows exact arranged spatial segments.
    pub fn segments(self) -> &'a [Curve3] {
        &self.data.segments
    }
    /// Returns complete source-boundary coverage when this trace needs no split.
    pub fn boundary(self) -> Option<BoundarySurfaceTraceRef<'a>> {
        self.data
            .boundary
            .as_ref()
            .map(|data| BoundarySurfaceTraceRef {
                source: self
                    .boundary_source
                    .expect("boundary proof retains its source revision"),
                data,
            })
    }
    /// Iterate the edits that installed this trace’s interior segments. Each
    /// result borrows its own step revisions. A boundary-covered trace yields
    /// no edits, and members of one chain, loop or bridge share an edit.
    pub fn splits(self) -> impl ExactSizeIterator<Item = SurfaceCurveFaceSplitRef<'a>> {
        self.data
            .splits
            .iter()
            .zip(self.snapshots)
            .map(|(data, (source, model))| SurfaceCurveFaceSplitRef {
                model,
                source,
                data,
            })
    }
}

/// An intersection whose selected pcurve is completely covered by a face boundary.
#[derive(Clone, Copy, Debug)]
pub struct BoundarySurfaceTraceRef<'a> {
    /// Revision whose directed edge uses established the overlap.
    source: &'a Model,
    /// Spatial curve, both pcurves, selected operand and the overlap witnesses.
    data: &'a crate::topology::ArenaBoundarySurfaceTrace,
}

impl<'a> BoundarySurfaceTraceRef<'a> {
    /// Returns the immutable revision whose boundary was proved to cover the trace.
    /// Earlier partitions may have split shared edges in this revision.
    pub fn source_model(self) -> &'a Model {
        self.source
    }

    /// Borrows the full spatial trace and both original surface pcurves.
    pub fn intersection(self) -> &'a SurfaceIntersectionCurve {
        &self.data.intersection
    }

    /// Returns which retained pcurve belongs to this source face.
    pub fn operand(self) -> SurfaceIntersectionOperand {
        self.data.operand
    }

    /// Iterates by increasing trace interval start, preserving boundary
    /// encounter order for ties. The intervals together cover the trace.
    pub fn overlaps(self) -> impl ExactSizeIterator<Item = BoundaryTraceOverlapRef<'a>> {
        self.data
            .overlaps
            .iter()
            .map(move |data| BoundaryTraceOverlapRef {
                source: self.source,
                data,
            })
    }
}

/// One paired parameter interval contributing to a boundary coverage proof.
#[derive(Clone, Copy, Debug)]
pub struct BoundaryTraceOverlapRef<'a> {
    /// Revision whose directed edge uses established the overlap.
    source: &'a Model,
    /// Directed use, paired public-chart intervals and any retained native span witness.
    data: &'a crate::topology::ArenaBoundaryTraceOverlap,
}

impl<'a> BoundaryTraceOverlapRef<'a> {
    /// The directed boundary occurrence in the snapshot used to prove coverage.
    pub fn edge_use(self) -> EdgeUseRef<'a> {
        EdgeUseRef {
            model: self.source,
            id: self.data.edge_use,
        }
    }

    /// Returns the covered interval in the materialized trace's public chart.
    /// Circular parameters are rational evaluation parameters, not sweep fractions.
    pub fn trace_range(self) -> &'a hypercurve::ParamRange {
        &self.data.trace_range
    }

    /// Returns the paired interval in the boundary pcurve's public chart.
    /// The endpoints correspond to those of [the trace interval](Self::trace_range)
    /// in order, so this interval can descend. On a spherical rim a
    /// seam can split one edge use across two trace intervals. Both
    /// report parameters on the original directed use.
    pub fn boundary_range(self) -> &'a hypercurve::ParamRange {
        &self.data.boundary_range
    }

    /// Borrow the retained native overlap for a circular or supported
    /// polynomial-branch trace. A line-line proof stores its paired ranges
    /// directly and returns `None` here.
    pub fn native_overlap(self) -> Option<&'a hypercurve::CurveIntersectionOverlap2> {
        self.data.native_overlap.as_ref()
    }
}

impl EdgeRef<'_> {
    /// Split at a strictly interior parameter and update every incident wire.
    /// Endpoints and out-of-range parameters give an invalid parameter domain.
    /// Exact comparison, pcurve subdivision or validation can also fail.
    /// A refused subdivision buffer for records, chart counts, incident
    /// wires or continuation pairs returns [`TopologyEditError::Geometry`]
    /// with numeric exhaustion. The original revision remains available
    /// for retry. Record cloning, scalar arithmetic and builder validation
    /// can allocate separately.
    pub fn split(self, parameter: Parameter) -> Result<EdgeSplit, TopologyEditError> {
        let (model, data) = self.model.inner.split_edge(self.id, parameter)?;
        Ok(EdgeSplit::from_parts(self.model, model, data))
    }
}

impl FaceRef<'_> {
    /// Join two distinct, nonadjacent vertices on a trimmed planar face’s
    /// outer wire by a straight chord. Both references must belong to this
    /// revision. Each existing hole must be assigned to one descendant.
    /// A chord crossing the outer wire or a hole fails topology validation.
    pub fn split(
        self,
        start: VertexRef<'_>,
        end: VertexRef<'_>,
    ) -> Result<FaceSplit, TopologyEditError> {
        self.model
            .require_revision(start.model, EntityKind::Vertex)
            .map_err(TopologyEditError::Reference)?;
        self.model
            .require_revision(end.model, EntityKind::Vertex)
            .map_err(TopologyEditError::Reference)?;
        let (model, data) = self.model.inner.split_face(self.id, start.id, end.id)?;
        Ok(FaceSplit::from_parts(self.model, model, data))
    }
    /// Cut a trimmed plane face with a spatial line segment. Each endpoint
    /// must attach to a unique outer-boundary vertex or edge interior.
    /// The search compares trim bounds in the original edge chart, including
    /// selected algebraic parameters without a stored scalar. A required
    /// incidence or order that cannot be decided returns its geometry error.
    /// Other spatial curve families produce an unsupported-curve error.
    ///
    /// Both descendants and their assigned holes must bound valid faces.
    /// Refused path or record storage aborts staging. Failure while rebuilding
    /// the model, including its contour cache, returns the validation report.
    /// The input remains available for retry.
    pub fn split_by_curve(self, curve: &Curve3) -> Result<CurveFaceSplit, TopologyEditError> {
        let (model, data) = self.model.inner.split_face_by_curve(self.id, curve)?;
        Ok(CurveFaceSplit::from_parts(self.model, model, data))
    }
    /// Partition a trimmed plane face by exact spatial line segments.
    /// Later lines split at crossings with earlier cuts. An empty slice
    /// retains the source face. More than one line can form a chain,
    /// loop or branch. When a segment cannot attach on its own, the
    /// edit can restart on the original plane using the junction rules
    /// of [`Self::split_by_surface_curves`]. Lines connecting different
    /// boundary wires can form a bridge cycle through holes. Endpoints on
    /// a previously subdivided hole are located within the retained trims.
    ///
    /// Duplicate, overlapping or ambiguously attached cuts fail. Trace
    /// indices in records and diagnostics refer to the caller's slice.
    /// A resource failure during attachment, arrangement or reservation
    /// of the public history stops the partition. When a network needs
    /// a shared chain, loop or bridge record, a refused allocation for
    /// that record returns numeric exhaustion. Retry on this face.
    pub fn split_by_curves(self, curves: &[Curve3]) -> Result<FacePartition, TopologyEditError> {
        let (model, data) = self.model.inner.split_face_by_curves(self.id, curves)?;
        FacePartition::from_parts(self.model, model, data).map_err(Into::into)
    }
    /// Cut with the spatial curve and the pcurve of the selected operand.
    /// Open traces attach to the outer boundary. Supported closed traces
    /// create paired boundary wires. A full latitude can divide a whole
    /// sphere, a polar cap or a band. On a cap or band the cut must lie
    /// strictly between its limits. The first descendant keeps the lower
    /// part in the face chart, even when the supplied longitude decreases.
    /// A recognized boundary trace is degenerate for this single cut.
    /// An operand proof applies only to its original carrier and chart.
    /// A different carrier requires a fresh spatial image proof, even
    /// when the chart coordinates appear identical.
    /// An exterior latitude returns [`TopologyEditError::ClosedFaceSplitNotInMaterial`].
    /// For a closed cut, failed reservations for the staged topology
    /// tables return a geometry error. Replay failures retain the
    /// validation report. Neither publishes a revision. The original
    /// face remains available for retry after an undecided comparison.
    pub fn split_by_surface_curve(
        self,
        curve: &SurfaceIntersectionCurve,
        operand: SurfaceIntersectionOperand,
    ) -> Result<SurfaceCurveFaceSplit, TopologyEditError> {
        let (model, data) = self
            .model
            .inner
            .split_face_by_surface_curve(self.id, curve, operand)?;
        Ok(SurfaceCurveFaceSplit::from_parts(self.model, model, data))
    }
    /// Cut a trimmed face along at least two connected pieces in traversal
    /// order. Each piece may reverse to meet its neighbor. The closed loop
    /// becomes a hole of the retained face and encloses the new face.
    ///
    /// When the signed area is unavailable, the edit tries an exact
    /// orientation proof and, for inconclusive geometry, up to six levels
    /// of dyadic winding probes. A work or storage refusal during a proof
    /// stops the edit with its geometry error. The source revision is
    /// unchanged on failure.
    pub fn split_by_surface_curve_loop(
        self,
        curves: &[SurfaceIntersectionCurve],
        operand: SurfaceIntersectionOperand,
    ) -> Result<SurfaceCurveLoopFaceSplit, TopologyEditError> {
        let (model, data) = self
            .model
            .inner
            .split_face_by_surface_curve_loop(self.id, curves, operand)?;
        Ok(SurfaceCurveLoopFaceSplit {
            model: Model::from_arena(model),
            source: self.model.clone(),
            data,
        })
    }
    /// Splits a trimmed face along an open chain of retained surface curves
    /// that runs between two outer-boundary points. At least two pieces
    /// must be supplied in connected order. Their directions may reverse.
    pub fn split_by_surface_curve_chain(
        self,
        curves: &[SurfaceIntersectionCurve],
        operand: SurfaceIntersectionOperand,
    ) -> Result<SurfaceCurveChainFaceSplit, TopologyEditError> {
        let (model, data) = self
            .model
            .inner
            .split_face_by_surface_curve_chain(self.id, curves, operand)?;
        Ok(SurfaceCurveChainFaceSplit {
            model: Model::from_arena(model),
            source: self.model.clone(),
            data,
        })
    }
    /// Partition using the pcurves of the selected operand. Complete boundary
    /// overlaps retain a coverage proof. Spherical latitude coverage
    /// includes whole-turn translations across the face seam and checks
    /// the spatial image on this face. Interior traces may split singly or
    /// form an open chain, a closed loop or a boundary-component bridge.
    /// A junction on the face boundary separates adjacent cuts even
    /// when the traces together form a closed polygon. A detached simple
    /// interior loop creates a hole and an enclosed face.
    ///
    /// For uncrossed pieces meeting at interior endpoints, the planner
    /// starts with the first eligible trace in canonical order. It seeks
    /// a shortest continuation by piece count, breaking ties by contact
    /// order. Each cut exposes its junctions for later cuts. If several
    /// descendants share both anchors, the first interior junction of a
    /// chain must select a unique face. The resulting wires still undergo
    /// validation. A dangling arm or unresolved attachment fails the edit.
    /// Refused reservations for the contact graph, split parameters or
    /// descendant list propagate as numeric exhaustion.
    ///
    /// Unresolved incidence, unsupported geometry and ambiguous attachment
    /// propagate through the edit error. Isolated contacts and incomplete
    /// reports do not certify boundary coverage. Refusal of either overlap
    /// buffer stops the edit with a numeric exhaustion error.
    ///
    /// Incomplete planar intersections retain their uncertainty reason.
    /// A resource failure during endpoint selection aborts the partition,
    /// even when the other end rules out that particular descendant.
    ///
    /// A bridge cycle joins the outer wire and one or more holes, meeting
    /// each crossed wire twice at distinct vertices. Untouched holes keep
    /// their exact curves, including Bézier trims. Each must belong to one
    /// validated descendant. Refusal of bridge incidence tables, directed
    /// paths, wire compaction or per-trace snapshots returns a geometry
    /// error. Each chain, loop or bridge cycle shares one edit record
    /// among its members. If that allocation fails, the partition returns
    /// numeric exhaustion even if an earlier cut succeeded. Retry on the
    /// unchanged source revision.
    pub fn split_by_surface_curves(
        self,
        curves: &[SurfaceIntersectionCurve],
        operand: SurfaceIntersectionOperand,
    ) -> Result<FacePartition, TopologyEditError> {
        let (model, data) = self
            .model
            .inner
            .split_face_by_surface_curves(self.id, curves, operand)?;
        FacePartition::from_parts(self.model, model, data).map_err(Into::into)
    }
}

#[cfg(test)]
mod tests {
    //! Provenance of grouped trace edits as seen through model-bound references.

    use super::*;

    /// Partition a cap by a two-piece crosscut, an enclosed triangle and an
    /// already covered side. Each source piece must select its own edge even
    /// when pieces arrive out of order and a later edit changes the face.
    /// Refusing either shared edit or the public revision table must leave
    /// all pieces retryable, even after the crosscut has been staged.
    #[test]
    fn chain_and_loop_members_identify_their_edges_in_the_edit_revision() {
        let point = |(x, y): (i32, i32)| Point3::new(x.into(), y.into(), Real::one());
        let body = builder::cuboid(Point3::origin(), point((8, 8))).unwrap();
        let cap = body
            .model()
            .faces()
            .find(|face| {
                face.outer().unwrap().edge_uses().all(|usage| {
                    usage.edge().end().point().try_coordinates().unwrap().z == Real::one()
                })
            })
            .unwrap();
        let lines = [
            ((3, 4), (0, 4)), // crosscut
            ((2, 2), (1, 1)), // triangle
            ((8, 0), (0, 0)), // existing boundary
            ((3, 4), (8, 4)), // crosscut
            ((3, 1), (2, 2)), // triangle
            ((1, 1), (3, 1)), // triangle
        ];
        let traces = lines.map(|(a, b)| {
            SurfaceIntersectionCurve::on_plane(
                Curve3::line(point(a), point(b)).unwrap(),
                cap.surface().geometry(),
            )
            .unwrap()
        });
        let run = || cap.split_by_surface_curves(&traces, SurfaceIntersectionOperand::First);
        use crate::reservation::with_refused_reservation;
        let original = cap.model().to_json().unwrap();
        for result in [
            with_refused_reservation::<ArenaSurfaceCurveChainFaceSplit, _>(0, run),
            with_refused_reservation::<ArenaSurfaceCurveLoopFaceSplit, _>(0, run),
            with_refused_reservation::<TraceRevisions, _>(0, run),
        ] {
            assert_eq!(
                result.unwrap_err(),
                TopologyEditError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            );
            assert_eq!(cap.model().to_json().unwrap(), original);
        }
        let partition = run().unwrap();
        assert_eq!(partition.details().source_face(), cap);
        assert_eq!(partition.details().faces().len(), 3);
        let mut seen = [false; 6];
        let mut chain = [None; 2];
        let mut ring = [None; 3];
        let mut loop_record = None;
        let mut chain_record = None;
        for trace in partition.details().traces() {
            let index = trace.source_index();
            assert!(!std::mem::replace(&mut seen[index], true));
            if index == 2 {
                let boundary = trace.boundary().unwrap();
                assert!(boundary.source_model().same_revision(cap.model()));
                assert_eq!(trace.splits().len(), 0);
                assert_eq!(boundary.overlaps().len(), 1);
                assert!(
                    boundary
                        .overlaps()
                        .all(|overlap| overlap.edge_use().wire().face() == cap)
                );
                continue;
            }
            assert!(trace.boundary().is_none());
            assert_eq!(trace.splits().len(), 1);
            let step = trace.splits().next().unwrap();
            let ((position, edge), slots) = if index == 0 || index == 3 {
                assert!(step.source_model().same_revision(cap.model()));
                assert!(!step.model().same_revision(partition.model()));
                assert!(step.loop_member().is_none());
                let ArenaSurfaceCurveFaceSplit::ChainMember(member) = step.data else {
                    unreachable!()
                };
                assert!(triomphe::Arc::ptr_eq(
                    *chain_record.get_or_insert(&member.chain),
                    &member.chain
                ));
                (step.chain_member().unwrap(), &mut chain[..])
            } else {
                assert!(step.model().same_revision(partition.model()));
                assert!(step.chain_member().is_none());
                let ArenaSurfaceCurveFaceSplit::LoopMember(member) = step.data else {
                    unreachable!()
                };
                assert!(triomphe::Arc::ptr_eq(
                    *loop_record.get_or_insert(&member.face),
                    &member.face
                ));
                (step.loop_member().unwrap(), &mut ring[..])
            };
            assert!(slots[position].replace(edge).is_none());
            assert!(edge.model().same_revision(step.model()));
            let (a, b) = lines[index];
            let ends = [
                edge.start().point().try_coordinates().unwrap(),
                edge.end().point().try_coordinates().unwrap(),
            ];
            assert!(ends.contains(&&point(a)) && ends.contains(&&point(b)));
            let uses: Vec<_> = edge.uses().collect();
            assert_eq!(uses.len(), 2);
            assert_ne!(uses[0].direction(), uses[1].direction());
            let incident = [uses[0].wire().face(), uses[1].wire().face()];
            assert!(
                incident.contains(&step.first_face()) && incident.contains(&step.second_face())
            );
        }
        assert!(seen.into_iter().all(|found| found));
        let [a, b] = chain.map(Option::unwrap);
        assert_eq!(a.end(), b.start());
        let [a, b, c] = ring.map(Option::unwrap);
        assert_eq!(
            [a.end(), b.end(), c.end()],
            [b.start(), c.start(), a.start()]
        );
    }

    /// A pair of overlapping boxes partitions three faces of each solid.
    /// A refused public revision table must abort both graph partitioning
    /// and face selection. The same graph remains usable for a full retry.
    #[test]
    fn partition_publication_retry() {
        use crate::reservation::with_refused_reservation;
        let point = |n: i32| Point3::new(n.into(), n.into(), n.into());
        let a = builder::cuboid(point(0), point(4)).unwrap();
        let b = builder::cuboid(point(2), point(6)).unwrap();
        let before = a.model().to_json().unwrap();
        let graph =
            boolean::intersection_graph(a.bodies().next().unwrap(), b.bodies().next().unwrap())
                .unwrap();
        let first = || graph.partition_first_faces();
        let run = || graph.select_first_faces(boolean::BooleanOperation::Intersection);
        let check = |error| {
            assert!(
                matches!(
                    error,
                    boolean::BooleanError::Geometry(GeometryError::Numeric(
                        hyperreal::Problem::Exhausted
                    ))
                ),
                "{error:?}"
            )
        };
        check(with_refused_reservation::<FacePartition, _>(0, first).unwrap_err());
        check(with_refused_reservation::<(Model, Model), _>(1, first).unwrap_err());
        check(with_refused_reservation::<FacePartition, _>(0, run).unwrap_err());
        let selection = run().unwrap();
        assert_eq!(a.model().to_json().unwrap(), before);
        let result = first().unwrap();
        assert!(result.source_model().same_revision(a.model()));
        assert_eq!(result.partitions().len(), 3);
        assert_eq!(
            result.model().solids().next().unwrap().volume().unwrap(),
            Real::from(64)
        );
        assert_eq!(
            result.model().to_json().unwrap(),
            selection.partitioned().model().to_json().unwrap()
        );
        for part in result.partitions() {
            assert!(part.model().same_revision(result.model()));
            assert!(part.source_model().same_revision(a.model()));
            assert!(part.traces().len() > 0);
            for trace in part.traces() {
                assert_eq!(trace.splits().len() == 0, trace.boundary().is_some());
            }
        }
    }
}
