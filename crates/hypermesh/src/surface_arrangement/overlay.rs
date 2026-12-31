//! Positive-area intersections of coplanar convex source faces. The clipping
//! cycle transports the exact boundary and the construction names of its
//! corners to the shared arrangement point arena.

use super::{
    ArrangementIncidence, ArrangementPointArena, ArrangementPointIdentity,
    intersect_arrangement_lines,
};
use crate::context::DecisionContext;
use crate::error::{HypermeshError, HypermeshResult, reserve_more, reserved};
use crate::geometry::{Classification, Plane};
use crate::intersection::pairwise_support_identity;
use crate::polygon::{
    ConstructionEdgeIdentity, ConstructionPlaneIdentity, ConstructionVertexIdentity, ConvexPolygon,
    KnownEdgeIdentityCycle,
};
use crate::predicate::classify_homogeneous_plane_form_decision;
use hyperlattice::Point3;

/// One corner of a positive-area coplanar intersection.
pub(super) struct OverlayVertex {
    /// Cartesian intersection of the current incident supports.
    point: Point3,
    /// Construction name from those two supports.
    identity: ArrangementPointIdentity,
    /// Source or split line traversed from this corner to its successor.
    pub(super) outgoing: ConstructionEdgeIdentity,
}

/// Additional construction names indexed by outgoing plane in ascending edge
/// order. Ordinary crossings need no extra storage.
#[derive(Default)]
struct RetainedClipCorners(
    /// Outgoing plane index and an alternative proof naming its starting corner.
    Vec<(usize, ArrangementPointIdentity)>,
);

impl RetainedClipCorners {
    /// All names transported from earlier cuts for this outgoing edge.
    fn for_edge(&self, edge: usize) -> impl Iterator<Item = &ArrangementPointIdentity> + Clone {
        let start = self.0.partition_point(|(i, _)| *i < edge);
        self.0[start..]
            .iter()
            .take_while(move |(i, _)| *i == edge)
            .map(|(_, id)| id)
    }

    /// Add a witness to an existing cycle while preserving edge order for later cuts.
    fn insert(&mut self, edge: usize, identity: ArrangementPointIdentity) -> HypermeshResult<()> {
        if self.for_edge(edge).any(|existing| existing == &identity) {
            return Ok(());
        }
        let end = self.0.partition_point(|(i, _)| *i <= edge);
        reserve_more(&mut self.0, 1, "coplanar overlay retained corners")?;
        self.0.insert(end, (edge, identity));
        Ok(())
    }

    /// Append a prior name while emitting the next plane of the new cycle.
    fn push(&mut self, edge: usize, identity: ArrangementPointIdentity) -> HypermeshResult<()> {
        reserve_more(&mut self.0, 1, "coplanar overlay retained corners")?;
        self.0.push((edge, identity));
        Ok(())
    }
}

/// Overlay cycle with both the current incident lines and the earlier
/// constructions of corners that acquired a new incident line during a cut.
pub(super) struct CoplanarOverlay {
    /// One vertex per retained positive-length boundary interval.
    pub(super) vertices: Vec<OverlayVertex>,
    /// Aliases keyed by the outgoing edge in the final plane cycle.
    corners: RetainedClipCorners,
}

impl CoplanarOverlay {
    /// Intern one vertex, bind every transported construction name to its
    /// arena index, and retain the corresponding source-edge memberships.
    pub(super) fn insert_vertex(
        &self,
        decisions: &DecisionContext,
        arena: &mut ArrangementPointArena,
        index: usize,
    ) -> HypermeshResult<u32> {
        let vertex = &self.vertices[index];
        let next = (index + 1) % self.vertices.len();
        let prior = self.corners.for_edge(next);
        let anchor = prior
            .clone()
            .find(|id| arena.retained_point(id).is_some())
            .unwrap_or(&vertex.identity);
        let point = arena.insert(decisions, anchor.clone(), vertex.point.clone())?;
        for id in std::iter::once(&vertex.identity).chain(prior) {
            if id != anchor {
                arena.bind_corner_identity(id, point)?;
            }
            arena.retain_overlay_source_edge_memberships(id, point)?;
        }
        Ok(point)
    }
}

/// Convex clip cycle with a construction identity for each edge plane.
struct IdentifiedPolygon {
    /// Plane-bounded geometry in the same cyclic order as the edge identities.
    polygon: ConvexPolygon,
    /// Each plane supports the segment ending at its projective vertex.
    plane_edges: Vec<ConstructionEdgeIdentity>,
    /// Prior names for surviving corners, including isolated one-sided contacts.
    retained_starts: RetainedClipCorners,
    /// Distinct construction names for a boundary line on which a later clip
    /// found a positive-length segment. The relation survives further trimming.
    coincident: Vec<(ConstructionEdgeIdentity, ConstructionEdgeIdentity)>,
}

impl IdentifiedPolygon {
    /// Align the source edge identities with the projective boundary cycle.
    fn from_source(polygon: &ConvexPolygon) -> HypermeshResult<Self> {
        let outgoing =
            polygon
                .known_edge_identities()
                .ok_or(HypermeshError::SurfaceArrangementFailed {
                    reason: "coplanar overlap face has no edge identities",
                })?;
        let edge_planes = polygon.edge_planes();
        if edge_planes.len() != outgoing.len()
            || edge_planes.len() != polygon.vertex_count()
            || edge_planes.len() < 3
        {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "coplanar overlap edge planes and identities are not aligned",
            });
        }
        let mut plane_edges = reserved(outgoing.len(), "coplanar overlay edge identities")?;
        for plane in 0..outgoing.len() {
            // ConvexPolygon stores source edge i and its half-space plane at
            // the same index. Its projective vertex i is the intersection of
            // planes i and i + 1, so retaining that direct alignment is what
            // lets a clipped vertex recover the correct construction recipe.
            plane_edges.push(outgoing.get(plane).ok_or(
                HypermeshError::SurfaceArrangementFailed {
                    reason: "coplanar overlap edge identity is absent",
                },
            )?);
        }
        let mut polygon = polygon.clone();
        // Keep the affine cycle as incidence evidence until the first trim.
        // replace_edge_planes invalidates it when the cycle changes.
        polygon.known_identities = None;
        Ok(Self {
            polygon,
            plane_edges,
            retained_starts: RetainedClipCorners::default(),
            coincident: Vec::new(),
        })
    }

    /// Record a second name for an interval, or a unique crossing with a
    /// transverse incident edge at an isolated contact. Two coincident lines
    /// cannot identify a point. A neighboring off-plane vertex proves transversality.
    fn retain_one_sided_contacts(
        &mut self,
        sides: &[Classification],
        cut: &ConstructionEdgeIdentity,
        support: ConstructionPlaneIdentity,
    ) -> HypermeshResult<()> {
        let count = sides.len();
        for (vertex, &side) in sides.iter().enumerate() {
            if side != Classification::On {
                continue;
            }
            let next = (vertex + 1) % count;
            let previous = (vertex + count - 1) % count;
            if sides[next] == Classification::On {
                let edge = &self.plane_edges[next];
                if edge != cut {
                    reserve_more(&mut self.coincident, 1, "coplanar overlay coincident lines")?;
                    self.coincident.push((edge.clone(), cut.clone()));
                }
            } else if sides[previous] != Classification::On {
                let id = intersect_arrangement_lines(&self.plane_edges[next], cut, support)?;
                self.retained_starts.insert(next, id)?;
            }
        }
        Ok(())
    }

    /// Materialize construction names supplied by a coincident boundary
    /// support at this corner. Incoming and outgoing lines meet transversely.
    fn retain_coincident_corner(
        &self,
        incoming: usize,
        outgoing: usize,
        support: ConstructionPlaneIdentity,
        starts: &mut RetainedClipCorners,
        target: usize,
    ) -> HypermeshResult<()> {
        let first = &self.plane_edges[incoming];
        let second = &self.plane_edges[outgoing];
        let aliases = |index: usize| {
            let edge = &self.plane_edges[index];
            self.coincident
                .iter()
                .filter_map(move |(primary, alias)| (primary == edge).then_some(alias))
        };
        for alias in aliases(incoming) {
            starts.insert(target, intersect_arrangement_lines(alias, second, support)?)?;
            for other in aliases(outgoing) {
                starts.insert(target, intersect_arrangement_lines(alias, other, support)?)?;
            }
        }
        for alias in aliases(outgoing) {
            starts.insert(target, intersect_arrangement_lines(first, alias, support)?)?;
        }
        Ok(())
    }

    /// Trim to the negative half-space while retaining the identities of
    /// old corners that acquire a different incident support.
    /// If the homogeneous sign is undecided, a retained affine corner
    /// can supply incidence under the same policy. Its nonzero affine
    /// sign cannot resolve the sign of the homogeneous representative.
    fn clip_negative(
        mut self,
        decisions: &DecisionContext,
        plane: &Plane,
        plane_edge: ConstructionEdgeIdentity,
        support: ConstructionPlaneIdentity,
    ) -> HypermeshResult<Option<Self>> {
        let count = self.polygon.vertex_count();
        let mut classifications = reserved(count, "coplanar overlay classifications")?;
        let mut has_negative = false;
        let mut has_positive = false;
        for vertex in 0..count {
            let classification = match classify_homogeneous_plane_form_decision(
                decisions,
                &self.polygon.vertex(vertex),
                plane,
            ) {
                Err(error @ HypermeshError::PredicateUndecided { .. }) => {
                    // Planes i and i+1 meet at source corner i+1. Incidence
                    // is invariant under homogeneous rescaling, including
                    // negative weights. Do not substitute an affine side.
                    let Some(point) = self
                        .polygon
                        .known_vertices
                        .as_ref()
                        .and_then(|cycle| cycle.get((vertex + 1) % count))
                    else {
                        return Err(error);
                    };
                    if crate::predicate::classify_point_decision(decisions, point, plane)?
                        != Classification::On
                    {
                        return Err(error);
                    }
                    crate::trace_dispatch!("coplanar-overlay", "retained-incidence");
                    Classification::On
                }
                result => result?,
            };
            has_negative |= classification == Classification::Negative;
            has_positive |= classification == Classification::Positive;
            classifications.push(classification);
        }
        if !has_positive {
            self.retain_one_sided_contacts(&classifications, &plane_edge, support)?;
            return Ok(Some(self));
        }
        if !has_negative {
            return Ok(None);
        }

        let [negative_count, _] = crate::clip::split_edge_counts(&classifications);
        let mut edges = reserved(negative_count, "coplanar overlay edge planes")?;
        let mut identities = reserved(negative_count, "coplanar overlay edge identities")?;
        let polygon_edges = self.polygon.edge_planes();
        let mut starts = RetainedClipCorners::default();
        for index in 0..count {
            let next = (index + 1) % count;
            let start = classifications[index];
            let (piece, _) = crate::clip::split_segment(start, classifications[next]);
            if !piece.keeps_source() && !piece.adds_cut() {
                continue;
            }

            if start.is_non_positive() {
                for id in self.retained_starts.for_edge(next) {
                    starts.push(edges.len(), id.clone())?;
                }
                if start == Classification::On {
                    self.retain_coincident_corner(index, next, support, &mut starts, edges.len())?;
                    let id = intersect_arrangement_lines(
                        &self.plane_edges[index],
                        &self.plane_edges[next],
                        support,
                    )?;
                    if !self.retained_starts.for_edge(next).any(|old| old == &id) {
                        starts.push(edges.len(), id)?;
                    }
                }
            }
            if piece.keeps_source() {
                edges.push(polygon_edges[next].clone());
                identities.push(self.plane_edges[next].clone());
            }
            if piece.adds_cut() {
                edges.push(plane.clone());
                identities.push(plane_edge.clone());
            }
        }
        if edges.len() < 3 || edges.len() != identities.len() {
            return Ok(None);
        }
        self.polygon.replace_edge_planes(edges);

        self.plane_edges = identities;
        self.retained_starts = starts;
        Ok(Some(self))
    }
}

/// Two distinct sides of the clipping triangle meet only at their common
/// source vertex. Both sides can touch a retained corner without becoming
/// its outgoing line. Recover the source name from those proved incidences.
fn retain_clipping_source_vertex(
    edges: KnownEdgeIdentityCycle<'_>,
    identity: &ArrangementPointIdentity,
    corners: &mut RetainedClipCorners,
    outgoing: usize,
) -> HypermeshResult<()> {
    let mut previous: Option<(u32, [u32; 2])> = None;
    for edge in edges.iter().chain(edges.get(0)) {
        let ConstructionEdgeIdentity::Source { mesh, endpoints } = edge else {
            previous = None;
            continue;
        };
        let on_edge = std::iter::once(identity)
            .chain(corners.for_edge(outgoing))
            .any(|id| ArrangementIncidence::identity_on_source_edge(id, mesh, endpoints));
        if on_edge
            && let Some((other_mesh, other_endpoints)) = previous
            && mesh == other_mesh
            && let Some(vertex) = endpoints.iter().find(|v| other_endpoints.contains(v))
        {
            let source =
                ArrangementPointIdentity::Construction(ConstructionVertexIdentity::Source {
                    mesh,
                    vertex: *vertex,
                });
            if &source != identity {
                corners.insert(outgoing, source)?;
            }
            break;
        }
        previous = on_edge.then_some((mesh, endpoints));
    }
    Ok(())
}

/// Clip two faces already classified as having positive-area overlap. Each
/// vertex carries its outgoing line and the names needed to propagate contacts
/// to adjacent source faces. Classification contributes to the caller’s receipt.
/// Missing identities, a collapsed output cycle, or an undecided required
/// predicate return an error before the caller schedules any constraints.
pub(super) fn coplanar_overlay(
    decisions: &DecisionContext,
    left_face: usize,
    left: &ConvexPolygon,
    right: &ConvexPolygon,
) -> HypermeshResult<CoplanarOverlay> {
    let right_edges =
        right
            .known_edge_identities()
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "coplanar overlap face has no edge identities",
            })?;
    let right_planes = right.edge_planes();
    if right_planes.len() != right_edges.len() {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "coplanar overlap clip planes and identities are not aligned",
        });
    }
    let support =
        pairwise_support_identity(left_face)?.ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "coplanar overlap face has no support identity",
        })?;
    let mut overlap = IdentifiedPolygon::from_source(left)?;
    for (edge, right_plane) in right_planes.iter().enumerate() {
        overlap = overlap
            .clip_negative(
                decisions,
                right_plane,
                right_edges
                    .get(edge)
                    .ok_or(HypermeshError::SurfaceArrangementFailed {
                        reason: "coplanar overlap clip identity is absent",
                    })?,
                support,
            )?
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "positive-area overlap clipped to an empty region",
            })?;
    }
    // A contained face may never have been trimmed. Emit its corners
    // in the same projective order as a clipped face.
    overlap.polygon.clear_known_vertices();
    let points = overlap.polygon.vertices_decision(decisions)?;
    if points.len() < 3 || points.len() != overlap.plane_edges.len() {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "positive-area overlap has no planar boundary cycle",
        });
    }
    let mut result = reserved(points.len(), "coplanar overlay vertices")?;
    let mut corners = std::mem::take(&mut overlap.retained_starts);
    for (index, point) in points.into_iter().enumerate() {
        let next = (index + 1) % overlap.plane_edges.len();
        overlap.retain_coincident_corner(index, next, support, &mut corners, next)?;
        let identity = intersect_arrangement_lines(
            &overlap.plane_edges[index],
            &overlap.plane_edges[next],
            support,
        )?;
        if corners.for_edge(next).next().is_some() {
            retain_clipping_source_vertex(right_edges, &identity, &mut corners, next)?;
        }
        result.push(OverlayVertex {
            point,
            identity,
            outgoing: overlap.plane_edges[next].clone(),
        });
    }
    Ok(CoplanarOverlay {
        vertices: result,
        corners,
    })
}

#[cfg(test)]
mod tests;
