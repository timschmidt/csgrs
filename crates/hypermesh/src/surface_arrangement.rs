//! Exact source-face corefinement, radial cells, winding truth, and output.
//!
//! This is the single production Boolean kernel. It consumes canonical
//! `hyperreal::Real` geometry through one operation-wide predicate policy and
//! materializes one or many results from a shared exact arrangement.

mod overlay;
use overlay::coplanar_overlay;

use crate::winding::{RayFacetRelation, ray_triangle_relation_with_origin_plane};

use std::cmp::Ordering;

use hyperlattice::{Point3, Real, Vector3};
use hyperreal::Rational;

use crate::bvh::{ExactBvh, ExactBvhQueryHierarchy};
use crate::context::{DecisionContext, MeshCertainty};
use crate::error::{HypermeshError, HypermeshResult, reserve_exact, reserve_more, reserved};
use crate::geometry::{Classification, Plane, axis_mut, axis_ref, compare_real_decision};
use crate::intersection::{
    PairwiseIntersectionEventIds, PairwiseIntersectionGraph, pairwise_support_identity,
    source_face_pair_key,
};
use crate::output::{
    BooleanMeshBatch, BooleanMeshClosureEvidence, BooleanMeshResult, TriangleSource,
};
use crate::point_interner::{PointCoordinates, PointInterner};
use crate::polygon::{
    ApproxBounds, ConstructionEdgeIdentity, ConstructionPlaneIdentity, ConstructionVertexIdentity,
    ConvexPolygon,
};
use crate::predicate::{classify_point_decision, classify_real, exact_rational_points_contradict};
use crate::storage_hash::{StorageHashMap, reserve_entries};
use crate::surface_reduction::{
    OutputFacet, RetainedPlaneClasses, SourcePlaneClasses, reduce_output_facets,
    retained_plane_classes, share_equal_output_coordinates,
};
use crate::winding::{BooleanExpression, BooleanProgram};

/// Operation-local name for a position shared by faces. One arena point can retain several
/// names, including both source and overlay constructions.
#[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
enum ArrangementPointIdentity {
    /// A source vertex, edge-plane crossing or meeting of three planes.
    Construction(
        /// Recipe retained by a source face or by the intersection graph.
        ConstructionVertexIdentity,
    ),
    /// A planar crossing without a simpler shared source or plane name.
    CoplanarEdges(
        /// Supporting line identities in canonical order.
        [ConstructionEdgeIdentity; 2],
    ),
}

#[derive(Clone, Eq, Ord, PartialEq, PartialOrd)]
/// Projected-face constraint before splitting at its incident arrangement points.
struct RawConstraint {
    /// Source point IDs in canonical endpoint order when scheduled for subdivision.
    endpoints: [u32; 2],
    /// Construction identity of the supporting line.
    line: ConstructionEdgeIdentity,
}

/// Minimum number of projected points beyond a line's endpoints that triggers
/// preparation of reusable Hyperlimit orientation queries for this face.
const RETAINED_LINE_ORIENTATION_QUERY_THRESHOLD: usize = 16;

/// Cached orientation of one authored segment during face subdivision.
struct RetainedProjectedLine<'a> {
    /// Endpoint positions in the projection order used during crossing discovery.
    endpoint_indices: [usize; 2],
    /// Borrows the original endpoint pair through crossing discovery and splitting.
    orientation: hyperlimit::Line2Orientation<&'a hypertri::ExactPoint>,
}

/// Parallel tables for classifying projected sites against the authored lines.
struct RetainedProjectedSchedule<'a> {
    /// One orientation per constraint in canonical order.
    lines: Vec<RetainedProjectedLine<'a>>,
    /// Original site queries followed by the new crossing queries, each run sorted by ID.
    point_queries: Vec<hyperlimit::Line2OrientationQuery<'a>>,
}

/// Keep the least construction identity among constraints with the same endpoint pair.
fn canonicalize_constraint_lines(constraints: &mut Vec<RawConstraint>) {
    constraints.sort_unstable();
    constraints.dedup_by_key(|constraint| constraint.endpoints);
}

/// Insert an undirected endpoint pair in sorted order once. A refused extension retains the existing edges.
fn insert_sorted_edge(edges: &mut Vec<[u32; 2]>, edge: [u32; 2]) -> HypermeshResult<()> {
    let Err(index) = edges.binary_search(&edge) else {
        return Ok(());
    };
    reserve_more(edges, 1, "face split constraint schedule")?;
    edges.insert(index, edge);
    Ok(())
}

/// Input to corefining one source triangle. The inline boundary suffices until pairwise
/// contacts or overlay propagation add work.
#[derive(Default)]
struct FaceWork {
    /// Arrangement point IDs in source vertex order.
    boundary: [u32; 3],
    /// Additional cut and overlay segments with their supporting line identities.
    constraints: Vec<RawConstraint>,
    /// Point IDs to retain as sites, including isolated contacts and propagated edge
    /// points.
    contacts: Vec<u32>,
}

impl FaceWork {
    /// Reserve the next cut or an entire overlay cycle before appending
    /// its constraints. Unchanged faces keep their inline boundary only.
    fn reserve_constraints(&mut self, count: usize) -> HypermeshResult<()> {
        reserve_more(
            &mut self.constraints,
            count,
            "surface arrangement face constraints",
        )
    }

    /// Return whether the face needs more than its source boundary, even if later
    /// processing removes duplicate events.
    fn is_changed(&self) -> bool {
        !self.constraints.is_empty() || !self.contacts.is_empty()
    }
}

/// Operation-local coordinates and construction witnesses shared across split faces.
struct ArrangementPointArena {
    /// Exact coordinates indexed by the compact point IDs.
    points: Vec<Point3>,
    /// Direct lookup by an already registered construction name.
    structural: StorageHashMap<ArrangementPointIdentity, u32>,
    /// First link for each point, or the sentinel when no names were recorded.
    identity_heads: Vec<u32>,
    /// Construction name and previous link of the same point.
    identity_links: Vec<(ArrangementPointIdentity, u32)>,
    /// Whether insertion must also retain all names for reverse lookup by point.
    record_identities: bool,
    /// Mesh, source-edge endpoints and compact ID for points known to lie on that edge.
    source_edge_points: Vec<(u32, [u32; 2], u32)>,
    /// Exact and policy-aware numeric lookup shared by all construction names.
    numeric: PointInterner<()>,
}

/// End of an identity chain, excluded from the set of assignable link indices.
const NO_IDENTITY_LINK: u32 = u32::MAX;

impl ArrangementPointArena {
    /// Reserve coordinate and lookup storage before accepting any points.
    fn with_capacity(capacity: usize) -> HypermeshResult<Self> {
        let points = reserved(capacity, "surface arrangement point arena")?;
        let mut structural = StorageHashMap::default();
        reserve_entries(
            &mut structural,
            capacity,
            "surface arrangement point identity index",
        )?;
        Ok(Self {
            points,
            structural,
            identity_heads: Vec::new(),
            identity_links: Vec::new(),
            record_identities: true,
            source_edge_points: Vec::new(),
            // Exact-rational points have a complete identity/fingerprint
            // schedule and need no interval grid. The interner promotes all
            // retained points to its policy-aware general schedule on the
            // first non-rational coordinate.
            numeric: PointInterner::try_with_capacity(capacity, true, false)?,
        })
    }

    /// Reuse a known name after checking for contradictory rational coordinates,
    /// or intern the point and bind its new name to the compact index.
    fn insert(
        &mut self,
        decisions: &DecisionContext,
        identity: ArrangementPointIdentity,
        point: Point3,
    ) -> HypermeshResult<u32> {
        if let Some(&existing) = self.structural.get(&identity) {
            if exact_rational_points_contradict(&self.points[existing as usize], &point) {
                return Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "one construction identity materialized at contradictory points",
                });
            }
            return Ok(existing);
        }

        reserve_entries(
            &mut self.structural,
            1,
            "surface arrangement point identity index",
        )?;
        let index = self
            .numeric
            .intern_owned(decisions, &mut self.points, point, None)?;
        let compact = u32::try_from(index).map_err(|_| HypermeshError::CapacityOverflow {
            operation: "surface arrangement point arena",
        })?;
        if self.record_identities {
            self.record_identity(&identity, compact)?;
        }
        self.structural.insert(identity, compact);
        Ok(compact)
    }

    /// Bind an additional construction name to a corner retained exactly by
    /// clipping. Its identity and the new incident supports name the same
    /// materialized point by construction.
    fn bind_corner_identity(
        &mut self,
        identity: &ArrangementPointIdentity,
        point: u32,
    ) -> HypermeshResult<()> {
        if let Some(existing) = self.retained_point(identity) {
            if existing != point {
                return Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "retained clip corner identities refer to different arrangement points",
                });
            }
            return Ok(());
        }
        reserve_entries(&mut self.structural, 1, "retained clip corner identity")?;
        if self.record_identities {
            self.record_identity(identity, point)?;
        }
        self.structural.insert(identity.clone(), point);
        Ok(())
    }

    /// Reserve head and link storage before changing either initialized list.
    /// A later alias can retry after refusal without publishing a partial binding.
    fn record_identity(
        &mut self,
        identity: &ArrangementPointIdentity,
        point: u32,
    ) -> HypermeshResult<()> {
        /// Shared diagnostic for the two tables representing one chain insertion.
        const OPERATION: &str = "surface arrangement point identities";
        let link = u32::try_from(self.identity_links.len())
            .ok()
            .filter(|&link| link != NO_IDENTITY_LINK)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: OPERATION,
            })?;
        let slot = point as usize;
        if self.identity_heads.len() <= slot {
            let count = crate::error::add_capacity::<u32>(slot, 1, OPERATION)?;
            let additional = count - self.identity_heads.len();
            reserve_more(&mut self.identity_heads, additional, OPERATION)?;
        }
        reserve_more(&mut self.identity_links, 1, OPERATION)?;
        if self.identity_heads.len() <= slot {
            self.identity_heads.resize(slot + 1, NO_IDENTITY_LINK);
        }
        self.identity_links
            .push((identity.clone(), self.identity_heads[slot]));
        self.identity_heads[slot] = link;
        Ok(())
    }

    /// The construction identities that name `point`.
    fn identities(&self, point: u32) -> impl Iterator<Item = &ArrangementPointIdentity> {
        let mut link = self
            .identity_heads
            .get(point as usize)
            .copied()
            .unwrap_or(NO_IDENTITY_LINK);
        std::iter::from_fn(move || {
            let (identity, next) = self.identity_links.get(link as usize)?;
            link = *next;
            Some(identity)
        })
    }

    /// Return the point already registered under this construction name.
    fn retained_point(&self, identity: &ArrangementPointIdentity) -> Option<u32> {
        self.structural.get(identity).copied()
    }

    /// Schedule an interior contact on each source edge named by this construction.
    /// Authored vertices already occur in their incident triangles.
    fn retain_overlay_source_edge_memberships(
        &mut self,
        identity: &ArrangementPointIdentity,
        point: u32,
    ) -> HypermeshResult<()> {
        let source_edge_count = match identity {
            ArrangementPointIdentity::Construction(
                ConstructionVertexIdentity::SourceEdgePlane { .. },
            ) => 1,
            ArrangementPointIdentity::CoplanarEdges(edges) => edges
                .iter()
                .filter(|edge| matches!(edge, ConstructionEdgeIdentity::Source { .. }))
                .count(),
            ArrangementPointIdentity::Construction(
                ConstructionVertexIdentity::Source { .. }
                | ConstructionVertexIdentity::PlaneTriple { .. },
            ) => 0,
        };
        reserve_more(
            &mut self.source_edge_points,
            source_edge_count,
            "retained source-edge point schedule",
        )?;
        match identity {
            ArrangementPointIdentity::Construction(
                ConstructionVertexIdentity::SourceEdgePlane {
                    mesh, endpoints, ..
                },
            ) => self.source_edge_points.push((*mesh, *endpoints, point)),
            ArrangementPointIdentity::CoplanarEdges(edges) => {
                for edge in edges {
                    if let ConstructionEdgeIdentity::Source { mesh, endpoints } = edge {
                        self.source_edge_points.push((*mesh, *endpoints, point));
                    }
                }
            }
            ArrangementPointIdentity::Construction(
                ConstructionVertexIdentity::Source { .. }
                | ConstructionVertexIdentity::PlaneTriple { .. },
            ) => {}
        }
        Ok(())
    }
}

/// A straight line of a face arrangement named by construction: a source
/// edge, or the intersection of two support planes of distinct plane classes.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
enum ArrangementLine {
    /// The line extending an authored mesh edge.
    SourceEdge {
        /// Operand owning the vertex indices.
        mesh: u32,
        /// Endpoint IDs in canonical order.
        endpoints: [u32; 2],
    },
    /// A noncoplanar cut between source faces.
    Planes(
        /// Distinct plane class representatives in increasing order.
        [u32; 2],
    ),
}

/// Incidences that follow from how arrangement points were built.
///
/// Index source vertices and edges by the support classes of their
/// incident triangles. An edge-plane crossing belongs to that edge and
/// plane. Triple intersections and overlay crossings likewise retain
/// their defining supports. A point on both distinct planes of a known
/// split line belongs to the line.
///
/// These are positive witnesses only. Missing or contradicted classes
/// supply no plane evidence. Predicates still decide ordering along a
/// line. Reusing a relation preserves the operation’s existing certainty,
/// including any approximation consumed while identifying a class.
struct ArrangementIncidence<'a> {
    /// Plane classes for this operation. Missing and contradicted classes cannot supply
    /// incidence evidence.
    planes: &'a SourcePlaneClasses,
    /// Sorted unique source edges and incident plane classes, keyed by mesh and canonical
    /// endpoint IDs.
    edge_classes: Vec<(u32, [u32; 2], u32)>,
    /// Sorted unique source vertices and incident classes, keyed by mesh and vertex ID.
    vertex_classes: Vec<(u32, u32, u32)>,
}

impl<'a> ArrangementIncidence<'a> {
    /// Index incidences of validated source triangles, reserving three entries per face in
    /// each table. Skip missing classes and identities other than source edges and
    /// vertices.
    fn new(polygons: &[ConvexPolygon], planes: &'a SourcePlaneClasses) -> HypermeshResult<Self> {
        /// Both incidence tables have at most three entries per source triangle.
        const OPERATION: &str = "arrangement incidence facts";
        let capacity = polygons
            .len()
            .checked_mul(3)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: OPERATION,
            })?;
        let mut edge_classes = reserved(capacity, OPERATION)?;
        let mut vertex_classes = reserved(capacity, OPERATION)?;
        for (face, polygon) in polygons.iter().enumerate() {
            let Some(class) = u32::try_from(face)
                .ok()
                .and_then(|face| planes.incidence_class(face))
            else {
                continue;
            };
            if let Some(edges) = polygon.known_edge_identities() {
                for edge in edges.iter() {
                    if let ConstructionEdgeIdentity::Source { mesh, endpoints } = edge {
                        edge_classes.push((mesh, endpoints, class));
                    }
                }
            }
            if let Some(vertices) = polygon.known_vertex_identities() {
                for vertex in vertices.iter() {
                    if let ConstructionVertexIdentity::Source { mesh, vertex } = vertex {
                        vertex_classes.push((mesh, vertex, class));
                    }
                }
            }
        }
        edge_classes.sort_unstable();
        edge_classes.dedup();
        vertex_classes.sort_unstable();
        vertex_classes.dedup();
        Ok(Self {
            planes,
            edge_classes,
            vertex_classes,
        })
    }

    /// Resolve an operation-local cutting plane to its noncontradicted class, declining
    /// foreign and missing face references.
    fn plane_class(&self, plane: ConstructionPlaneIdentity) -> Option<u32> {
        self.planes
            .incidence_class(crate::intersection::pairwise_support_face(plane)?)
    }

    /// The line a face constraint lies on, when construction names it.
    fn line(&self, identity: &ConstructionEdgeIdentity) -> Option<ArrangementLine> {
        match identity {
            ConstructionEdgeIdentity::Source { mesh, endpoints } => {
                Some(ArrangementLine::SourceEdge {
                    mesh: *mesh,
                    endpoints: *endpoints,
                })
            }
            ConstructionEdgeIdentity::Split { planes } => {
                let mut classes = [self.plane_class(planes[0])?, self.plane_class(planes[1])?];
                classes.sort_unstable();
                (classes[0] != classes[1]).then_some(ArrangementLine::Planes(classes))
            }
        }
    }

    /// Test recorded membership of the canonical source edge in a plane class. Absence
    /// leaves geometric incidence undecided.
    fn edge_in_class(&self, mesh: u32, endpoints: [u32; 2], class: u32) -> bool {
        self.edge_classes
            .binary_search(&(mesh, endpoints, class))
            .is_ok()
    }

    /// Check whether a point’s source vertex, incident edge or defining planes establish
    /// membership in a particular class.
    fn identity_on_plane(&self, identity: &ArrangementPointIdentity, class: u32) -> bool {
        let edge_on_plane = |edge: &ConstructionEdgeIdentity| match edge {
            ConstructionEdgeIdentity::Source { mesh, endpoints } => {
                self.edge_in_class(*mesh, *endpoints, class)
            }
            ConstructionEdgeIdentity::Split { planes } => planes
                .iter()
                .any(|&plane| self.plane_class(plane) == Some(class)),
        };
        match identity {
            ArrangementPointIdentity::Construction(ConstructionVertexIdentity::Source {
                mesh,
                vertex,
            }) => self
                .vertex_classes
                .binary_search(&(*mesh, *vertex, class))
                .is_ok(),
            ArrangementPointIdentity::Construction(
                ConstructionVertexIdentity::SourceEdgePlane {
                    mesh,
                    endpoints,
                    plane,
                },
            ) => {
                self.plane_class(*plane) == Some(class)
                    || self.edge_in_class(*mesh, *endpoints, class)
            }
            ArrangementPointIdentity::Construction(ConstructionVertexIdentity::PlaneTriple {
                planes,
            }) => planes
                .iter()
                .any(|&plane| self.plane_class(plane) == Some(class)),
            ArrangementPointIdentity::CoplanarEdges(edges) => edges.iter().any(edge_on_plane),
        }
    }

    /// Recognize endpoints, source-edge crossings and coplanar edge intersections on the
    /// named edge. A triple of planes alone supplies no source edge.
    fn identity_on_source_edge(
        identity: &ArrangementPointIdentity,
        mesh: u32,
        endpoints: [u32; 2],
    ) -> bool {
        match identity {
            ArrangementPointIdentity::Construction(ConstructionVertexIdentity::Source {
                mesh: point_mesh,
                vertex,
            }) => *point_mesh == mesh && endpoints.contains(vertex),
            ArrangementPointIdentity::Construction(
                ConstructionVertexIdentity::SourceEdgePlane {
                    mesh: point_mesh,
                    endpoints: point_endpoints,
                    ..
                },
            ) => *point_mesh == mesh && *point_endpoints == endpoints,
            ArrangementPointIdentity::Construction(ConstructionVertexIdentity::PlaneTriple {
                ..
            }) => false,
            ArrangementPointIdentity::CoplanarEdges(edges) => {
                edges.contains(&ConstructionEdgeIdentity::Source { mesh, endpoints })
            }
        }
    }

    /// Whether construction places `point` on `line`. Every point of the
    /// face being split was decided on its support, of class `face_class`.
    fn point_on_line(
        &self,
        arena: &ArrangementPointArena,
        point: u32,
        line: ArrangementLine,
        face_class: Option<u32>,
    ) -> bool {
        match line {
            ArrangementLine::SourceEdge { mesh, endpoints } => arena
                .identities(point)
                .any(|identity| Self::identity_on_source_edge(identity, mesh, endpoints)),
            ArrangementLine::Planes(classes) => classes.iter().all(|&class| {
                face_class == Some(class)
                    || arena
                        .identities(point)
                        .any(|identity| self.identity_on_plane(identity, class))
            }),
        }
    }
}

/// Shared point table and oriented triangle rows after splitting the source faces. Test
/// builds also keep constraint and contact rows for verification.
#[derive(Debug)]
struct SurfaceCorefinement {
    /// Source and generated affine positions in arena order.
    points: Vec<Point3>,
    /// Prefix sums delimiting each source face’s triangles with a final terminal offset.
    face_offsets: Box<[u32]>,
    /// Subdivision triangles in source-face order, indexed into the shared point table.
    triangles: Vec<[u32; 3]>,
    /// Optional marks on source points for prioritizing vertices from a previous Boolean
    /// when operand order would otherwise rank fresh points first.
    older_points: Option<Box<[bool]>>,
    /// Test-only prefix sums delimiting split constraints by source face.
    #[cfg(test)]
    constraint_offsets: Box<[u32]>,
    /// Test-only edges used to check constraint recovery after triangulation.
    #[cfg(test)]
    constraints: Vec<[u32; 2]>,
    /// Test-only prefix sums delimiting contact points by source face.
    #[cfg(test)]
    contact_offsets: Box<[u32]>,
    /// Test-only point IDs retained to verify contact insertion.
    #[cfg(test)]
    contacts: Vec<u32>,
}

impl SurfaceCorefinement {
    /// Borrow the triangles of an existing source face. Requires a valid face ordinal and
    /// internally consistent offsets.
    fn face_triangles(&self, face: usize) -> &[[u32; 3]] {
        let start = self.face_offsets[face] as usize;
        let end = self.face_offsets[face + 1] as usize;
        &self.triangles[start..end]
    }

    /// Borrow the recovered constraint row for a valid source face during testing.
    #[cfg(test)]
    fn face_constraints(&self, face: usize) -> &[[u32; 2]] {
        let start = self.constraint_offsets[face] as usize;
        let end = self.constraint_offsets[face + 1] as usize;
        &self.constraints[start..end]
    }

    /// Borrow the contact row for a valid source face during testing.
    #[cfg(test)]
    fn face_contacts(&self, face: usize) -> &[u32] {
        let start = self.contact_offsets[face] as usize;
        let end = self.contact_offsets[face + 1] as usize;
        &self.contacts[start..end]
    }
}

/// Side toward the normal of the facet in its stored vertex order.
const FRONT: usize = 0;
/// Side opposite the normal of the facet in its stored vertex order.
const BACK: usize = 1;

/// One oriented source sheet contributing to a geometric facet.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct FacetContribution {
    /// Index of the source polygon in the arrangement input.
    face: u32,
    /// Sign of the source triangle orientation against the canonical vertex triple.
    orientation: i8,
}

/// One geometric triangle shared by its contributing sheets.
#[derive(Clone, Copy, Debug)]
struct SurfaceFacet {
    /// Sorted arrangement-point IDs defining the reference orientation.
    vertices: [u32; 3],
    /// Outer front and back cells after accounting for coincident sheets.
    cells: [u32; 2],
}

/// Incidences and absolute winding vectors used to classify every requested Boolean root.
#[derive(Debug)]
struct SurfaceCellComplex {
    /// Unique geometric triangles in corefinement encounter order.
    facets: Vec<SurfaceFacet>,
    /// Half-open row boundaries in the flat contribution table, with a final end offset.
    contribution_offsets: Box<[u32]>,
    /// Source sheets grouped by facet, ordered by source face and orientation.
    contributions: Vec<FacetContribution>,
    /// Signed winding jump per facet and operand, retained for test inspection.
    #[cfg(test)]
    transitions: Box<[i32]>,
    /// Absolute winding per cell, with one contiguous row per cell in operand order.
    cell_windings: Box<[i32]>,
    /// Number of winding components in each cell row.
    operand_count: usize,
    /// Number of indexed cells classified by winding propagation.
    cell_count: u32,
    /// Number of connected cell components that required a separate winding seed.
    #[cfg(test)]
    component_count: u32,
    /// Number of undirected edge groups in the sheet rotation system.
    #[cfg(test)]
    radial_edge_count: u32,
    /// Largest number of sheet uses grouped on one undirected edge.
    #[cfg(test)]
    max_radial_degree: u32,
}

/// Use the public Boolean instruction directly for evaluation on each cell.
type CellTruthNode = BooleanExpression;

/// Truth changes across all facets, with one oriented row per requested root.
#[derive(Debug, Eq, PartialEq)]
struct ExpressionClassifications {
    /// Number of requested roots, preserving repeats and input order.
    expression_count: usize,
    /// Number of columns in each boundary selection row.
    facet_count: usize,
    /// Root-major signs indicate keep (+1), reverse (−1), or omit (0).
    classifications: Vec<i8>,
    /// Truth of each root at the all-zero winding of the unbounded exterior.
    exterior_inside: Vec<bool>,
}

impl ExpressionClassifications {
    /// Read one root/facet pair using valid fixture indices.
    #[cfg(test)]
    fn classification(&self, expression: usize, facet: usize) -> i8 {
        self.classifications[expression * self.facet_count + facet]
    }
}

impl SurfaceCellComplex {
    /// Borrow a valid fixture facet’s source sheets by its two adjacent offsets.
    #[cfg(test)]
    fn facet_contributions(&self, facet: usize) -> &[FacetContribution] {
        let start = self.contribution_offsets[facet] as usize;
        let end = self.contribution_offsets[facet + 1] as usize;
        &self.contributions[start..end]
    }

    /// Resolve a contribution row with checked offsets before consuming its source evidence.
    fn checked_facet_contributions(&self, facet: usize) -> HypermeshResult<&[FacetContribution]> {
        checked_contribution_row(&self.contribution_offsets, &self.contributions, facet)
    }

    /// Return the winding jump of a valid fixture facet in operand order.
    #[cfg(test)]
    fn facet_transition(&self, facet: usize) -> &[i32] {
        let start = facet * self.operand_count;
        &self.transitions[start..start + self.operand_count]
    }

    /// Borrow the absolute winding row of a cell indexed by this complex.
    fn cell_winding(&self, cell: u32) -> &[i32] {
        let start = cell as usize * self.operand_count;
        &self.cell_windings[start..start + self.operand_count]
    }

    /// Compare the front and back winding truth to orient or omit this facet.
    fn facet_classification(&self, facet: usize, operation: crate::winding::BooleanOp) -> i8 {
        let cells = self.facets[facet].cells;
        crate::winding::classify_polygon_output(
            self.cell_winding(cells[FRONT]),
            self.cell_winding(cells[BACK]),
            operation,
        )
    }

    /// Evaluate each instruction once per cell, then read each root on both sides of each facet.
    /// Evaluate the exterior at zero winding. Program, matrix size and reservation failures
    /// propagate before a selection is returned.
    fn classify_expressions(
        &self,
        nodes: &[CellTruthNode],
        roots: &[u32],
    ) -> HypermeshResult<ExpressionClassifications> {
        BooleanProgram::Expressions { nodes, roots }.validate(self.operand_count)?;
        let truth_len = (self.cell_count as usize).checked_mul(roots.len()).ok_or(
            HypermeshError::CapacityOverflow {
                operation: "surface cell expression truth table",
            },
        )?;
        let mut root_truth = reserved(truth_len, "surface cell expression truth table")?;
        root_truth.resize(truth_len, 0_u8);
        let mut node_truth = reserved(nodes.len(), "surface cell expression node state")?;
        node_truth.resize(nodes.len(), 0_u8);
        for cell in 0..self.cell_count {
            let winding = self.cell_winding(cell);
            evaluate_cell_truth_nodes(nodes, winding, &mut node_truth);
            let start = cell as usize * roots.len();
            for (expression, root) in roots.iter().copied().enumerate() {
                root_truth[start + expression] = node_truth[root as usize];
            }
        }

        let classification_len =
            roots
                .len()
                .checked_mul(self.facets.len())
                .ok_or(HypermeshError::CapacityOverflow {
                    operation: "surface facet expression classifications",
                })?;
        let mut classifications = reserved(
            classification_len,
            "surface facet expression classifications",
        )?;
        for expression in 0..roots.len() {
            for facet in &self.facets {
                let front = root_truth[facet.cells[FRONT] as usize * roots.len() + expression] != 0;
                let back = root_truth[facet.cells[BACK] as usize * roots.len() + expression] != 0;
                classifications.push(match (front, back) {
                    (false, true) => 1,
                    (true, false) => -1,
                    _ => 0,
                });
            }
        }
        let mut zero_winding = reserved(self.operand_count, "surface exterior winding state")?;
        zero_winding.resize(self.operand_count, 0_i32);
        evaluate_cell_truth_nodes(nodes, &zero_winding, &mut node_truth);
        let mut exterior_inside = reserved(roots.len(), "surface output exterior classifications")?;
        exterior_inside.extend(roots.iter().map(|root| node_truth[*root as usize] != 0));
        Ok(ExpressionClassifications {
            expression_count: roots.len(),
            facet_count: self.facets.len(),
            classifications,
            exterior_inside,
        })
    }
}

/// Evaluate validated instructions in dependency order into a reusable byte per node.
/// Operand membership means nonzero winding. Built-in operations consume the whole winding row.
fn evaluate_cell_truth_nodes(nodes: &[CellTruthNode], winding: &[i32], truth: &mut [u8]) {
    for (node, instruction) in nodes.iter().enumerate() {
        truth[node] = match *instruction {
            CellTruthNode::False => 0,
            CellTruthNode::True => 1,
            CellTruthNode::Operand(operand) => u8::from(winding[operand as usize] != 0),
            CellTruthNode::Not(input) => 1 - truth[input as usize],
            CellTruthNode::And([left, right]) => truth[left as usize] & truth[right as usize],
            CellTruthNode::Or([left, right]) => truth[left as usize] | truth[right as usize],
            CellTruthNode::Xor([left, right]) => truth[left as usize] ^ truth[right as usize],
            CellTruthNode::Operation(operation) => u8::from(operation.contains(winding)),
        };
    }
}

/// Distinct corefined triangle shared by one or more authored sheets.
#[derive(Clone, Copy)]
struct PendingFacet {
    /// Canonical arrangement point triple against which sheet orientation is measured.
    vertices: [u32; 3],
}

/// Source sheet awaiting grouping into the contiguous rows for its geometric facet.
#[derive(Clone, Copy)]
struct PendingContribution {
    /// Index of the canonical triangle in the pending facet table.
    facet: u32,
    /// Authored face and its orientation relative to the canonical triangle.
    contribution: FacetContribution,
}

/// Incidence of one triangle sheet on an undirected arrangement edge.
#[derive(Clone, Copy)]
struct EdgeUse {
    /// Endpoint IDs in ascending order, shared by every use in this ring.
    edge: [u32; 2],
    /// Geometric triangle supplying the oriented side lookup.
    facet: u32,
    /// Contribution index distinguishing coincident authored sheets.
    sheet: u32,
    /// Third point of the triangle, selecting a radial ray about the edge.
    opposite: u32,
}

/// One sheet crossing in the cyclic order around an arrangement edge.
#[derive(Clone, Copy)]
struct RadialUse {
    /// Geometric triangle used to recover the side before or after the crossing.
    facet: u32,
    /// Contribution row defining the source face and orientation.
    sheet: u32,
    /// Arrangement point selecting the ray through the triangle interior.
    opposite: u32,
    /// Angular half relative to the reference ray, used before comparing within a half.
    half: u8,
    /// Whether the preceding sorted entry lies on this same ray.
    coincident_with_previous: bool,
    /// Whether crossing in ring order enters the oriented source sheet's back side.
    positive_crossing: bool,
    /// Component, face and sheet tie-breakers, complemented for a negative crossing.
    layer: [u32; 3],
}

/// Zero-angle sector between two adjacent sheets on one geometric ray.
#[derive(Clone, Copy)]
struct SheetLayerBoundary {
    /// Sorted source component IDs bounding this sector.
    components: [u32; 2],
    /// Authored faces in the corresponding component order.
    faces: [u32; 2],
    /// Side node that can join a continuation of this sector.
    node: u32,
    /// Local geometric ray ordinal, shared by all crossings in its stack.
    ray_group: u32,
    /// Sorted index of the crossing immediately before the sector.
    radial_index: u32,
}

/// Connected components of sheet sides or source faces during cell assembly.
struct CellDisjointSets {
    /// A root points to itself. Every other parent precedes its child.
    parents: Vec<u32>,
}

impl CellDisjointSets {
    /// Start with one component per node. Both the row count and final cell count
    /// must fit in a `u32`. Preserve the allocation cause if storage is refused.
    fn new(node_count: usize) -> HypermeshResult<Self> {
        let count = compact_len(node_count, "surface cell side nodes")?;
        let mut parents = reserved(node_count, "surface cell side nodes")?;
        parents.extend(0..count);
        Ok(Self { parents })
    }

    /// Find the least node of an existing component and compress the traversed path.
    fn find(&mut self, node: usize) -> usize {
        let mut root = node;
        while self.parents[root] as usize != root {
            root = self.parents[root] as usize;
        }
        let mut cursor = node;
        while self.parents[cursor] as usize != root {
            let next = self.parents[cursor] as usize;
            self.parents[cursor] = root as u32;
            cursor = next;
        }
        root
    }

    /// Join two existing nodes while keeping the least member as root.
    fn union(&mut self, left: usize, right: usize) {
        let left = self.find(left);
        let right = self.find(right);
        if left == right {
            return;
        }
        let (root, child) = if left < right {
            (left, right)
        } else {
            (right, left)
        };
        self.parents[child] = root as u32;
    }

    /// Replace parents with consecutive cell IDs in order of least member.
    /// On visiting a nonroot its parent already holds the final cell ID.
    /// The parent allocation becomes the returned map, including for an empty set.
    fn into_cells(mut self) -> (Vec<u32>, u32) {
        let mut cell_count = 0;
        for node in 0..self.parents.len() {
            let parent = self.parents[node] as usize;
            self.parents[node] = if parent == node {
                let id = cell_count;
                cell_count += 1;
                id
            } else {
                self.parents[parent]
            };
        }
        (self.parents, cell_count)
    }
}

/// Build one shared winding table for Boolean selection. Require complete, ordered
/// triangle rows, a uniform operand width and strictly increasing canonical source pairs.
/// The hierarchy and any plane evidence must describe those same polygons. Join sheet
/// sides around each edge before classifying cells, then retain just the exterior pair on
/// each geometric facet and all contributing sources. Invalid incidence, conflicting
/// windings, size or reservation failures and unresolved decisions propagate before a
/// complex is returned. Predicates share the caller’s certainty receipt.
fn assemble_surface_cells(
    decisions: &DecisionContext,
    polygons: &[ConvexPolygon],
    surface: &SurfaceCorefinement,
    radially_separated_face_pair_keys: &[u64],
    face_planes: Option<&SourcePlaneClasses>,
    source_bvh: &ExactBvhQueryHierarchy,
) -> HypermeshResult<SurfaceCellComplex> {
    if surface.face_offsets.len() != polygons.len().saturating_add(1)
        || surface.face_offsets.first() != Some(&0)
        || surface.face_offsets.last().copied().map(|end| end as usize)
            != Some(surface.triangles.len())
        || !surface.face_offsets.is_sorted()
    {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface corefinement topology is not aligned with its sources",
        });
    }
    let operand_count = polygons.first().map_or(0, |polygon| polygon.delta_w.len());
    if polygons
        .iter()
        .any(|polygon| polygon.delta_w.len() != operand_count)
    {
        return Err(HypermeshError::WindingDimensionMismatch {
            expected: operand_count,
            actual: polygons
                .iter()
                .find(|polygon| polygon.delta_w.len() != operand_count)
                .map_or(operand_count, |polygon| polygon.delta_w.len()),
        });
    }
    if radially_separated_face_pair_keys.iter().any(|&pair| {
        let first = pair >> u32::BITS;
        let second = pair as u32;
        first >= u64::from(second) || second as usize >= polygons.len()
    }) || radially_separated_face_pair_keys
        .windows(2)
        .any(|pairs| pairs[0] >= pairs[1])
    {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "radially separated source-face pairs are not canonical",
        });
    }

    let (pending, contribution_offsets, contributions, _transitions, sheet_transitions) =
        bundle_surface_facets(polygons, surface, operand_count)?;
    if pending.is_empty() {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface corefinement contains no facets",
        });
    }

    let has_coincident_sheets = contributions.len() != pending.len();
    let side_count =
        contributions
            .len()
            .checked_mul(2)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "surface cell side nodes",
            })?;
    let mut sets = CellDisjointSets::new(side_count)?;
    let face_components = if has_coincident_sheets {
        let mut components = CellDisjointSets::new(polygons.len())?;
        for &pair in radially_separated_face_pair_keys {
            components.union((pair >> u32::BITS) as usize, pair as u32 as usize);
        }
        components.into_cells().0
    } else {
        Vec::new()
    };
    let edge_use_capacity =
        contributions
            .len()
            .checked_mul(3)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "surface radial edge uses",
            })?;
    let mut edge_uses = reserved(edge_use_capacity, "surface radial edge uses")?;
    for (facet, pending_facet) in pending.iter().enumerate() {
        let compact_facet = compact_len(facet, "surface radial facet IDs")?;
        let start = contribution_offsets[facet] as usize;
        let end = contribution_offsets[facet + 1] as usize;
        if start == end || end > contributions.len() {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface facet contribution storage is malformed",
            });
        }
        let [a, b, c] = pending_facet.vertices;
        for sheet in start..end {
            let sheet = compact_len(sheet, "surface radial sheet IDs")?;
            for (start, end, opposite) in [(a, b, c), (b, c, a), (c, a, b)] {
                edge_uses.push(EdgeUse {
                    edge: sorted_edge([start, end]),
                    facet: compact_facet,
                    sheet,
                    opposite,
                });
            }
        }
    }
    edge_uses.sort_unstable_by_key(|edge_use| {
        [
            edge_use.edge[0],
            edge_use.edge[1],
            edge_use.facet,
            edge_use.sheet,
            edge_use.opposite,
        ]
    });

    let mut edges = Vec::new();
    let mut radial = Vec::<RadialUse>::new();
    let mut layer_boundaries = Vec::<SheetLayerBoundary>::new();
    let mut edge_start = 0;
    #[cfg(test)]
    let mut max_radial_degree = 0_u32;
    while edge_start < edge_uses.len() {
        let edge = edge_uses[edge_start].edge;
        let mut edge_end = edge_start + 1;
        while edge_end < edge_uses.len() && edge_uses[edge_end].edge == edge {
            edge_end += 1;
        }
        reserve_more(&mut edges, 1, "surface radial edges")?;
        edges.push(edge);
        #[cfg(test)]
        {
            max_radial_degree =
                max_radial_degree.max(compact_len(edge_end - edge_start, "surface radial degree")?);
        }
        let uses = &edge_uses[edge_start..edge_end];
        // A bundled sheet can end at an edge without bounding any volume:
        // opposite copies of one flat triangle are a closed PWN source. Uses
        // are sorted by facet, so matching endpoints prove one geometric ray.
        // Admit its cyclic zero-angle strata only when the exact aggregate
        // transition cancels in every operand. An open or cross-operand sheet
        // must still fail the ordinary radial-topology checks.
        let transition_start = uses[0].facet as usize * operand_count;
        let cancelled_bundle = uses.len() > 1
            && uses[0].facet == uses[uses.len() - 1].facet
            && _transitions[transition_start..transition_start + operand_count]
                .iter()
                .all(|&delta| delta == 0);
        if let [first, second] = uses {
            assemble_two_sheet_edge(
                decisions,
                &surface.points,
                &pending,
                edge,
                cancelled_bundle,
                first,
                second,
                &contributions,
                radially_separated_face_pair_keys,
                face_planes,
                &mut sets,
            )?;
        } else if !try_assemble_two_face_transverse_ring(
            decisions,
            &surface.points,
            &pending,
            edge,
            uses,
            &contributions,
            face_planes,
            &mut sets,
        )? {
            assemble_radial_ring(
                decisions,
                &surface.points,
                &pending,
                edge,
                cancelled_bundle,
                uses,
                &mut radial,
                &mut layer_boundaries,
                &contributions,
                &face_components,
                radially_separated_face_pair_keys,
                face_planes,
                &mut sets,
            )?;
        }
        edge_start = edge_end;
    }

    let (side_cells, cell_count) = sets.into_cells();
    if side_cells.len() != side_count {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface topology side cells are incomplete",
        });
    }
    let topology_transitions = if has_coincident_sheets {
        &sheet_transitions
    } else {
        &_transitions
    };
    let bounds = surface_bounds(decisions, &surface.points)?;
    let (cell_windings, _component_count) = classify_surface_cells(
        decisions,
        polygons,
        surface,
        face_planes,
        source_bvh,
        &bounds,
        &surface.points,
        &pending,
        &side_cells,
        topology_transitions,
        &contribution_offsets,
        &contributions,
        operand_count,
        cell_count,
        &edges,
    )?;

    let mut facets = reserved(pending.len(), "surface geometric facets")?;
    let mut bundle_side_scratch = Vec::<u64>::new();
    for (bundle, pending_facet) in pending.into_iter().enumerate() {
        let start = contribution_offsets[bundle] as usize;
        let end = contribution_offsets[bundle + 1] as usize;
        let side_start = start
            .checked_mul(2)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "surface geometric facet sheet sides",
            })?;
        let side_end = end.checked_mul(2).ok_or(HypermeshError::CapacityOverflow {
            operation: "surface geometric facet sheet sides",
        })?;
        let bundle_sheets = side_cells.get(side_start..side_end).ok_or(
            HypermeshError::SurfaceArrangementFailed {
                reason: "surface geometric facet has no topology sheet",
            },
        )?;
        let transition_start = bundle * operand_count;
        let cells = geometric_facet_outer_cells(
            bundle_sheets,
            &cell_windings,
            operand_count,
            &_transitions[transition_start..transition_start + operand_count],
            &mut bundle_side_scratch,
        )?;
        facets.push(SurfaceFacet {
            vertices: pending_facet.vertices,
            cells,
        });
    }

    Ok(SurfaceCellComplex {
        facets,
        contribution_offsets,
        contributions,
        #[cfg(test)]
        transitions: _transitions.into_boxed_slice(),
        cell_windings: cell_windings.into_boxed_slice(),
        operand_count,
        cell_count,
        #[cfg(test)]
        component_count: _component_count,
        #[cfg(test)]
        radial_edge_count: compact_len(edges.len(), "surface radial edge count")?,
        #[cfg(test)]
        max_radial_degree,
    })
}

/// Resolve the front and back cells of a facet from its oriented sheet pairs. Bound every
/// referenced row before cancelling interior sides and require the front winding plus the
/// signed aggregate jump to equal the back winding in every operand. For a balanced stack
/// only a zero jump permits using the first front cell on both sides. Report missing rows,
/// branching and arithmetic overflow separately.
fn geometric_facet_outer_cells(
    sheet_side_cells: &[u32],
    cell_windings: &[i32],
    operand_count: usize,
    transition: &[i32],
    scratch: &mut Vec<u64>,
) -> HypermeshResult<[u32; 2]> {
    if sheet_side_cells.is_empty()
        || !sheet_side_cells.len().is_multiple_of(2)
        || transition.len() != operand_count
    {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface geometric facet has incomplete sheet topology",
        });
    }
    // Bound even the internal rows that disappear when sheet sides cancel.
    let last = *sheet_side_cells.iter().max().expect("nonempty sheet sides") as usize;
    let end = last
        .checked_mul(operand_count)
        .and_then(|start| start.checked_add(operand_count))
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "surface geometric facet winding rows",
        })?;
    if end > cell_windings.len() {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface geometric facet references an absent winding cell",
        });
    }
    let Some(cells) = geometric_facet_side_cells(sheet_side_cells, scratch)? else {
        if transition.iter().any(|&delta| delta != 0) {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface geometric facet sheet stack has no outer sides",
            });
        }
        return Ok([sheet_side_cells[FRONT]; 2]);
    };
    // Both endpoints came from the bounded side table.
    let [front, back] = cells.map(|cell| {
        let start = cell as usize * operand_count;
        &cell_windings[start..start + operand_count]
    });
    for component in 0..operand_count {
        if front[component]
            .checked_add(transition[component])
            .ok_or(HypermeshError::WindingOverflow)?
            != back[component]
        {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface geometric facet outer winding transition is inconsistent",
            });
        }
    }
    Ok(cells)
}

/// Return a single sheet’s ordered pair directly. For multiple sheets, sort packed cell
/// and side IDs in reusable scratch and cancel front occurrences against back occurrences
/// of the same cell. Return `None` for complete balance. Otherwise require exactly one
/// excess on each side. This tests net incidence only and does not establish winding
/// consistency or connectivity.
fn geometric_facet_side_cells(
    sheet_side_cells: &[u32],
    scratch: &mut Vec<u64>,
) -> HypermeshResult<Option<[u32; 2]>> {
    if sheet_side_cells.is_empty() || !sheet_side_cells.len().is_multiple_of(2) {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface geometric facet has incomplete sheet topology",
        });
    }
    if let [front, back] = sheet_side_cells {
        return Ok(Some([*front, *back]));
    }
    scratch.clear();
    reserve_more(
        scratch,
        sheet_side_cells.len(),
        "surface geometric facet sheet sides",
    )?;
    scratch.extend(
        sheet_side_cells
            .as_chunks::<2>()
            .0
            .iter()
            .flat_map(|cells| {
                [
                    u64::from(cells[FRONT]) << 1,
                    (u64::from(cells[BACK]) << 1) | 1,
                ]
            }),
    );
    scratch.sort_unstable();
    let mut outer = [None; 2];
    let mut start = 0;
    while start < scratch.len() {
        let cell = (scratch[start] >> 1) as u32;
        let mut counts = [0_usize; 2];
        let mut end = start + 1;
        counts[(scratch[start] & 1) as usize] = 1;
        while end < scratch.len() && (scratch[end] >> 1) as u32 == cell {
            counts[(scratch[end] & 1) as usize] += 1;
            end += 1;
        }
        let side = if counts[FRONT] == counts[BACK] {
            None
        } else if counts[FRONT].checked_sub(counts[BACK]) == Some(1) {
            Some(FRONT)
        } else if counts[BACK].checked_sub(counts[FRONT]) == Some(1) {
            Some(BACK)
        } else {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface geometric facet sheet stack branches",
            });
        };
        if let Some(side) = side
            && outer[side].replace(cell).is_some()
        {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface geometric facet sheet stack branches",
            });
        }
        start = end;
    }
    match outer {
        [None, None] => Ok(None),
        [Some(front), Some(back)] => Ok(Some([front, back])),
        _ => Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface geometric facet sheet stack has incomplete outer sides",
        }),
    }
}

/// Locate the geometric facet containing a seed sheet in sorted contribution offsets.
/// Reduce the entire bundle’s paired sides so a seed cannot select an interior layer in
/// place of an exterior cell. Propagate missing ranges, unrepresentable indices, scratch
/// refusal or a branching balance. A balanced stack supplies no outer pair.
fn surface_sheet_bundle_side_cells(
    sheet_side_cells: &[u32],
    contribution_offsets: &[u32],
    sheet: usize,
    scratch: &mut Vec<u64>,
) -> HypermeshResult<(usize, Option<[u32; 2]>)> {
    let sheet = compact_len(sheet, "surface cell seed sheet IDs")?;
    let boundary = contribution_offsets.partition_point(|&offset| offset <= sheet);
    let bundle = boundary
        .checked_sub(1)
        .ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "surface cell seed references an absent geometric facet",
        })?;
    let start = contribution_offsets.get(bundle).copied().ok_or(
        HypermeshError::SurfaceArrangementFailed {
            reason: "surface cell seed references an absent geometric facet",
        },
    )? as usize;
    let end = contribution_offsets.get(bundle + 1).copied().ok_or(
        HypermeshError::SurfaceArrangementFailed {
            reason: "surface cell seed references an absent geometric facet",
        },
    )? as usize;
    if sheet < start as u32 || sheet >= end as u32 {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface cell seed geometric facet storage is malformed",
        });
    }
    let side_start = start
        .checked_mul(2)
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "surface cell seed sheet sides",
        })?;
    let side_end = end.checked_mul(2).ok_or(HypermeshError::CapacityOverflow {
        operation: "surface cell seed sheet sides",
    })?;
    let bundle_sheets = sheet_side_cells.get(side_start..side_end).ok_or(
        HypermeshError::SurfaceArrangementFailed {
            reason: "surface cell seed geometric facet storage is malformed",
        },
    )?;
    if bundle_sheets.is_empty() || !bundle_sheets.len().is_multiple_of(2) {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface cell seed geometric facet storage is malformed",
        });
    }
    if let [front, back] = bundle_sheets {
        return Ok((bundle, Some([*front, *back])));
    }
    geometric_facet_side_cells(bundle_sheets, scratch).map(|cells| (bundle, cells))
}

/// Join the two sectors of a degree-two edge by matching each sheet’s outgoing side to the
/// other’s incoming side in cyclic order. Reject a shared ray unless retained separation
/// settles the decision or the sole bundle cancels in every operand. Resolve both pairs of
/// side nodes before changing the partition.
#[allow(clippy::too_many_arguments)]
fn assemble_two_sheet_edge(
    decisions: &DecisionContext,
    points: &[Point3],
    facets: &[PendingFacet],
    edge: [u32; 2],
    cancelled_bundle: bool,
    first: &EdgeUse,
    second: &EdgeUse,
    contributions: &[FacetContribution],
    radially_separated_face_pair_keys: &[u64],
    face_planes: Option<&SourcePlaneClasses>,
    sets: &mut CellDisjointSets,
) -> HypermeshResult<()> {
    let retained_separation = sheets_have_retained_radial_separation(
        first.sheet,
        second.sheet,
        contributions,
        radially_separated_face_pair_keys,
    )?;
    if !retained_separation
        && !cancelled_bundle
        && same_radial_ray(
            decisions,
            points,
            edge,
            first.opposite,
            second.opposite,
            sheets_share_plane_class(face_planes, contributions, first.sheet, second.sheet),
        )?
    {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "two-facet radial edge has one geometric ray",
        });
    }
    let first_after = facet_side_node(facets, first.facet, first.sheet, edge, true)?;
    let first_before = facet_side_node(facets, first.facet, first.sheet, edge, false)?;
    let second_after = facet_side_node(facets, second.facet, second.sheet, edge, true)?;
    let second_before = facet_side_node(facets, second.facet, second.sheet, edge, false)?;
    sets.union(first_after, second_before);
    sets.union(second_after, first_before);
    Ok(())
}

/// Group the validated face rows by sorted triples of distinct point IDs. Assign facets in
/// encounter order and store each oriented source face in its facet’s offset range.
/// Accumulate signed winding jumps per facet with checked arithmetic. The final vector
/// holds separate per-sheet jumps only when some facet has multiple contributors. Reject
/// absent points, repeated IDs, overflow or refused table growth before returning any of
/// the five tables.
fn bundle_surface_facets(
    polygons: &[ConvexPolygon],
    surface: &SurfaceCorefinement,
    operand_count: usize,
) -> HypermeshResult<(
    Vec<PendingFacet>,
    Box<[u32]>,
    Vec<FacetContribution>,
    Vec<i32>,
    Vec<i32>,
)> {
    let transition_capacity = surface.triangles.len().checked_mul(operand_count).ok_or(
        HypermeshError::CapacityOverflow {
            operation: "surface facet winding transitions",
        },
    )?;
    let mut facet_lookup = StorageHashMap::<[u32; 3], u32>::default();
    reserve_entries(
        &mut facet_lookup,
        surface.triangles.len(),
        "surface facet bundle index",
    )?;
    let mut facets = Vec::<PendingFacet>::new();
    let mut transitions =
        reserved::<i32>(transition_capacity, "surface facet winding transitions")?;
    let mut pending_contributions =
        reserved(surface.triangles.len(), "surface facet contributions")?;

    for (face, polygon) in polygons.iter().enumerate() {
        for &triangle in surface.face_triangles(face) {
            if triangle
                .iter()
                .any(|&point| point as usize >= surface.points.len())
            {
                return Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "surface facet references an absent arrangement point",
                });
            }
            let mut canonical = triangle;
            canonical.sort_unstable();
            if canonical[0] == canonical[1] || canonical[1] == canonical[2] {
                return Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "surface corefinement contains a degenerate facet",
                });
            }
            let orientation = triangle_orientation(triangle, canonical)?;
            let facet = if let Some(&facet) = facet_lookup.get(&canonical) {
                facet
            } else {
                let facet = compact_len(facets.len(), "surface facet bundle IDs")?;
                reserve_more(&mut facets, 1, "surface facet bundles")?;
                facets.push(PendingFacet {
                    vertices: canonical,
                });
                transitions.extend(std::iter::repeat_n(0, operand_count));
                facet_lookup.insert(canonical, facet);
                facet
            };
            let start = facet as usize * operand_count;
            for (component, delta) in polygon.delta_w.iter().copied().enumerate() {
                let signed = i32::from(orientation)
                    .checked_mul(delta)
                    .ok_or(HypermeshError::WindingOverflow)?;
                transitions[start + component] = transitions[start + component]
                    .checked_add(signed)
                    .ok_or(HypermeshError::WindingOverflow)?;
            }
            pending_contributions.push(PendingContribution {
                facet,
                contribution: FacetContribution {
                    face: compact_len(face, "surface facet source face IDs")?,
                    orientation,
                },
            });
        }
    }

    pending_contributions.sort_unstable_by_key(|pending| {
        (
            pending.facet,
            pending.contribution.face,
            pending.contribution.orientation,
        )
    });
    let mut contribution_offsets = reserved(
        facets.len().saturating_add(1),
        "surface facet contribution offsets",
    )?;
    let mut contributions = reserved(pending_contributions.len(), "surface facet contributions")?;
    contribution_offsets.push(0_u32);
    let mut next = 0;
    for facet in 0..facets.len() {
        while next < pending_contributions.len()
            && pending_contributions[next].facet as usize == facet
        {
            contributions.push(pending_contributions[next].contribution);
            next += 1;
        }
        contribution_offsets.push(compact_len(
            contributions.len(),
            "surface facet contribution offsets",
        )?);
    }
    if next != pending_contributions.len()
        || contribution_offsets.len() != facets.len().saturating_add(1)
    {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface facet contributions are incomplete",
        });
    }
    // With one authored contribution per geometric bundle, the aggregate
    // transition is already the sheet transition. Retain a second row owner
    // only when coincident contributions genuinely require independent sheet
    // topology.
    let mut sheet_transitions = Vec::new();
    if contributions.len() != facets.len() {
        let sheet_transition_capacity = contributions.len().checked_mul(operand_count).ok_or(
            HypermeshError::CapacityOverflow {
                operation: "surface sheet winding transitions",
            },
        )?;
        reserve_exact(
            &mut sheet_transitions,
            sheet_transition_capacity,
            "surface sheet winding transitions",
        )?;
        for contribution in &contributions {
            let polygon = polygons.get(contribution.face as usize).ok_or(
                HypermeshError::SurfaceArrangementFailed {
                    reason: "surface contribution references an absent source face",
                },
            )?;
            for &delta in &polygon.delta_w {
                sheet_transitions.push(
                    i32::from(contribution.orientation)
                        .checked_mul(delta)
                        .ok_or(HypermeshError::WindingOverflow)?,
                );
            }
        }
    }
    Ok((
        facets,
        contribution_offsets.into_boxed_slice(),
        contributions,
        transitions,
        sheet_transitions,
    ))
}

/// Compare two orderings of the same three distinct vertex IDs. Cyclic shifts contribute
/// +1 and reversals contribute −1 to the winding jump. Reject a different vertex set. The
/// caller checks distinctness.
fn triangle_orientation(source: [u32; 3], canonical: [u32; 3]) -> HypermeshResult<i8> {
    if source == canonical
        || source == [canonical[1], canonical[2], canonical[0]]
        || source == [canonical[2], canonical[0], canonical[1]]
    {
        Ok(1)
    } else if source == [canonical[0], canonical[2], canonical[1]]
        || source == [canonical[2], canonical[1], canonical[0]]
        || source == [canonical[1], canonical[0], canonical[2]]
    {
        Ok(-1)
    } else {
        Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface facet orientation does not match its vertex set",
        })
    }
}

/// Recover the retained component and authored face of a radial crossing. Use the face
/// itself when no component entry is available. An absent contribution cannot identify a
/// layer.
fn radial_source_layer(
    radial: &RadialUse,
    contributions: &[FacetContribution],
    face_components: &[u32],
) -> HypermeshResult<(u32, u32)> {
    let contribution = contributions.get(radial.sheet as usize).ok_or(
        HypermeshError::SurfaceArrangementFailed {
            reason: "surface radial ring references an absent sheet contribution",
        },
    )?;
    Ok((
        face_components
            .get(contribution.face as usize)
            .copied()
            .unwrap_or(contribution.face),
        contribution.face,
    ))
}

/// Test the cyclic interval just after `from` through `to` inclusive. Every source
/// component encountered must have as many entries as exits. Check distinct, in-range
/// positions and propagate missing sheet identities. Recounting each component takes
/// quadratic time in the interval length and no extra allocation.
fn radial_layer_boundaries_share_stratum(
    from: u32,
    to: u32,
    radial: &[RadialUse],
    contributions: &[FacetContribution],
    face_components: &[u32],
) -> HypermeshResult<bool> {
    let from = from as usize;
    let to = to as usize;
    if from >= radial.len() || to >= radial.len() || from == to {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface coincident layer boundary has an invalid radial position",
        });
    }
    let crossing_count = if from < to {
        to - from
    } else {
        radial.len() - from + to
    };

    // A zero-angle layer can continue through the open sector between two
    // adjacent geometric rays only when that route returns to the same side
    // of every authored surface component. Checking retained source-component
    // balances prevents an unrelated coincident sheet from being bypassed.
    // Radial degrees are normally tiny, so the allocation-free quadratic scan
    // is cheaper than constructing a per-edge sparse map.
    for offset in 1..=crossing_count {
        let index = (from + offset) % radial.len();
        let (component, _) = radial_source_layer(&radial[index], contributions, face_components)?;
        let mut balance = 0_i64;
        for candidate_offset in 1..=crossing_count {
            let candidate = &radial[(from + candidate_offset) % radial.len()];
            let (candidate_component, _) =
                radial_source_layer(candidate, contributions, face_components)?;
            if candidate_component == component {
                balance += if candidate.positive_crossing { 1 } else { -1 };
            }
        }
        if balance != 0 {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Assemble the general cyclic order for one nonempty group of edge uses. Require indexed
/// facets, valid opposite vertices and two side nodes per sheet. Order the rays by angular
/// half and orientation under the shared policy, reversing the component tie order on
/// exit. Only a proved cancelling bundle may occupy a single ray. Join successive sides,
/// then connect matching layers across adjacent rays only with source continuity and
/// balanced crossings. Scratch is reusable. Discard the in-progress partition if topology
/// or a decision fails.
#[allow(clippy::too_many_arguments)]
fn assemble_radial_ring(
    decisions: &DecisionContext,
    points: &[Point3],
    facets: &[PendingFacet],
    edge: [u32; 2],
    cancelled_bundle: bool,
    uses: &[EdgeUse],
    radial: &mut Vec<RadialUse>,
    layer_boundaries: &mut Vec<SheetLayerBoundary>,
    contributions: &[FacetContribution],
    face_components: &[u32],
    radially_separated_face_pair_keys: &[u64],
    face_planes: Option<&SourcePlaneClasses>,
    sets: &mut CellDisjointSets,
) -> HypermeshResult<()> {
    radial.clear();
    reserve_more(radial, uses.len(), "surface radial ring scratch")?;
    for edge_use in uses {
        let after_side = facet_side(facets, edge_use.facet, edge, true)?;
        let contribution = contributions.get(edge_use.sheet as usize).ok_or(
            HypermeshError::SurfaceArrangementFailed {
                reason: "surface radial ring references an absent sheet contribution",
            },
        )?;
        let component = face_components
            .get(contribution.face as usize)
            .copied()
            .unwrap_or(contribution.face);
        let ascending = [component, contribution.face, edge_use.sheet];
        let positive_crossing = (after_side == BACK) == (contribution.orientation > 0);
        radial.push(RadialUse {
            facet: edge_use.facet,
            sheet: edge_use.sheet,
            opposite: edge_use.opposite,
            half: 0,
            coincident_with_previous: false,
            positive_crossing,
            // Positive angular crossings enter retained source components in
            // canonical component order; antipodal negative crossings leave
            // them in reverse order. This gives coincident sheets one
            // untwisted zero-angle stack across every corefined facet.
            layer: if positive_crossing {
                ascending
            } else {
                ascending.map(|key| u32::MAX - key)
            },
        });
    }
    let coplanar = |left: &RadialUse, right: &RadialUse| {
        sheets_share_plane_class(face_planes, contributions, left.sheet, right.sheet)
    };
    let &reference = radial
        .first()
        .ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "surface radial edge has fewer than two geometric rays",
        })?;
    for index in 1..radial.len() {
        radial[index].half = if radial[index].opposite == radial[index - 1].opposite {
            radial[index - 1].half
        } else {
            radial_half(
                decisions,
                points,
                edge,
                reference.opposite,
                radial[index].opposite,
                coplanar(&reference, &radial[index]),
            )?
        };
    }
    let mut failure = None;
    radial.sort_unstable_by(|left, right| {
        if left.half != right.half {
            return left.half.cmp(&right.half);
        }
        if failure.is_some() {
            return Ordering::Equal;
        }
        match compare_radial_rays(
            decisions,
            points,
            edge,
            left.opposite,
            right.opposite,
            coplanar(left, right),
        ) {
            Ok(Ordering::Equal) => left
                .layer
                .cmp(&right.layer)
                .then_with(|| left.facet.cmp(&right.facet))
                .then_with(|| left.sheet.cmp(&right.sheet)),
            Ok(ordering) => ordering,
            Err(error) => {
                failure = Some(error);
                Ordering::Equal
            }
        }
    });
    if let Some(error) = failure {
        return Err(error);
    }

    let mut distinct_rays = 1_usize;
    for index in 1..radial.len() {
        let coincident = same_radial_ray(
            decisions,
            points,
            edge,
            radial[index - 1].opposite,
            radial[index].opposite,
            coplanar(&radial[index - 1], &radial[index]),
        )?;
        radial[index].coincident_with_previous = coincident;
        if !coincident {
            distinct_rays += 1;
        }
    }
    if distinct_rays < 2 && !cancelled_bundle {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface radial edge has fewer than two geometric rays",
        });
    }

    // Both scratch reservations must succeed before joining any sides.
    layer_boundaries.clear();
    reserve_more(
        layer_boundaries,
        radial.len(),
        "surface coincident layer boundaries",
    )?;

    // Every contribution is one authored sheet. Equal geometric rays are a
    // zero-angle stack rather than one collapsed interface, so the ordinary
    // cyclic successor relation creates the intermediate winding strata.
    for index in 0..radial.len() {
        let next = (index + 1) % radial.len();
        let after = facet_side_node(facets, radial[index].facet, radial[index].sheet, edge, true)?;
        let before = facet_side_node(facets, radial[next].facet, radial[next].sheet, edge, false)?;
        sets.union(after, before);
    }

    // Equal rays describe a zero-angle stack. When the same layer boundary
    // appears on another ray, it is the same symbolic stratum only if every
    // participating authored surface proves that its source faces continue
    // across this edge. This retained adjacency joins coincident layers across
    // triangulation and manifold edges, while a sheet that diverges simply has
    // no compatible boundary and remains distinct.
    let mut group_start = 0;
    let mut ray_group = 0_u32;
    while group_start < radial.len() {
        let mut group_end = group_start + 1;
        while group_end < radial.len() && radial[group_end].coincident_with_previous {
            group_end += 1;
        }
        if group_end - group_start > 1 {
            let mut unique_components = true;
            for left in group_start..group_end {
                let (left_component, _) =
                    radial_source_layer(&radial[left], contributions, face_components)?;
                for right in &radial[group_start..left] {
                    let (right_component, _) =
                        radial_source_layer(right, contributions, face_components)?;
                    if left_component == right_component {
                        unique_components = false;
                        break;
                    }
                }
                if !unique_components {
                    break;
                }
            }
            if unique_components {
                for index in group_start..group_end - 1 {
                    let (left_component, left_face) =
                        radial_source_layer(&radial[index], contributions, face_components)?;
                    let (right_component, right_face) =
                        radial_source_layer(&radial[index + 1], contributions, face_components)?;
                    let (components, faces) = if left_component < right_component {
                        ([left_component, right_component], [left_face, right_face])
                    } else {
                        ([right_component, left_component], [right_face, left_face])
                    };
                    let node = facet_side_node(
                        facets,
                        radial[index].facet,
                        radial[index].sheet,
                        edge,
                        true,
                    )?;
                    layer_boundaries.push(SheetLayerBoundary {
                        components,
                        faces,
                        node: u32::try_from(node).map_err(|_| {
                            HypermeshError::CapacityOverflow {
                                operation: "surface coincident layer boundary nodes",
                            }
                        })?,
                        ray_group,
                        radial_index: compact_len(
                            index,
                            "surface coincident layer boundary radial indices",
                        )?,
                    });
                }
            }
        }
        group_start = group_end;
        ray_group = ray_group
            .checked_add(1)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "surface radial ray groups",
            })?;
    }
    layer_boundaries.sort_unstable_by_key(|boundary| {
        [
            boundary.components[0],
            boundary.components[1],
            boundary.faces[0],
            boundary.faces[1],
            boundary.ray_group,
            boundary.radial_index,
            boundary.node,
        ]
    });
    let mut boundary_start = 0;
    while boundary_start < layer_boundaries.len() {
        let components = layer_boundaries[boundary_start].components;
        let mut boundary_end = boundary_start + 1;
        while boundary_end < layer_boundaries.len()
            && layer_boundaries[boundary_end].components == components
        {
            boundary_end += 1;
        }
        for current in boundary_start..boundary_end {
            for previous in boundary_start..current {
                let current_group = layer_boundaries[current].ray_group;
                let previous_group = layer_boundaries[previous].ray_group;
                let groups_are_adjacent = current_group + 1 == previous_group
                    || previous_group + 1 == current_group
                    || (current_group == 0 && previous_group + 1 == ray_group)
                    || (previous_group == 0 && current_group + 1 == ray_group);
                if groups_are_adjacent
                    && (0..2).all(|component| {
                        source_faces_have_retained_radial_separation(
                            layer_boundaries[current].faces[component],
                            layer_boundaries[previous].faces[component],
                            radially_separated_face_pair_keys,
                        )
                    })
                    && radial_layer_boundaries_share_stratum(
                        layer_boundaries[current].radial_index,
                        layer_boundaries[previous].radial_index,
                        radial,
                        contributions,
                        face_components,
                    )?
                {
                    sets.union(
                        layer_boundaries[current].node as usize,
                        layer_boundaries[previous].node as usize,
                    );
                }
            }
        }
        boundary_start = boundary_end;
    }
    Ok(())
}

/// Join four antipodal half-facets from two transverse triangulated source faces.
/// Decline other multiplicities or coplanarity before joining any side nodes.
fn try_assemble_two_face_transverse_ring(
    decisions: &DecisionContext,
    points: &[Point3],
    facets: &[PendingFacet],
    edge: [u32; 2],
    uses: &[EdgeUse],
    contributions: &[FacetContribution],
    face_planes: Option<&SourcePlaneClasses>,
    sets: &mut CellDisjointSets,
) -> HypermeshResult<bool> {
    // A validated planar triangulation has at most two facets from one source
    // face on an edge, and two such facets occupy antipodal radial rays. When
    // four unbundled facets split evenly between two source faces, one
    // nonzero orientation therefore proves the complete alternating cycle:
    // `a, b, -a, -b`. Retain that topology instead of rediscovering the other
    // three relations and sorting four rays. Coplanar, coincident, bundled,
    // or higher-degree incidence declines to the complete exact ring path.
    let [_, _, _, _] = uses else {
        return Ok(false);
    };
    let mut face_ids = [0; 2];
    let mut face_uses = [[None; 2]; 2];
    let mut face_counts = [0_usize; 2];
    for &edge_use in uses {
        let contribution = contributions.get(edge_use.sheet as usize).ok_or(
            HypermeshError::SurfaceArrangementFailed {
                reason: "surface radial ring references an absent sheet contribution",
            },
        )?;
        let face_slot = if face_counts[0] == 0 || face_ids[0] == contribution.face {
            0
        } else if face_counts[1] == 0 || face_ids[1] == contribution.face {
            1
        } else {
            return Ok(false);
        };
        face_ids[face_slot] = contribution.face;
        let use_slot = face_counts[face_slot];
        if use_slot >= 2 {
            return Ok(false);
        }
        face_uses[face_slot][use_slot] = Some(edge_use);
        face_counts[face_slot] += 1;
    }
    if face_counts != [2, 2] {
        return Ok(false);
    }
    let [
        [Some(first), Some(first_opposite)],
        [Some(second), Some(second_opposite)],
    ] = face_uses
    else {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "transverse radial ring grouping is incomplete",
        });
    };
    let second_half = match radial_triple_classification(
        decisions,
        points,
        edge,
        first.opposite,
        second.opposite,
        sheets_share_plane_class(face_planes, contributions, first.sheet, second.sheet),
    )? {
        Classification::Positive => [second, second_opposite],
        Classification::Negative => [second_opposite, second],
        Classification::On => return Ok(false),
    };
    let ring = [first, second_half[0], first_opposite, second_half[1]];
    for index in 0..ring.len() {
        let next = (index + 1) % ring.len();
        let after = facet_side_node(facets, ring[index].facet, ring[index].sheet, edge, true)?;
        let before = facet_side_node(facets, ring[next].facet, ring[next].sheet, edge, false)?;
        sets.union(after, before);
    }
    Ok(true)
}

/// Borrow one contribution range from a flat table. Check both offset entries and reject
/// reversed or out-of-bounds ranges. The caller decides whether an empty row is
/// meaningful.
fn checked_contribution_row<'a>(
    contribution_offsets: &[u32],
    contributions: &'a [FacetContribution],
    facet: usize,
) -> HypermeshResult<&'a [FacetContribution]> {
    /// Report missing offset entries, reversed ranges and slices beyond
    /// the flat table uniformly. Empty slices are valid at this layer.
    const MALFORMED: HypermeshError = HypermeshError::SurfaceArrangementFailed {
        reason: "surface output facet contribution storage is malformed",
    };
    let start = contribution_offsets.get(facet).copied().ok_or(MALFORMED)? as usize;
    let end = facet
        .checked_add(1)
        .and_then(|terminal| contribution_offsets.get(terminal))
        .copied()
        .ok_or(MALFORMED)? as usize;
    if start > end {
        return Err(MALFORMED);
    }
    contributions.get(start..end).ok_or(MALFORMED)
}

/// Resolve both sheet contributions before looking for proof of distinct rays. A missing
/// sheet is malformed incidence. A negative result leaves the relation to geometric
/// predicates.
fn sheets_have_retained_radial_separation(
    left: u32,
    right: u32,
    contributions: &[FacetContribution],
    radially_separated_face_pair_keys: &[u64],
) -> HypermeshResult<bool> {
    let left =
        contributions
            .get(left as usize)
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "surface radial ring references an absent sheet contribution",
            })?;
    let right =
        contributions
            .get(right as usize)
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "surface radial ring references an absent sheet contribution",
            })?;
    // Two subdivisions of one source face, or two authored manifold
    // neighbors, are known to occupy opposite radial sides without repeating
    // a coordinate equality decision.
    Ok(source_faces_have_retained_radial_separation(
        left.face,
        right.face,
        radially_separated_face_pair_keys,
    ))
}

/// Accept subdivisions of one source face or a canonical pair found in the sorted list of
/// retained manifold neighbors. Distinct face IDs alone give no separation proof.
fn source_faces_have_retained_radial_separation(
    left: u32,
    right: u32,
    radially_separated_face_pair_keys: &[u64],
) -> bool {
    left == right
        || source_face_pair_key(left, right).is_some_and(|pair| {
            radially_separated_face_pair_keys
                .binary_search(&pair)
                .is_ok()
        })
}

/// Find the sorted edge in the canonical triangle cycle. The sector after a forward edge
/// is on the front and the sector before it is on the back. Reverse these sides for
/// reverse traversal. Reject absent facets and edges.
fn facet_side(
    facets: &[PendingFacet],
    facet: u32,
    edge: [u32; 2],
    after: bool,
) -> HypermeshResult<usize> {
    let vertices = facets
        .get(facet as usize)
        .ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "surface radial ring references an absent facet",
        })?
        .vertices;
    let mut directed_forward = None;
    for index in 0..3 {
        let from = vertices[index];
        let to = vertices[(index + 1) % 3];
        if sorted_edge([from, to]) == edge {
            directed_forward = Some(from == edge[0]);
            break;
        }
    }
    let directed_forward = directed_forward.ok_or(HypermeshError::SurfaceArrangementFailed {
        reason: "surface radial facet does not contain its indexed edge",
    })?;
    let after_side = if directed_forward { FRONT } else { BACK };
    Ok(if after { after_side } else { 1 - after_side })
}

/// Map an incident sheet to its front or back node in the paired side table. Check
/// incidence and index arithmetic. The caller sizes the table from the same sheet count.
fn facet_side_node(
    facets: &[PendingFacet],
    facet: u32,
    sheet: u32,
    edge: [u32; 2],
    after: bool,
) -> HypermeshResult<usize> {
    let side = facet_side(facets, facet, edge, after)?;
    (sheet as usize)
        .checked_mul(2)
        .and_then(|node| node.checked_add(side))
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "surface cell side node IDs",
        })
}

/// Place a valid ray in the half-turn starting at the reference ray or the one starting at
/// its antipode. For coplanar apices use the projected dot sign to choose the boundary.
/// Propagate unresolved predicates and reject a zero projection on this path.
fn radial_half(
    decisions: &DecisionContext,
    points: &[Point3],
    edge: [u32; 2],
    reference: u32,
    candidate: u32,
    known_coplanar: bool,
) -> HypermeshResult<u8> {
    if reference == candidate {
        return Ok(0);
    }
    match radial_triple_classification(
        decisions,
        points,
        edge,
        reference,
        candidate,
        known_coplanar,
    )? {
        Classification::Positive => Ok(0),
        Classification::Negative => Ok(1),
        Classification::On => {
            match radial_dot_classification(decisions, points, edge, reference, candidate)? {
                Classification::Positive => Ok(0),
                Classification::Negative => Ok(1),
                Classification::On => Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "surface radial ray is degenerate on its edge",
                }),
            }
        }
    }
}

/// Order rays already assigned to the same angular half. A positive triple product puts
/// the left ray first. Within a plane accept like directions as equal and reject antipodal
/// or degenerate projections. Repeated apex IDs compare equal without a predicate.
fn compare_radial_rays(
    decisions: &DecisionContext,
    points: &[Point3],
    edge: [u32; 2],
    left: u32,
    right: u32,
    known_coplanar: bool,
) -> HypermeshResult<Ordering> {
    if left == right {
        return Ok(Ordering::Equal);
    }
    match radial_triple_classification(decisions, points, edge, left, right, known_coplanar)? {
        Classification::Positive => Ok(Ordering::Less),
        Classification::Negative => Ok(Ordering::Greater),
        Classification::On => {
            match radial_dot_classification(decisions, points, edge, left, right)? {
                Classification::Positive => Ok(Ordering::Equal),
                Classification::Negative => Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "antipodal surface rays occupied one angular half",
                }),
                Classification::On => Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "surface radial ray is degenerate on its edge",
                }),
            }
        }
    }
}

/// Recognize a shared radial direction by common apex ID or by coplanarity and a positive
/// projected dot product. Opposite rays are distinct. A zero projected dot for coplanar
/// distinct apices indicates degeneracy. Decisions use the caller’s certainty policy.
fn same_radial_ray(
    decisions: &DecisionContext,
    points: &[Point3],
    edge: [u32; 2],
    left: u32,
    right: u32,
    known_coplanar: bool,
) -> HypermeshResult<bool> {
    if left == right {
        return Ok(true);
    }
    if radial_triple_classification(decisions, points, edge, left, right, known_coplanar)?
        != Classification::On
    {
        return Ok(false);
    }
    match radial_dot_classification(decisions, points, edge, left, right)? {
        Classification::Positive => Ok(true),
        Classification::Negative => Ok(false),
        Classification::On => Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface radial ray is degenerate on its edge",
        }),
    }
}

/// Whether two sheets were cut from source faces of one plane class, so that
/// their facets around a shared edge lie in one plane.
fn sheets_share_plane_class(
    face_planes: Option<&SourcePlaneClasses>,
    contributions: &[FacetContribution],
    left: u32,
    right: u32,
) -> bool {
    let class = |sheet: u32| {
        let face = contributions.get(sheet as usize)?.face;
        face_planes?.incidence_class(face)
    };
    class(left).is_some_and(|class_left| class(right) == Some(class_left))
}

/// The side of `right`'s apex relative to the plane through `edge` and
/// `left`'s apex. Two facets cut from faces of one plane class lie in one
/// plane, so `known_coplanar` gives `On` without the determinant.
fn radial_triple_classification(
    decisions: &DecisionContext,
    points: &[Point3],
    edge: [u32; 2],
    left: u32,
    right: u32,
    known_coplanar: bool,
) -> HypermeshResult<Classification> {
    if known_coplanar {
        return Ok(Classification::On);
    }
    let origin = point_by_id(points, edge[0])?;
    let endpoint = point_by_id(points, edge[1])?;
    let left = point_by_id(points, left)?;
    let right = point_by_id(points, right)?;
    decisions
        .decide(
            hyperlimit::orient3(origin, endpoint, left, right, decisions.policy()),
            "surface radial orientation",
        )
        .map(|sign| match sign {
            // Hyperlimit's affine orientation is det(a-d, b-d, c-d),
            // the negative of edge dot (left cross right) for this ordering.
            hyperlimit::Sign::Negative => Classification::Positive,
            hyperlimit::Sign::Zero => Classification::On,
            hyperlimit::Sign::Positive => Classification::Negative,
        })
}

/// Classify the dot product of the two apex displacements perpendicular to the edge,
/// scaled by squared edge length. Prefer the exact rational sign, then decide the factored
/// expression under policy. Reject absent point IDs.
fn radial_dot_classification(
    decisions: &DecisionContext,
    points: &[Point3],
    edge: [u32; 2],
    left: u32,
    right: u32,
) -> HypermeshResult<Classification> {
    let origin = point_by_id(points, edge[0])?;
    let direction = point_by_id(points, edge[1])? - origin;
    let left = point_by_id(points, left)? - origin;
    let right = point_by_id(points, right)? - origin;
    if let Some(ordering) = exact_radial_perpendicular_dot_ordering(&direction, &left, &right) {
        return Ok(match ordering {
            Ordering::Less => Classification::Negative,
            Ordering::Equal => Classification::On,
            Ordering::Greater => Classification::Positive,
        });
    }
    let perpendicular_dot =
        direction.dot(&direction) * left.dot(&right) - direction.dot(&left) * direction.dot(&right);
    classify_real(decisions, &perpendicular_dot)
}

/// Sign the dot product of the two edge–apex cross products as a sum of twelve signed
/// rational products. Return `None` if any vector component lacks a borrowed exact
/// rational value, so the caller can use general scalar arithmetic.
fn exact_radial_perpendicular_dot_ordering(
    direction: &Vector3,
    left: &Vector3,
    right: &Vector3,
) -> Option<Ordering> {
    let [dx, dy, dz] = [&direction.0[0], &direction.0[1], &direction.0[2]];
    let [lx, ly, lz] = [&left.0[0], &left.0[1], &left.0[2]];
    let [rx, ry, rz] = [&right.0[0], &right.0[1], &right.0[2]];
    let [dx, dy, dz] = [
        dx.exact_rational_ref()?,
        dy.exact_rational_ref()?,
        dz.exact_rational_ref()?,
    ];
    let [lx, ly, lz] = [
        lx.exact_rational_ref()?,
        ly.exact_rational_ref()?,
        lz.exact_rational_ref()?,
    ];
    let [rx, ry, rz] = [
        rx.exact_rational_ref()?,
        ry.exact_rational_ref()?,
        rz.exact_rational_ref()?,
    ];
    // This predicate needs only the sign of `(direction cross left) dot
    // (direction cross right)`. Retain exact-rational scalar facts long enough
    // for Hyperreal to schedule the whole polynomial and compare its signed
    // magnitudes without materializing or reducing an otherwise dead `Real`.
    Some(Rational::signed_product_sum_ordering(
        [
            true, true, false, false, true, true, false, false, true, true, false, false,
        ],
        [
            [dx, dx, ly, ry],
            [dy, dy, lx, rx],
            [dx, dy, lx, ry],
            [dx, dy, ly, rx],
            [dx, dx, lz, rz],
            [dz, dz, lx, rx],
            [dx, dz, lx, rz],
            [dx, dz, lz, rx],
            [dy, dy, lz, rz],
            [dz, dz, ly, ry],
            [dy, dz, ly, rz],
            [dy, dz, lz, ry],
        ],
    ))
}

/// Resolve an arrangement point ID or report broken topology before constructing an edge
/// vector or a facet.
fn point_by_id(points: &[Point3], point: u32) -> HypermeshResult<&Point3> {
    points
        .get(point as usize)
        .ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "surface topology references an absent arrangement point",
        })
}

/// Compute componentwise extrema of a nonempty arrangement point table for seed-ray
/// queries. Each replacement uses a scalar decision under the shared policy. Propagate
/// undecided comparisons and reject an empty table.
fn surface_bounds(decisions: &DecisionContext, points: &[Point3]) -> HypermeshResult<ApproxBounds> {
    let first = points
        .first()
        .ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "surface cell complex has no arrangement points",
        })?;
    let mut minimum = first.clone();
    let mut maximum = first.clone();
    for point in &points[1..] {
        for axis in 0..3 {
            if compare_real_decision(decisions, axis_ref(point, axis), axis_ref(&minimum, axis))?
                .is_lt()
            {
                *axis_mut(&mut minimum, axis) = axis_ref(point, axis).clone();
            }
            if compare_real_decision(decisions, axis_ref(point, axis), axis_ref(&maximum, axis))?
                .is_gt()
            {
                *axis_mut(&mut maximum, axis) = axis_ref(point, axis).clone();
            }
        }
    }
    Ok(ApproxBounds::new(minimum, maximum))
}

/// Choose a seed sheet in a connected cell component. Prefer the first incidence unless
/// its bundle cancels, then search along the incidence lists for a bundle with exterior
/// sides. Fall back to the first sheet for a wholly balanced component. Requires validated
/// links, one mark per cell and an unvisited start. Restore temporary marks on success.
#[allow(clippy::too_many_arguments)]
fn choose_surface_component_seed_facet(
    start_cell: u32,
    heads: &[u32],
    next: &[u32],
    sheet_side_cells: &[u32],
    contribution_offsets: &[u32],
    visited: &mut [bool],
    queue: &mut Vec<u32>,
    side_scratch: &mut Vec<u64>,
) -> HypermeshResult<usize> {
    let first_incidence = heads
        .get(start_cell as usize)
        .copied()
        .filter(|incidence| *incidence != u32::MAX)
        .ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "surface cell has no incident facet",
        })?;
    let first_facet = first_incidence as usize / 2;
    if surface_sheet_bundle_side_cells(
        sheet_side_cells,
        contribution_offsets,
        first_facet,
        side_scratch,
    )?
    .1
    .is_some()
    {
        return Ok(first_facet);
    }

    // A net-zero coincident bundle can be a closed zero-angle sheet cycle.
    // Such a cycle has no geometric side from which to anchor absolute PWN
    // winding. Walk only its already assembled cell component and prefer any
    // incident bundle with real front/back sides. Reuse `visited` and undo the
    // temporary marks, so this uncommon path needs no cell-sized allocation.
    queue.clear();
    reserve_more(queue, 1, "surface cell traversal queue")?;
    queue.push(start_cell);
    visited[start_cell as usize] = true;
    let mut head = 0;
    let mut selected = None;
    'search: while head < queue.len() {
        let cell = queue[head];
        head += 1;
        let mut incidence = heads[cell as usize];
        while incidence != u32::MAX {
            let facet = incidence as usize / 2;
            if surface_sheet_bundle_side_cells(
                sheet_side_cells,
                contribution_offsets,
                facet,
                side_scratch,
            )?
            .1
            .is_some()
            {
                selected = Some(facet);
                break 'search;
            }
            let side = incidence as usize & 1;
            let neighbor = *sheet_side_cells.get(facet * 2 + 1 - side).ok_or(
                HypermeshError::SurfaceArrangementFailed {
                    reason: "surface facet references an absent cell",
                },
            )?;
            if !visited[neighbor as usize] {
                reserve_more(queue, 1, "surface cell traversal queue")?;
                visited[neighbor as usize] = true;
                queue.push(neighbor);
            }
            incidence = next[incidence as usize];
        }
    }
    for &cell in queue.iter() {
        visited[cell as usize] = false;
    }
    queue.clear();
    Ok(selected.unwrap_or(first_facet))
}

/// Build paired sheet incidences, seed each connected component independently and
/// propagate absolute winding vectors through it. A front-to-back step adds the sheet
/// transition and the reverse step subtracts it. Check agreement even on revisits. The
/// returned flat table is indexed by cell then operand. Report invalid dimensions, missing
/// incidences, incompatible jumps, arithmetic failures or storage errors before publishing
/// the table.
fn classify_surface_cells(
    decisions: &DecisionContext,
    polygons: &[ConvexPolygon],
    surface: &SurfaceCorefinement,
    face_planes: Option<&SourcePlaneClasses>,
    source_bvh: &ExactBvhQueryHierarchy,
    bounds: &ApproxBounds,
    points: &[Point3],
    bundles: &[PendingFacet],
    sheet_side_cells: &[u32],
    transitions: &[i32],
    contribution_offsets: &[u32],
    contributions: &[FacetContribution],
    operand_count: usize,
    cell_count: u32,
    edges: &[[u32; 2]],
) -> HypermeshResult<(Vec<i32>, u32)> {
    if !sheet_side_cells.len().is_multiple_of(2) {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface facet side-cell dimensions are incomplete",
        });
    }
    let facet_count = sheet_side_cells.len() / 2;
    if transitions.len() != facet_count.saturating_mul(operand_count) {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface facet transition dimensions are incomplete",
        });
    }
    let incidence_count = facet_count
        .checked_mul(2)
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "surface cell incidences",
        })?;
    if incidence_count > u32::MAX as usize {
        return Err(HypermeshError::CapacityOverflow {
            operation: "surface cell incidences",
        });
    }
    let mut heads = reserved(cell_count as usize, "surface cell incidence heads")?;
    heads.resize(cell_count as usize, u32::MAX);
    let mut next = reserved(incidence_count, "surface cell incidence links")?;
    next.resize(incidence_count, u32::MAX);
    for facet in 0..facet_count {
        for side in [FRONT, BACK] {
            let cell = sheet_side_cells[facet * 2 + side] as usize;
            let head = heads
                .get_mut(cell)
                .ok_or(HypermeshError::SurfaceArrangementFailed {
                    reason: "surface facet references an absent cell",
                })?;
            let incidence = facet * 2 + side;
            next[incidence] = *head;
            *head = incidence as u32;
        }
    }

    let winding_len = (cell_count as usize).checked_mul(operand_count).ok_or(
        HypermeshError::CapacityOverflow {
            operation: "surface cell winding vectors",
        },
    )?;
    let mut windings = reserved(winding_len, "surface cell winding vectors")?;
    windings.resize(winding_len, 0_i32);
    let mut visited = reserved(cell_count as usize, "surface cell visitation marks")?;
    visited.resize(cell_count as usize, false);
    let mut queue = Vec::<u32>::new();
    let mut seed_side_scratch = Vec::<u64>::new();
    let mut component_count = 0_u32;
    for cell in 0..cell_count {
        if visited[cell as usize] {
            continue;
        }
        let incidence = heads[cell as usize];
        if incidence == u32::MAX {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface cell has no incident facet",
            });
        }
        let seed_facet = choose_surface_component_seed_facet(
            cell,
            &heads,
            &next,
            sheet_side_cells,
            contribution_offsets,
            &mut visited,
            &mut queue,
            &mut seed_side_scratch,
        )?;
        let (seed_cell, seed_winding) = seed_surface_cell_winding(
            decisions,
            polygons,
            surface,
            face_planes,
            source_bvh,
            bounds,
            points,
            bundles,
            sheet_side_cells,
            contribution_offsets,
            contributions,
            operand_count,
            edges,
            seed_facet,
        )?;
        if visited[seed_cell as usize] {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface cell component seed aliases an earlier component",
            });
        }
        let seed_start = seed_cell as usize * operand_count;
        windings[seed_start..seed_start + operand_count].copy_from_slice(&seed_winding);
        visited[seed_cell as usize] = true;
        queue.clear();
        reserve_more(&mut queue, 1, "surface cell traversal queue")?;
        queue.push(seed_cell);
        let mut queue_head = 0;
        while queue_head < queue.len() {
            let current = queue[queue_head];
            queue_head += 1;
            let mut incidence = heads[current as usize];
            while incidence != u32::MAX {
                let facet = incidence as usize / 2;
                let side = incidence as usize & 1;
                let neighbor = sheet_side_cells[facet * 2 + 1 - side];
                let sign = if side == FRONT { 1_i32 } else { -1_i32 };
                let current_start = current as usize * operand_count;
                let neighbor_start = neighbor as usize * operand_count;
                let transition_start = facet * operand_count;
                for component in 0..operand_count {
                    let delta = sign
                        .checked_mul(transitions[transition_start + component])
                        .ok_or(HypermeshError::WindingOverflow)?;
                    let expected = windings[current_start + component]
                        .checked_add(delta)
                        .ok_or(HypermeshError::WindingOverflow)?;
                    if visited[neighbor as usize]
                        && windings[neighbor_start + component] != expected
                    {
                        return Err(HypermeshError::SurfaceArrangementFailed {
                            reason: "surface cell winding propagation is inconsistent",
                        });
                    }
                }
                if !visited[neighbor as usize] {
                    for component in 0..operand_count {
                        let delta = sign
                            .checked_mul(transitions[transition_start + component])
                            .expect("surface winding arithmetic was checked above");
                        windings[neighbor_start + component] = windings[current_start + component]
                            .checked_add(delta)
                            .expect("surface winding arithmetic was checked above");
                    }
                    reserve_more(&mut queue, 1, "surface cell traversal queue")?;
                    visited[neighbor as usize] = true;
                    queue.push(neighbor);
                }
                incidence = next[incidence as usize];
            }
        }
        component_count =
            component_count
                .checked_add(1)
                .ok_or(HypermeshError::CapacityOverflow {
                    operation: "surface cell components",
                })?;
    }
    Ok((windings, component_count))
}

/// Anchor a component at a selected sheet’s geometric centroid. Try positive coordinate
/// axes first, then directions with coordinates 1, t and t² in cyclic order. Allow two
/// excluded parameters per triangle and edge plus one more candidate. Isolate each trial’s
/// decisions and retain only the successful receipt. If all attempts fail, distinguish any
/// unresolved predicate from purely geometric degeneracy.
fn seed_surface_cell_winding(
    decisions: &DecisionContext,
    polygons: &[ConvexPolygon],
    surface: &SurfaceCorefinement,
    face_planes: Option<&SourcePlaneClasses>,
    source_bvh: &ExactBvhQueryHierarchy,
    bounds: &ApproxBounds,
    points: &[Point3],
    bundles: &[PendingFacet],
    sheet_side_cells: &[u32],
    contribution_offsets: &[u32],
    contributions: &[FacetContribution],
    operand_count: usize,
    edges: &[[u32; 2]],
    seed_facet: usize,
) -> HypermeshResult<(u32, Vec<i32>)> {
    let seed_side_start = seed_facet
        .checked_mul(2)
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "surface cell seed sheet sides",
        })?;
    let seed_side_end = seed_side_start
        .checked_add(2)
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "surface cell seed sheet sides",
        })?;
    let seed_cells = sheet_side_cells.get(seed_side_start..seed_side_end).ok_or(
        HypermeshError::SurfaceArrangementFailed {
            reason: "surface cell seed references an absent facet",
        },
    )?;
    let seed_cells = [seed_cells[FRONT], seed_cells[BACK]];
    let (seed_bundle, seed_outer_cells) = surface_sheet_bundle_side_cells(
        sheet_side_cells,
        contribution_offsets,
        seed_facet,
        &mut Vec::new(),
    )?;
    let triangle = bundles
        .get(seed_bundle)
        .ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "surface cell seed references an absent geometric facet",
        })?
        .vertices;
    let seed_contributions =
        checked_contribution_row(contribution_offsets, contributions, seed_bundle)?;
    let point = surface_facet_centroid(points, triangle)?;
    let constraint_count = surface.triangles.len().checked_add(edges.len()).ok_or(
        HypermeshError::CapacityOverflow {
            operation: "surface cell seed direction constraints",
        },
    )?;
    let candidate_count = constraint_count
        .checked_mul(2)
        .and_then(|count| count.checked_add(1))
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "surface cell seed direction candidates",
        })?;
    let mut unresolved = None;
    let mut try_direction =
        |primary_axis: usize, direction: &Vector3| -> HypermeshResult<Option<(u32, Vec<i32>)>> {
            let local = decisions.isolated();
            match try_seed_surface_cell_winding(
                &local,
                polygons,
                face_planes,
                source_bvh,
                bounds,
                primary_axis,
                points,
                seed_contributions,
                operand_count,
                seed_cells,
                triangle,
                seed_outer_cells,
                &point,
                direction,
            ) {
                Ok(Some(result)) => {
                    decisions.absorb(local.certainty());
                    Ok(Some(result))
                }
                Ok(None) => Ok(None),
                Err(HypermeshError::PredicateUndecided { refinement, .. }) => {
                    unresolved.get_or_insert(refinement);
                    Ok(None)
                }
                Err(error) => Err(error),
            }
        };
    let axes = seed_ray_axis_order(bounds, &point);
    for primary_axis in axes {
        let mut coordinates = [Real::zero(), Real::zero(), Real::zero()];
        coordinates[primary_axis] = Real::one();
        let direction = Vector3::new(coordinates);
        if let Some(result) = try_direction(primary_axis, &direction)? {
            return Ok(result);
        }
    }

    let primary_axis = axes[0];
    let linear_axis = (primary_axis + 1) % 3;
    let quadratic_axis = (primary_axis + 2) % 3;
    for candidate in 1..=candidate_count {
        let parameter =
            Real::from(
                u64::try_from(candidate).map_err(|_| HypermeshError::CapacityOverflow {
                    operation: "surface cell seed direction parameter",
                })?,
            );
        let mut coordinates = [Real::zero(), Real::zero(), Real::zero()];
        coordinates[primary_axis] = Real::one();
        coordinates[linear_axis] = parameter.clone();
        coordinates[quadratic_axis] = parameter.clone() * parameter;
        let direction = Vector3::new(coordinates);
        if let Some(result) = try_direction(primary_axis, &direction)? {
            return Ok(result);
        }
    }
    if let Some(refinement) = unresolved {
        Err(HypermeshError::PredicateUndecided {
            predicate: "surface cell seed direction separation",
            refinement,
        })
    } else {
        Err(HypermeshError::SurfaceArrangementFailed {
            reason: "finite exact seed direction family did not avoid every facet and edge",
        })
    }
}

/// Try the shortest estimated positive-axis escape first, breaking ties by axis index.
/// This ordering schedules trials only. Each candidate still needs a ray decision.
fn seed_ray_axis_order(bounds: &ApproxBounds, point: &Point3) -> [usize; 3] {
    let mut axes = [0_usize, 1, 2];
    axes.sort_unstable_by(|&left, &right| {
        approximate_positive_axis_distance(bounds, point, left)
            .total_cmp(&approximate_positive_axis_distance(bounds, point, right))
            .then_with(|| left.cmp(&right))
    });
    axes
}

/// Estimate distance to the positive box face using lossy scalar exports. Rank
/// unavailable, nonfinite or negative estimates last so no approximate distance is used to
/// certify a crossing.
fn approximate_positive_axis_distance(bounds: &ApproxBounds, point: &Point3, axis: usize) -> f64 {
    let distance = axis_ref(&bounds.max, axis)
        .to_f64_lossy()
        .zip(axis_ref(point, axis).to_f64_lossy())
        .map(|(maximum, coordinate)| maximum - coordinate);
    match distance {
        Some(distance) if distance.is_finite() && distance >= 0.0 => distance,
        _ => f64::INFINITY,
    }
}

/// Construct the componentwise mean of three indexed points using scalar division by
/// three. Propagate missing point IDs and preserve the scalar cause of a failed division.
fn surface_facet_centroid(points: &[Point3], triangle: [u32; 3]) -> HypermeshResult<Point3> {
    let [a, b, c] = triangle
        .map(|point| point_by_id(points, point))
        .map(|point| point.cloned());
    let [a, b, c] = [a?, b?, c?];
    let denominator = Real::from(3_u8);
    let coordinate = |a: Real, b: Real, c: Real| {
        ((a + b + c) / denominator.clone()).map_err(|source| HypermeshError::Scalar {
            operation: "surface facet centroid",
            source,
        })
    };
    Ok(Point3::new(
        coordinate(a.x, b.x, c.x)?,
        coordinate(a.y, b.y, c.y)?,
        coordinate(a.z, b.z, c.z)?,
    ))
}

/// Try one direction whose primary component is one and whose other components are
/// nonnegative. Query from the seed to a point beyond the positive bound, then count
/// crossings of original source triangles once each. Return no result for a degenerate
/// ray. Require an origin hit belonging to the seed and reject unrelated origin faces.
/// Choose the outward or inward side according to ray orientation, using the seed sheet
/// itself for a balanced bundle.
fn try_seed_surface_cell_winding(
    decisions: &DecisionContext,
    polygons: &[ConvexPolygon],
    face_planes: Option<&SourcePlaneClasses>,
    source_bvh: &ExactBvhQueryHierarchy,
    bounds: &ApproxBounds,
    primary_axis: usize,
    points: &[Point3],
    seed_contributions: &[FacetContribution],
    operand_count: usize,
    seed_cells: [u32; 2],
    seed_triangle: [u32; 3],
    seed_outer_cells: Option<[u32; 2]>,
    point: &Point3,
    direction: &Vector3,
) -> HypermeshResult<Option<(u32, Vec<i32>)>> {
    // The seed is the centroid of its facet, so it lies in the facet's plane
    // and in the support of every source face the facet was cut from or
    // decided coplanar with; its ray parameter on those is zero by
    // construction.
    let frontward =
        match ray_facet_relation(decisions, points, seed_triangle, point, direction, true)? {
            RayFacetRelation::Origin { frontward } => frontward,
            RayFacetRelation::Degenerate => return Ok(None),
            RayFacetRelation::Miss | RayFacetRelation::Ahead { .. } => {
                return Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "surface seed does not lie inside its source facet",
                });
            }
        };
    let distance = axis_ref(&bounds.max, primary_axis).clone()
        - axis_ref(point, primary_axis).clone()
        + Real::one();
    let endpoint = Point3::new(
        point.x.clone() + distance.clone() * direction.0[0].clone(),
        point.y.clone() + distance.clone() * direction.0[1].clone(),
        point.z.clone() + distance * direction.0[2].clone(),
    );
    let bounds = ApproxBounds::new(point.clone(), endpoint);
    // Bounds only prune the winding query. An undecided overlap leaves
    // every source face eligible for the ray test, in the same source order.
    // Discard the partial traversal and propagate all other failures.
    let candidate_faces = match source_bvh.query_bounds_decision(decisions, polygons, &bounds) {
        Ok(faces) => Some(faces),
        Err(HypermeshError::PredicateUndecided { .. }) => {
            crate::trace_dispatch!("winding-seed", "unpruned");
            None
        }
        Err(error) => return Err(error),
    };

    let mut winding = reserved(operand_count, "surface cell seed winding")?;
    winding.resize(operand_count, 0_i32);
    let mut saw_origin = false;
    for index in 0..candidate_faces.as_ref().map_or(polygons.len(), Vec::len) {
        let face = candidate_faces
            .as_ref()
            .map_or(index, |faces| faces[index] as usize);
        let polygon = polygons
            .get(face)
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "surface seed broad phase returned an absent source face",
            })?;
        // Absolute winding belongs to the original PWN boundary. Corefinement
        // only subdivides that boundary for topology, so an exact ray crosses
        // each convex source triangle at most once and applies its transition
        // once. Testing the subdivisions here would also make their artificial
        // internal edges unnecessary ray degeneracies.
        let origin_in_plane = seed_contributions.iter().any(|contribution| {
            contribution.face as usize == face
                || face_planes.is_some_and(|planes| {
                    u32::try_from(face)
                        .ok()
                        .and_then(|face| planes.incidence_class(face))
                        .is_some_and(|class| {
                            planes.incidence_class(contribution.face) == Some(class)
                        })
                })
        });
        match ray_source_polygon_relation(decisions, polygon, point, direction, origin_in_plane)? {
            RayFacetRelation::Miss => {}
            RayFacetRelation::Degenerate => return Ok(None),
            RayFacetRelation::Ahead { frontward } => {
                crate::winding::apply_transition_in_place(
                    &mut winding,
                    if frontward { 1 } else { -1 },
                    &polygon.delta_w,
                )?;
            }
            RayFacetRelation::Origin { .. } => {
                if !seed_contributions
                    .iter()
                    .any(|contribution| contribution.face as usize == face)
                {
                    return Err(HypermeshError::SurfaceArrangementFailed {
                        reason: "surface seed lies inside more than one geometric facet",
                    });
                }
                saw_origin = true;
            }
        }
    }
    if !saw_origin {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface seed broad phase omitted its source facet",
        });
    }
    let side = if frontward { FRONT } else { BACK };
    Ok(Some((
        seed_outer_cells.map_or(seed_cells[side], |cells| cells[side]),
        winding,
    )))
}

/// Look up the three arrangement vertices before deciding the ray relation. The caller may
/// supply proof that the origin lies in the supporting plane. Triangle edge hits still
/// require the ray predicate’s degeneracy handling.
fn ray_facet_relation(
    decisions: &DecisionContext,
    points: &[Point3],
    triangle: [u32; 3],
    origin: &Point3,
    direction: &Vector3,
    origin_in_plane: bool,
) -> HypermeshResult<RayFacetRelation> {
    let [a, b, c] = triangle.map(|vertex| point_by_id(points, vertex));
    ray_triangle_relation_with_origin_plane(
        decisions,
        [a?, b?, c?],
        origin,
        direction,
        origin_in_plane,
    )
}

/// Use the retained source triangle for the winding ray so artificial subdivision edges do
/// not create extra crossings. Require a complete three-vertex cycle and pass through any
/// known plane incidence.
fn ray_source_polygon_relation(
    decisions: &DecisionContext,
    polygon: &ConvexPolygon,
    origin: &Point3,
    direction: &Vector3,
    origin_in_plane: bool,
) -> HypermeshResult<RayFacetRelation> {
    let vertices =
        polygon
            .known_vertices
            .as_ref()
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "source face has no retained vertex cycle",
            })?;
    if vertices.len() != 3 {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "source face retained vertex cycle is not triangular",
        });
    }
    let [a, b, c] = [vertices.get(0), vertices.get(1), vertices.get(2)];
    let [a, b, c] = [a, b, c].map(|vertex| {
        vertex.ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "source face retained vertex cycle is incomplete",
        })
    });
    ray_triangle_relation_with_origin_plane(
        decisions,
        [a?, b?, c?],
        origin,
        direction,
        origin_in_plane,
    )
}

/// Insert source boundaries before graph points, propagate retained edge contacts and
/// triangulate each source face. Symbolic cuts can use recorded incidences. A failed
/// reservation or face subdivision discards the unfinished result.
fn corefine_surface(
    decisions: &DecisionContext,
    polygons: &[ConvexPolygon],
    intersections: &PairwiseIntersectionGraph,
    source_vertex_count: usize,
    planes: &SourcePlaneClasses,
    retained_plane_classes: &[Option<std::sync::Arc<RetainedPlaneClasses>>],
) -> HypermeshResult<SurfaceCorefinement> {
    if intersections.len() != polygons.len() {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "intersection graph and source-face counts differ",
        });
    }
    let initial_points = source_vertex_count
        .checked_add(intersections.construction_point_count())
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "surface arrangement initial points",
        })?;
    let mut arena = ArrangementPointArena::with_capacity(initial_points)?;
    // Exact rational arithmetic decides every zero of rational geometry, and
    // every point constructed from it is rational, so construction incidences
    // only save work when some coordinate is symbolic.
    let symbolic = polygons.iter().any(|polygon| {
        polygon.known_vertices.as_ref().is_none_or(|vertices| {
            vertices
                .iter()
                .any(|point| !point.has_exact_rational_coordinates())
        })
    });
    arena.record_identities = symbolic;
    let mut work = reserved(polygons.len(), "surface arrangement face work")?;
    for polygon in polygons {
        work.push(FaceWork {
            boundary: add_source_boundary(decisions, polygon, &mut arena)?,
            ..FaceWork::default()
        });
    }
    let older_points = older_source_points(polygons, retained_plane_classes, &work)?;
    // Pairwise point IDs are already operation-wide aliases. Translate each
    // one only after source vertices establish identity precedence, then
    // release this transient table before per-face triangulation.
    let point_count = intersections.construction_point_count();
    let mut point_map = reserved(point_count, "surface arrangement graph point remap")?;
    point_map.resize(point_count, None);
    append_intersection_constraints(
        decisions,
        polygons,
        intersections,
        &mut point_map,
        &mut arena,
        &mut work,
    )?;
    drop(point_map);
    propagate_retained_source_edge_points(polygons, &mut arena, &mut work)?;

    let offset_capacity =
        polygons
            .len()
            .checked_add(1)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "surface arrangement face offsets",
            })?;
    let mut face_offsets = reserved(offset_capacity, "surface arrangement face offsets")?;
    face_offsets.push(0_u32);
    #[cfg(test)]
    let mut constraint_offsets = Vec::new();
    #[cfg(test)]
    let mut contact_offsets = Vec::new();
    #[cfg(test)]
    for offsets in [&mut constraint_offsets, &mut contact_offsets] {
        reserve_exact(offsets, offset_capacity, "surface arrangement face offsets")?;
        offsets.push(0_u32);
    }
    let mut triangles = Vec::new();
    #[cfg(test)]
    let mut constraints = Vec::new();
    #[cfg(test)]
    let mut contacts = Vec::new();
    let incidence = if symbolic && work.iter().any(FaceWork::is_changed) {
        Some(ArrangementIncidence::new(polygons, planes)?)
    } else {
        None
    };
    for (face, (polygon, face_work)) in polygons.iter().zip(work).enumerate() {
        let result = corefine_face(
            decisions,
            face,
            polygon,
            &face_work,
            &mut arena,
            incidence.as_ref(),
        )?;
        reserve_more(
            &mut triangles,
            result.triangles.len(),
            "surface arrangement triangles",
        )?;
        #[cfg(test)]
        {
            reserve_more(
                &mut constraints,
                result.constraints.len(),
                "surface arrangement constraints",
            )?;
            reserve_more(
                &mut contacts,
                result.contacts.len(),
                "surface arrangement contacts",
            )?;
        }
        triangles.extend(result.triangles);
        #[cfg(test)]
        {
            constraints.extend(result.constraints);
            contacts.extend(result.contacts);
        }
        face_offsets.push(compact_len(
            triangles.len(),
            "surface arrangement triangle offsets",
        )?);
        #[cfg(test)]
        {
            constraint_offsets.push(compact_len(
                constraints.len(),
                "surface arrangement constraint offsets",
            )?);
            contact_offsets.push(compact_len(
                contacts.len(),
                "surface arrangement contact offsets",
            )?);
        }
    }
    Ok(SurfaceCorefinement {
        points: arena.points,
        face_offsets: face_offsets.into_boxed_slice(),
        triangles,
        older_points,
        #[cfg(test)]
        constraint_offsets: constraint_offsets.into_boxed_slice(),
        #[cfg(test)]
        constraints,
        #[cfg(test)]
        contact_offsets: contact_offsets.into_boxed_slice(),
        #[cfg(test)]
        contacts,
    })
}

/// Source points that are vertices of an operand retaining an earlier
/// Boolean's facts, which output reduction ranks as older than the other
/// operands' vertices and the points this Boolean builds. Arena points are
/// numbered by first use, operands in order, so the marks are needed only
/// when a retained operand follows one that is not.
fn older_source_points(
    polygons: &[ConvexPolygon],
    retained_plane_classes: &[Option<std::sync::Arc<RetainedPlaneClasses>>],
    work: &[FaceWork],
) -> HypermeshResult<Option<Box<[bool]>>> {
    let retained = |mesh: isize| {
        usize::try_from(mesh)
            .ok()
            .and_then(|mesh| retained_plane_classes.get(mesh))
            .is_some_and(Option::is_some)
    };
    let mut fresh_seen = false;
    let mut needed = false;
    for mesh in 0..retained_plane_classes.len() {
        let mesh = mesh as isize;
        if retained(mesh) {
            needed |= fresh_seen;
        } else {
            fresh_seen = true;
        }
    }
    if !needed {
        return Ok(None);
    }
    let count = work
        .iter()
        .flat_map(|face| face.boundary)
        .max()
        .map_or(0, |point| point as usize + 1);
    let mut older = reserved(count, "older source points")?;
    older.resize(count, false);
    for (polygon, face) in polygons.iter().zip(work) {
        if retained(polygon.mesh_index) {
            for point in face.boundary {
                older[point as usize] = true;
            }
        }
    }
    Ok(Some(older.into_boxed_slice()))
}

/// Encode a count or the next ordinal, reporting the owning table on overflow.
fn compact_len(len: usize, operation: &'static str) -> HypermeshResult<u32> {
    u32::try_from(len).map_err(|_| HypermeshError::CapacityOverflow { operation })
}

/// Require a retained triangle with aligned vertex and edge identities. Intern its three
/// corners in traversal order using the operation context.
fn add_source_boundary(
    decisions: &DecisionContext,
    polygon: &ConvexPolygon,
    arena: &mut ArrangementPointArena,
) -> HypermeshResult<[u32; 3]> {
    let vertices =
        polygon
            .known_vertices
            .as_ref()
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "source face has no retained vertex cycle",
            })?;
    let vertex_identities =
        polygon
            .known_vertex_identities()
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "source face has no canonical vertex identities",
            })?;
    let edge_identities =
        polygon
            .known_edge_identities()
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "source face has no canonical edge identities",
            })?;
    if vertices.len() != 3
        || vertices.len() != vertex_identities.len()
        || vertices.len() != edge_identities.len()
    {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "source face geometry and identity cycles are not aligned",
        });
    }
    let mut boundary = [0; 3];
    for (slot, (point, identity)) in vertices.iter().zip(vertex_identities).enumerate() {
        boundary[slot] = arena.insert(
            decisions,
            ArrangementPointIdentity::Construction(identity),
            point.clone(),
        )?;
    }
    Ok(boundary)
}

/// Transfer contacts and cuts from graph rows into the matching source-face schedules.
/// Process area overlaps once and retain the same constraints on both faces. On error the
/// caller discards the partial schedules.
fn append_intersection_constraints(
    decisions: &DecisionContext,
    polygons: &[ConvexPolygon],
    intersections: &PairwiseIntersectionGraph,
    point_map: &mut [Option<u32>],
    arena: &mut ArrangementPointArena,
    work: &mut [FaceWork],
) -> HypermeshResult<()> {
    for face in 0..polygons.len() {
        for event in intersections.event_ids(face)? {
            match event? {
                PairwiseIntersectionEventIds::NonCoplanarPoint {
                    point,
                    other_polygon: _,
                }
                | PairwiseIntersectionEventIds::CoplanarPoint {
                    point,
                    other_polygon: _,
                } => {
                    let point = map_graph_point(decisions, intersections, point_map, arena, point)?;
                    reserve_more(
                        &mut work[face].contacts,
                        1,
                        "surface arrangement face contacts",
                    )?;
                    work[face].contacts.push(point);
                }
                PairwiseIntersectionEventIds::NonCoplanarSegment {
                    endpoints,
                    other_polygon,
                } => {
                    let endpoints = endpoints.map(|point| {
                        map_graph_point(decisions, intersections, point_map, arena, point)
                    });
                    let endpoints = [endpoints[0].clone()?, endpoints[1].clone()?];
                    let line = pairwise_split_line(face, other_polygon as usize)?;
                    work[face].reserve_constraints(1)?;
                    work[face]
                        .constraints
                        .push(RawConstraint { endpoints, line });
                }
                PairwiseIntersectionEventIds::CoplanarSegment {
                    endpoints,
                    other_polygon: _,
                } => {
                    let first = intersections.construction_point(endpoints[0])?.0;
                    let second = intersections.construction_point(endpoints[1])?.0;
                    let line =
                        boundary_line_for_segment(decisions, &polygons[face], first, second)?;
                    let endpoints = [
                        map_graph_point(decisions, intersections, point_map, arena, endpoints[0])?,
                        map_graph_point(decisions, intersections, point_map, arena, endpoints[1])?,
                    ];
                    work[face].reserve_constraints(1)?;
                    work[face]
                        .constraints
                        .push(RawConstraint { endpoints, line });
                }
                PairwiseIntersectionEventIds::CoplanarOverlap { other_polygon } => {
                    let other = other_polygon as usize;
                    if face >= other {
                        continue;
                    }
                    let overlay = coplanar_overlay(
                        decisions,
                        face,
                        &polygons[face],
                        polygons
                            .get(other)
                            .ok_or(HypermeshError::SurfaceArrangementFailed {
                                reason: "coplanar overlap references an absent face",
                            })?,
                    )?;
                    let mut point_ids =
                        reserved(overlay.vertices.len(), "coplanar overlay point IDs")?;
                    for i in 0..overlay.vertices.len() {
                        point_ids.push(overlay.insert_vertex(decisions, arena, i)?);
                    }
                    work[face].reserve_constraints(point_ids.len())?;
                    work[other].reserve_constraints(point_ids.len())?;
                    for index in 0..overlay.vertices.len() {
                        let constraint = RawConstraint {
                            endpoints: [
                                point_ids[index],
                                point_ids[(index + 1) % overlay.vertices.len()],
                            ],
                            line: overlay.vertices[index].outgoing.clone(),
                        };
                        work[face].constraints.push(constraint.clone());
                        work[other].constraints.push(constraint);
                    }
                }
            }
        }
    }
    Ok(())
}

/// Subdivide every incident source face at the overlay points on its edges.
/// Boundary endpoints are already present. Duplicate memberships schedule one contact.
fn propagate_retained_source_edge_points(
    polygons: &[ConvexPolygon],
    arena: &mut ArrangementPointArena,
    work: &mut [FaceWork],
) -> HypermeshResult<()> {
    let mut source_edge_points = std::mem::take(&mut arena.source_edge_points);
    source_edge_points.sort_unstable();
    source_edge_points.dedup();
    if source_edge_points.is_empty() {
        return Ok(());
    }

    if polygons.len() != work.len() {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "source polygons and face work differ",
        });
    }
    for (polygon, face_work) in polygons.iter().zip(work) {
        let boundary = face_work.boundary;
        let edge_identities =
            polygon
                .known_edge_identities()
                .ok_or(HypermeshError::SurfaceArrangementFailed {
                    reason: "source face has no canonical edge identities",
                })?;
        if edge_identities.len() != boundary.len() {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "source face boundary and edge identities are not aligned",
            });
        }
        let mut inserted = false;
        for edge in 0..boundary.len() {
            let line =
                edge_identities
                    .get(edge)
                    .ok_or(HypermeshError::SurfaceArrangementFailed {
                        reason: "source edge identity cycle is incomplete",
                    })?;
            let ConstructionEdgeIdentity::Source { mesh, endpoints } = line else {
                continue;
            };
            let key = (mesh, endpoints);
            let edge_boundary = [boundary[edge], boundary[(edge + 1) % boundary.len()]];
            let start =
                source_edge_points.partition_point(|&(candidate_mesh, candidate_endpoints, _)| {
                    (candidate_mesh, candidate_endpoints) < key
                });
            let end =
                source_edge_points.partition_point(|&(candidate_mesh, candidate_endpoints, _)| {
                    (candidate_mesh, candidate_endpoints) <= key
                });
            let retained = &source_edge_points[start..end];
            let additional = retained
                .iter()
                .filter(|(_, _, point)| !edge_boundary.contains(point))
                .count();
            if additional != 0 {
                reserve_more(
                    &mut face_work.contacts,
                    additional,
                    "retained source-edge face schedule",
                )?;
                face_work.contacts.extend(
                    retained
                        .iter()
                        .map(|&(_, _, point)| point)
                        .filter(|point| !edge_boundary.contains(point)),
                );
                inserted = true;
            }
        }
        if inserted {
            face_work.contacts.sort_unstable();
            face_work.contacts.dedup();
        }
    }
    Ok(())
}

/// Reuse the previously mapped ID, or insert a graph point with its canonical recipe and
/// remember the result. A missing slot or recipe fails the transfer.
fn map_graph_point(
    decisions: &DecisionContext,
    graph: &PairwiseIntersectionGraph,
    point_map: &mut [Option<u32>],
    arena: &mut ArrangementPointArena,
    point: u32,
) -> HypermeshResult<u32> {
    let remapped =
        point_map
            .get_mut(point as usize)
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "intersection event references an absent construction point",
            })?;
    if let Some(point) = *remapped {
        return Ok(point);
    }
    let (materialized, identity) = graph.construction_point(point)?;
    let point = arena.insert(
        decisions,
        ArrangementPointIdentity::Construction(identity.clone()),
        materialized.clone(),
    )?;
    *remapped = Some(point);
    Ok(point)
}

/// Name a noncoplanar cut by its sorted pair of distinct operation-local face planes.
/// Reject equal or unavailable identities.
fn pairwise_split_line(face: usize, other: usize) -> HypermeshResult<ConstructionEdgeIdentity> {
    let mut planes = [
        pairwise_support_identity(face)?.ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "source face has no operation-local support identity",
        })?,
        pairwise_support_identity(other)?.ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "intersecting face has no operation-local support identity",
        })?,
    ];
    planes.sort_unstable();
    if planes[0] == planes[1] {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "non-coplanar cut has one support-plane identity",
        });
    }
    Ok(ConstructionEdgeIdentity::Split { planes })
}

/// Find source edge planes containing both segment endpoints under the operation policy.
/// Use the least matching edge identity, failing if no named edge supports the segment.
fn boundary_line_for_segment(
    decisions: &DecisionContext,
    polygon: &ConvexPolygon,
    first: &Point3,
    second: &Point3,
) -> HypermeshResult<ConstructionEdgeIdentity> {
    let identities =
        polygon
            .known_edge_identities()
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "coplanar contact face has no edge identities",
            })?;
    let mut found = None;
    // Edge plane `i` bounds the polygon along its edge `i`, which the identity
    // at the same index names.
    let edge_planes = polygon.edge_planes();
    for (edge, plane) in edge_planes.iter().enumerate() {
        if classify_point_decision(decisions, first, plane)? == Classification::On
            && classify_point_decision(decisions, second, plane)? == Classification::On
        {
            let identity =
                identities
                    .get(edge)
                    .ok_or(HypermeshError::SurfaceArrangementFailed {
                        reason: "coplanar contact edge identity is absent",
                    })?;
            if found.as_ref().is_none_or(|existing| identity < *existing) {
                found = Some(identity);
            }
        }
    }
    found.ok_or(HypermeshError::SurfaceArrangementFailed {
        reason: "coplanar contact segment is not on a source edge",
    })
}

/// Name the unique point at which two transverse arrangement lines meet.
/// Prefer the common source vertex or plane construction when the supports supply one.
fn intersect_arrangement_lines(
    first: &ConstructionEdgeIdentity,
    second: &ConstructionEdgeIdentity,
    support: ConstructionPlaneIdentity,
) -> HypermeshResult<ArrangementPointIdentity> {
    if first == second {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "adjacent arrangement edges have one construction identity",
        });
    }
    if let (
        ConstructionEdgeIdentity::Source {
            mesh: first_mesh,
            endpoints: first_endpoints,
        },
        ConstructionEdgeIdentity::Source {
            mesh: second_mesh,
            endpoints: second_endpoints,
        },
    ) = (first, second)
        && first_mesh == second_mesh
        && let Some(vertex) = first_endpoints
            .iter()
            .find(|vertex| second_endpoints.contains(vertex))
    {
        return Ok(ArrangementPointIdentity::Construction(
            ConstructionVertexIdentity::Source {
                mesh: *first_mesh,
                vertex: *vertex,
            },
        ));
    }
    let source_split = |source: &ConstructionEdgeIdentity,
                        split: &ConstructionEdgeIdentity|
     -> Option<ConstructionVertexIdentity> {
        let ConstructionEdgeIdentity::Split { planes } = split else {
            return None;
        };
        let other = if planes[0] == support {
            planes[1]
        } else if planes[1] == support {
            planes[0]
        } else {
            return None;
        };
        Some(source.intersection_identity(other))
    };
    if matches!(first, ConstructionEdgeIdentity::Source { .. })
        && let Some(identity) = source_split(first, second)
    {
        return Ok(ArrangementPointIdentity::Construction(identity));
    }
    if matches!(second, ConstructionEdgeIdentity::Source { .. })
        && let Some(identity) = source_split(second, first)
    {
        return Ok(ArrangementPointIdentity::Construction(identity));
    }
    if let (
        ConstructionEdgeIdentity::Split { planes: first },
        ConstructionEdgeIdentity::Split { planes: second },
    ) = (first, second)
        && first.contains(&support)
        && second.contains(&support)
    {
        let first_other = if first[0] == support {
            first[1]
        } else {
            first[0]
        };
        let second_other = if second[0] == support {
            second[1]
        } else {
            second[0]
        };
        if first_other != second_other {
            let mut planes = [support, first_other, second_other];
            planes.sort_unstable();
            return Ok(ArrangementPointIdentity::Construction(
                ConstructionVertexIdentity::PlaneTriple { planes },
            ));
        }
    }
    let mut edges = [first.clone(), second.clone()];
    edges.sort_unstable();
    Ok(ArrangementPointIdentity::CoplanarEdges(edges))
}

/// Completed subdivision of one source face in global arrangement point IDs.
struct FaceResult {
    /// Output triangles in the original source-face winding.
    triangles: Vec<[u32; 3]>,
    #[cfg(test)]
    /// Protected endpoint pairs used by the subdivision fixture.
    constraints: Vec<[u32; 2]>,
    #[cfg(test)]
    /// Source contact IDs retained for checking the fixture.
    contacts: Vec<u32>,
}

/// One arena point and its exact two-coordinate projection on the chosen face chart.
struct ProjectedFacePoint {
    /// Position in the arrangement arena.
    id: u32,
    /// Coordinates on the two retained Cartesian axes.
    point: hypertri::ExactPoint,
}

/// Subdivide a source triangle along its authored constraints and contacts. The changed-face path
/// resolves projected crossings, protects the split segments, and restores the source winding
/// after constrained triangulation. Temporary point and edge schedules are operation-local.
fn corefine_face(
    decisions: &DecisionContext,
    face: usize,
    polygon: &ConvexPolygon,
    work: &FaceWork,
    arena: &mut ArrangementPointArena,
    incidence: Option<&ArrangementIncidence<'_>>,
) -> HypermeshResult<FaceResult> {
    if !work.is_changed() {
        return Ok(FaceResult {
            triangles: triangulate_convex_boundary(&work.boundary)?,
            #[cfg(test)]
            constraints: work
                .boundary
                .iter()
                .copied()
                .zip(work.boundary.iter().copied().cycle().skip(1))
                .take(work.boundary.len())
                .map(|(from, to)| sorted_edge([from, to]))
                .collect(),
            #[cfg(test)]
            contacts: Vec::new(),
        });
    }
    let boundary = &work.boundary;
    let edge_identities =
        polygon
            .known_edge_identities()
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "source face has no canonical edge identities",
            })?;
    if edge_identities.len() != boundary.len() {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "source face boundary and edge identities are not aligned",
        });
    }
    let authored_capacity = boundary.len().checked_add(work.constraints.len()).ok_or(
        HypermeshError::CapacityOverflow {
            operation: "face authored constraint schedule",
        },
    )?;
    let mut authored = reserved(authored_capacity, "face authored constraint schedule")?;
    for edge in 0..boundary.len() {
        authored.push(RawConstraint {
            endpoints: sorted_edge([boundary[edge], boundary[(edge + 1) % boundary.len()]]),
            line: edge_identities
                .get(edge)
                .ok_or(HypermeshError::SurfaceArrangementFailed {
                    reason: "source edge identity cycle is incomplete",
                })?,
        });
    }
    for constraint in &work.constraints {
        let endpoints = sorted_edge(constraint.endpoints);
        if endpoints[0] == endpoints[1] {
            continue;
        }
        authored.push(RawConstraint {
            endpoints,
            line: constraint.line.clone(),
        });
    }
    canonicalize_constraint_lines(&mut authored);
    // The line each authored constraint lies on, when construction names it,
    // and the plane class of this face, on whose support every point below is
    // decided.
    let face_class = incidence.and_then(|incidence| {
        u32::try_from(face)
            .ok()
            .and_then(|face| incidence.planes.incidence_class(face))
    });
    let mut authored_lines = Vec::new();
    if let Some(incidence) = incidence {
        reserve_exact(
            &mut authored_lines,
            authored.len(),
            "face authored constraint lines",
        )?;
        authored_lines.extend(
            authored
                .iter()
                .map(|constraint| incidence.line(&constraint.line)),
        );
    }
    let authored_line = |index: usize| authored_lines.get(index).copied().flatten();
    let point_capacity = boundary
        .len()
        .checked_add(work.contacts.len())
        .and_then(|count| {
            authored
                .len()
                .checked_mul(2)
                .and_then(|endpoints| count.checked_add(endpoints))
        })
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "face arrangement point schedule",
        })?;
    let mut point_ids = reserved(point_capacity, "face arrangement point schedule")?;
    point_ids.extend(boundary.iter().copied());
    point_ids.extend(work.contacts.iter().copied());
    for constraint in &authored {
        point_ids.extend(constraint.endpoints);
    }
    point_ids.sort_unstable();
    point_ids.dedup();
    let support = polygon.support_plane();
    let edges = polygon.edge_planes();
    let projection_axis = projection_axis(decisions, support, ProjectionPurpose::Corefinement)?;
    let axes =
        projection_axes(projection_axis).ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "source face projection axis is invalid",
        })?;
    let mut projected = reserved(point_ids.len(), "face projected point schedule")?;
    for &point in &point_ids {
        let materialized =
            arena
                .points
                .get(point as usize)
                .ok_or(HypermeshError::SurfaceArrangementFailed {
                    reason: "face constraint references an absent point",
                })?;
        // A point built on this face's plane, or on one of its edges, lies in
        // that plane exactly; the zero needs no proof.
        let on_support = incidence.zip(face_class).is_some_and(|(incidence, class)| {
            arena
                .identities(point)
                .any(|identity| incidence.identity_on_plane(identity, class))
        });
        let on_edge = |edge: usize| {
            incidence.is_some()
                && matches!(
                    edge_identities.get(edge),
                    Some(ConstructionEdgeIdentity::Source { mesh, endpoints })
                        if arena.identities(point).any(|identity| {
                            ArrangementIncidence::identity_on_source_edge(
                                identity, mesh, endpoints,
                            )
                        })
                )
        };
        if (!on_support
            && classify_point_decision(decisions, materialized, support)? != Classification::On)
            || edges
                .iter()
                .enumerate()
                .try_fold(false, |outside, (edge, plane)| {
                    Ok::<_, HypermeshError>(
                        outside
                            || (!on_edge(edge)
                                && classify_point_decision(decisions, materialized, plane)?
                                    == Classification::Positive),
                    )
                })?
        {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "face arrangement point lies outside its source face",
            });
        }
        projected.push(ProjectedFacePoint {
            id: point,
            point: project_point(materialized, axes),
        });
    }

    // Decide once from the original projection whether repeated queries
    // justify preparing the lines and the per-point word coordinates.
    let retain = projected.len().saturating_sub(2) >= RETAINED_LINE_ORIENTATION_QUERY_THRESHOLD;
    let mut retained_schedule = retain
        .then(|| projected_schedule(&projected, &authored))
        .transpose()?;

    let mut crossing_points = Vec::new();
    for (left_index, left) in authored.iter().enumerate() {
        for (right_index, right) in authored.iter().enumerate().skip(left_index + 1) {
            if left
                .endpoints
                .iter()
                .any(|point| right.endpoints.contains(point))
            {
                continue;
            }
            let left_schedule = retained_schedule
                .as_ref()
                .map(|schedule| &schedule.lines[left_index]);
            let right_schedule = retained_schedule
                .as_ref()
                .map(|schedule| &schedule.lines[right_index]);
            let left_points = match left_schedule {
                Some(line) => line.orientation.endpoints(),
                None => projected_segment(&projected, left.endpoints)?,
            };
            let right_points = match right_schedule {
                Some(line) => line.orientation.endpoints(),
                None => projected_segment(&projected, right.endpoints)?,
            };
            if let Some(incidence) = incidence
                && constraints_meet_by_construction(
                    incidence,
                    arena,
                    face_class,
                    [left.endpoints, right.endpoints],
                    [authored_line(left_index), authored_line(right_index)],
                )
            {
                // An endpoint on the other constraint's line has orientation
                // zero, so the two cannot cross properly.
                continue;
            }
            let left_queries = match (retained_schedule.as_ref(), left_schedule) {
                (Some(schedule), Some(line)) => Some(projected_line_queries_at(
                    &schedule.point_queries,
                    line.endpoint_indices,
                )?),
                _ => None,
            };
            let right_queries = match (retained_schedule.as_ref(), right_schedule) {
                (Some(schedule), Some(line)) => Some(projected_line_queries_at(
                    &schedule.point_queries,
                    line.endpoint_indices,
                )?),
                _ => None,
            };
            if !segments_properly_cross(
                decisions,
                left_points,
                left_schedule.map(|line| &line.orientation),
                left_queries,
                right_points,
                right_schedule.map(|line| &line.orientation),
                right_queries,
            )? {
                continue;
            }
            let support_identity = pairwise_support_identity(face)?.ok_or(
                HypermeshError::SurfaceArrangementFailed {
                    reason: "source face has no operation-local support identity",
                },
            )?;
            let identity = intersect_arrangement_lines(&left.line, &right.line, support_identity)?;
            let point_id = if let Some(point) = arena.retained_point(&identity) {
                point
            } else {
                let planar = face_crossing_point(decisions, left_points, right_points)?;
                let point = lift_planar_point(&planar, support, projection_axis, axes)?;
                if classify_point_decision(decisions, &point, support)? != Classification::On {
                    return Err(HypermeshError::SurfaceArrangementFailed {
                        reason: "lifted face crossing does not lie on its source support",
                    });
                }
                arena.insert(decisions, identity, point)?
            };
            if projected
                .binary_search_by_key(&point_id, |projected| projected.id)
                .is_err()
            {
                reserve_more(&mut crossing_points, 1, "face crossing point schedule")?;
                crossing_points.push(ProjectedFacePoint {
                    id: point_id,
                    point: project_point(&arena.points[point_id as usize], axes),
                });
            }
        }
    }
    // A crossing retained from another face may precede an original site.
    // Keep both runs separate so sorting never moves a borrowed endpoint.
    crossing_points.sort_unstable_by_key(|site| site.id);
    crossing_points.dedup_by_key(|site| site.id);
    let point_count = projected.len().checked_add(crossing_points.len()).ok_or(
        HypermeshError::CapacityOverflow {
            operation: "face projected point schedule",
        },
    )?;
    if let Some(schedule) = &mut retained_schedule {
        reserve_more(
            &mut schedule.point_queries,
            crossing_points.len(),
            "face retained point orientation schedule",
        )?;
        schedule.point_queries.extend(
            crossing_points
                .iter()
                .map(|site| hyperlimit::line2_orientation_query(&site.point)),
        );
    }

    // Line identities have served crossing construction by this point. CDT
    // consumes only the unique canonical endpoint pairs, kept sorted here.
    let mut split_edges = reserved(authored.len(), "face split constraint schedule")?;
    let mut on_segment = reserved(point_count, "face constraint point schedule")?;
    // Points on each authored line, decided or known by construction, for the
    // triangulation: constraints on one named line share one set.
    let mut collinear = FaceCollinearSets::default();
    for (constraint_index, constraint) in authored.iter().enumerate() {
        on_segment.clear();
        // Authored endpoints define this exact closed segment. Seed them
        // directly and reserve policy-aware incidence tests for other points
        // that may split it through crossings, contacts, or overlaps.
        on_segment.extend_from_slice(&constraint.endpoints);
        let line = authored_line(constraint_index);
        let set = match incidence {
            Some(_) => Some(collinear.open(line, constraint.endpoints)?),
            None => None,
        };
        let segment = projected_segment(&projected, constraint.endpoints)?;
        for (projected_index, projected_point) in
            ordered_projected_points(&projected, &crossing_points)
        {
            if constraint.endpoints.contains(&projected_point.id) {
                continue;
            }
            let on_line = match (incidence, line) {
                (Some(incidence), Some(line)) => {
                    incidence.point_on_line(arena, projected_point.id, line, face_class)
                }
                _ => false,
            };
            let location = planar_point_segment_location(
                decisions,
                segment,
                &projected_point.point,
                on_line,
                retained_schedule
                    .as_ref()
                    .map(|schedule| &schedule.lines[constraint_index].orientation),
                retained_schedule
                    .as_ref()
                    .map(|schedule| &schedule.point_queries[projected_index]),
            )?;
            if let Some(set) = set
                && location != hyperlimit::PointSegmentLocation::OffLine
            {
                collinear.insert(set, projected_point.id)?;
            }
            if location.is_on_segment() {
                on_segment.push(projected_point.id);
            }
        }
        sort_point_ids_on_segment(
            decisions,
            [&projected, &crossing_points],
            constraint.endpoints,
            &mut on_segment,
        )?;
        for pair in on_segment.windows(2) {
            let edge = sorted_edge([pair[0], pair[1]]);
            if edge[0] != edge[1] {
                insert_sorted_edge(&mut split_edges, edge)?;
            }
        }
    }
    drop(retained_schedule);

    let mut boundary_edges = [
        sorted_edge([boundary[0], boundary[1]]),
        sorted_edge([boundary[1], boundary[2]]),
        sorted_edge([boundary[2], boundary[0]]),
    ];
    boundary_edges.sort_unstable();
    let only_source_boundary = point_count == boundary.len()
        && split_edges.len() == boundary_edges.len()
        && split_edges.as_slice() == boundary_edges;
    #[cfg(test)]
    let contacts = {
        let mut contacts = work.contacts.clone();
        contacts.sort_unstable();
        contacts.dedup();
        contacts
    };
    if only_source_boundary {
        return Ok(FaceResult {
            triangles: triangulate_convex_boundary(boundary)?,
            #[cfg(test)]
            constraints: boundary_edges.to_vec(),
            #[cfg(test)]
            contacts,
        });
    }

    point_ids.clear();
    reserve_exact(&mut point_ids, point_count, "face triangulation point IDs")?;
    let mut points = reserved(point_count, "face triangulation points")?;
    for (_, projected_point) in ordered_projected_points(projected, crossing_points) {
        point_ids.push(projected_point.id);
        points.push(projected_point.point);
    }
    let mut constraints = reserved(split_edges.len(), "face triangulation constraints")?;
    for edge in &split_edges {
        let from = point_ids.binary_search(&edge[0]).map_err(|_| {
            HypermeshError::SurfaceArrangementFailed {
                reason: "face constraint start is absent from the projected point schedule",
            }
        })?;
        let to = point_ids.binary_search(&edge[1]).map_err(|_| {
            HypermeshError::SurfaceArrangementFailed {
                reason: "face constraint end is absent from the projected point schedule",
            }
        })?;
        constraints.push(hypertri::Constraint::new(from, to));
    }
    let context = hypertri::TriangulationContext::new(decisions.policy());
    let facts = collinear.triangulation_facts(&point_ids, decisions.certainty())?;
    let outcome = hypertri::cdt::constrained_triangulation_convex_hull_with_collinear_facts(
        &context,
        &points,
        &constraints,
        &facts,
    )
    .map_err(map_triangulation_error)?;
    decisions.absorb(match outcome.certainty {
        hypertri::TriangulationCertainty::Certified => MeshCertainty::Certified,
        hypertri::TriangulationCertainty::Approximate512Consumed => {
            MeshCertainty::Approximate512Consumed
        }
    });
    let source_positive = source_projection_is_positive(decisions, &point_ids, &points, boundary)?;
    let mut triangles = reserved(outcome.value.len(), "surface arrangement face triangles")?;
    for triangle in &outcome.value {
        let mut triangle = triangle.map(|vertex| point_ids[vertex]);
        // Hypertri's checked topology entry point returns only strictly
        // positive triangles and has already absorbed every predicate into its
        // outcome certainty. Preserve that exact postcondition instead of
        // repeating one orientation decision per output triangle.
        if !source_positive {
            triangle.swap(1, 2);
        }
        triangles.push(triangle);
    }
    #[cfg(test)]
    let constraints = constraints
        .iter()
        .map(|constraint| sorted_edge([point_ids[constraint.from], point_ids[constraint.to]]))
        .collect::<Vec<_>>();
    Ok(FaceResult {
        triangles,
        #[cfg(test)]
        constraints,
        #[cfg(test)]
        contacts,
    })
}

/// Fan a convex boundary from its first vertex in cyclic order. Fewer than three sites yield no triangle.
/// Reserve the complete triangle row before appending any fan triangles.
fn triangulate_convex_boundary(boundary: &[u32]) -> HypermeshResult<Vec<[u32; 3]>> {
    let mut triangles = reserved(
        boundary.len().saturating_sub(2),
        "surface arrangement face triangles",
    )?;
    for index in 1..boundary.len().saturating_sub(1) {
        triangles.push([boundary[0], boundary[index], boundary[index + 1]]);
    }
    Ok(triangles)
}

/// Find the first nonzero projected boundary turn and return its sign. An entirely flat fan is invalid.
fn source_projection_is_positive(
    decisions: &DecisionContext,
    point_ids: &[u32],
    points: &[hypertri::ExactPoint],
    boundary: &[u32],
) -> HypermeshResult<bool> {
    for index in 1..boundary.len().saturating_sub(1) {
        match planar_orientation(
            decisions,
            triangulation_point(point_ids, points, boundary[0])?,
            triangulation_point(point_ids, points, boundary[index])?,
            triangulation_point(point_ids, points, boundary[index + 1])?,
        )? {
            Classification::Positive => return Ok(true),
            Classification::Negative => return Ok(false),
            Classification::On => {}
        }
    }
    Err(HypermeshError::SurfaceArrangementFailed {
        reason: "source face projection is degenerate",
    })
}

/// Look up a boundary ID in sorted IDs and the parallel coordinate slice.
fn triangulation_point<'point>(
    point_ids: &[u32],
    points: &'point [hypertri::ExactPoint],
    id: u32,
) -> HypermeshResult<&'point hypertri::ExactPoint> {
    point_ids
        .binary_search(&id)
        .ok()
        .and_then(|index| points.get(index))
        .ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "source boundary references an absent triangulation point",
        })
}

/// Merge disjoint, ID-sorted sites in arena order for predicate calls and CDT input.
/// Keep each site's query index in the original-then-crossing storage order.
/// Borrow the runs during splitting and consume them for triangulation.
fn ordered_projected_points<T: std::borrow::Borrow<ProjectedFacePoint>>(
    original: impl IntoIterator<Item = T, IntoIter: ExactSizeIterator>,
    crossings: impl IntoIterator<Item = T>,
) -> impl Iterator<Item = (usize, T)> {
    let original = original.into_iter();
    let mut second = (original.len()..).zip(crossings).peekable();
    let mut first = original.enumerate().peekable();
    std::iter::from_fn(move || match (first.peek(), second.peek()) {
        (Some((_, a)), Some((_, b))) if b.borrow().id < a.borrow().id => second.next(),
        (Some(_), _) => first.next(),
        _ => second.next(),
    })
}

/// Resolve a site in the sorted original and crossing runs or reject an absent ID.
fn projected_face_point(
    points: [&[ProjectedFacePoint]; 2],
    id: u32,
) -> HypermeshResult<&hypertri::ExactPoint> {
    points
        .into_iter()
        .find_map(|run| {
            run.binary_search_by_key(&id, |point| point.id)
                .ok()
                .map(|index| &run[index].point)
        })
        .ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "face constraint references an absent projected point",
        })
}

/// Resolve both source endpoint IDs to coordinates in the current sorted projection.
fn projected_segment(
    points: &[ProjectedFacePoint],
    endpoints: [u32; 2],
) -> HypermeshResult<[&hypertri::ExactPoint; 2]> {
    projected_segment_at(points, projected_segment_indices(points, endpoints)?)
}

/// Find both positions of a constraint in the sorted projection before the crossing pass.
fn projected_segment_indices(
    points: &[ProjectedFacePoint],
    endpoints: [u32; 2],
) -> HypermeshResult<[usize; 2]> {
    let point = |id| {
        points
            .binary_search_by_key(&id, |point| point.id)
            .map_err(|_| HypermeshError::SurfaceArrangementFailed {
                reason: "face constraint endpoint is absent from projected points",
            })
    };
    Ok([point(endpoints[0])?, point(endpoints[1])?])
}

/// Borrow the two projected coordinates at previously resolved table indices.
fn projected_segment_at(
    points: &[ProjectedFacePoint],
    indices: [usize; 2],
) -> HypermeshResult<[&hypertri::ExactPoint; 2]> {
    let point = |index: usize| {
        points.get(index).map(|point| &point.point).ok_or(
            HypermeshError::SurfaceArrangementFailed {
                reason: "face constraint endpoint index is outside projected points",
            },
        )
    };
    Ok([point(indices[0])?, point(indices[1])?])
}

/// Compile a face's lines and queries against one immutable projection.
/// Propagate missing endpoints and storage refusals before publishing either table.
fn projected_schedule<'a>(
    points: &'a [ProjectedFacePoint],
    constraints: &[RawConstraint],
) -> HypermeshResult<RetainedProjectedSchedule<'a>> {
    let mut lines = reserved(constraints.len(), "face retained line orientation schedule")?;
    for constraint in constraints {
        let endpoint_indices = projected_segment_indices(points, constraint.endpoints)?;
        let [a, b] = projected_segment_at(points, endpoint_indices)?;
        lines.push(RetainedProjectedLine {
            endpoint_indices,
            orientation: hyperlimit::line2_orientation(a, b),
        });
    }
    let mut point_queries = reserved(points.len(), "face retained point orientation schedule")?;
    point_queries.extend(
        points
            .iter()
            .map(|p| hyperlimit::line2_orientation_query(&p.point)),
    );
    Ok(RetainedProjectedSchedule {
        lines,
        point_queries,
    })
}

/// Borrow orientation inputs for both previously located endpoints, checking their table bounds.
fn projected_line_queries_at<'a>(
    queries: &'a [hyperlimit::Line2OrientationQuery<'a>],
    indices: [usize; 2],
) -> HypermeshResult<[&'a hyperlimit::Line2OrientationQuery<'a>; 2]> {
    let query = |index: usize| {
        queries
            .get(index)
            .ok_or(HypermeshError::SurfaceArrangementFailed {
                reason: "face line query index is outside projected points",
            })
    };
    Ok([query(indices[0])?, query(indices[1])?])
}

/// Construct the projected site after the face constraints straddle each other.
/// Preserve arithmetic failures and consume the denominator decision before
/// lifting the point. Only certified parallelism contradicts a proper crossing.
/// A terminal zero cannot establish that inconsistency.
fn face_crossing_point(
    decisions: &DecisionContext,
    [a, b]: [&hypertri::ExactPoint; 2],
    [c, d]: [&hypertri::ExactPoint; 2],
) -> HypermeshResult<hypertri::ExactPoint> {
    let outcome = hyperlimit::intersect_supporting_lines2(a, b, c, d, decisions.policy()).map_err(
        |source| HypermeshError::Scalar {
            operation: "projected face constraint intersection",
            source,
        },
    )?;
    let qualified = matches!(
        outcome,
        hyperlimit::PredicateOutcome::Decided {
            certainty: hyperlimit::Certainty::Approximate,
            ..
        }
    );
    decisions
        .decide(outcome, "projected face constraint intersection")?
        .ok_or(if qualified {
            HypermeshError::PredicateUndecided {
                predicate: "proper face crossing with an approximately zero line determinant",
                refinement: None,
            }
        } else {
            HypermeshError::SurfaceArrangementFailed {
                reason: "proper face constraints have no intersection point",
            }
        })
}

/// Require strict opposite orientations on both supporting lines. Test the right endpoints
/// first and stop if they do not straddle the left line. Contacts and overlaps are handled
/// separately. Optional schedules must correspond to the same lines and endpoint order.
fn segments_properly_cross(
    decisions: &DecisionContext,
    left: [&hypertri::ExactPoint; 2],
    left_orientation: Option<&hyperlimit::Line2Orientation<&hypertri::ExactPoint>>,
    left_queries: Option<[&hyperlimit::Line2OrientationQuery<'_>; 2]>,
    right: [&hypertri::ExactPoint; 2],
    right_orientation: Option<&hyperlimit::Line2Orientation<&hypertri::ExactPoint>>,
    right_queries: Option<[&hyperlimit::Line2OrientationQuery<'_>; 2]>,
) -> HypermeshResult<bool> {
    let opposite = |first, second| {
        matches!(
            (first, second),
            (Classification::Negative, Classification::Positive)
                | (Classification::Positive, Classification::Negative)
        )
    };
    let right_sides = [
        planar_orientation_with_line(
            decisions,
            left,
            right[0],
            left_orientation,
            right_queries.map(|queries| queries[0]),
        )?,
        planar_orientation_with_line(
            decisions,
            left,
            right[1],
            left_orientation,
            right_queries.map(|queries| queries[1]),
        )?,
    ];
    if !opposite(right_sides[0], right_sides[1]) {
        return Ok(false);
    }
    let left_sides = [
        planar_orientation_with_line(
            decisions,
            right,
            left[0],
            right_orientation,
            left_queries.map(|queries| queries[0]),
        )?,
        planar_orientation_with_line(
            decisions,
            right,
            left[1],
            right_orientation,
            left_queries.map(|queries| queries[1]),
        )?,
    ];
    Ok(opposite(left_sides[0], left_sides[1]))
}

/// Whether construction puts an endpoint of either constraint on the other's
/// line, or both on one line.
fn constraints_meet_by_construction(
    incidence: &ArrangementIncidence<'_>,
    arena: &ArrangementPointArena,
    face_class: Option<u32>,
    endpoints: [[u32; 2]; 2],
    lines: [Option<ArrangementLine>; 2],
) -> bool {
    if lines[0].is_some() && lines[0] == lines[1] {
        return true;
    }
    (0..2).any(|side| {
        lines[side].is_some_and(|line| {
            endpoints[1 - side]
                .iter()
                .any(|&point| incidence.point_on_line(arena, point, line, face_class))
        })
    })
}

/// Locate `point` relative to the closed segment `edge`. When construction
/// already puts the point on the segment's line, only its position along the
/// line is decided.
fn planar_point_segment_location(
    decisions: &DecisionContext,
    edge: [&hypertri::ExactPoint; 2],
    point: &hypertri::ExactPoint,
    on_line: bool,
    orientation: Option<&hyperlimit::Line2Orientation<&hypertri::ExactPoint>>,
    query: Option<&hyperlimit::Line2OrientationQuery<'_>>,
) -> HypermeshResult<hyperlimit::PointSegmentLocation> {
    let outcome = if on_line {
        hyperlimit::classify_point_segment_with_known_orientation(
            edge[0],
            edge[1],
            point,
            hyperlimit::PredicateOutcome::decided(
                hyperlimit::Sign::Zero,
                hyperlimit::Certainty::Exact,
                hyperlimit::Escalation::Structural,
            ),
            decisions.policy(),
        )
    } else {
        match (orientation, query) {
            (Some(orientation), Some(query)) => {
                hyperlimit::classify_point_segment_with_orientation_and_query(
                    orientation,
                    query,
                    decisions.policy(),
                )
            }
            (Some(orientation), None) => hyperlimit::classify_point_segment_with_orientation(
                orientation,
                point,
                decisions.policy(),
            ),
            (None, _) => {
                hyperlimit::classify_point_segment(edge[0], edge[1], point, decisions.policy())
            }
        }
    };
    decisions.decide(outcome, "surface arrangement point on segment")
}

/// Points of one face known to lie on each authored line, by decision or by
/// construction. Constraints on one named line share a set; a constraint
/// whose line has no name has its own.
#[derive(Default)]
struct FaceCollinearSets {
    /// Map a known supporting line to the set shared by its constraints.
    named: Vec<(ArrangementLine, usize)>,
    /// Sorted distinct source point IDs for each named or anonymous line.
    sets: Vec<Vec<u32>>,
}

impl FaceCollinearSets {
    /// Reuse a named line or start a fresh set and insert the two endpoints.
    /// A reservation failure leaves the names and point memberships unchanged.
    fn open(
        &mut self,
        line: Option<ArrangementLine>,
        endpoints: [u32; 2],
    ) -> HypermeshResult<usize> {
        let existing = line.and_then(|line| {
            self.named
                .iter()
                .find(|(named, _)| *named == line)
                .map(|&(_, set)| set)
        });
        // Reserve both memberships before publishing either one. When the
        // row is new, its name and storage must also be ready together.
        let operation = "face collinear point sets";
        let set = if let Some(set) = existing {
            let points = &mut self.sets[set];
            if points.capacity() - points.len() < 2 {
                let [a, b] = endpoints;
                let additional = usize::from(points.binary_search(&a).is_err())
                    + usize::from(a != b && points.binary_search(&b).is_err());
                reserve_more(points, additional, operation)?;
            }
            set
        } else {
            reserve_more(&mut self.sets, 1, operation)?;
            if line.is_some() {
                reserve_more(&mut self.named, 1, operation)?;
            }
            let mut points = Vec::new();
            reserve_more(&mut points, 2, operation)?;
            let set = self.sets.len();
            self.sets.push(points);
            if let Some(line) = line {
                self.named.push((line, set));
            }
            set
        };
        for point in endpoints {
            self.insert(set, point)?;
        }
        Ok(set)
    }

    /// Insert the source ID in sorted order, reserving only for a new membership.
    fn insert(&mut self, set: usize, point: u32) -> HypermeshResult<()> {
        let points = &mut self.sets[set];
        if let Err(index) = points.binary_search(&point) {
            reserve_more(points, 1, "face collinear point sets")?;
            points.insert(index, point);
        }
        Ok(())
    }

    /// The sets of three or more points as triangulation facts over the
    /// sorted triangulation point IDs, with the certainty of every decision
    /// the operation has consumed so far.
    fn triangulation_facts(
        &self,
        point_ids: &[u32],
        certainty: MeshCertainty,
    ) -> HypermeshResult<hypertri::cdt::CollinearPointFacts> {
        let mut facts = hypertri::cdt::CollinearPointFacts::new(match certainty {
            MeshCertainty::Certified => hypertri::TriangulationCertainty::Certified,
            MeshCertainty::Approximate512Consumed => {
                hypertri::TriangulationCertainty::Approximate512Consumed
            }
        });
        let mut indices = Vec::new();
        for set in self.sets.iter().filter(|set| set.len() >= 3) {
            indices.clear();
            reserve_more(&mut indices, set.len(), "face collinear point facts")?;
            for point in set {
                indices.push(point_ids.binary_search(point).map_err(|_| {
                    HypermeshError::SurfaceArrangementFailed {
                        reason: "collinear face point is absent from the triangulation points",
                    }
                })?);
            }
            facts.push_line(&indices).map_err(map_triangulation_error)?;
        }
        Ok(facts)
    }
}

/// Classify a point against an oriented segment’s supporting line under the operation
/// policy. Reuse the line and, when present, its point query. Without a prepared line
/// evaluate the planar orientation directly. Left is positive and right is negative.
fn planar_orientation_with_line(
    decisions: &DecisionContext,
    edge: [&hypertri::ExactPoint; 2],
    point: &hypertri::ExactPoint,
    orientation: Option<&hyperlimit::Line2Orientation<&hypertri::ExactPoint>>,
    query: Option<&hyperlimit::Line2OrientationQuery<'_>>,
) -> HypermeshResult<Classification> {
    let outcome = match (orientation, query) {
        (Some(orientation), Some(query)) => {
            hyperlimit::classify_point_line_with_orientation_and_query(
                orientation,
                query,
                decisions.policy(),
            )
        }
        (Some(orientation), None) => {
            hyperlimit::classify_point_line_with_orientation(orientation, point, decisions.policy())
        }
        (None, _) => return planar_orientation(decisions, edge[0], edge[1], point),
    };
    let side = decisions.decide(outcome, "surface arrangement retained line orientation")?;
    Ok(match side {
        hyperlimit::LineSide::Right => Classification::Negative,
        hyperlimit::LineSide::On => Classification::On,
        hyperlimit::LineSide::Left => Classification::Positive,
    })
}

/// Stably insertion-sort IDs of known segment points in increasing projected x, or y when
/// the endpoints agree in x. The result need not follow the authored traversal. Resolve
/// IDs in the two sorted runs and propagate any failed comparison before the caller
/// forms subedges.
fn sort_point_ids_on_segment(
    decisions: &DecisionContext,
    points: [&[ProjectedFacePoint]; 2],
    edge: [u32; 2],
    indices: &mut [u32],
) -> HypermeshResult<()> {
    let use_x = !compare_real_decision(
        decisions,
        &projected_face_point(points, edge[0])?.x,
        &projected_face_point(points, edge[1])?.x,
    )?
    .is_eq();
    for index in 1..indices.len() {
        let mut cursor = index;
        while cursor > 0 {
            let left = projected_face_point(points, indices[cursor])?;
            let right = projected_face_point(points, indices[cursor - 1])?;
            let ordering = if use_x {
                compare_real_decision(decisions, &left.x, &right.x)?
            } else {
                compare_real_decision(decisions, &left.y, &right.y)?
            };
            if !ordering.is_lt() {
                break;
            }
            indices.swap(cursor, cursor - 1);
            cursor -= 1;
        }
    }
    Ok(())
}

/// Decide the sign of the oriented double area in the face chart. Use Hyperlimit’s
/// orientation predicate and retain the policy receipt or surface the undecided predicate.
fn planar_orientation(
    decisions: &DecisionContext,
    a: &hypertri::ExactPoint,
    b: &hypertri::ExactPoint,
    c: &hypertri::ExactPoint,
) -> HypermeshResult<Classification> {
    let sign = decisions.decide(
        hyperlimit::orient2(a, b, c, decisions.policy()),
        "surface arrangement orientation",
    )?;
    Ok(match sign {
        hyperlimit::Sign::Negative => Classification::Negative,
        hyperlimit::Sign::Zero => Classification::On,
        hyperlimit::Sign::Positive => Classification::Positive,
    })
}

/// Whether projection is required to publish the face or only to simplify its boundary.
pub(crate) enum ProjectionPurpose {
    /// A changed face needs one invertible chart to include its contacts and cuts.
    Corefinement,
    /// Optional vertex removal keeps the original fan on the first undecided sign.
    Reduction,
}

/// Prefer a visibly nonzero rational component, then try signs in Cartesian order.
/// Dropping axis i is invertible on the support whenever its normal component
/// is nonzero. For corefinement a later witness therefore suffices even if an
/// earlier sign is unknown. Preserve that error if no component works. A consumed
/// approximate classification stays in the shared receipt.
pub(crate) fn projection_axis(
    decisions: &DecisionContext,
    plane: &Plane,
    purpose: ProjectionPurpose,
) -> HypermeshResult<usize> {
    let normal = [&plane.normal.x, &plane.normal.y, &plane.normal.z];
    if let Some(axis) = normal.iter().position(|component| {
        component
            .exact_rational_ref()
            .is_some_and(|value| !value.is_zero())
    }) {
        return Ok(axis);
    }
    let mut blocker = None;
    for (axis, component) in normal.into_iter().enumerate() {
        match classify_real(decisions, component) {
            Ok(Classification::On) => {}
            Ok(_) => return Ok(axis),
            Err(error @ HypermeshError::PredicateUndecided { .. })
                if matches!(purpose, ProjectionPurpose::Corefinement) =>
            {
                blocker.get_or_insert(error);
            }
            Err(error) => return Err(error),
        }
    }
    Err(blocker.unwrap_or(HypermeshError::SurfaceArrangementFailed {
        reason: "source face has a zero support normal",
    }))
}

/// Return the two Cartesian axes in increasing order after dropping x, y or z. An index
/// outside the three spatial axes supplies no chart.
pub(crate) fn projection_axes(dropped: usize) -> Option<[usize; 2]> {
    match dropped {
        0 => Some([1, 2]),
        1 => Some([0, 2]),
        2 => Some([0, 1]),
        _ => None,
    }
}

/// Borrow x or y for indices zero and one. Other indices select z. Callers supply only the
/// three indices of a validated chart.
fn point_axis(point: &Point3, axis: usize) -> &Real {
    match axis {
        0 => &point.x,
        1 => &point.y,
        _ => &point.z,
    }
}

/// Clone the two selected coordinates into the planar triangulation kernel in chart order.
/// Callers select the axes with [`projection_axes`] and retain the source plane for
/// lifting crossings.
pub(crate) fn project_point(point: &Point3, [u, v]: [usize; 2]) -> hypertri::ExactPoint {
    hypertri::ExactPoint::new(point_axis(point, u).clone(), point_axis(point, v).clone())
}

/// Recover the dropped coordinate by solving the support plane equation for it. Check
/// chart order before indexing the normal. Preserve the scalar cause of a failed division
/// in [`HypermeshError::TriangulationScalar`]. The caller verifies support incidence after
/// lifting.
fn lift_planar_point(
    point: &hypertri::ExactPoint,
    plane: &Plane,
    dropped: usize,
    [u, v]: [usize; 2],
) -> HypermeshResult<Point3> {
    if projection_axes(dropped) != Some([u, v]) {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "source face projection axis is invalid",
        });
    }
    let normal = [&plane.normal.x, &plane.normal.y, &plane.normal.z];
    let one = Real::one();
    let numerator = Real::signed_product_sum(
        [false; 3],
        [
            [normal[u], &point.x],
            [normal[v], &point.y],
            [&plane.offset, &one],
        ],
    );
    let coordinate = (numerator / normal[dropped]).map_err(HypermeshError::TriangulationScalar)?;
    Ok(match dropped {
        0 => Point3::new(coordinate, point.x.clone(), point.y.clone()),
        1 => Point3::new(point.x.clone(), coordinate, point.y.clone()),
        _ => Point3::new(point.x.clone(), point.y.clone(), coordinate),
    })
}

/// Carry predicate names and refinement requests, scalar causes, count limits and reservation causes
/// across the planar triangulation boundary. Retain input, capability and ear
/// selection failures with the original Hypertri error and its source chain.
pub(crate) fn map_triangulation_error(error: hypertri::Error) -> HypermeshError {
    match error {
        hypertri::Error::ReservationFailed { operation, source } => {
            HypermeshError::ReservationFailed { operation, source }
        }
        hypertri::Error::CollinearLineCountOverflow => HypermeshError::CapacityOverflow {
            operation: "collinear line count",
        },
        hypertri::Error::EarcutCounterOverflow => HypermeshError::CapacityOverflow {
            operation: "earcut diagnostic count",
        },
        hypertri::Error::Scalar(problem) => HypermeshError::TriangulationScalar(problem),
        hypertri::Error::PredicateUndecided {
            predicate,
            refinement,
        } => HypermeshError::PredicateUndecided {
            predicate,
            refinement,
        },
        cause @ (hypertri::Error::InvalidInput { .. }
        | hypertri::Error::InvalidRingIndex(_)
        | hypertri::Error::InvalidSimplex(_)
        | hypertri::Error::NoEarFound
        | hypertri::Error::UnsupportedFeature { .. }) => HypermeshError::Triangulation(cause),
    }
}

/// Canonicalize a pair of point IDs for undirected constraint or edge lookup. Keep
/// traversal and sheet orientation separately.
fn sorted_edge(mut edge: [u32; 2]) -> [u32; 2] {
    edge.sort_unstable();
    edge
}

/// One corefinement and radial cell complex shared by all output roots.
pub(crate) struct ExactSurfaceArrangement {
    /// Shared exact points and per-face triangle storage.
    corefinement: SurfaceCorefinement,
    /// Facet incidences and winding rows used for boundary selection.
    cells: SurfaceCellComplex,
    /// Source support relations available for reduction and certified reuse.
    planes: SourcePlaneClasses,
}

/// Intersect candidate source faces, subdivide constraints, then assemble the radial cells.
/// The same decision context carries all consumed predicate qualifications.
pub(crate) fn build_surface_arrangement(
    decisions: &DecisionContext,
    polygons: &[ConvexPolygon],
    certified_embedded_inputs: &[bool],
    retained_plane_classes: &[Option<std::sync::Arc<RetainedPlaneClasses>>],
    source_vertex_count: usize,
) -> HypermeshResult<ExactSurfaceArrangement> {
    let source_bvh = ExactBvh::build_for_query_hierarchy_decision(decisions, polygons)?;
    let mut graph = crate::intersection::pairwise_intersections_by_polygon_from_bvh(
        decisions,
        polygons,
        certified_embedded_inputs,
        &source_bvh.hierarchy,
    )?;
    let source_bvh = source_bvh.compact()?;
    // Plane classes join coplanar faces before corefinement, which takes
    // incidences on one plane from either face's construction identities.
    let planes = SourcePlaneClasses::new(
        polygons,
        graph.take_face_pair_facts(),
        retained_plane_classes,
    )?;
    let corefinement = corefine_surface(
        decisions,
        polygons,
        &graph,
        source_vertex_count,
        &planes,
        retained_plane_classes,
    )?;
    drop(graph);
    let cells = assemble_surface_cells(
        decisions,
        polygons,
        &corefinement,
        planes.radially_separated(),
        Some(&planes),
        &source_bvh,
    )?;
    Ok(ExactSurfaceArrangement {
        corefinement,
        cells,
        planes,
    })
}

impl ExactSurfaceArrangement {
    /// Evaluate the requested roots against this arrangement and assemble a shared output batch.
    pub(crate) fn materialize_program(
        &self,
        decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
        program: BooleanProgram<'_>,
    ) -> HypermeshResult<BooleanMeshBatch> {
        match program {
            BooleanProgram::Operation(operation) => {
                let mut classifications =
                    reserved(self.cells.facets.len(), "surface output classifications")?;
                classifications.extend(
                    (0..self.cells.facets.len())
                        .map(|facet| self.cells.facet_classification(facet, operation)),
                );
                materialize_surface_outputs(
                    decisions,
                    polygons,
                    &self.corefinement,
                    &self.cells,
                    &self.planes,
                    1,
                    &classifications,
                    &[false],
                )
            }
            BooleanProgram::Expressions { nodes, roots } => {
                let classifications = self.cells.classify_expressions(nodes, roots)?;
                self.materialize_expression_classifications(decisions, polygons, &classifications)
            }
        }
    }

    /// Test the single-operation classification against the shared program entry point.
    #[cfg(test)]
    fn materialize_operation(
        &self,
        decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
        operation: crate::winding::BooleanOp,
    ) -> HypermeshResult<BooleanMeshBatch> {
        let mut classifications =
            reserved(self.cells.facets.len(), "surface output classifications")?;
        classifications.extend(
            (0..self.cells.facets.len())
                .map(|facet| self.cells.facet_classification(facet, operation)),
        );
        self.materialize_classifications(decisions, polygons, &classifications)
    }

    /// Materialize a fixture row with a bounded exterior, including deliberately malformed rows.
    #[cfg(test)]
    fn materialize_classifications(
        &self,
        decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
        classifications: &[i8],
    ) -> HypermeshResult<BooleanMeshBatch> {
        materialize_surface_outputs(
            decisions,
            polygons,
            &self.corefinement,
            &self.cells,
            &self.planes,
            1,
            classifications,
            &[false],
        )
    }

    /// Check the facet stride before materializing the root-major selections and their exterior flags.
    fn materialize_expression_classifications(
        &self,
        decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
        classifications: &ExpressionClassifications,
    ) -> HypermeshResult<BooleanMeshBatch> {
        if classifications.facet_count != self.cells.facets.len() {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface expression classifications and facets differ",
            });
        }
        materialize_surface_outputs(
            decisions,
            polygons,
            &self.corefinement,
            &self.cells,
            &self.planes,
            classifications.expression_count,
            &classifications.classifications,
            &classifications.exterior_inside,
        )
    }
}

/// Certify and reduce each oriented selection, then compact the vertices used by any result.
/// Carry an oriented source for each triangle and each root’s exterior truth. Retain plane
/// classes only for a certified operation. The batch is published after all roots finish.
fn materialize_surface_outputs(
    decisions: &DecisionContext,
    polygons: &[ConvexPolygon],
    surface: &SurfaceCorefinement,
    cells: &SurfaceCellComplex,
    planes: &SourcePlaneClasses,
    expression_count: usize,
    classifications: &[i8],
    exterior_inside: &[bool],
) -> HypermeshResult<BooleanMeshBatch> {
    let classification_count = expression_count.checked_mul(cells.facets.len()).ok_or(
        HypermeshError::CapacityOverflow {
            operation: "surface output classification matrix",
        },
    )?;
    if classifications.len() != classification_count {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface output classification matrix has invalid dimensions",
        });
    }
    if exterior_inside.len() != expression_count {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface output exterior classifications have invalid dimensions",
        });
    }
    let mut used = reserved(surface.points.len(), "surface output used points")?;
    used.resize(surface.points.len(), false);
    let mut selected = reserved(expression_count, "surface outputs")?;
    for expression in 0..expression_count {
        let start = expression * cells.facets.len();
        let row = &classifications[start..start + cells.facets.len()];
        let mut triangle_count = 0_usize;
        for &classification in row {
            if !matches!(classification, -1..=1) {
                return Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "surface output classification is invalid",
                });
            }
            triangle_count += usize::from(classification != 0);
        }
        certify_selected_surface_output(decisions, surface, cells, row)?;
        let mut facets = reserved(triangle_count, "surface output triangles")?;
        for (facet_index, (facet, &classification)) in cells.facets.iter().zip(row).enumerate() {
            if classification == 0 {
                continue;
            }
            let mut triangle = facet.vertices;
            if classification == -1 {
                triangle.swap(1, 2);
            }
            let contribution = cells
                .checked_facet_contributions(facet_index)?
                .first()
                .ok_or(HypermeshError::SurfaceArrangementFailed {
                    reason: "surface output facet has no source contribution",
                })?;
            if !matches!(contribution.orientation, -1 | 1) {
                return Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "surface output contribution orientation is invalid",
                });
            }
            let polygon = polygons.get(contribution.face as usize).ok_or(
                HypermeshError::SurfaceArrangementFailed {
                    reason: "surface output contribution references an absent face",
                },
            )?;
            facets.push(OutputFacet {
                vertices: triangle,
                source: TriangleSource {
                    mesh: polygon.mesh_index,
                    triangle: polygon.polygon_index,
                    orientation: classification * contribution.orientation,
                },
                face: contribution.face,
            });
        }
        // The certified selection is closed. Reduction keeps its set,
        // closure, orientation and embedding while dropping the vertices that
        // the set does not need.
        let facets = reduce_output_facets(
            &surface.points,
            surface.older_points.as_deref(),
            polygons,
            planes,
            facets,
        )?;
        for facet in &facets {
            for &point in &facet.vertices {
                *used.get_mut(point as usize).ok_or(
                    HypermeshError::SurfaceArrangementFailed {
                        reason: "surface output facet references an absent point",
                    },
                )? = true;
            }
        }
        selected.push(facets);
    }

    let vertex_count = used.iter().filter(|is_used| **is_used).count();
    let mut vertices = reserved(vertex_count, "surface output vertices")?;
    let mut remap = reserved(surface.points.len(), "surface output vertex remap")?;
    remap.resize(surface.points.len(), u32::MAX);
    for (point, (source, is_used)) in surface.points.iter().zip(&used).enumerate() {
        if !is_used {
            continue;
        }
        remap[point] = compact_len(vertices.len(), "surface output vertex IDs")?;
        vertices.push(source.clone());
    }
    share_equal_output_coordinates(&mut vertices);

    // Retained plane classes are strict facts. Record them only when no
    // decision of this operation consumed the approximate terminal.
    let retain_planes = decisions.certainty() == MeshCertainty::Certified;
    let mut outputs = reserved(expression_count, "surface outputs")?;
    let mut plane_classes = reserved(expression_count, "surface outputs")?;
    for (facets, &exterior_inside) in selected.iter().zip(exterior_inside) {
        let mut triangles = reserved(facets.len(), "surface output triangles")?;
        let mut sources = reserved(facets.len(), "surface output provenance")?;
        for facet in facets {
            let triangle = facet
                .vertices
                .map(|point| remap_output_vertex(&remap, point, vertex_count));
            let [a, b, c] = triangle;
            triangles.push([a?, b?, c?]);
            sources.push(facet.source);
        }
        outputs.push(BooleanMeshResult {
            triangles,
            sources,
            exterior_inside,
        });
        plane_classes.push(if retain_planes {
            retained_plane_classes(planes, polygons, facets)?
        } else {
            None
        });
    }
    Ok(BooleanMeshBatch::from_arrangement(
        vertices,
        outputs,
        crate::ConstructionEvidence::DECLARED_COORDINATES
            .with_predicate_certainty(decisions.certainty()),
        decisions.certainty(),
        plane_classes,
    ))
}

/// Resolve one selected source point to a compact vertex of the shared batch.
/// Unused rows start at the all-ones ID. If the arena spans every `u32` ID,
/// every addressable source row was selected, so that ID denotes a real vertex.
fn remap_output_vertex(remap: &[u32], point: u32, vertex_count: usize) -> HypermeshResult<u32> {
    remap
        .get(point as usize)
        .copied()
        .filter(|&output| (output as usize) < vertex_count)
        .ok_or(HypermeshError::SurfaceArrangementFailed {
            reason: "surface output point has no compact vertex",
        })
}

/// Check facet signs, geometric nondegeneracy, unique vertex triples and directed edge balance.
/// A balanced edge may have more than two uses. The empty selection passes. Required signs
/// use the caller’s policy, and checked table reservations preserve their native causes.
fn certify_selected_surface_output(
    decisions: &DecisionContext,
    surface: &SurfaceCorefinement,
    cells: &SurfaceCellComplex,
    classifications: &[i8],
) -> HypermeshResult<BooleanMeshClosureEvidence> {
    if classifications.len() != cells.facets.len() {
        return Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface output classifications and facets differ",
        });
    }
    let mut selected_count = 0_usize;
    for &classification in classifications {
        if !matches!(classification, -1..=1) {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output classification is invalid",
            });
        }
        selected_count = selected_count
            .checked_add(usize::from(classification != 0))
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "surface output certificate facets",
            })?;
    }
    let mut triangles = StorageHashMap::<[u32; 3], ()>::default();
    reserve_entries(
        &mut triangles,
        selected_count,
        "surface output triangle certificate",
    )?;
    let expected_edges = selected_count
        .checked_add(selected_count / 2)
        .and_then(|edges| edges.checked_add(selected_count & 1))
        .ok_or(HypermeshError::CapacityOverflow {
            operation: "surface output edge certificate",
        })?;
    let mut edges = StorageHashMap::<[u32; 2], [u32; 2]>::default();
    reserve_entries(
        &mut edges,
        expected_edges,
        "surface output edge certificate",
    )?;
    for (facet, &classification) in cells.facets.iter().zip(classifications) {
        if classification == 0 {
            continue;
        }
        let triangle = facet.vertices;
        let [a, b, c] = triangle.map(|point| {
            surface
                .points
                .get(point as usize)
                .ok_or(HypermeshError::SurfaceArrangementFailed {
                    reason: "surface output facet references an absent point",
                })
        });
        let [a, b, c] = [a?, b?, c?];
        if triangle[0] == triangle[1]
            || triangle[1] == triangle[2]
            || triangle[0] == triangle[2]
            || !Plane::decide_points_are_nondegenerate(decisions, a, b, c)?
        {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output contains a degenerate triangle",
            });
        }
        let mut triangle_key = triangle;
        triangle_key.sort_unstable();
        if triangles.insert(triangle_key, ()).is_some() {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output contains duplicate triangle geometry",
            });
        }
        let mut oriented = triangle;
        if classification == -1 {
            oriented.swap(1, 2);
        }
        for edge in [
            [oriented[0], oriented[1]],
            [oriented[1], oriented[2]],
            [oriented[2], oriented[0]],
        ] {
            let canonical = sorted_edge(edge);
            if edges.len() == edges.capacity() && !edges.contains_key(&canonical) {
                reserve_entries(&mut edges, 1, "surface output edge certificate")?;
            }
            let uses = edges.entry(canonical).or_default();
            let direction = usize::from(edge != canonical);
            uses[direction] =
                uses[direction]
                    .checked_add(1)
                    .ok_or(HypermeshError::CapacityOverflow {
                        operation: "surface output edge multiplicity",
                    })?;
        }
    }

    let mut evidence = BooleanMeshClosureEvidence::default();
    for uses in edges.values() {
        let total = u64::from(uses[0]) + u64::from(uses[1]);
        if total == 1 {
            evidence.boundary_edges += 1;
        } else if total > 2 {
            evidence.non_manifold_edges += 1;
        }
        if uses[0] != uses[1] {
            evidence.unbalanced_edges += 1;
        }
    }
    if !evidence.has_no_boundary() {
        return Err(HypermeshError::OpenOutput {
            boundary_edges: evidence.boundary_edges,
            unbalanced_edges: evidence.unbalanced_edges,
            non_manifold_edges: evidence.non_manifold_edges,
        });
    }
    Ok(evidence)
}

/// Exercise construction identities, constrained face subdivision, radial topology,
/// winding propagation and Boolean selection with exact fixtures and policy and storage
/// failure controls.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::context::MeshContext;
    use crate::intersection::pairwise_intersections_by_polygon;
    use crate::test_support::approximate_convex_triangle;
    use std::collections::{BTreeMap, BTreeSet};

    /// Refuse either incidence table before it is populated. Rebuilding
    /// must bind all three edges and vertices to their source support,
    /// while the same position IDs from a different mesh remain distinct.
    #[test]
    fn support_incidence_refusals_keep_the_original_plane_class() {
        let polygons = [triangle(
            [p(0, 0, 0), p(2, 0, 0), p(0, 2, 0)],
            0,
            0,
            [3, 7, 11],
        )];
        let planes = SourcePlaneClasses::new(&polygons, Default::default(), &[]).unwrap();
        let build = || ArrangementIncidence::new(&polygons, &planes);
        for skip in 0..2 {
            crate::test_support::assert_refusal(
                crate::test_allocation::refuse(None, skip, build),
                "arrangement incidence facts",
            );
            let facts = build().unwrap();
            assert_eq!(facts.vertex_classes, [(0, 3, 0), (0, 7, 0), (0, 11, 0)]);
            assert_eq!(
                facts.edge_classes,
                [(0, [3, 7], 0), (0, [3, 11], 0), (0, [7, 11], 0)]
            );
            assert!(!facts.edge_in_class(1, [3, 7], 0));
            assert!(!facts.edge_in_class(0, [3, 7], 1));
        }
    }

    /// Target the face work row and all three offset arrays of five
    /// disjoint triangles. The test-only contact and constraint tables share
    /// the production offset limit.
    #[test]
    fn support_incidence_refusals_leave_the_source_face_retryable() {
        use std::alloc::Layout;
        let polygons = (0..5)
            .map(|i| {
                let x = 4 * i as i64;
                triangle(
                    [p(x, 0, 0), p(x + 2, 0, 0), p(x, 2, 0)],
                    0,
                    i,
                    [3 * i, 3 * i + 1, 3 * i + 2],
                )
            })
            .collect::<Vec<_>>();
        let decisions = crate::test_support::approximate_decisions();
        let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
        let planes = SourcePlaneClasses::new(&polygons, Default::default(), &[]).unwrap();
        let build = || corefine_surface(&decisions, &polygons, &graph, 15, &planes, &[]);
        let offsets = Layout::array::<u32>(6).unwrap();
        for (layout, skip, operation) in [
            (
                Layout::array::<FaceWork>(5).unwrap(),
                0,
                "surface arrangement face work",
            ),
            (offsets, 0, "surface arrangement face offsets"),
            (offsets, 1, "surface arrangement face offsets"),
            (offsets, 2, "surface arrangement face offsets"),
        ] {
            crate::test_support::assert_refusal(
                crate::test_allocation::refuse(Some(layout), skip, build),
                operation,
            );
            let surface = build().unwrap();
            assert_eq!(surface.face_triangles(0), &[[0, 1, 2]]);
            assert_eq!(surface.face_constraints(0), &[[0, 1], [1, 2], [0, 2]]);
            assert!(surface.face_contacts(0).is_empty());
        }
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    /// Propagating an overlay vertex across an authored edge must retain
    /// the allocator cause. A fresh schedule skips the two boundary ends
    /// and inserts each interior point only once.
    #[test]
    fn support_incidence_refusals_preserve_retained_edge_contacts() {
        let polygons = [triangle(
            [p(0, 0, 0), p(2, 0, 0), p(0, 2, 0)],
            0,
            0,
            [0, 1, 2],
        )];
        let build = || {
            let mut arena = ArrangementPointArena::with_capacity(0).unwrap();
            arena.source_edge_points = [0, 1, 3, 3].map(|point| (0, [0, 1], point)).to_vec();
            arena
        };
        let mut work = [FaceWork {
            boundary: [0, 1, 2],
            ..FaceWork::default()
        }];
        let mut arena = build();
        crate::test_support::assert_refusal(
            crate::test_allocation::refuse(None, 0, || {
                propagate_retained_source_edge_points(&polygons, &mut arena, &mut work)
            }),
            "retained source-edge face schedule",
        );
        assert!(!work[0].is_changed());
        propagate_retained_source_edge_points(&polygons, &mut build(), &mut work).unwrap();
        assert_eq!(work[0].contacts, [3]);
    }

    /// Populate the point remap before refusing the first growth on the
    /// receiving face. Retry from the same unchanged face rows.
    fn retry_face_growth(
        polygons: [ConvexPolygon; 2],
        operation: &str,
    ) -> (ArrangementPointArena, [FaceWork; 2]) {
        let decisions = crate::test_support::approximate_decisions();
        let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
        let mut remap = vec![None; graph.construction_point_count()];
        let mut arena = ArrangementPointArena::with_capacity(8).unwrap();
        let mut work = polygons.each_ref().map(|polygon| FaceWork {
            boundary: add_source_boundary(&decisions, polygon, &mut arena).unwrap(),
            ..FaceWork::default()
        });
        for point in 0..graph.construction_point_count() {
            map_graph_point(&decisions, &graph, &mut remap, &mut arena, point as u32).unwrap();
        }
        crate::test_support::assert_refusal(
            crate::test_allocation::refuse(None, 0, || {
                append_intersection_constraints(
                    &decisions, &polygons, &graph, &mut remap, &mut arena, &mut work,
                )
            }),
            operation,
        );
        assert!(work.iter().all(|row| !row.is_changed()));
        append_intersection_constraints(
            &decisions, &polygons, &graph, &mut remap, &mut arena, &mut work,
        )
        .unwrap();
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        (arena, work)
    }

    /// Refuse the first additional cut on a face after the graph points
    /// have already been transferred. A retry must constrain both faces
    /// to the same pair of vertices and the same two support planes.
    #[test]
    fn support_cut_growth_preserves_both_faces() {
        let polygons = [
            triangle([p(0, 0, 0), p(2, 0, 0), p(0, 2, 0)], 0, 0, [0, 1, 2]),
            triangle([p(1, -1, -1), p(1, 3, -1), p(1, -1, 3)], 1, 1, [0, 1, 2]),
        ];
        let (arena, work) = retry_face_growth(polygons, "surface arrangement face constraints");
        assert_eq!(work[0].constraints.len(), 1);
        assert!(work[0].constraints == work[1].constraints);
        let cut = &work[0].constraints[0];
        assert_eq!(cut.line, pairwise_split_line(0, 1).unwrap());
        let positions = cut.endpoints.map(|id| &arena.points[id as usize]);
        assert!(positions.contains(&&p(1, 0, 0)) && positions.contains(&&p(1, 1, 0)));
    }

    /// Two different meshes share exactly the origin. Retry must register
    /// one contact on each side without introducing a spurious cut.
    #[test]
    fn support_contact_growth_preserves_both_faces() {
        let polygons = [
            triangle([p(0, 0, 0), p(2, 0, 0), p(0, 2, 0)], 0, 0, [0, 1, 2]),
            triangle([p(0, 0, 0), p(0, -1, 1), p(0, -2, 1)], 1, 1, [0, 1, 2]),
        ];
        let (arena, work) = retry_face_growth(polygons, "surface arrangement face contacts");
        for row in work {
            assert!(row.constraints.is_empty());
            assert_eq!(row.contacts, [row.boundary[0]]);
            assert_eq!(arena.points[row.contacts[0] as usize], p(0, 0, 0));
        }
    }

    /// When a class contains a conflicting distinct-plane fact, neither
    /// face can lend its support incidence to another edge or vertex.
    #[test]
    fn support_incidence_rejects_contradictory_classes() {
        let polygons = [
            triangle([p(0, 0, 0), p(2, 0, 0), p(0, 2, 0)], 0, 0, [0, 1, 2]),
            triangle([p(0, 2, 0), p(2, 0, 0), p(2, 2, 0)], 0, 1, [2, 1, 3]),
        ];
        for contradictory in [false, true] {
            let facts = crate::intersection::SourceFacePairFacts {
                coplanar: Box::new([source_face_pair_key(0, 1).unwrap()]),
                distinct_planes: if contradictory {
                    Box::new([source_face_pair_key(0, 1).unwrap()])
                } else {
                    Box::default()
                },
                ..Default::default()
            };
            let planes = SourcePlaneClasses::new(&polygons, facts, &[]).unwrap();
            let incidence = ArrangementIncidence::new(&polygons, &planes).unwrap();
            let name = ArrangementPointIdentity::Construction(ConstructionVertexIdentity::Source {
                mesh: 0,
                vertex: 3,
            });
            assert_eq!(incidence.identity_on_plane(&name, 0), !contradictory);
            assert_eq!(incidence.edge_in_class(0, [2, 3], 0), !contradictory);
            assert_eq!(
                incidence.vertex_classes.len(),
                if contradictory { 0 } else { 4 }
            );
            assert_eq!(
                incidence.edge_classes.len(),
                if contradictory { 0 } else { 5 }
            );
            assert_eq!(
                incidence.plane_class(pairwise_support_identity(1).unwrap().unwrap()),
                (!contradictory).then_some(0)
            );
        }
    }

    /// Balanced stacks must validate the chosen representative, and
    /// cancelled internal cells still need a complete winding row.
    #[test]
    fn facet_rows_reject_missing_winding_cells() {
        let mut scratch = Vec::new();
        for (sides, rows) in [
            ([1, 0, 0, 1], 1),
            ([0, 1, 1, 0], 1),
            ([0, 1, 1, 2], 1),
            ([0, 2, 2, 1], 2),
        ] {
            assert_eq!(
                geometric_facet_outer_cells(&sides, &[0, 0][..rows], 1, &[0], &mut scratch),
                Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "surface geometric facet references an absent winding cell"
                })
            );
        }
    }

    /// A compact ID can fit usize while the exclusive row end overflows.
    /// Check either side, including the last legal ID on the wider host.
    #[test]
    fn facet_rows_check_terminal_offset_before_indexing() {
        for cells in [[u32::MAX, 0], [0, u32::MAX]] {
            let error =
                geometric_facet_outer_cells(&cells, &[0], 1, &[0], &mut Vec::new()).unwrap_err();
            if usize::BITS == 32 {
                assert_eq!(
                    error,
                    HypermeshError::CapacityOverflow {
                        operation: "surface geometric facet winding rows"
                    }
                );
            } else {
                assert_eq!(
                    error,
                    HypermeshError::SurfaceArrangementFailed {
                        reason: "surface geometric facet references an absent winding cell"
                    }
                );
            }
        }
    }

    /// A chain of two sheets needs temporary side counts. A refused
    /// buffer must remain available for a retry with the same transitions.
    #[test]
    fn facet_rows_preserve_side_buffer_refusals() {
        let mut scratch = Vec::new();
        let mut classify =
            || geometric_facet_outer_cells(&[0, 1, 1, 2], &[0, 1, 2], 1, &[2], &mut scratch);
        crate::test_support::assert_refusal(
            crate::test_allocation::refuse(None, 0, &mut classify),
            "surface geometric facet sheet sides",
        );
        assert_eq!(classify().unwrap(), [0, 2]);
    }

    /// Keep both coincident source sheets on retry after each separate
    /// bundle allocation. Their equal oriented contributions must add.
    #[test]
    fn facet_bundle_refusals_preserve_contributions() {
        let mut polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 1);
        polygons.extend(tetrahedron([0, 0, 0], 4, 1, 4, 0, 0, 1));
        let decisions = crate::test_support::approximate_decisions();
        let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
        let surface = corefine_test_surface(&decisions, &polygons, &graph).unwrap();
        let build = || bundle_surface_facets(&polygons, &surface, 1);
        for (skip, stage) in [
            "surface facet bundle index",
            "surface facet winding transitions",
            "surface facet contributions",
            "surface facet bundles",
            "surface facet contribution offsets",
            "surface facet contributions",
            "surface sheet winding transitions",
        ]
        .into_iter()
        .enumerate()
        {
            crate::test_support::assert_refusal(
                crate::test_allocation::refuse(None, skip, build),
                stage,
            );
            let (facets, offsets, contributions, total, sheets) = build().unwrap();
            assert_eq!(facets.len(), 4);
            assert_eq!(&*offsets, &[0, 2, 4, 6, 8]);
            assert_eq!(contributions.len(), 8);
            assert_eq!(total.len(), 4);
            for (facet, &transition) in total.iter().enumerate() {
                let index = 2 * facet;
                assert_eq!(contributions[index].face, facet as u32);
                assert_eq!(contributions[index + 1].face, facet as u32 + 4);
                assert_eq!(sheets[index], sheets[index + 1]);
                assert_eq!(transition, 2 * sheets[index]);
                assert_eq!(transition.abs(), 2);
            }
        }
    }

    /// Face rows must cover the entire triangle table exactly once.
    /// Malformed offsets must fail before slicing or reserving bundles.
    #[test]
    fn facet_offsets_reject_invalid_ranges() {
        let polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 1);
        let decisions = crate::test_support::approximate_decisions();
        let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
        let mut surface = corefine_test_surface(&decisions, &polygons, &graph).unwrap();
        let bvh = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();
        for offsets in [
            [0, u32::MAX, 2, 3, 4],
            [0, 2, 1, 3, 4],
            [1, 1, 2, 3, 4],
            [0, 1, 2, 3, 3],
        ] {
            surface.face_offsets = Box::new(offsets);
            let failure = assemble_surface_cells(&decisions, &polygons, &surface, &[], None, &bvh)
                .unwrap_err();
            assert_eq!(
                failure,
                HypermeshError::SurfaceArrangementFailed {
                    reason: "surface corefinement topology is not aligned with its sources"
                }
            );
        }
    }

    /// Fail the first edge allocation and each table built around it.
    /// A fresh assembly must recover the tetrahedron and both cell labels.
    #[test]
    fn facet_edge_refusals_leave_the_surface_reusable() {
        let polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 1);
        let decisions = crate::test_support::approximate_decisions();
        let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
        let surface = corefine_test_surface(&decisions, &polygons, &graph).unwrap();
        let bvh = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();
        let build = || assemble_surface_cells(&decisions, &polygons, &surface, &[], None, &bvh);
        // Six bundle allocations and one parent table precede the edge uses.
        for (layout, skip, stage) in [
            (None, 8, "surface radial edges"),
            (None, 7, "surface radial edge uses"),
            (
                Some(std::alloc::Layout::array::<SurfaceFacet>(4).unwrap()),
                0,
                "surface geometric facets",
            ),
        ] {
            crate::test_support::assert_refusal(
                crate::test_allocation::refuse(layout, skip, build),
                stage,
            );
            let cells = build().unwrap();
            assert_eq!(cells.radial_edge_count, 6);
            assert_eq!(cells.facets.len(), 4);
            let mut labels = cells.cell_windings.to_vec();
            labels.sort_unstable();
            assert_eq!(labels, [0, 1]);
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// An empty edge fan has no reference direction and cannot join sides.
    #[test]
    fn radial_ring_rejects_empty_incidence() {
        let decisions = crate::test_support::approximate_decisions();
        let mut sets = CellDisjointSets::new(0).unwrap();
        assert_eq!(
            assemble_radial_ring(
                &decisions,
                &[],
                &[],
                [0, 1],
                false,
                &[],
                &mut Vec::new(),
                &mut Vec::new(),
                &[],
                &[],
                &[],
                None,
                &mut sets,
            ),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface radial edge has fewer than two geometric rays",
            })
        );
    }

    /// Two coincident sheets continue across the same straight edge.
    /// Their zero-angle stratum must still connect after a refused scratch buffer.
    #[test]
    fn radial_ring_refusals_allow_rebuilding_three_strata() {
        let decisions = crate::test_support::approximate_decisions();
        let points = [p(0, 0, 0), p(1, 0, 0), p(0, 1, 0), p(0, -1, 0)];
        let edge = [0, 1];
        let facets = [2, 3].map(|opposite| PendingFacet {
            vertices: [0, 1, opposite],
        });
        let uses = [0, 1, 2, 3].map(|sheet| EdgeUse {
            edge,
            facet: sheet / 2,
            sheet,
            opposite: 2 + sheet / 2,
        });
        let contributions = [0, 1, 2, 3].map(|sheet| FacetContribution {
            face: sheet % 2,
            orientation: if sheet < 2 { -1 } else { 1 },
        });
        // Preallocate the first table when targeting the second. Their
        // element layouts can coincide.
        for (capacity, layout, stage) in [
            (
                0,
                std::alloc::Layout::array::<RadialUse>(4).unwrap(),
                "surface radial ring scratch",
            ),
            (
                4,
                std::alloc::Layout::array::<SheetLayerBoundary>(4).unwrap(),
                "surface coincident layer boundaries",
            ),
        ] {
            let mut radial = Vec::with_capacity(capacity);
            let mut boundaries = Vec::new();
            let mut build = |sets: &mut CellDisjointSets| {
                assemble_radial_ring(
                    &decisions,
                    &points,
                    &facets,
                    edge,
                    false,
                    &uses,
                    &mut radial,
                    &mut boundaries,
                    &contributions,
                    &[0, 1],
                    &[],
                    None,
                    sets,
                )
            };
            let mut initial = CellDisjointSets::new(8).unwrap();
            let result = crate::test_allocation::refuse(Some(layout), 0, || build(&mut initial));
            assert_eq!(
                initial.parents,
                [0, 1, 2, 3, 4, 5, 6, 7],
                "{stage}: {result:?}"
            );
            crate::test_support::assert_refusal(result, stage);
            build(&mut initial).unwrap();
            assert_eq!(
                radial.iter().map(|r| r.sheet).collect::<Vec<_>>(),
                [0, 1, 3, 2]
            );
            assert_eq!(boundaries.len(), 2);
            assert_eq!(initial.into_cells(), (vec![0, 1, 2, 0, 1, 0, 0, 2], 3));
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Recover both absolute winding rows with the same source hierarchy
    /// after refusing each dense component table in turn.
    #[test]
    fn winding_tables_preserve_storage_errors() {
        let polygons = tetrahedron([0, 0, 0], 3, 0, 0, 0, 1, 3);
        let decisions = crate::test_support::approximate_decisions();
        let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
        let surface = corefine_test_surface(&decisions, &polygons, &graph).unwrap();
        let bvh = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();
        let (facets, offsets, contributions, transitions, _) =
            bundle_surface_facets(&polygons, &surface, 3).unwrap();
        let sides = contributions
            .iter()
            .flat_map(|c| if c.orientation > 0 { [0, 1] } else { [1, 0] })
            .collect::<Vec<_>>();
        let bounds = surface_bounds(&decisions, &surface.points).unwrap();
        let edges = [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]];
        let build = || {
            classify_surface_cells(
                &decisions,
                &polygons,
                &surface,
                None,
                &bvh,
                &bounds,
                &surface.points,
                &facets,
                &sides,
                &transitions,
                &offsets,
                &contributions,
                3,
                2,
                &edges,
            )
        };
        for (skip, stage) in [
            "surface cell incidence heads",
            "surface cell incidence links",
            "surface cell winding vectors",
            "surface cell visitation marks",
        ]
        .into_iter()
        .enumerate()
        {
            crate::test_support::assert_refusal(
                crate::test_allocation::refuse(None, skip, build),
                stage,
            );
            assert_eq!(build().unwrap(), (vec![0, 0, 0, 0, 1, 0], 1));
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// A closed stack has no exterior pair. Refusing the component search
    /// queue must leave its seed unmarked and permit the same fallback on retry.
    #[test]
    fn winding_tables_keep_seed_queue_retryable() {
        let mut queue = Vec::new();
        let mut sides = Vec::with_capacity(4);
        let mut visited = [false; 2];
        let mut search = |marks: &mut [bool]| {
            choose_surface_component_seed_facet(
                0,
                &[0, 1],
                &[3, 2, u32::MAX, u32::MAX],
                &[0, 1, 1, 0],
                &[0, 2],
                marks,
                &mut queue,
                &mut sides,
            )
        };
        crate::test_support::assert_refusal(
            crate::test_allocation::refuse(None, 0, || search(&mut visited)),
            "surface cell traversal queue",
        );
        assert_eq!(visited, [false; 2]);
        assert_eq!(search(&mut visited).unwrap(), 0);
        assert_eq!(visited, [false; 2]);
        assert!(queue.is_empty());
    }

    /// A vertical ray from the base centroid enters the tetrahedron and
    /// leaves through the sloping face. Retry with the original BVH and seed.
    #[test]
    fn winding_tables_seed_row_preserves_the_selected_operand() {
        let polygons = tetrahedron([0, 0, 0], 3, 0, 0, 0, 7, 19);
        let decisions = crate::test_support::approximate_decisions();
        let bvh = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();
        let points = [p(0, 0, 0), p(0, 3, 0), p(3, 0, 0), p(0, 0, 3)];
        let bounds = surface_bounds(&decisions, &points).unwrap();
        let origin = p(1, 1, 0);
        let direction = Vector3::new([Real::zero(), Real::zero(), Real::one()]);
        let seed = || {
            try_seed_surface_cell_winding(
                &decisions,
                &polygons,
                None,
                &bvh,
                &bounds,
                2,
                &points,
                &[FacetContribution {
                    face: 0,
                    orientation: 1,
                }],
                19,
                [0, 1],
                [0, 1, 2],
                None,
                &origin,
                &direction,
            )
        };
        crate::test_support::assert_refusal(
            crate::test_allocation::refuse(
                Some(std::alloc::Layout::array::<i32>(19).unwrap()),
                0,
                seed,
            ),
            "surface cell seed winding",
        );
        let mut expected = vec![0; 19];
        expected[7] = 1;
        assert_eq!(seed().unwrap(), Some((1, expected)));
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    /// A proved zero and an unresolved normal component must retain
    /// distinct scalar causes at the inverse projection boundary.
    #[test]
    fn face_chart_preserves_division_causes() {
        use hyperreal::Problem;
        use std::error::Error;

        let point = hypertri::ExactPoint::new(Real::one(), Real::one());
        for (coefficient, expected) in [
            (terminally_unresolved_zero(), Problem::UnknownZero),
            (Real::zero(), Problem::DivideByZero),
        ] {
            let plane = Plane::new(
                Point3::new(Real::one(), Real::zero(), coefficient),
                Real::zero(),
            );
            let error = lift_planar_point(&point, &plane, 2, [0, 1]).unwrap_err();
            assert_eq!(error, HypermeshError::TriangulationScalar(expected));
            assert_eq!(
                error
                    .source()
                    .and_then(|cause| cause.downcast_ref::<Problem>()),
                Some(&expected)
            );
        }
    }

    /// Only the two retained axes in their canonical order define a
    /// chart. A bad index must fail before looking up a normal component.
    #[test]
    fn face_chart_validates_axes_before_indexing() {
        let plane = Plane::new(p(1, 2, 3), Real::from(-14));
        let point = p(1, 2, 3);
        let planar = project_point(&point, [0, 1]);
        for (dropped, axes) in [
            (3, [0, 1]),
            (2, [1, 0]),
            (2, [0, 0]),
            (2, [1, 3]),
            (2, [0, 2]),
        ] {
            assert_eq!(
                lift_planar_point(&planar, &plane, dropped, axes),
                Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "source face projection axis is invalid"
                })
            );
        }
        for dropped in 0..3 {
            let axes = projection_axes(dropped).unwrap();
            assert_eq!(
                lift_planar_point(&project_point(&point, axes), &plane, dropped, axes).unwrap(),
                point
            );
        }
    }

    /// The unchanged face still needs one triangle. Refuse its storage
    /// and verify that the retry preserves source traversal and edge IDs.
    #[test]
    fn face_chart_unchanged_triangle_storage_is_fallible() {
        let decisions = crate::test_support::approximate_decisions();
        let polygon = triangle([p(0, 0, 0), p(0, 3, 0), p(3, 0, 0)], 0, 0, [0, 1, 2]);
        let work = FaceWork {
            boundary: [2, 1, 0],
            ..FaceWork::default()
        };
        let mut arena = ArrangementPointArena::with_capacity(3).unwrap();
        let mut vertex = 0;
        for point in [p(3, 0, 0), p(0, 3, 0), p(0, 0, 0)] {
            insert_test_point(&decisions, &mut arena, &mut vertex, point);
        }
        let mut build = || corefine_face(&decisions, 0, &polygon, &work, &mut arena, None);
        crate::test_support::assert_refusal(
            crate::test_allocation::refuse(None, 0, &mut build),
            "surface arrangement face triangles",
        );
        let result = build().unwrap();
        assert_eq!(result.triangles, [[2, 1, 0]]);
        assert_eq!(result.constraints, [[1, 2], [0, 1], [0, 2]]);
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    /// A refused named line must not leave an anonymous row or an
    /// incomplete endpoint pair. Retrying must bind the same first ID.
    #[test]
    fn face_chart_line_refusal_retains_membership() {
        let line = Some(ArrangementLine::Planes([1, 2]));
        for skip in 0..3 {
            let mut sets = FaceCollinearSets::default();
            crate::test_support::assert_refusal(
                crate::test_allocation::refuse(None, skip, || sets.open(line, [5, 3])),
                "face collinear point sets",
            );
            assert!(sets.named.is_empty());
            assert!(sets.sets.is_empty());
            assert_eq!(sets.open(line, [5, 3]).unwrap(), 0);
            assert_eq!(sets.open(line, [2, 1]).unwrap(), 0);
            assert_eq!(sets.sets, [vec![1, 2, 3, 5]]);
        }
    }

    /// An ID in the sorted schedule cannot stand in for a missing
    /// parallel row of projected coordinates.
    #[test]
    fn face_chart_rejects_missing_coordinate_rows() {
        let points = [hypertri::ExactPoint::new(Real::one(), Real::zero())];
        assert_eq!(
            triangulation_point(&[4, 9], &points, 4).unwrap(),
            &points[0]
        );
        for id in [9, 10] {
            assert_eq!(
                triangulation_point(&[4, 9], &points, id),
                Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "source boundary references an absent triangulation point"
                })
            );
        }
    }

    /// A row with one spare position cannot commit just the first of two
    /// new endpoints. Repeated endpoints must still fit without allocating.
    #[test]
    fn face_chart_existing_line_refusal_is_atomic() {
        let line = ArrangementLine::Planes([1, 2]);
        let mut points = Vec::with_capacity(4);
        points.extend([1, 3, 5]);
        let mut sets = FaceCollinearSets {
            named: vec![(line, 0)],
            sets: vec![points],
        };
        crate::test_support::assert_refusal(
            crate::test_allocation::refuse(None, 0, || sets.open(Some(line), [2, 4])),
            "face collinear point sets",
        );
        assert_eq!(sets.sets, [vec![1, 3, 5]]);
        let (result, refused) =
            crate::test_allocation::try_refuse(None, 0, || sets.open(Some(line), [2, 2]));
        assert_eq!(refused, None);
        assert_eq!(result.unwrap(), 0);
        assert_eq!(sets.open(Some(line), [2, 4]).unwrap(), 0);
        assert_eq!(sets.sets, [vec![1, 2, 3, 4, 5]]);
    }

    /// The two initial arena allocations and each identity-list reservation
    /// retain independent native causes. A retry must record exactly one alias.
    #[test]
    fn arena_reservations_keep_identity_binding_retryable() {
        use crate::test_allocation::refuse;
        for (skip, stage) in [
            (0, "surface arrangement point arena"),
            (1, "surface arrangement point identity index"),
        ] {
            let result = refuse(None, skip, || ArrangementPointArena::with_capacity(3));
            assert!(
                matches!(result, Err(HypermeshError::ReservationFailed { operation, .. }) if operation == stage)
            );
        }
        let ctx = DecisionContext::new(&crate::MeshContext::new(
            hyperlimit::PredicatePolicy::STRICT,
        ));
        let source = |vertex| {
            ArrangementPointIdentity::Construction(ConstructionVertexIdentity::Source {
                mesh: 0,
                vertex,
            })
        };
        for skip in 0..2 {
            let mut arena = ArrangementPointArena::with_capacity(3).unwrap();
            arena.record_identities = false;
            let first = source(0);
            let alias = source(1);
            let id = arena.insert(&ctx, first.clone(), p(0, 0, 0)).unwrap();
            arena.record_identities = true;
            let result = refuse(None, skip, || arena.bind_corner_identity(&alias, id));
            assert!(matches!(
                result,
                Err(HypermeshError::ReservationFailed {
                    operation: "surface arrangement point identities",
                    ..
                })
            ));
            assert!(arena.identity_heads.is_empty() && arena.identity_links.is_empty());
            assert_eq!(arena.retained_point(&first), Some(id));
            assert_eq!(arena.retained_point(&alias), None);
            arena.bind_corner_identity(&alias, id).unwrap();
            arena.bind_corner_identity(&alias, id).unwrap();
            assert_eq!(arena.retained_point(&alias), Some(id));
            assert_eq!(arena.identities(id).collect::<Vec<_>>(), [&alias]);
        }
    }

    /// A refused two-edge contact schedule stays empty and can replay both rows.
    #[test]
    fn refused_source_edge_memberships_preserve_both_contacts_on_retry() {
        let identity = ArrangementPointIdentity::CoplanarEdges([
            ConstructionEdgeIdentity::Source {
                mesh: 0,
                endpoints: [0, 1],
            },
            ConstructionEdgeIdentity::Source {
                mesh: 1,
                endpoints: [2, 3],
            },
        ]);
        let mut arena = ArrangementPointArena::with_capacity(1).unwrap();
        let result = crate::test_allocation::refuse(None, 0, || {
            arena.retain_overlay_source_edge_memberships(&identity, 0)
        });
        assert!(matches!(
            result,
            Err(HypermeshError::ReservationFailed {
                operation: "retained source-edge point schedule",
                ..
            })
        ));
        assert!(arena.source_edge_points.is_empty());
        arena
            .retain_overlay_source_edge_memberships(&identity, 0)
            .unwrap();
        assert_eq!(arena.source_edge_points, [(0, [0, 1], 0), (1, [2, 3], 0)]);
    }

    /// A missing recovery step and rejected input must remain distinguishable after projection.
    #[test]
    fn triangulation_diagnostic_preserves_capability_and_input_errors() {
        use std::error::Error as _;
        for cause in [
            hypertri::Error::UnsupportedFeature {
                feature: "constraint recovery",
            },
            hypertri::Error::InvalidInput {
                reason: "invalid projected ring",
            },
            hypertri::Error::InvalidRingIndex(hyperlimit::error::RingIndexError {
                position: 1,
                index: 8,
                vertex_count: 7,
            }),
            hypertri::Error::InvalidSimplex(hyperlimit::error::SimplexError::Empty),
            hypertri::Error::NoEarFound,
        ] {
            let error = map_triangulation_error(cause.clone());
            assert_eq!(
                error.source().and_then(|source| source.downcast_ref()),
                Some(&cause)
            );
        }
    }

    /// Preserve the failed membership reservation and distinguish the line-count limit.
    #[test]
    fn collinear_fact_resource_failures_reach_surface_arrangement() {
        let operation = "index collinear memberships";
        let source = Vec::<usize>::new().try_reserve(usize::MAX).unwrap_err();
        assert_eq!(
            map_triangulation_error(hypertri::Error::ReservationFailed {
                operation,
                source: source.clone()
            }),
            HypermeshError::ReservationFailed { operation, source }
        );
        assert_eq!(
            map_triangulation_error(hypertri::Error::CollinearLineCountOverflow),
            HypermeshError::CapacityOverflow {
                operation: "collinear line count"
            }
        );
    }

    /// Report the exhausted Earcut counter as a capacity limit during arrangement.
    #[test]
    fn earcut_counter_exhaustion_reaches_surface_arrangement() {
        assert_eq!(
            map_triangulation_error(hypertri::Error::EarcutCounterOverflow),
            HypermeshError::CapacityOverflow {
                operation: "earcut diagnostic count",
            }
        );
    }

    /// The closing vertex equals the first by the sine addition identity.
    /// Carry the strict refusal through the arrangement and retry with a terminal.
    #[test]
    fn triangulation_refinement_reaches_surface_arrangement() {
        use std::error::Error;
        let mut points = [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]
            .map(|(x, y)| hypertri::Point2::new(Real::from(x), Real::from(y)));
        points[4].x = terminally_unresolved_zero();
        let run = |policy| {
            hypertri::earcut(&hypertri::TriangulationContext::new(policy), &points, &[])
                .map_err(map_triangulation_error)
        };
        let error = run(hyperlimit::PredicatePolicy::STRICT).unwrap_err();
        let request = hyperlimit::PredicateRefinement {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        };
        assert_eq!(
            error,
            HypermeshError::PredicateUndecided {
                predicate: "point2_equal",
                refinement: Some(request),
            }
        );
        assert_eq!(error.source().unwrap().downcast_ref(), Some(&request));
        let retry = run(hyperlimit::PredicatePolicy::APPROXIMATE_512).unwrap();
        assert_eq!(
            retry.certainty,
            hypertri::TriangulationCertainty::Approximate512Consumed
        );
        assert_eq!(retry.value.len(), 6);
        assert_eq!(run(hyperlimit::PredicatePolicy::STRICT).unwrap_err(), error);
    }

    /// Preserve both the public variant and source of a projected coordinate failure.
    #[test]
    fn triangulation_scalar_cause_reaches_surface_arrangement() {
        use std::error::Error;
        for problem in [
            hyperreal::Problem::UnknownZero,
            hyperreal::Problem::Exhausted,
        ] {
            let error = map_triangulation_error(hypertri::Error::Scalar(problem));
            assert_eq!(error, HypermeshError::TriangulationScalar(problem));
            assert_eq!(
                error.source().and_then(|cause| cause.downcast_ref()),
                Some(&problem)
            );
        }
    }

    /// Embed an integer triple exactly for arrangement and overlay fixtures.
    pub(super) fn p(x: i64, y: i64, z: i64) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    /// Verify a recognized trigonometric identity and return a separate zero whose strict
    /// sign remains unresolved.
    fn terminally_unresolved_zero() -> Real {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        crate::test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one())
    }

    /// Exercise the construction boundary directly. The classifier normally
    /// excludes parallel pairs. A missing proof here must still differ from
    /// a contradiction, even on a warm strict retry after an approximate call.
    #[test]
    fn face_crossing_retains_the_denominator_decision() {
        use hyperlimit::{Escalation, PredicatePolicy, PredicateRefinement, RefinementNeed};
        let point = |x: i32, y: i32| hypertri::ExactPoint::new(x.into(), y.into());
        let a = point(0, 0);
        let b = point(1, 0);
        let unresolved = hypertri::ExactPoint::new(Real::one(), terminally_unresolved_zero());
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            let decisions = DecisionContext::new(&MeshContext::new(policy));
            assert!(matches!(
                face_crossing_point(&decisions, [&a, &b], [&point(0, 1), &point(1, 1)]),
                Err(HypermeshError::SurfaceArrangementFailed {
                    reason: "proper face constraints have no intersection point"
                })
            ));
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
            let result = face_crossing_point(&decisions, [&a, &b], [&b, &unresolved]);
            if policy == PredicatePolicy::STRICT {
                assert_eq!(
                    result,
                    Err(HypermeshError::PredicateUndecided {
                        predicate: "projected face constraint intersection",
                        refinement: Some(PredicateRefinement {
                            needed: RefinementNeed::RealRefinement,
                            stage: Escalation::Undecided
                        }),
                    })
                );
                assert_eq!(decisions.certainty(), MeshCertainty::Certified);
            } else {
                assert_eq!(
                    result,
                    Err(HypermeshError::PredicateUndecided {
                        predicate: "proper face crossing with an approximately zero line determinant",
                        refinement: None,
                    })
                );
                assert_eq!(decisions.certainty(), MeshCertainty::Approximate512Consumed);
            }
        }
    }

    /// An unresolved component cannot justify a zero normal. Optional
    /// reduction may decline immediately, while a required chart can use
    /// any certified nonzero component. A rational witness bypasses both.
    #[test]
    fn face_chart_distinguishes_unknown_zero_and_nonzero_normals() {
        use ProjectionPurpose::{Corefinement, Reduction};
        let strict = MeshContext::new(crate::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&strict);
        let u = terminally_unresolved_zero();
        let normal = |x, y, z| Plane::new(Point3::new(x, y, z), Real::zero());
        let axis = |plane, purpose, _expected| {
            let run = || projection_axis(&decisions, &plane, purpose);
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
                reset();
                let result = with_recording(run);
                assert_eq!(
                    take_trace().path_count("hypermesh", "classify-real", "hyperlimit"),
                    _expected
                );
                result
            }
            #[cfg(not(feature = "dispatch-trace"))]
            run()
        };
        let root = Real::from(2).sqrt().unwrap();
        assert_eq!(
            axis(
                normal(u.clone(), root.clone(), Real::one()),
                Corefinement,
                0
            ),
            Ok(2)
        );
        let later = normal(u.clone(), root, Real::zero());
        assert!(matches!(
            axis(later.clone(), Reduction, 1),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
        assert_eq!(axis(later, Corefinement, 2), Ok(1));
        assert!(matches!(
            axis(normal(u, Real::zero(), Real::zero()), Corefinement, 1),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
        assert!(matches!(
            axis(Plane::new(Point3::origin(), Real::zero()), Corefinement, 0),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "source face has a zero support normal"
            })
        ));
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    /// The triangle normal is (u, sqrt(2), -sqrt(2)) with u an unresolved
    /// sine addition identity. Choose barycentric weights (1/2, 1/4, 1/4).
    fn symbolic_contact() -> ([Point3; 3], Point3) {
        let a = Point3::origin();
        let b = p(0, 1, 1);
        let c = Point3::new(
            Real::from(2).sqrt().unwrap(),
            Real::from(2),
            Real::from(2) + terminally_unresolved_zero(),
        );
        let point = Point3::new(
            (&c.x / Real::from(4)).unwrap(),
            (Real::from(3) / Real::from(4)).unwrap(),
            ((&b.z + &c.z) / Real::from(4)).unwrap(),
        );
        ([a, b, c], point)
    }

    /// Subdivision in the invertible xz chart must preserve all three
    /// oriented boundary edges and the interior contact.
    #[test]
    fn face_chart_later_component_subdivides_a_symbolic_triangle() {
        let strict = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        for (context, expected) in [
            (strict, MeshCertainty::Certified),
            (
                crate::test_support::APPROXIMATE_CONTEXT,
                MeshCertainty::Approximate512Consumed,
            ),
        ] {
            let ([a, b, c], point) = symbolic_contact();
            let triangle = crate::convex_triangle(&context, &a, &b, &c, 0, 0).unwrap();
            assert_eq!(triangle.certainty, MeshCertainty::Certified);
            let mut polygon = triangle.value;
            polygon
                .set_source_triangle_edge_identities(0, [0, 1, 2])
                .unwrap();
            let decisions = DecisionContext::new(&context);
            let mut arena = ArrangementPointArena::with_capacity(4).unwrap();
            let boundary = add_source_boundary(&decisions, &polygon, &mut arena).unwrap();
            let contact = insert_test_point(&decisions, &mut arena, &mut 0, point);
            let work = FaceWork {
                boundary,
                contacts: vec![contact],
                ..FaceWork::default()
            };
            let result = corefine_face(&decisions, 0, &polygon, &work, &mut arena, None).unwrap();
            assert_eq!(decisions.certainty(), expected);
            assert_eq!(result.contacts, [contact]);
            assert_eq!(result.triangles.len(), 3);
            let mut edges = result
                .triangles
                .into_iter()
                .map(|mut row| {
                    let position = row.iter().position(|id| *id == contact).unwrap();
                    row.rotate_left(position);
                    [row[1], row[2]]
                })
                .collect::<Vec<_>>();
            edges.sort_unstable();
            let [a, b, c] = boundary;
            assert_eq!(edges, [[a, b], [b, c], [c, a]]);
        }
    }

    /// The tetrahedra lie on opposite sides of y=z and share only the
    /// second shell's apex. The union splits one face into three. Removing
    /// the first operand again must recover the oriented second shell.
    #[test]
    fn face_chart_symbolic_contact_survives_boolean_reuse() {
        use crate::{
            BooleanExpression, BooleanOp, BooleanProgram, Triangle, TriangleMesh, boolean,
        };
        let shell = |positions| {
            TriangleMesh::new(
                positions,
                [[0, 1, 2], [0, 3, 1], [0, 2, 3], [1, 3, 2]]
                    .map(|[a, b, c]| Triangle::new(a, b, c))
                    .to_vec(),
            )
        };
        let nodes = [
            BooleanOp::Union,
            BooleanOp::Intersection,
            BooleanOp::Difference,
        ]
        .map(BooleanExpression::Operation);
        let strict = MeshContext::new(crate::PredicatePolicy::STRICT);
        for (context, expected) in [
            (strict, MeshCertainty::Certified),
            (
                crate::test_support::APPROXIMATE_CONTEXT,
                MeshCertainty::Approximate512Consumed,
            ),
        ] {
            let ([a, b, c], point) = symbolic_contact();
            let first = shell(vec![a, b, c, p(0, 0, 3)]);
            let second = shell(vec![point, p(1, 3, 0), p(2, 3, 0), p(1, 4, 0)]);
            let run = || {
                let out = boolean(
                    &context,
                    &[first.as_ref(), second.as_ref()],
                    BooleanProgram::Expressions {
                        nodes: &nodes,
                        roots: &[0, 1, 2],
                    },
                )
                .unwrap();
                assert_eq!(out.certainty, expected);
                assert_eq!(out.value.vertices.len(), 8);
                assert_eq!(&out.value.vertices[..4], &first.positions[..]);
                assert_eq!(&out.value.vertices[4..], &second.positions[..]);
                let union = &out.value.results[0];
                assert_eq!(
                    union.triangles.as_ref(),
                    [
                        [0, 4, 2],
                        [1, 2, 4],
                        [0, 1, 4],
                        [0, 3, 1],
                        [0, 2, 3],
                        [1, 3, 2],
                        [4, 5, 6],
                        [4, 7, 5],
                        [4, 6, 7],
                        [5, 7, 6]
                    ]
                );
                assert_eq!(
                    union
                        .sources
                        .iter()
                        .map(|s| (s.mesh, s.triangle, s.orientation))
                        .collect::<Vec<_>>(),
                    [
                        (0, 0, 1),
                        (0, 0, 1),
                        (0, 0, 1),
                        (0, 1, 1),
                        (0, 2, 1),
                        (0, 3, 1),
                        (1, 4, 1),
                        (1, 5, 1),
                        (1, 6, 1),
                        (1, 7, 1)
                    ]
                );
                assert!(out.value.results[1].triangles.is_empty());
                assert!(out.value.results[1].sources.is_empty());
                assert_eq!(
                    out.value.results[2].triangles.as_ref(),
                    [[0, 3, 1], [0, 2, 3], [1, 3, 2], [0, 1, 2]]
                );
                let union = out.value.into_triangle_meshes().unwrap().remove(0);
                union.validate_closed_pwn(&context).unwrap();
                let recovered = boolean(
                    &context,
                    &[union.as_ref(), first.as_ref()],
                    BooleanProgram::Operation(BooleanOp::Difference),
                )
                .unwrap();
                assert_eq!(recovered.certainty, expected);
                assert_eq!(TriangleMesh::try_from(recovered.value).unwrap(), second);
            };
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
                reset();
                with_recording(run);
                let trace = take_trace();
                let counts = [
                    trace.path_count("hypermesh", "winding-seed", "unpruned"),
                    trace.path_count("hypermesh", "coplanar-overlay", "retained-incidence"),
                ];
                assert_eq!(
                    counts,
                    if expected == MeshCertainty::Certified {
                        [10, 9]
                    } else {
                        [0, 0]
                    }
                );
            }
            #[cfg(not(feature = "dispatch-trace"))]
            run();
        }
    }

    /// Give a triangular fixture its operation-local mesh and vertex indices.
    pub(super) fn triangle(
        points: [Point3; 3],
        mesh: usize,
        face: usize,
        vertices: [usize; 3],
    ) -> ConvexPolygon {
        let mut polygon = approximate_convex_triangle(
            &points[0],
            &points[1],
            &points[2],
            mesh as isize,
            face as isize,
        );
        polygon
            .set_source_triangle_edge_identities(mesh, vertices)
            .unwrap();
        polygon
    }

    /// Match each triangular half-edge contact to its own identity, including the closing
    /// edge where the index wraps.
    #[test]
    fn coplanar_contact_segments_name_the_edge_they_lie_on() {
        // Edge plane `i` and edge identity `i` describe the same edge. A
        // segment on one edge once took the identity of the edge before it,
        // which construction incidences would then trust.
        let decisions =
            DecisionContext::new(&MeshContext::new(hyperlimit::PredicatePolicy::STRICT));
        let points = [p(0, 0, 0), p(4, 0, 0), p(0, 4, 0)];
        let polygon = triangle(points.clone(), 0, 0, [10, 11, 12]);
        let half = |left: &Real, right: &Real| ((left + right) / Real::from(2)).unwrap();
        for (start, end, endpoints) in [(0, 1, [10, 11]), (1, 2, [11, 12]), (2, 0, [10, 12])] {
            let middle = Point3::new(
                half(&points[start].x, &points[end].x),
                half(&points[start].y, &points[end].y),
                Real::zero(),
            );
            assert_eq!(
                boundary_line_for_segment(&decisions, &polygon, &points[start], &middle).unwrap(),
                ConstructionEdgeIdentity::Source { mesh: 0, endpoints },
            );
        }
    }

    /// Count distinct named source vertices across test polygons to seed the point arena.
    fn source_vertex_count(polygons: &[ConvexPolygon]) -> usize {
        polygons
            .iter()
            .filter_map(ConvexPolygon::known_vertex_identities)
            .flatten()
            .collect::<BTreeSet<_>>()
            .len()
    }

    /// Build the test arrangement from source polygons with no retained embedding or plane
    /// facts.
    fn arrange_surface(
        decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
    ) -> HypermeshResult<ExactSurfaceArrangement> {
        build_surface_arrangement(decisions, polygons, &[], &[], source_vertex_count(polygons))
    }

    /// Recover the plane classes from a copy of the graph so tests can inspect both the
    /// original events and the subdivision.
    fn corefine_test_surface(
        decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
        graph: &PairwiseIntersectionGraph,
    ) -> HypermeshResult<SurfaceCorefinement> {
        let planes = SourcePlaneClasses::new(polygons, graph.clone().take_face_pair_facts(), &[])?;
        corefine_surface(
            decisions,
            polygons,
            graph,
            source_vertex_count(polygons),
            &planes,
            &[],
        )
    }

    /// An untouched face must need only the inline triangle and empty vector headers.
    #[test]
    fn unchanged_face_work_keeps_its_boundary_inline() {
        assert_eq!(std::mem::size_of::<FaceWork>(), 64);
        let work = FaceWork {
            boundary: [0, 1, 2],
            ..FaceWork::default()
        };
        assert!(!work.is_changed());
        assert_eq!(work.constraints.capacity(), 0);
        assert_eq!(work.contacts.capacity(), 0);
    }

    /// Only connect zero-angle layers when the intervening crossings balance by source
    /// component. An unrelated unmatched crossing must block the continuation.
    #[test]
    fn retained_component_balance_prevents_coincident_layer_bypass() {
        let make_radial = |components: [u32; 6], positive: [bool; 6]| {
            components
                .into_iter()
                .zip(positive)
                .enumerate()
                .map(|(sheet, (component, positive_crossing))| RadialUse {
                    facet: 0,
                    sheet: sheet as u32,
                    opposite: 0,
                    half: 0,
                    coincident_with_previous: false,
                    positive_crossing,
                    layer: [component, 0, 0],
                })
                .collect::<Vec<_>>()
        };
        let contributions = |components: [u32; 6]| {
            components
                .map(|face| FacetContribution {
                    face,
                    orientation: 1,
                })
                .to_vec()
        };
        let face_components = [0, 1, 2];

        // C- and C+ are the only crossings between these two C/B layer
        // boundaries, so they describe one retained stratum.
        let components = [0, 2, 1, 1, 2, 0];
        let radial = make_radial(components, [true, false, false, true, true, false]);
        assert!(
            radial_layer_boundaries_share_stratum(
                1,
                3,
                &radial,
                &contributions(components),
                &face_components,
            )
            .unwrap()
        );

        // A+ lies between these otherwise matching C/B boundaries. Joining
        // them would bypass A and assign two operand-A windings to one cell.
        let components = [0, 1, 2, 0, 2, 1];
        let radial = make_radial(components, [false, true, true, true, false, false]);
        assert!(
            !radial_layer_boundaries_share_stratum(
                1,
                4,
                &radial,
                &contributions(components),
                &face_components,
            )
            .unwrap()
        );
    }

    /// A cut visible from both faces must map each endpoint once. A missing transfer slot
    /// fails before consuming the point.
    #[test]
    fn directed_graph_events_reuse_one_arrangement_point_transfer() {
        let polygons = [
            triangle([p(0, 0, 0), p(2, 0, 0), p(0, 2, 0)], 0, 0, [0, 1, 2]),
            triangle([p(1, -1, -1), p(1, 3, -1), p(1, -1, 3)], 1, 1, [0, 1, 2]),
        ];
        let decisions = crate::test_support::approximate_decisions();
        let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
        let point = match graph.event_ids(0).unwrap().next().unwrap().unwrap() {
            PairwiseIntersectionEventIds::NonCoplanarSegment { endpoints, .. } => endpoints[0],
            _ => panic!("transverse triangles must produce a segment"),
        };
        let mut remap = vec![None; graph.construction_point_count()];
        let mut arena = ArrangementPointArena::with_capacity(remap.len()).unwrap();
        assert_eq!(
            map_graph_point(&decisions, &graph, &mut [], &mut arena, point).unwrap_err(),
            HypermeshError::SurfaceArrangementFailed {
                reason: "intersection event references an absent construction point",
            }
        );
        let first = map_graph_point(&decisions, &graph, &mut remap, &mut arena, point).unwrap();
        let structural_count = arena.structural.len();
        let second = map_graph_point(&decisions, &graph, &mut remap, &mut arena, point).unwrap();

        assert_eq!(first, second);
        assert_eq!(remap[point as usize], Some(first));
        assert_eq!(arena.structural.len(), structural_count);
        assert_eq!(arena.points.len(), 1);
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    /// Build four outward oriented faces with one nonzero operand winding at the given offset.
    fn tetrahedron(
        origin: [i64; 3],
        extent: i64,
        mesh: usize,
        face_start: usize,
        vertex_start: usize,
        operand: usize,
        operand_count: usize,
    ) -> Vec<ConvexPolygon> {
        let [x, y, z] = origin;
        let vertices = [
            p(x, y, z),
            p(x + extent, y, z),
            p(x, y + extent, z),
            p(x, y, z + extent),
        ];
        let source_vertices = [
            vertex_start,
            vertex_start + 1,
            vertex_start + 2,
            vertex_start + 3,
        ];
        let faces = [
            [0_usize, 2, 1],
            [0_usize, 1, 3],
            [0_usize, 3, 2],
            [1_usize, 2, 3],
        ];
        faces
            .into_iter()
            .enumerate()
            .map(|(local_face, face)| {
                let mut polygon = triangle(
                    face.map(|vertex| vertices[vertex].clone()),
                    mesh,
                    face_start + local_face,
                    face.map(|vertex| source_vertices[vertex]),
                );
                polygon.delta_w = vec![0; operand_count];
                polygon.delta_w[operand] = 1;
                polygon
            })
            .collect()
    }

    /// Orient each tetrahedron face away from the opposite vertex under the fixture policy
    /// and assign a unit jump in the requested operand. Requires a decidably noncoplanar
    /// quadruple and a valid operand index.
    fn tetrahedron_from_vertices(
        vertices: [Point3; 4],
        mesh: usize,
        face_start: usize,
        vertex_start: usize,
        operand: usize,
        operand_count: usize,
    ) -> Vec<ConvexPolygon> {
        let decisions = crate::test_support::approximate_decisions();
        [
            ([1_usize, 2, 3], 0_usize),
            ([0_usize, 3, 2], 1_usize),
            ([0_usize, 1, 3], 2_usize),
            ([0_usize, 2, 1], 3_usize),
        ]
        .into_iter()
        .enumerate()
        .map(|(local_face, (mut face, interior))| {
            let support =
                Plane::from_points(&vertices[face[0]], &vertices[face[1]], &vertices[face[2]]);
            match classify_point_decision(&decisions, &vertices[interior], &support).unwrap() {
                Classification::Positive => face.swap(1, 2),
                Classification::Negative => {}
                Classification::On => panic!("test tetrahedron is degenerate"),
            }
            let mut polygon = triangle(
                face.map(|vertex| vertices[vertex].clone()),
                mesh,
                face_start + local_face,
                face.map(|vertex| vertex_start + vertex),
            );
            polygon.delta_w = vec![0; operand_count];
            polygon.delta_w[operand] = 1;
            polygon
        })
        .collect()
    }

    /// Triangulate the exposed faces of eight unit cubes around the missing center of a
    /// three-by-three layer. Share lattice vertex IDs and apply the unit jump in the
    /// selected operand.
    fn voxel_ring(operand: usize, operand_count: usize) -> Vec<ConvexPolygon> {
        let occupied = (0_i64..3)
            .flat_map(|x| (0_i64..3).map(move |y| (x, y, 0_i64)))
            .filter(|&(x, y, _)| (x, y) != (1, 1))
            .collect::<BTreeSet<_>>();
        let faces = [
            ((-1, 0, 0), [[0, 0, 0], [0, 0, 1], [0, 1, 1], [0, 1, 0]]),
            ((1, 0, 0), [[1, 0, 0], [1, 1, 0], [1, 1, 1], [1, 0, 1]]),
            ((0, -1, 0), [[0, 0, 0], [1, 0, 0], [1, 0, 1], [0, 0, 1]]),
            ((0, 1, 0), [[0, 1, 0], [0, 1, 1], [1, 1, 1], [1, 1, 0]]),
            ((0, 0, -1), [[0, 0, 0], [0, 1, 0], [1, 1, 0], [1, 0, 0]]),
            ((0, 0, 1), [[0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]]),
        ];
        let mut vertex_ids = BTreeMap::<(i64, i64, i64), usize>::new();
        let mut polygons = Vec::new();
        for &(x, y, z) in &occupied {
            for &((dx, dy, dz), offsets) in &faces {
                if occupied.contains(&(x + dx, y + dy, z + dz)) {
                    continue;
                }
                let grid = offsets.map(|[ox, oy, oz]| (x + ox, y + oy, z + oz));
                let vertices = grid.map(|vertex| {
                    if let Some(&id) = vertex_ids.get(&vertex) {
                        id
                    } else {
                        let id = vertex_ids.len();
                        vertex_ids.insert(vertex, id);
                        id
                    }
                });
                let points = grid.map(|(px, py, pz)| p(px, py, pz));
                for local in [[0_usize, 1, 2], [0_usize, 2, 3]] {
                    let mut polygon = triangle(
                        local.map(|index| points[index].clone()),
                        0,
                        polygons.len(),
                        local.map(|index| vertices[index]),
                    );
                    polygon.delta_w = vec![0; operand_count];
                    polygon.delta_w[operand] = 1;
                    polygons.push(polygon);
                }
            }
        }
        polygons
    }

    /// Run full arrangement with a fresh receipt under the supplied policy and return
    /// certainty, subdivision and cells. Use for fixtures that must succeed.
    fn arranged_cells(
        polygons: &[ConvexPolygon],
        policy: hyperlimit::PredicatePolicy,
    ) -> (MeshCertainty, SurfaceCorefinement, SurfaceCellComplex) {
        let context = MeshContext::new(policy);
        let decisions = DecisionContext::new(&context);
        let arrangement = arrange_surface(&decisions, polygons).unwrap();
        (
            decisions.certainty(),
            arrangement.corefinement,
            arrangement.cells,
        )
    }

    /// Return the three undirected endpoint pairs of a triangle in cyclic edge order.
    fn triangle_edges(triangle: [u32; 3]) -> [[u32; 2]; 3] {
        [
            sorted_edge([triangle[0], triangle[1]]),
            sorted_edge([triangle[1], triangle[2]]),
            sorted_edge([triangle[2], triangle[0]]),
        ]
    }

    /// Verify that every split constraint of the given source face occurs as an edge in
    /// its completed subdivision.
    fn assert_constraints_are_edges(surface: &SurfaceCorefinement, face: usize) {
        let edges = surface
            .face_triangles(face)
            .iter()
            .flat_map(|triangle| triangle_edges(*triangle))
            .collect::<BTreeSet<_>>();
        assert!(
            surface
                .face_constraints(face)
                .iter()
                .all(|constraint| edges.contains(constraint))
        );
    }

    /// Verify constraint recovery directly on a single face result before transferring its
    /// rows into the global tables.
    fn assert_face_result_constraints_are_edges(result: &FaceResult) {
        let edges = result
            .triangles
            .iter()
            .flat_map(|triangle| triangle_edges(*triangle))
            .collect::<BTreeSet<_>>();
        assert!(
            result
                .constraints
                .iter()
                .all(|constraint| edges.contains(constraint))
        );
    }

    /// Collect facet orientations selected by a built-in Boolean and check for a nonempty,
    /// edge-balanced boundary.
    fn selected_facets_are_closed(
        cells: &SurfaceCellComplex,
        operation: crate::winding::BooleanOp,
    ) -> bool {
        facet_classifications_are_closed(
            cells,
            &(0..cells.facets.len())
                .map(|facet| cells.facet_classification(facet, operation))
                .collect::<Vec<_>>(),
        )
    }

    /// Check a full row of −1, 0 and +1 selections by counting both directions of every
    /// retained edge. Require at least one edge. This permits balanced nonmanifold
    /// incidence and does not prove embedding.
    fn facet_classifications_are_closed(
        cells: &SurfaceCellComplex,
        classifications: &[i8],
    ) -> bool {
        if classifications.len() != cells.facets.len() {
            return false;
        }
        let mut edge_uses = BTreeMap::<[u32; 2], [u32; 2]>::new();
        for (facet, &classification) in classifications.iter().enumerate() {
            if classification == 0 {
                continue;
            }
            let mut triangle = cells.facets[facet].vertices;
            if classification == -1 {
                triangle.swap(1, 2);
            }
            for [start, end] in [
                [triangle[0], triangle[1]],
                [triangle[1], triangle[2]],
                [triangle[2], triangle[0]],
            ] {
                edge_uses.entry(sorted_edge([start, end])).or_default()
                    [usize::from(start > end)] += 1;
            }
        }
        !edge_uses.is_empty() && edge_uses.values().all(|uses| uses[0] == uses[1])
    }

    /// Check a bounded selection's row counts, referenced vertices, source names and edge balance.
    fn assert_materialized_output(
        _decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
        batch: &BooleanMeshBatch,
        selected_facets: usize,
    ) {
        assert_eq!(batch.results.len(), 1);
        let output = &batch.results[0];
        assert_eq!(output.triangles.len(), selected_facets);
        assert_eq!(output.sources.len(), selected_facets);
        let mut used = vec![false; batch.vertices.len()];
        for triangle in &output.triangles {
            for &vertex in triangle {
                used[vertex as usize] = true;
            }
        }
        assert!(used.into_iter().all(|is_used| is_used));
        assert!(output.sources.iter().all(|source| {
            matches!(source.orientation, -1 | 1)
                && polygons.iter().any(|polygon| {
                    polygon.mesh_index == source.mesh && polygon.polygon_index == source.triangle
                })
        }));
        let evidence = crate::output::boolean_mesh_closure_evidence(output);
        assert!(evidence.has_no_boundary());
    }

    /// Check one root against the shared vertex bounds and expected number of selected facets.
    fn assert_materialized_batch_output(
        _decisions: &DecisionContext,
        polygons: &[ConvexPolygon],
        vertices: &[Point3],
        output: &BooleanMeshResult,
        selected_facets: usize,
    ) {
        assert_eq!(output.triangles.len(), selected_facets);
        assert_eq!(output.sources.len(), selected_facets);
        assert!(
            output
                .triangles
                .iter()
                .flatten()
                .all(|&vertex| (vertex as usize) < vertices.len())
        );
        assert!(output.sources.iter().all(|source| {
            matches!(source.orientation, -1 | 1)
                && polygons.iter().any(|polygon| {
                    polygon.mesh_index == source.mesh && polygon.polygon_index == source.triangle
                })
        }));
        assert!(crate::output::boolean_mesh_closure_evidence(output).has_no_boundary());
    }

    /// Sum signed origin-based determinants over oriented triangles. A closed tetrahedron with
    /// positive axis intercepts a, b, c contributes their product in outward orientation.
    fn signed_six_volume(vertices: &[Point3], output: &BooleanMeshResult) -> Real {
        let mut volume = Real::zero();
        for triangle in &output.triangles {
            let a = &vertices[triangle[0] as usize];
            let b = &vertices[triangle[1] as usize];
            let c = &vertices[triangle[2] as usize];
            volume += &a.x * &(&b.y * &c.z - &b.z * &c.y)
                + &a.y * &(&b.z * &c.x - &b.x * &c.z)
                + &a.z * &(&b.x * &c.y - &b.y * &c.x);
        }
        volume
    }

    /// A ray through the artificial diagonal of a split triangle is degenerate on both
    /// pieces but crosses the original source once with certified orientation.
    #[test]
    fn source_winding_ray_ignores_artificial_corefinement_edges() {
        let source = triangle([p(0, 0, 0), p(4, 0, 0), p(0, 4, 0)], 0, 0, [0, 1, 2]);
        let points = [p(0, 0, 0), p(4, 0, 0), p(2, 2, 0), p(0, 4, 0)];
        let origin = p(1, 1, -1);
        let direction = Vector3::new([Real::zero(), Real::zero(), Real::one()]);

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            assert!(matches!(
                ray_source_polygon_relation(&decisions, &source, &origin, &direction, false)
                    .unwrap(),
                RayFacetRelation::Ahead { frontward: true }
            ));
            for triangle in [[0, 1, 2], [0, 2, 3]] {
                assert!(matches!(
                    ray_facet_relation(&decisions, &points, triangle, &origin, &direction, false)
                        .unwrap(),
                    RayFacetRelation::Degenerate
                ));
            }
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Check compact ordinals against the published arena extent without
    /// allocating billions of points. Absence and the largest valid ID differ.
    #[test]
    fn output_vertex_remap_checks_the_actual_arena_extent() {
        let missing = Err(HypermeshError::SurfaceArrangementFailed {
            reason: "surface output point has no compact vertex",
        });
        let map = [u32::MAX, 0, 2];
        assert_eq!(remap_output_vertex(&map, 0, u32::MAX as usize), missing);
        assert_eq!(remap_output_vertex(&map, 1, 1), Ok(0));
        assert_eq!(remap_output_vertex(&map, 2, 2), missing);
        assert_eq!(remap_output_vertex(&map, 3, 3), missing);
        if let Some(full) = (u32::MAX as usize).checked_add(1) {
            assert_eq!(remap_output_vertex(&map, 0, full), Ok(u32::MAX));
        }
    }

    /// A refused parent table is retryable. Number components by their least
    /// member, including interleaved nodes with more than one parent hop.
    #[test]
    fn cell_parent_storage_and_compaction_preserve_the_partition() {
        let result = crate::test_allocation::refuse(None, 0, || CellDisjointSets::new(8));
        crate::test_support::assert_refusal(result, "surface cell side nodes");
        if let Some(too_many) = (u32::MAX as usize).checked_add(1) {
            assert!(matches!(
                CellDisjointSets::new(too_many),
                Err(HypermeshError::CapacityOverflow {
                    operation: "surface cell side nodes"
                })
            ));
        }
        let mut sets = CellDisjointSets::new(8).unwrap();
        for (left, right) in [(7, 5), (5, 2), (4, 6), (2, 1), (0, 4)] {
            sets.union(left, right);
        }
        let allocation = sets.parents.as_ptr();
        let (cells, count) = crate::test_allocation::refuse(None, 0, || {
            let result = sets.into_cells();
            // The refusal must still be armed after compaction.
            assert!(Vec::<u8>::new().try_reserve_exact(1).is_err());
            result
        });
        assert_eq!(cells.as_ptr(), allocation);
        assert_eq!(cells, [0, 1, 1, 2, 0, 1, 0, 1]);
        assert_eq!(count, 3);
        assert_eq!(CellDisjointSets::new(0).unwrap().into_cells(), (vec![], 0));
    }

    /// Compare both edge insertion orders for every simple graph on five
    /// nodes with transitive closure of the adjacency matrix. Rank components
    /// by their first reachable member to check the published cell numbering.
    #[test]
    fn cell_labels_match_reachability_for_every_five_node_graph() {
        let edges: Vec<_> = (0..5).flat_map(|a| (0..a).map(move |b| (a, b))).collect();
        for graph in 0..(1 << edges.len()) {
            let mut forward = CellDisjointSets::new(5).unwrap();
            let mut backward = CellDisjointSets::new(5).unwrap();
            let mut reachable: [u8; 5] = std::array::from_fn(|node| 1 << node);
            for (bit, &(a, b)) in edges.iter().enumerate() {
                if graph & (1 << bit) != 0 {
                    forward.union(a, b);
                    reachable[a] |= 1 << b;
                    reachable[b] |= 1 << a;
                }
            }
            for (bit, &(a, b)) in edges.iter().enumerate().rev() {
                if graph & (1 << bit) != 0 {
                    backward.union(b, a);
                }
            }
            for via in 0..5 {
                let from_via = reachable[via];
                for row in &mut reachable {
                    if *row & (1 << via) != 0 {
                        *row |= from_via;
                    }
                }
            }
            let roots = reachable.map(u8::trailing_zeros);
            let distinct: BTreeSet<_> = roots.iter().copied().collect();
            let expected = roots.map(|root| distinct.range(..root).count() as u32);
            for sets in [forward, backward] {
                let (cells, count) = sets.into_cells();
                assert_eq!(count as usize, distinct.len(), "graph {graph}");
                assert_eq!(cells, expected, "graph {graph}");
            }
        }
    }

    /// Each cell-truth and initial selection reservation must preserve its native
    /// error. Retry on the same tetrahedron and distinguish the solid, exterior
    /// complement and empty roots by orientation, membership and provenance.
    #[test]
    fn refused_boolean_output_tables_preserve_the_cause_and_retry() {
        use crate::test_allocation::refuse;
        use crate::test_support::assert_refusal;
        use crate::winding::BooleanOp;
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        let polygons = tetrahedron([0, 0, 0], 2, 0, 0, 0, 0, 1);
        let arrangement = arrange_surface(&decisions, &polygons).unwrap();
        let nodes = [
            CellTruthNode::Operand(0),
            CellTruthNode::Not(0),
            CellTruthNode::False,
        ];
        let roots = [0, 1, 2];
        for (skip, stage) in [
            "surface cell expression truth table",
            "surface cell expression node state",
            "surface facet expression classifications",
            "surface exterior winding state",
            "surface output exterior classifications",
        ]
        .into_iter()
        .enumerate()
        {
            let result = refuse(None, skip, || {
                arrangement.cells.classify_expressions(&nodes, &roots)
            });
            assert_refusal(result, stage);
        }
        for (skip, stage) in [
            "surface output classifications",
            "surface output used points",
            "surface outputs",
            "surface output triangle certificate",
            "surface output edge certificate",
        ]
        .into_iter()
        .enumerate()
        {
            let result = refuse(None, skip, || {
                arrangement.materialize_program(
                    &decisions,
                    &polygons,
                    BooleanProgram::Operation(BooleanOp::Union),
                )
            });
            assert_refusal(result, stage);
        }
        let batch = arrangement
            .materialize_program(
                &decisions,
                &polygons,
                BooleanProgram::Expressions {
                    nodes: &nodes,
                    roots: &roots,
                },
            )
            .unwrap();
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        assert_eq!(batch.vertices.len(), 4);
        assert_eq!(batch.results.len(), 3);
        for (result, exterior, six_volume) in
            [(&batch.results[0], false, 8), (&batch.results[1], true, -8)]
        {
            assert_eq!(result.exterior_inside, exterior);
            assert_eq!(
                signed_six_volume(&batch.vertices, result),
                Real::from(six_volume)
            );
            assert_eq!(result.triangles.len(), 4);
            assert!(crate::boolean_mesh_closure_evidence(result).is_closed());
            let source_faces = result
                .sources
                .iter()
                .map(|source| {
                    assert_eq!(
                        (source.mesh, source.orientation),
                        (0, if exterior { -1 } else { 1 })
                    );
                    source.triangle
                })
                .collect::<BTreeSet<_>>();
            assert_eq!(source_faces, BTreeSet::from([0, 1, 2, 3]));
        }
        assert_eq!(batch.results[2], BooleanMeshResult::default());
    }

    /// Compare single-row and program materialization on intersecting tetrahedra under both policies.
    #[test]
    fn one_arrangement_materializes_every_builtin_operation_deterministically() {
        let mut polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 2);
        polygons.extend(tetrahedron([1, 1, -1], 4, 1, 4, 0, 1, 2));
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let arrangement = arrange_surface(&decisions, &polygons).unwrap();
            for operation in [
                crate::winding::BooleanOp::Union,
                crate::winding::BooleanOp::Intersection,
                crate::winding::BooleanOp::Difference,
                crate::winding::BooleanOp::SymmetricDifference,
            ] {
                let selected = (0..arrangement.cells.facets.len())
                    .filter(|&facet| arrangement.cells.facet_classification(facet, operation) != 0)
                    .count();
                let first = arrangement
                    .materialize_operation(&decisions, &polygons, operation)
                    .unwrap();
                let second = arrangement
                    .materialize_program(
                        &decisions,
                        &polygons,
                        BooleanProgram::Operation(operation),
                    )
                    .unwrap();
                assert_eq!(first, second);
                assert_materialized_output(&decisions, &polygons, &first, selected);
                assert_eq!(
                    classify_real(
                        &decisions,
                        &signed_six_volume(&first.vertices, &first.results[0]),
                    )
                    .unwrap(),
                    Classification::Positive
                );
            }
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Accept disjoint intersection and contact unions with balanced non-manifold edges.
    #[test]
    fn direct_materialization_accepts_empty_and_balanced_nonmanifold_outputs() {
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);

            let mut disjoint = tetrahedron([0, 0, 0], 1, 0, 0, 0, 0, 2);
            disjoint.extend(tetrahedron([3, 0, 0], 1, 1, 4, 4, 1, 2));
            let arrangement = arrange_surface(&decisions, &disjoint).unwrap();
            let empty = arrangement
                .materialize_operation(
                    &decisions,
                    &disjoint,
                    crate::winding::BooleanOp::Intersection,
                )
                .unwrap();
            assert!(empty.vertices.is_empty());
            assert!(empty.results[0].triangles.is_empty());
            assert_materialized_output(&decisions, &disjoint, &empty, 0);

            let mut tangent = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 2);
            tangent.extend(tetrahedron_from_vertices(
                [p(0, 0, 0), p(4, 0, 0), p(0, -4, 0), p(0, 0, -4)],
                1,
                4,
                0,
                1,
                2,
            ));
            let arrangement = arrange_surface(&decisions, &tangent).unwrap();
            let union = arrangement
                .materialize_operation(&decisions, &tangent, crate::winding::BooleanOp::Union)
                .unwrap();
            assert_materialized_output(&decisions, &tangent, &union, 8);
            let evidence = crate::output::boolean_mesh_closure_evidence(&union.results[0]);
            assert_eq!(evidence.non_manifold_edges, 1);
            assert!(!evidence.is_closed());
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Corrupt classification dimensions, signs, incidences and selected geometry independently.
    #[test]
    fn direct_materialization_rejects_every_malformed_output_path() {
        let polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 1);
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        let mut arrangement = arrange_surface(&decisions, &polygons).unwrap();
        let classifications = (0..arrangement.cells.facets.len())
            .map(|facet| {
                arrangement
                    .cells
                    .facet_classification(facet, crate::winding::BooleanOp::Union)
            })
            .collect::<Vec<_>>();

        assert!(matches!(
            arrangement.materialize_classifications(
                &decisions,
                &polygons,
                &classifications[..classifications.len() - 1],
            ),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output classification matrix has invalid dimensions"
            })
        ));
        let impossible = ExpressionClassifications {
            expression_count: usize::MAX,
            facet_count: arrangement.cells.facets.len(),
            classifications: Vec::new(),
            exterior_inside: Vec::new(),
        };
        assert_eq!(
            arrangement.materialize_expression_classifications(&decisions, &polygons, &impossible),
            Err(HypermeshError::CapacityOverflow {
                operation: "surface output classification matrix",
            })
        );
        let malformed_matrix = ExpressionClassifications {
            expression_count: 2,
            facet_count: arrangement.cells.facets.len(),
            classifications: classifications.clone(),
            exterior_inside: vec![false; 2],
        };
        assert!(matches!(
            arrangement.materialize_expression_classifications(
                &decisions,
                &polygons,
                &malformed_matrix,
            ),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output classification matrix has invalid dimensions"
            })
        ));
        let wrong_facet_count = ExpressionClassifications {
            expression_count: 1,
            facet_count: arrangement.cells.facets.len() + 1,
            classifications: classifications.clone(),
            exterior_inside: vec![false],
        };
        assert!(matches!(
            arrangement.materialize_expression_classifications(
                &decisions,
                &polygons,
                &wrong_facet_count,
            ),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface expression classifications and facets differ"
            })
        ));
        let no_outputs = arrangement
            .materialize_expression_classifications(
                &decisions,
                &polygons,
                &ExpressionClassifications {
                    expression_count: 0,
                    facet_count: arrangement.cells.facets.len(),
                    classifications: Vec::new(),
                    exterior_inside: Vec::new(),
                },
            )
            .unwrap();
        assert!(no_outputs.vertices.is_empty());
        assert!(no_outputs.results.is_empty());
        let mut invalid_classification = classifications.clone();
        invalid_classification[0] = 2;
        assert!(matches!(
            arrangement
                .materialize_classifications(&decisions, &polygons, &invalid_classification,),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output classification is invalid"
            })
        ));

        let saved_point = arrangement.cells.facets[0].vertices[0];
        arrangement.cells.facets[0].vertices[0] = u32::MAX;
        assert!(matches!(
            arrangement.materialize_classifications(&decisions, &polygons, &classifications),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output facet references an absent point"
            })
        ));
        arrangement.cells.facets[0].vertices[0] = saved_point;

        let saved_point = arrangement.cells.facets[0].vertices[1];
        arrangement.cells.facets[0].vertices[1] = arrangement.cells.facets[0].vertices[0];
        assert!(matches!(
            arrangement.materialize_classifications(&decisions, &polygons, &classifications),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output contains a degenerate triangle"
            })
        ));
        arrangement.cells.facets[0].vertices[1] = saved_point;

        let saved_offset = arrangement.cells.contribution_offsets[1];
        arrangement.cells.contribution_offsets[1] = arrangement.cells.contribution_offsets[0];
        assert!(matches!(
            arrangement.materialize_classifications(&decisions, &polygons, &classifications),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output facet has no source contribution"
            })
        ));
        arrangement.cells.contribution_offsets[1] = saved_offset;

        let saved_start = arrangement.cells.contribution_offsets[0];
        arrangement.cells.contribution_offsets[0] = saved_offset;
        arrangement.cells.contribution_offsets[1] = saved_start;
        assert!(matches!(
            arrangement.materialize_classifications(&decisions, &polygons, &classifications),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output facet contribution storage is malformed"
            })
        ));
        arrangement.cells.contribution_offsets[0] = saved_start;
        arrangement.cells.contribution_offsets[1] = u32::MAX;
        assert!(matches!(
            arrangement.materialize_classifications(&decisions, &polygons, &classifications),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output facet contribution storage is malformed"
            })
        ));
        arrangement.cells.contribution_offsets[1] = saved_offset;

        let saved_orientation = arrangement.cells.contributions[0].orientation;
        arrangement.cells.contributions[0].orientation = 0;
        assert!(matches!(
            arrangement.materialize_classifications(&decisions, &polygons, &classifications),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output contribution orientation is invalid"
            })
        ));
        arrangement.cells.contributions[0].orientation = saved_orientation;

        let saved_face = arrangement.cells.contributions[0].face;
        arrangement.cells.contributions[0].face = u32::MAX;
        assert!(matches!(
            arrangement.materialize_classifications(&decisions, &polygons, &classifications),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output contribution references an absent face"
            })
        ));
        arrangement.cells.contributions[0].face = saved_face;

        let duplicate_facet = arrangement.cells.facets[0];
        let duplicate_contribution = arrangement.cells.contributions[0];
        let saved_offsets = arrangement.cells.contribution_offsets.clone();
        arrangement.cells.facets.push(duplicate_facet);
        arrangement.cells.contributions.push(duplicate_contribution);
        let mut duplicate_offsets = saved_offsets.to_vec();
        duplicate_offsets.push(arrangement.cells.contributions.len() as u32);
        arrangement.cells.contribution_offsets = duplicate_offsets.into_boxed_slice();
        let mut duplicate_classifications = classifications.clone();
        duplicate_classifications.push(classifications[0]);
        assert!(matches!(
            arrangement.materialize_classifications(
                &decisions,
                &polygons,
                &duplicate_classifications,
            ),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface output contains duplicate triangle geometry"
            })
        ));
        arrangement.cells.facets.pop();
        arrangement.cells.contributions.pop();
        arrangement.cells.contribution_offsets = saved_offsets;

        let mut open_classifications = vec![0; classifications.len()];
        open_classifications[0] = classifications[0];
        assert!(matches!(
            arrangement.materialize_classifications(&decisions, &polygons, &open_classifications,),
            Err(HypermeshError::OpenOutput { .. })
        ));

        let output = arrangement
            .materialize_classifications(&decisions, &polygons, &classifications)
            .unwrap();
        assert_eq!(
            signed_six_volume(&output.vertices, &output.results[0]),
            Real::from(64)
        );
        assert!(
            output.results[0]
                .sources
                .iter()
                .all(|source| source.orientation == 1)
        );
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    /// An unresolved triangle rank prevents strict output certification. The terminal
    /// policy consumes approximation and reports the resulting degeneracy instead of
    /// publishing the face.
    #[test]
    fn output_certification_obeys_the_strict_and_approximate_512_terminal_policy() {
        let surface = SurfaceCorefinement {
            points: vec![
                Point3::new(Real::zero(), Real::zero(), Real::zero()),
                Point3::new(Real::one(), Real::one(), Real::zero()),
                Point3::new(
                    Real::from(2),
                    Real::from(2) + terminally_unresolved_zero(),
                    Real::zero(),
                ),
            ],
            face_offsets: Vec::new().into_boxed_slice(),
            triangles: Vec::new(),
            older_points: None,
            constraint_offsets: Vec::new().into_boxed_slice(),
            constraints: Vec::new(),
            contact_offsets: Vec::new().into_boxed_slice(),
            contacts: Vec::new(),
        };
        let cells = SurfaceCellComplex {
            facets: vec![SurfaceFacet {
                vertices: [0, 1, 2],
                cells: [0, 0],
            }],
            contribution_offsets: vec![0, 0].into_boxed_slice(),
            contributions: Vec::new(),
            transitions: Vec::new().into_boxed_slice(),
            cell_windings: Vec::new().into_boxed_slice(),
            operand_count: 0,
            cell_count: 0,
            component_count: 0,
            radial_edge_count: 0,
            max_radial_degree: 0,
        };

        let strict_context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let strict = DecisionContext::new(&strict_context);
        assert!(matches!(
            certify_selected_surface_output(&strict, &surface, &cells, &[1]),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
        assert_eq!(strict.certainty(), MeshCertainty::Certified);

        let approximate_context = MeshContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
        let approximate = DecisionContext::new(&approximate_context);
        assert_eq!(
            certify_selected_surface_output(&approximate, &surface, &cells, &[1]).unwrap_err(),
            HypermeshError::SurfaceArrangementFailed {
                reason: "surface output contains a degenerate triangle",
            }
        );
        assert_eq!(
            approximate.certainty(),
            MeshCertainty::Approximate512Consumed
        );
    }

    /// Check directed cancellation, reversal, cycles and branching independently of the
    /// radial sort. Cross-check the aggregate jump and seed lookup through both single and
    /// multiple contributions.
    #[test]
    fn directed_sheet_balance_recovers_only_one_geometric_outer_pair() {
        let chain = [0, 1, 1, 2];
        let mut scratch = Vec::new();
        assert_eq!(
            geometric_facet_side_cells(&chain, &mut scratch).unwrap(),
            Some([0, 2])
        );
        assert_eq!(
            geometric_facet_outer_cells(&chain, &[0, 0, 1, 0, 1, 1], 2, &[1, 1], &mut scratch,)
                .unwrap(),
            [0, 2]
        );

        let reversed = [1, 0, 2, 1];
        assert_eq!(
            geometric_facet_side_cells(&reversed, &mut scratch).unwrap(),
            Some([2, 0])
        );
        let canceling_cycle = [0, 1, 1, 0];
        assert_eq!(
            geometric_facet_side_cells(&canceling_cycle, &mut scratch).unwrap(),
            None
        );
        assert_eq!(
            geometric_facet_outer_cells(&canceling_cycle, &[0, 1], 1, &[0], &mut scratch,).unwrap(),
            [0, 0]
        );

        for malformed in [vec![0, 1, 0, 2], vec![0, 1, 2, 3]] {
            assert_eq!(
                geometric_facet_side_cells(&malformed, &mut scratch).unwrap_err(),
                HypermeshError::SurfaceArrangementFailed {
                    reason: "surface geometric facet sheet stack branches",
                }
            );
        }
        assert_eq!(
            geometric_facet_outer_cells(&chain, &[0, 1, 2], 1, &[1], &mut scratch).unwrap_err(),
            HypermeshError::SurfaceArrangementFailed {
                reason: "surface geometric facet outer winding transition is inconsistent",
            }
        );

        let side_cells = [0, 1, 2, 3, 3, 4];
        let offsets = [0, 1, 3];
        assert_eq!(
            surface_sheet_bundle_side_cells(&side_cells, &offsets, 0, &mut scratch).unwrap(),
            (0, Some([0, 1]))
        );
        for sheet in [1, 2] {
            assert_eq!(
                surface_sheet_bundle_side_cells(&side_cells, &offsets, sheet, &mut scratch)
                    .unwrap(),
                (1, Some([2, 4]))
            );
        }
        assert!(surface_sheet_bundle_side_cells(&side_cells, &offsets, 3, &mut scratch).is_err());
    }

    /// Require one certified tetrahedron to separate winding zero from winding one across
    /// four outward faces under both policies, with six degree-two edges and intact source
    /// indices.
    #[test]
    fn exact_radial_tetrahedron_builds_two_reciprocal_cells() {
        let polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 1);
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let (certainty, surface, cells) = arranged_cells(&polygons, policy);
            assert_eq!(certainty, MeshCertainty::Certified);
            assert_eq!(surface.points.len(), 4);
            assert_eq!(cells.facets.len(), 4);
            assert_eq!(cells.contributions.len(), 4);
            assert_eq!(cells.operand_count, 1);
            assert_eq!(cells.cell_count, 2);
            assert_eq!(cells.component_count, 1);
            assert_eq!(cells.radial_edge_count, 6);
            assert_eq!(cells.max_radial_degree, 2);

            let mut windings = (0..cells.cell_count)
                .map(|cell| cells.cell_winding(cell).to_vec())
                .collect::<Vec<_>>();
            windings.sort_unstable();
            assert_eq!(windings, [vec![0], vec![1]]);
            for facet in 0..cells.facets.len() {
                assert_eq!(cells.facet_contributions(facet).len(), 1);
                assert_eq!(cells.facet_transition(facet).len(), 1);
                assert_eq!(
                    cells.facet_classification(facet, crate::winding::BooleanOp::Union)
                        * cells.facet_contributions(facet)[0].orientation,
                    1
                );
                assert!(
                    cells.facets[facet]
                        .vertices
                        .iter()
                        .all(|vertex| (*vertex as usize) < surface.points.len())
                );
                assert!((cells.facet_contributions(facet)[0].face as usize) < polygons.len());
            }
        }
    }

    /// Check that two disconnected nested shells both carry the outer winding in their
    /// shared material region. Verify all four Boolean boundary counts under both
    /// policies.
    #[test]
    fn disconnected_nested_shells_receive_global_absolute_windings() {
        let mut polygons = tetrahedron([0, 0, 0], 10, 0, 0, 0, 0, 2);
        polygons.extend(tetrahedron([2, 2, 2], 1, 1, 4, 0, 1, 2));
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let (certainty, _, cells) = arranged_cells(&polygons, policy);
            assert_eq!(certainty, MeshCertainty::Certified);
            assert_eq!(cells.facets.len(), 8);
            assert_eq!(cells.cell_count, 4);
            assert_eq!(cells.component_count, 2);
            let mut windings = (0..cells.cell_count)
                .map(|cell| cells.cell_winding(cell).to_vec())
                .collect::<Vec<_>>();
            windings.sort_unstable();
            assert_eq!(windings, [vec![0, 0], vec![1, 0], vec![1, 0], vec![1, 1]]);

            let selected = |operation| {
                (0..cells.facets.len())
                    .filter(|&facet| cells.facet_classification(facet, operation) != 0)
                    .count()
            };
            assert_eq!(selected(crate::winding::BooleanOp::Union), 4);
            assert_eq!(selected(crate::winding::BooleanOp::Intersection), 4);
            assert_eq!(selected(crate::winding::BooleanOp::Difference), 8);
            assert_eq!(selected(crate::winding::BooleanOp::SymmetricDifference), 8);
        }
    }

    /// Two coincident operands must share four geometric facets while retaining both
    /// sources, three winding states and the expected boundary counts for each Boolean
    /// operation.
    #[test]
    fn coincident_shells_bundle_multiplicity_before_cell_assembly() {
        let mut polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 2);
        polygons.extend(tetrahedron([0, 0, 0], 4, 1, 4, 0, 1, 2));
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let (certainty, surface, cells) = arranged_cells(&polygons, policy);
            assert_eq!(certainty, MeshCertainty::Certified);
            assert_eq!(surface.points.len(), 4);
            assert_eq!(cells.facets.len(), 4);
            assert_eq!(cells.contributions.len(), 8);
            assert_eq!(cells.cell_count, 3);
            assert_eq!(cells.component_count, 1);
            assert_eq!(cells.max_radial_degree, 4);
            assert!(
                (0..cells.facets.len()).all(|facet| cells.facet_contributions(facet).len() == 2)
            );
            let mut windings = (0..cells.cell_count)
                .map(|cell| cells.cell_winding(cell).to_vec())
                .collect::<Vec<_>>();
            windings.sort_unstable();
            assert_eq!(windings, [vec![0, 0], vec![1, 0], vec![1, 1]]);

            let selected = |operation| {
                (0..cells.facets.len())
                    .filter(|&facet| cells.facet_classification(facet, operation) != 0)
                    .count()
            };
            assert_eq!(selected(crate::winding::BooleanOp::Union), 4);
            assert_eq!(selected(crate::winding::BooleanOp::Intersection), 4);
            assert_eq!(selected(crate::winding::BooleanOp::Difference), 0);
            assert_eq!(selected(crate::winding::BooleanOp::SymmetricDifference), 0);
        }
    }

    /// Require one transverse component to expose all four two-operand winding states and
    /// balanced boundaries for each built-in Boolean.
    #[test]
    fn transverse_overlapping_shells_form_all_four_winding_cells() {
        let mut polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 2);
        polygons.extend(tetrahedron([1, 1, -1], 4, 1, 4, 0, 1, 2));
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let (certainty, _, cells) = arranged_cells(&polygons, policy);
            assert_eq!(certainty, MeshCertainty::Certified);
            assert_eq!(cells.component_count, 1);
            assert_eq!(cells.cell_count, 4);
            assert!(cells.max_radial_degree >= 4);
            let mut windings = (0..cells.cell_count)
                .map(|cell| cells.cell_winding(cell).to_vec())
                .collect::<Vec<_>>();
            windings.sort_unstable();
            assert_eq!(windings, [vec![0, 0], vec![0, 1], vec![1, 0], vec![1, 1]]);
            for operation in [
                crate::winding::BooleanOp::Union,
                crate::winding::BooleanOp::Intersection,
                crate::winding::BooleanOp::Difference,
                crate::winding::BooleanOp::SymmetricDifference,
            ] {
                assert!(selected_facets_are_closed(&cells, operation));
            }
        }
    }

    /// Evaluate seven roots over three nested operands, including empty and
    /// exterior-filled results. Check orientations, shared vertex use and program errors
    /// against one cell table.
    #[test]
    fn one_cell_table_evaluates_batched_arbitrary_multi_operand_expressions() {
        let mut polygons = tetrahedron([0, 0, 0], 12, 0, 0, 0, 0, 3);
        polygons.extend(tetrahedron([1, 1, 1], 6, 1, 4, 0, 1, 3));
        polygons.extend(tetrahedron([2, 2, 2], 1, 2, 8, 0, 2, 3));
        let nodes = [
            CellTruthNode::False,        // 0
            CellTruthNode::True,         // 1
            CellTruthNode::Operand(0),   // 2: A
            CellTruthNode::Operand(1),   // 3: B
            CellTruthNode::Operand(2),   // 4: C
            CellTruthNode::Not(3),       // 5: !B
            CellTruthNode::And([2, 5]),  // 6: A && !B
            CellTruthNode::Or([6, 4]),   // 7: (A && !B) || C
            CellTruthNode::Or([2, 3]),   // 8
            CellTruthNode::Or([8, 4]),   // 9: union
            CellTruthNode::And([2, 3]),  // 10
            CellTruthNode::And([10, 4]), // 11: intersection
            CellTruthNode::Not(4),       // 12: !C
            CellTruthNode::And([6, 12]), // 13: A - B - C
            CellTruthNode::Xor([2, 3]),  // 14
            CellTruthNode::Xor([14, 4]), // 15: parity
        ];
        let roots = [0_u32, 1, 9, 11, 13, 15, 7];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let arrangement = arrange_surface(&decisions, &polygons).unwrap();
            let cells = &arrangement.cells;
            assert_eq!(cells.component_count, 3);
            assert_eq!(cells.cell_count, 6);
            let classified = cells.classify_expressions(&nodes, &roots).unwrap();
            assert_eq!(classified.expression_count, roots.len());
            assert_eq!(classified.facet_count, cells.facets.len());
            assert_eq!(
                classified.exterior_inside,
                [false, true, false, false, false, false, false]
            );
            let selected = (0..classified.expression_count)
                .map(|expression| {
                    (0..classified.facet_count)
                        .filter(|&facet| classified.classification(expression, facet) != 0)
                        .count()
                })
                .collect::<Vec<_>>();
            assert_eq!(selected, [0, 0, 4, 4, 8, 12, 12]);
            let batch = arrangement
                .materialize_program(
                    &decisions,
                    &polygons,
                    BooleanProgram::Expressions {
                        nodes: &nodes,
                        roots: &roots,
                    },
                )
                .unwrap();
            assert_eq!(batch.results.len(), roots.len());
            assert_eq!(batch.vertices.len(), 12);
            assert_eq!(
                batch
                    .results
                    .iter()
                    .map(|result| result.exterior_inside)
                    .collect::<Vec<_>>(),
                classified.exterior_inside
            );
            let mut used = vec![false; batch.vertices.len()];
            for (expression, &selected_count) in selected.iter().enumerate() {
                let classifications = (0..classified.facet_count)
                    .map(|facet| classified.classification(expression, facet))
                    .collect::<Vec<_>>();
                if selected_count != 0 {
                    assert!(facet_classifications_are_closed(cells, &classifications));
                }
                let output = &batch.results[expression];
                for &vertex in output.triangles.iter().flatten() {
                    used[vertex as usize] = true;
                }
                assert_materialized_batch_output(
                    &decisions,
                    &polygons,
                    &batch.vertices,
                    output,
                    selected_count,
                );
            }
            assert!(used.into_iter().all(|is_used| is_used));

            assert!(matches!(
                cells.classify_expressions(&[CellTruthNode::Operand(3)], &[0]),
                Err(HypermeshError::InvalidBooleanProgram {
                    reason: crate::error::BooleanProgramError::OperandOutOfBounds {
                        node: 0,
                        operand: 3,
                        operand_count: 3
                    }
                })
            ));
            assert!(matches!(
                cells.classify_expressions(&[CellTruthNode::Not(0)], &[0]),
                Err(HypermeshError::InvalidBooleanProgram {
                    reason: crate::error::BooleanProgramError::NonEarlierDependency {
                        node: 0,
                        dependency: 0
                    }
                })
            ));
            assert!(matches!(
                cells.classify_expressions(&nodes, &[u32::MAX]),
                Err(HypermeshError::InvalidBooleanProgram { reason: crate::error::BooleanProgramError::RootOutOfBounds { output: 0, root: u32::MAX, node_count } }) if node_count == nodes.len()
            ));
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Require two tetrahedra touching along one edge to expose three winding states and a
    /// balanced eight-face union. Their regularized intersection has no selected facets.
    #[test]
    fn edge_tangent_closed_shells_build_one_nonmanifold_radial_component() {
        let mut polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 2);
        polygons.extend(tetrahedron_from_vertices(
            [p(0, 0, 0), p(4, 0, 0), p(0, -4, 0), p(0, 0, -4)],
            1,
            4,
            0,
            1,
            2,
        ));
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let (certainty, _, cells) = arranged_cells(&polygons, policy);
            assert_eq!(certainty, MeshCertainty::Certified);
            assert_eq!(cells.component_count, 1);
            assert_eq!(cells.cell_count, 3);
            assert_eq!(cells.max_radial_degree, 4);
            let mut windings = (0..cells.cell_count)
                .map(|cell| cells.cell_winding(cell).to_vec())
                .collect::<Vec<_>>();
            windings.sort_unstable();
            assert_eq!(windings, [vec![0, 0], vec![0, 1], vec![1, 0]]);
            assert_eq!(
                (0..cells.facets.len())
                    .filter(|&facet| {
                        cells.facet_classification(facet, crate::winding::BooleanOp::Union) != 0
                    })
                    .count(),
                8
            );
            assert!(selected_facets_are_closed(
                &cells,
                crate::winding::BooleanOp::Union
            ));
            assert_eq!(
                (0..cells.facets.len())
                    .filter(|&facet| {
                        cells.facet_classification(facet, crate::winding::BooleanOp::Intersection)
                            != 0
                    })
                    .count(),
                0
            );
        }
    }

    /// Check the four winding states across an oppositely oriented shared triangle of
    /// distinct operands. Verify Boolean selections in both difference directions and
    /// materialize the reverse difference.
    #[test]
    fn opposite_side_face_coincidence_classifies_shared_interface_once() {
        let a = p(4, 0, 0);
        let b = p(0, 4, 0);
        let c = p(0, 0, 4);
        let mut polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 2);
        polygons.extend(tetrahedron_from_vertices(
            [a, b, c, p(4, 4, 4)],
            1,
            4,
            0,
            1,
            2,
        ));
        let b_minus_a = [
            CellTruthNode::Operand(0),
            CellTruthNode::Operand(1),
            CellTruthNode::Not(0),
            CellTruthNode::And([1, 2]),
        ];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let arrangement = arrange_surface(&decisions, &polygons).unwrap();
            let cells = &arrangement.cells;
            assert_eq!(cells.facets.len(), 7);
            assert_eq!(cells.contributions.len(), 8);
            assert_eq!(cells.component_count, 1);
            assert_eq!(cells.cell_count, 4);
            let mut windings = (0..cells.cell_count)
                .map(|cell| cells.cell_winding(cell).to_vec())
                .collect::<Vec<_>>();
            windings.sort_unstable();
            assert_eq!(windings, [vec![0, 0], vec![0, 1], vec![1, 0], vec![1, 1]]);
            let selected = |operation| {
                (0..cells.facets.len())
                    .filter(|&facet| cells.facet_classification(facet, operation) != 0)
                    .count()
            };
            assert_eq!(selected(crate::winding::BooleanOp::Union), 6);
            assert_eq!(selected(crate::winding::BooleanOp::Intersection), 0);
            assert_eq!(selected(crate::winding::BooleanOp::Difference), 4);
            assert_eq!(selected(crate::winding::BooleanOp::SymmetricDifference), 6);
            let reverse = cells.classify_expressions(&b_minus_a, &[3]).unwrap();
            let reverse_classifications = (0..reverse.facet_count)
                .map(|facet| reverse.classification(0, facet))
                .collect::<Vec<_>>();
            assert_eq!(
                reverse_classifications
                    .iter()
                    .filter(|classification| **classification != 0)
                    .count(),
                4
            );
            assert!(facet_classifications_are_closed(
                cells,
                &reverse_classifications
            ));
            let reverse_output = arrangement
                .materialize_classifications(&decisions, &polygons, &reverse_classifications)
                .unwrap();
            assert_materialized_output(&decisions, &polygons, &reverse_output, 4);
            assert!(selected_facets_are_closed(
                cells,
                crate::winding::BooleanOp::Union
            ));
            assert!(selected_facets_are_closed(
                cells,
                crate::winding::BooleanOp::Difference
            ));
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Keep both sources of a same-operand interface while verifying its zero jump, equal
    /// side windings and exclusion from the materialized six-face union.
    #[test]
    fn same_operand_opposite_side_coincidence_removes_the_internal_sheet_cycle() {
        let a = p(4, 0, 0);
        let b = p(0, 4, 0);
        let c = p(0, 0, 4);
        let mut polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 1);
        polygons.extend(tetrahedron_from_vertices(
            [a, b, c, p(4, 4, 4)],
            1,
            4,
            4,
            0,
            1,
        ));

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let arrangement = arrange_surface(&decisions, &polygons).unwrap();
            let cells = &arrangement.cells;
            assert_eq!(cells.facets.len(), 7);
            assert_eq!(cells.contributions.len(), 8);
            assert_eq!(cells.component_count, 1);

            let shared = (0..cells.facets.len())
                .filter(|&facet| cells.facet_contributions(facet).len() == 2)
                .collect::<Vec<_>>();
            assert_eq!(shared.len(), 1);
            assert_eq!(cells.facet_transition(shared[0]), [0]);
            assert_eq!(
                cells.cell_winding(cells.facets[shared[0]].cells[FRONT]),
                cells.cell_winding(cells.facets[shared[0]].cells[BACK])
            );
            assert_eq!(
                cells.facet_classification(shared[0], crate::winding::BooleanOp::Union),
                0
            );
            assert_eq!(
                (0..cells.facets.len())
                    .filter(|&facet| {
                        cells.facet_classification(facet, crate::winding::BooleanOp::Union) != 0
                    })
                    .count(),
                6
            );
            assert!(selected_facets_are_closed(
                cells,
                crate::winding::BooleanOp::Union
            ));
            let output = arrangement
                .materialize_operation(&decisions, &polygons, crate::winding::BooleanOp::Union)
                .unwrap();
            assert_materialized_output(&decisions, &polygons, &output, 6);
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// A negative jump on a nested shell must cancel the outer winding inside the cavity
    /// while preserving both boundaries in the union.
    #[test]
    fn nested_negative_shell_forms_an_exact_cavity() {
        let mut polygons = tetrahedron([0, 0, 0], 12, 0, 0, 0, 0, 1);
        let mut cavity = tetrahedron([2, 2, 2], 2, 0, 4, 4, 0, 1);
        for polygon in &mut cavity {
            polygon.delta_w[0] = -1;
        }
        polygons.extend(cavity);

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let (certainty, _, cells) = arranged_cells(&polygons, policy);
            assert_eq!(certainty, MeshCertainty::Certified);
            assert_eq!(cells.facets.len(), 8);
            assert_eq!(cells.cell_count, 4);
            assert_eq!(cells.component_count, 2);
            let mut windings = (0..cells.cell_count)
                .map(|cell| cells.cell_winding(cell).to_vec())
                .collect::<Vec<_>>();
            windings.sort_unstable();
            assert_eq!(windings, [vec![0], vec![0], vec![1], vec![1]]);
            assert_eq!(
                (0..cells.facets.len())
                    .filter(|&facet| {
                        cells.facet_classification(facet, crate::winding::BooleanOp::Union) != 0
                    })
                    .count(),
                8
            );
            assert!(selected_facets_are_closed(
                &cells,
                crate::winding::BooleanOp::Union
            ));
        }
    }

    /// Require the through-hole of the voxel ring to remain connected to the exterior.
    /// Check two cell labels, all 96 degree-two edges and the closed 64-triangle boundary.
    #[test]
    fn genus_one_voxel_ring_has_one_inside_and_one_outside_cell() {
        let polygons = voxel_ring(0, 1);
        assert_eq!(polygons.len(), 64);
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let (certainty, surface, cells) = arranged_cells(&polygons, policy);
            assert_eq!(certainty, MeshCertainty::Certified);
            assert_eq!(surface.points.len(), 32);
            assert_eq!(cells.facets.len(), 64);
            assert_eq!(cells.cell_count, 2);
            assert_eq!(cells.component_count, 1);
            assert_eq!(cells.radial_edge_count, 96);
            assert_eq!(cells.max_radial_degree, 2);
            let mut windings = (0..cells.cell_count)
                .map(|cell| cells.cell_winding(cell).to_vec())
                .collect::<Vec<_>>();
            windings.sort_unstable();
            assert_eq!(windings, [vec![0], vec![1]]);
            assert_eq!(
                (0..cells.facets.len())
                    .filter(|&facet| {
                        cells.facet_classification(facet, crate::winding::BooleanOp::Union) != 0
                    })
                    .count(),
                64
            );
            assert!(selected_facets_are_closed(
                &cells,
                crate::winding::BooleanOp::Union
            ));
        }
    }

    /// Transverse shells of one operand must retain winding two in the overlap while
    /// selecting only the closed exterior boundary for union.
    #[test]
    fn same_operand_transverse_pwn_preserves_winding_multiplicity() {
        let mut polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 1);
        polygons.extend(tetrahedron([1, 1, -1], 4, 0, 4, 4, 0, 1));
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let (certainty, _, cells) = arranged_cells(&polygons, policy);
            assert_eq!(certainty, MeshCertainty::Certified);
            assert_eq!(cells.component_count, 1);
            assert_eq!(cells.cell_count, 4);
            assert!(cells.max_radial_degree >= 4);
            let mut windings = (0..cells.cell_count)
                .map(|cell| cells.cell_winding(cell).to_vec())
                .collect::<Vec<_>>();
            windings.sort_unstable();
            assert_eq!(windings, [vec![0], vec![1], vec![1], vec![2]]);
            let selected = (0..cells.facets.len())
                .filter(|&facet| {
                    cells.facet_classification(facet, crate::winding::BooleanOp::Union) != 0
                })
                .count();
            assert!(selected > 0);
            assert!(selected < cells.facets.len());
            assert!(selected_facets_are_closed(
                &cells,
                crate::winding::BooleanOp::Union
            ));
        }
    }

    /// Compare cell winding multisets, certified receipts and symmetric Boolean boundary
    /// counts after a reflected similarity, source reversal and operand relabeling.
    #[test]
    fn exact_embedding_and_operand_permutation_preserve_cell_truth() {
        let first = [p(0, 0, 0), p(4, 0, 0), p(0, 4, 0), p(0, 0, 4)];
        let second = [p(1, 1, -1), p(5, 1, -1), p(1, 5, -1), p(1, 1, 3)];
        let transform = |[x, y, z]: [i64; 3]| p(100 - 7 * z, -50 + 7 * x, 33 + 7 * y);
        let transformed_first = [
            transform([0, 0, 0]),
            transform([4, 0, 0]),
            transform([0, 4, 0]),
            transform([0, 0, 4]),
        ];
        let transformed_second = [
            transform([1, 1, -1]),
            transform([5, 1, -1]),
            transform([1, 5, -1]),
            transform([1, 1, 3]),
        ];

        let build =
            |left: [Point3; 4], right: [Point3; 4], left_operand: usize, right_operand: usize| {
                let mut polygons = tetrahedron_from_vertices(left, 0, 0, 0, left_operand, 2);
                polygons.extend(tetrahedron_from_vertices(right, 1, 4, 0, right_operand, 2));
                polygons
            };
        let base = build(first.clone(), second.clone(), 0, 1);
        let transformed = build(transformed_first, transformed_second, 0, 1);
        let permuted = build(first, second, 1, 0);
        let mut reordered = base.clone();
        reordered.reverse();

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let (base_certainty, base_surface, base_cells) = arranged_cells(&base, policy);
            let (transformed_certainty, transformed_surface, transformed_cells) =
                arranged_cells(&transformed, policy);
            let (permuted_certainty, _, permuted_cells) = arranged_cells(&permuted, policy);
            let (reordered_certainty, reordered_surface, reordered_cells) =
                arranged_cells(&reordered, policy);
            assert_eq!(base_certainty, MeshCertainty::Certified);
            assert_eq!(transformed_certainty, base_certainty);
            assert_eq!(permuted_certainty, base_certainty);
            assert_eq!(reordered_certainty, base_certainty);
            assert_eq!(transformed_surface.points.len(), base_surface.points.len());
            assert_eq!(reordered_surface.points.len(), base_surface.points.len());
            assert_eq!(transformed_cells.facets.len(), base_cells.facets.len());
            assert_eq!(reordered_cells.facets.len(), base_cells.facets.len());
            assert_eq!(transformed_cells.cell_count, base_cells.cell_count);
            assert_eq!(reordered_cells.cell_count, base_cells.cell_count);
            assert_eq!(
                transformed_cells.component_count,
                base_cells.component_count
            );
            assert_eq!(reordered_cells.component_count, base_cells.component_count);
            assert_eq!(
                transformed_cells.max_radial_degree,
                base_cells.max_radial_degree
            );
            assert_eq!(
                reordered_cells.max_radial_degree,
                base_cells.max_radial_degree
            );

            let signature = |cells: &SurfaceCellComplex| {
                let mut windings = (0..cells.cell_count)
                    .map(|cell| cells.cell_winding(cell).to_vec())
                    .collect::<Vec<_>>();
                windings.sort_unstable();
                windings
            };
            let base_signature = signature(&base_cells);
            assert_eq!(signature(&transformed_cells), base_signature);
            assert_eq!(signature(&reordered_cells), base_signature);
            let mut swapped_signature = signature(&permuted_cells)
                .into_iter()
                .map(|winding| vec![winding[1], winding[0]])
                .collect::<Vec<_>>();
            swapped_signature.sort_unstable();
            assert_eq!(swapped_signature, base_signature);

            for operation in [
                crate::winding::BooleanOp::Union,
                crate::winding::BooleanOp::Intersection,
                crate::winding::BooleanOp::SymmetricDifference,
            ] {
                let selected = |cells: &SurfaceCellComplex| {
                    (0..cells.facets.len())
                        .filter(|&facet| cells.facet_classification(facet, operation) != 0)
                        .count()
                };
                assert_eq!(selected(&transformed_cells), selected(&base_cells));
                assert_eq!(selected(&reordered_cells), selected(&base_cells));
                assert_eq!(selected(&permuted_cells), selected(&base_cells));
                assert!(selected_facets_are_closed(&base_cells, operation));
                assert!(selected_facets_are_closed(&transformed_cells, operation));
                assert!(selected_facets_are_closed(&reordered_cells, operation));
                assert!(selected_facets_are_closed(&permuted_cells, operation));
            }
        }
    }

    /// Check 40 disjoint operands in one expression batch. Union and parity keep all
    /// faces, intersection keeps none and all three outputs share the compact vertex
    /// table.
    #[test]
    fn forty_operands_share_one_arrangement_and_batched_truth_table() {
        /// Give each disjoint tetrahedron its own operand and component.
        /// All three expressions read the same forty winding entries per cell.
        const OPERAND_COUNT: usize = 40;
        let mut polygons = Vec::with_capacity(OPERAND_COUNT * 4);
        for operand in 0..OPERAND_COUNT {
            let x = i64::try_from(operand).unwrap() * 3;
            polygons.extend(tetrahedron(
                [x, 0, 0],
                1,
                operand,
                operand * 4,
                0,
                operand,
                OPERAND_COUNT,
            ));
        }
        let mut nodes = (0..OPERAND_COUNT)
            .map(|operand| CellTruthNode::Operand(u32::try_from(operand).unwrap()))
            .collect::<Vec<_>>();
        let mut union = 0_u32;
        for operand in 1..OPERAND_COUNT {
            nodes.push(CellTruthNode::Or([union, u32::try_from(operand).unwrap()]));
            union = u32::try_from(nodes.len() - 1).unwrap();
        }
        let mut intersection = 0_u32;
        for operand in 1..OPERAND_COUNT {
            nodes.push(CellTruthNode::And([
                intersection,
                u32::try_from(operand).unwrap(),
            ]));
            intersection = u32::try_from(nodes.len() - 1).unwrap();
        }
        let mut parity = 0_u32;
        for operand in 1..OPERAND_COUNT {
            nodes.push(CellTruthNode::Xor([
                parity,
                u32::try_from(operand).unwrap(),
            ]));
            parity = u32::try_from(nodes.len() - 1).unwrap();
        }

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let arrangement = arrange_surface(&decisions, &polygons).unwrap();
            let cells = &arrangement.cells;
            assert_eq!(cells.operand_count, OPERAND_COUNT);
            assert_eq!(cells.component_count as usize, OPERAND_COUNT);
            assert_eq!(cells.cell_count as usize, OPERAND_COUNT * 2);
            let classified = cells
                .classify_expressions(&nodes, &[union, intersection, parity])
                .unwrap();
            let selected = (0..classified.expression_count)
                .map(|expression| {
                    (0..classified.facet_count)
                        .filter(|&facet| classified.classification(expression, facet) != 0)
                        .count()
                })
                .collect::<Vec<_>>();
            assert_eq!(selected, [OPERAND_COUNT * 4, 0, OPERAND_COUNT * 4]);
            let batch = arrangement
                .materialize_expression_classifications(&decisions, &polygons, &classified)
                .unwrap();
            assert_eq!(batch.results.len(), 3);
            assert_eq!(batch.vertices.len(), OPERAND_COUNT * 4);
            for (expression, &selected_count) in selected.iter().enumerate() {
                let classifications = (0..classified.facet_count)
                    .map(|facet| classified.classification(expression, facet))
                    .collect::<Vec<_>>();
                if selected_count != 0 {
                    assert!(facet_classifications_are_closed(cells, &classifications));
                }
                assert_materialized_batch_output(
                    &decisions,
                    &polygons,
                    &batch.vertices,
                    &batch.results[expression],
                    selected_count,
                );
            }
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Verify each disjoint tetrahedron contributes two cells and all four output faces
    /// with sources under both policies. Use 32 shells by default or a positive count from
    /// `HYPERMESH_TOPOLOGY_SHELLS`.
    #[test]
    fn disconnected_shell_scaling_preserves_every_exact_component() {
        let shell_count = std::env::var("HYPERMESH_TOPOLOGY_SHELLS")
            .ok()
            .and_then(|value| value.parse::<usize>().ok())
            .unwrap_or(32);
        assert!(shell_count > 0);
        let mut polygons = Vec::with_capacity(shell_count.saturating_mul(4));
        for shell in 0..shell_count {
            let x = i64::try_from(shell).unwrap().checked_mul(3).unwrap();
            polygons.extend(tetrahedron([x, 0, 0], 1, 0, shell * 4, shell * 4, 0, 1));
        }
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let arrangement = arrange_surface(&decisions, &polygons).unwrap();
            let surface = &arrangement.corefinement;
            let cells = &arrangement.cells;
            assert_eq!(surface.points.len(), shell_count * 4);
            assert_eq!(cells.facets.len(), shell_count * 4);
            assert_eq!(cells.cell_count as usize, shell_count * 2);
            assert_eq!(cells.component_count as usize, shell_count);
            assert_eq!(cells.radial_edge_count as usize, shell_count * 6);
            assert_eq!(cells.max_radial_degree, 2);
            assert_eq!(
                (0..cells.facets.len())
                    .filter(|&facet| {
                        cells.facet_classification(facet, crate::winding::BooleanOp::Union) != 0
                    })
                    .count(),
                shell_count * 4
            );
            assert!(selected_facets_are_closed(
                cells,
                crate::winding::BooleanOp::Union
            ));
            let output = arrangement
                .materialize_operation(&decisions, &polygons, crate::winding::BooleanOp::Union)
                .unwrap();
            assert_eq!(output.vertices.len(), shell_count * 4);
            assert_eq!(output.results[0].triangles.len(), shell_count * 4);
            assert_eq!(output.results[0].sources.len(), shell_count * 4);
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Duplicating one orientation or reversing it in another operand cannot close a
    /// one-ray edge. Verify rejection of both two-sheet and larger stacks without a
    /// certainty downgrade.
    #[test]
    fn one_ray_requires_cancellation_in_each_operand() {
        for copies in [1, 2] {
            for cross_operand in [false, true] {
                let mut polygons = Vec::new();
                for copy in 0..copies {
                    let mut first =
                        triangle([p(0, 0, 0), p(4, 0, 0), p(0, 4, 0)], 0, copy * 2, [0, 1, 2]);
                    first.delta_w = vec![1, 0];
                    let mut second = if cross_operand {
                        triangle(
                            [p(0, 4, 0), p(4, 0, 0), p(0, 0, 0)],
                            1,
                            copy * 2 + 1,
                            [2, 1, 0],
                        )
                    } else {
                        triangle(
                            [p(0, 0, 0), p(4, 0, 0), p(0, 4, 0)],
                            0,
                            copy * 2 + 1,
                            [0, 1, 2],
                        )
                    };
                    second.delta_w = if cross_operand {
                        vec![0, 1]
                    } else {
                        vec![1, 0]
                    };
                    polygons.extend([first, second]);
                }
                for policy in [
                    hyperlimit::PredicatePolicy::STRICT,
                    hyperlimit::PredicatePolicy::APPROXIMATE_512,
                ] {
                    let context = MeshContext::new(policy);
                    let decisions = DecisionContext::new(&context);
                    assert_eq!(
                        arrange_surface(&decisions, &polygons).err().unwrap(),
                        HypermeshError::SurfaceArrangementFailed {
                            reason: if copies == 1 {
                                "two-facet radial edge has one geometric ray"
                            } else {
                                "surface radial edge has fewer than two geometric rays"
                            },
                        }
                    );
                    assert_eq!(decisions.certainty(), MeshCertainty::Certified);
                }
            }
        }
    }

    /// An isolated triangle cannot bound a volume. Both policies must reject its one-ray
    /// edge during cell assembly with a certified decision.
    #[test]
    fn open_surface_is_rejected_by_exact_radial_topology() {
        let polygons = vec![triangle(
            [p(0, 0, 0), p(4, 0, 0), p(0, 4, 0)],
            0,
            0,
            [0, 1, 2],
        )];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
            let surface = corefine_test_surface(&decisions, &polygons, &graph).unwrap();
            let source_bvh = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
                .unwrap()
                .compact()
                .unwrap();
            assert_eq!(
                assemble_surface_cells(&decisions, &polygons, &surface, &[], None, &source_bvh)
                    .unwrap_err(),
                HypermeshError::SurfaceArrangementFailed {
                    reason: "surface radial edge has fewer than two geometric rays",
                }
            );
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Corrupt retained pair order, source IDs, operand width and point incidence
    /// separately and check the exact assembly diagnostic for each under strict decisions.
    #[test]
    fn surface_topology_rejects_malformed_incidence_and_winding_dimensions() {
        let polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 2);
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
        let mut surface = corefine_test_surface(&decisions, &polygons, &graph).unwrap();
        let source_bvh = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();

        let malformed_pair_sets = [
            vec![(u64::from(1_u32) << u32::BITS) | 1],
            vec![source_face_pair_key(0, polygons.len() as u32).unwrap()],
            vec![
                source_face_pair_key(0, 2).unwrap(),
                source_face_pair_key(0, 1).unwrap(),
            ],
        ];
        for malformed in malformed_pair_sets {
            assert_eq!(
                assemble_surface_cells(
                    &decisions,
                    &polygons,
                    &surface,
                    &malformed,
                    None,
                    &source_bvh,
                )
                .unwrap_err(),
                HypermeshError::SurfaceArrangementFailed {
                    reason: "radially separated source-face pairs are not canonical",
                }
            );
        }

        let mut malformed = polygons.clone();
        malformed[1].delta_w.pop();
        let malformed_bvh = ExactBvh::build_for_query_hierarchy_decision(&decisions, &malformed)
            .unwrap()
            .compact()
            .unwrap();
        assert_eq!(
            assemble_surface_cells(&decisions, &malformed, &surface, &[], None, &malformed_bvh)
                .unwrap_err(),
            HypermeshError::WindingDimensionMismatch {
                expected: 2,
                actual: 1,
            }
        );

        surface.triangles[0][0] = u32::MAX;
        assert_eq!(
            assemble_surface_cells(&decisions, &polygons, &surface, &[], None, &source_bvh)
                .unwrap_err(),
            HypermeshError::SurfaceArrangementFailed {
                reason: "surface facet references an absent arrangement point",
            }
        );
    }

    /// Force coincident same-operand contributions beyond the signed winding range and
    /// require assembly to return overflow without publishing partial cells.
    #[test]
    fn coincident_facet_transition_overflow_is_reported_atomically() {
        let mut polygons = tetrahedron([0, 0, 0], 4, 0, 0, 0, 0, 1);
        polygons.extend(tetrahedron([0, 0, 0], 4, 1, 4, 0, 0, 1));
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
        let surface = corefine_test_surface(&decisions, &polygons, &graph).unwrap();
        for polygon in &mut polygons[..4] {
            polygon.delta_w[0] = i32::MAX;
        }
        for polygon in &mut polygons[4..] {
            polygon.delta_w[0] = 1;
        }
        let source_bvh = ExactBvh::build_for_query_hierarchy_decision(&decisions, &polygons)
            .unwrap()
            .compact()
            .unwrap();
        assert_eq!(
            assemble_surface_cells(&decisions, &polygons, &surface, &[], None, &source_bvh)
                .unwrap_err(),
            HypermeshError::WindingOverflow
        );
    }

    /// Name a fixture cut with the operation’s source support and a second plane from a
    /// reserved test mesh, ordered canonically.
    fn test_split_line(face: usize, plane: u32) -> ConstructionEdgeIdentity {
        let mut planes = [
            pairwise_support_identity(face).unwrap().unwrap(),
            ConstructionPlaneIdentity {
                mesh: u32::MAX - 1,
                plane,
            },
        ];
        planes.sort_unstable();
        ConstructionEdgeIdentity::Split { planes }
    }

    /// Require the least line identity for a repeated endpoint pair and check that split
    /// edges remain sorted and unique after out-of-order insertion.
    #[test]
    fn flat_constraint_schedules_preserve_canonical_order_and_identity() {
        let low = test_split_line(0, 1);
        let high = test_split_line(0, 2);
        assert!(low < high);
        let mut constraints = vec![
            RawConstraint {
                endpoints: [4, 7],
                line: high.clone(),
            },
            RawConstraint {
                endpoints: [1, 9],
                line: high,
            },
            RawConstraint {
                endpoints: [4, 7],
                line: low.clone(),
            },
        ];
        canonicalize_constraint_lines(&mut constraints);
        assert_eq!(constraints.len(), 2);
        assert_eq!(constraints[0].endpoints, [1, 9]);
        assert_eq!(constraints[1].endpoints, [4, 7]);
        assert_eq!(constraints[1].line, low);

        let mut split_edges = Vec::new();
        for edge in [[4, 7], [1, 9], [2, 3], [4, 7], [1, 9]] {
            insert_sorted_edge(&mut split_edges, edge).unwrap();
        }
        assert_eq!(split_edges, [[1, 9], [2, 3], [4, 7]]);
    }

    /// Intersect two cuts on a common support and require the sorted triple of source
    /// planes as the point identity.
    #[test]
    fn crossing_split_lines_produce_the_canonical_plane_triple_identity() {
        let support = pairwise_support_identity(0).unwrap().unwrap();
        let identity = intersect_arrangement_lines(
            &pairwise_split_line(0, 1).unwrap(),
            &pairwise_split_line(0, 2).unwrap(),
            support,
        )
        .unwrap();
        let mut planes = [
            pairwise_support_identity(0).unwrap().unwrap(),
            pairwise_support_identity(1).unwrap().unwrap(),
            pairwise_support_identity(2).unwrap().unwrap(),
        ];
        planes.sort_unstable();
        assert_eq!(
            identity,
            ArrangementPointIdentity::Construction(ConstructionVertexIdentity::PlaneTriple {
                planes,
            })
        );
    }

    /// Give the next fixture point a distinct authored vertex name and return its interned
    /// ID, allowing coincident coordinates to reuse an existing point.
    fn insert_test_point(
        decisions: &DecisionContext,
        arena: &mut ArrangementPointArena,
        vertex: &mut u32,
        point: Point3,
    ) -> u32 {
        let identity = ArrangementPointIdentity::Construction(ConstructionVertexIdentity::Source {
            mesh: u32::MAX - 2,
            vertex: *vertex,
        });
        *vertex += 1;
        arena.insert(decisions, identity, point).unwrap()
    }

    /// Subdivide a triangle around two disjoint interior loops. Require all nine
    /// constraints as edges of the thirteen triangles and no isolated contact.
    #[test]
    fn bounded_face_pslg_keeps_disconnected_inner_cells() {
        let polygons = vec![
            triangle([p(0, 0, 0), p(20, 0, 0), p(0, 20, 0)], 0, 0, [0, 1, 2]),
            triangle([p(2, 2, 0), p(4, 2, 0), p(2, 4, 0)], 1, 1, [0, 1, 2]),
            triangle([p(8, 2, 0), p(10, 2, 0), p(8, 4, 0)], 2, 2, [0, 1, 2]),
        ];

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
            let surface = corefine_test_surface(&decisions, &polygons, &graph).unwrap();

            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
            assert_eq!(surface.face_triangles(0).len(), 13);
            assert_eq!(surface.face_constraints(0).len(), 9);
            assert!(surface.face_contacts(0).is_empty());
            assert_constraints_are_edges(&surface, 0);
        }
    }

    /// Retain nested triangular constraints on the outer face and check edge recovery in
    /// every affected subdivision under both policies.
    #[test]
    fn bounded_face_pslg_keeps_nested_constraint_loops() {
        let polygons = vec![
            triangle([p(0, 0, 0), p(30, 0, 0), p(0, 30, 0)], 0, 0, [0, 1, 2]),
            triangle([p(4, 4, 0), p(16, 4, 0), p(4, 16, 0)], 1, 1, [0, 1, 2]),
            triangle([p(6, 6, 0), p(9, 6, 0), p(6, 9, 0)], 2, 2, [0, 1, 2]),
        ];

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
            let surface = corefine_test_surface(&decisions, &polygons, &graph).unwrap();

            assert_eq!(surface.face_triangles(0).len(), 13);
            assert_eq!(surface.face_constraints(0).len(), 9);
            assert!(surface.face_contacts(0).is_empty());
            for face in 0..polygons.len() {
                assert_constraints_are_edges(&surface, face);
            }
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Locate the crossing at (5, 5, 0) and verify that all three subdivided faces use its
    /// arena ID and preserve their split constraints.
    #[test]
    fn crossing_face_constraints_share_one_triple_point() {
        #[cfg(feature = "dispatch-trace")]
        let _recording = {
            hyperreal::dispatch_trace::reset();
            hyperreal::dispatch_trace::recording_scope()
        };

        let polygons = vec![
            triangle([p(0, 0, 0), p(20, 0, 0), p(0, 20, 0)], 0, 0, [0, 1, 2]),
            triangle([p(5, -2, -2), p(5, 20, -2), p(5, -2, 2)], 1, 1, [0, 1, 2]),
            triangle([p(-2, 5, -2), p(20, 5, -2), p(-2, 5, 2)], 2, 2, [0, 1, 2]),
        ];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
            let surface = corefine_test_surface(&decisions, &polygons, &graph).unwrap();

            let center = surface
                .points
                .iter()
                .position(|point| point == &p(5, 5, 0))
                .expect("the two cuts have one exact crossing");
            assert!(surface.face_triangles(0).len() >= 8);
            for face in 0..polygons.len() {
                assert!(
                    surface
                        .face_triangles(face)
                        .iter()
                        .any(|triangle| triangle.contains(&(center as u32)))
                );
                assert_constraints_are_edges(&surface, face);
            }
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
        #[cfg(feature = "dispatch-trace")]
        {
            let trace = hyperreal::dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "line-intersection-point",
                    "exact-dyadic-stack"
                ),
                2
            );
            assert_eq!(
                trace.path_count(
                    "hypermesh",
                    "classify-point",
                    "affine-rational-floating-filter"
                ),
                119
            );
        }
    }

    /// Reverse a coincident triangle and compare its unordered subdivision with the
    /// original. Check that the point table still contains just the three source vertices.
    #[test]
    fn opposite_winding_coincident_faces_reuse_one_point_set() {
        let first = triangle([p(0, 0, 0), p(6, 0, 0), p(0, 6, 0)], 0, 0, [0, 1, 2]);
        let second = triangle([p(0, 6, 0), p(6, 0, 0), p(0, 0, 0)], 1, 1, [0, 1, 2]);
        let polygons = [first, second];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
            let surface = corefine_test_surface(&decisions, &polygons, &graph).unwrap();

            let canonical = |face: usize| {
                let mut triangles = surface.face_triangles(face).to_vec();
                for triangle in &mut triangles {
                    triangle.sort_unstable();
                }
                triangles.sort_unstable();
                triangles
            };
            assert_eq!(surface.points.len(), 3);
            assert_eq!(canonical(0), canonical(1));
            assert_constraints_are_edges(&surface, 0);
            assert_constraints_are_edges(&surface, 1);
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Identify the six vertices of a partial coplanar overlap and require the same four
    /// canonical triangles on both source faces with all constraints recovered.
    #[test]
    fn partial_coplanar_overlap_reuses_the_same_bounded_cell_triangulation() {
        let polygons = [
            triangle([p(0, 0, 0), p(6, 0, 0), p(0, 6, 0)], 0, 0, [0, 1, 2]),
            triangle([p(5, 5, 0), p(-1, 5, 0), p(5, -1, 0)], 1, 1, [0, 1, 2]),
        ];
        let overlap_points = [
            p(4, 0, 0),
            p(5, 0, 0),
            p(5, 1, 0),
            p(1, 5, 0),
            p(0, 5, 0),
            p(0, 4, 0),
        ];

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let graph = pairwise_intersections_by_polygon(&decisions, &polygons).unwrap();
            let surface = corefine_test_surface(&decisions, &polygons, &graph).unwrap();
            let overlap = surface
                .points
                .iter()
                .enumerate()
                .filter_map(|(index, point)| {
                    overlap_points
                        .contains(point)
                        .then_some(u32::try_from(index).unwrap())
                })
                .collect::<BTreeSet<_>>();
            assert_eq!(overlap.len(), overlap_points.len());

            let canonical_overlap = |face: usize| {
                let mut triangles = surface
                    .face_triangles(face)
                    .iter()
                    .copied()
                    .filter(|triangle| triangle.iter().all(|point| overlap.contains(point)))
                    .collect::<Vec<_>>();
                for triangle in &mut triangles {
                    triangle.sort_unstable();
                }
                triangles.sort_unstable();
                triangles
            };
            let left = canonical_overlap(0);
            let right = canonical_overlap(1);
            assert_eq!(left.len(), overlap_points.len() - 2);
            assert_eq!(left, right);
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
            assert_constraints_are_edges(&surface, 0);
            assert_constraints_are_edges(&surface, 1);
        }
    }

    /// Check that overlapping horizontal constraints and two terminating cuts split at the
    /// existing junctions, producing ten protected edges without extra points.
    #[test]
    fn collinear_overlaps_and_t_junctions_split_into_one_edge_set() {
        let polygon = triangle([p(0, 0, 0), p(24, 0, 0), p(0, 24, 0)], 0, 0, [0, 1, 2]);
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let mut arena = ArrangementPointArena::with_capacity(11).unwrap();
            let boundary = add_source_boundary(&decisions, &polygon, &mut arena).unwrap();
            let mut work = FaceWork {
                boundary,
                ..FaceWork::default()
            };
            let mut vertex = 0;
            for (line, endpoints) in [
                (0, [p(2, 5, 0), p(18, 5, 0)]),
                (1, [p(8, 5, 0), p(16, 5, 0)]),
                (2, [p(10, 2, 0), p(10, 5, 0)]),
                (3, [p(12, 5, 0), p(12, 8, 0)]),
            ] {
                let endpoints = endpoints
                    .map(|point| insert_test_point(&decisions, &mut arena, &mut vertex, point));
                work.constraints.push(RawConstraint {
                    endpoints,
                    line: test_split_line(0, line),
                });
            }
            let result = corefine_face(&decisions, 0, &polygon, &work, &mut arena, None).unwrap();
            assert_eq!(arena.points.len(), 11);
            assert_eq!(result.constraints.len(), 10);
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
            assert_face_result_constraints_are_edges(&result);
        }
    }

    /// Crossing IDs from earlier faces can interleave with the original projection.
    /// Splitting and triangulation must agree on order without permuting query slots.
    #[test]
    fn interleaved_projected_sites_keep_their_query_indices() {
        let site = |id: u32| ProjectedFacePoint {
            id,
            point: project_point(&p(id.into(), 0, 0), [0, 1]),
        };
        let original = [2, 5].map(site);
        let crossings = [0, 4, 9].map(site);
        let expected = [(0, 2), (2, 0), (4, 3), (5, 1), (9, 4)];
        assert!(
            ordered_projected_points(&original, &crossings)
                .map(|(i, p)| (p.id, i))
                .eq(expected)
        );
        assert!(
            ordered_projected_points(&original, [])
                .map(|(i, p)| (p.id, i))
                .eq([(2, 0), (5, 1)])
        );
        assert!(
            ordered_projected_points([], &crossings)
                .map(|(i, p)| (p.id, i))
                .eq([(0, 0), (4, 1), (9, 2)])
        );
        assert!(
            ordered_projected_points(original, crossings)
                .map(|(i, p)| (p.id, i))
                .eq(expected)
        );
    }

    /// Cross seventeen horizontal and seventeen vertical constraints under both policies.
    /// Check the complete finite grid of intersections and split edges, including boundary
    /// splits.
    #[test]
    fn dense_crossing_discovery_exhausts_the_finite_grid_without_a_pass_limit() {
        /// Use this many constraints per axis. Each vertical segment
        /// crosses every horizontal one strictly inside both segments.
        const LINE_COUNT: u32 = 17;
        let polygon = triangle([p(0, 0, 0), p(40, 0, 0), p(0, 40, 0)], 0, 0, [0, 1, 2]);
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let mut arena = ArrangementPointArena::with_capacity(3).unwrap();
            let boundary = add_source_boundary(&decisions, &polygon, &mut arena).unwrap();
            let mut work = FaceWork {
                boundary,
                ..FaceWork::default()
            };
            work.constraints
                .try_reserve((LINE_COUNT * 2) as usize)
                .unwrap();
            let mut vertex = 0;
            for coordinate in 1..=LINE_COUNT {
                let endpoints = [p(coordinate.into(), 0, 0), p(coordinate.into(), 18, 0)]
                    .map(|point| insert_test_point(&decisions, &mut arena, &mut vertex, point));
                work.constraints.push(RawConstraint {
                    endpoints,
                    line: test_split_line(0, coordinate - 1),
                });
            }
            for coordinate in 1..=LINE_COUNT {
                let endpoints = [p(0, coordinate.into(), 0), p(18, coordinate.into(), 0)]
                    .map(|point| insert_test_point(&decisions, &mut arena, &mut vertex, point));
                work.constraints.push(RawConstraint {
                    endpoints,
                    line: test_split_line(0, LINE_COUNT + coordinate - 1),
                });
            }
            #[cfg(feature = "dispatch-trace")]
            let recording = {
                hyperreal::dispatch_trace::reset();
                hyperreal::dispatch_trace::recording_scope()
            };
            let result = corefine_face(&decisions, 0, &polygon, &work, &mut arena, None).unwrap();
            #[cfg(feature = "dispatch-trace")]
            {
                drop(recording);
                let trace = hyperreal::dispatch_trace::take_trace();
                assert_eq!(trace.layer_count("hyperlimit"), 4_810_063);
                assert_eq!(
                    trace.path_count(
                        "hyperlimit",
                        "line2_orientation",
                        "certified-real-det2-filter"
                    ),
                    14_504
                );
                assert_eq!(
                    trace.path_count(
                        "hyperlimit",
                        "line2_orientation",
                        "exact-word-homogeneous-det2"
                    ),
                    646
                );
                // One fact lookup per endpoint of the 34 constraints and three boundary edges.
                assert_eq!(
                    trace.path_count("hyperlattice_point", "query", "point2-structural-facts"),
                    74
                );
            }
            assert_eq!(
                arena.points.len(),
                3 + (LINE_COUNT * LINE_COUNT + 4 * LINE_COUNT) as usize
            );
            assert_eq!(
                result.constraints.len(),
                3 + (2 * LINE_COUNT) as usize + (2 * LINE_COUNT * (LINE_COUNT + 1)) as usize
            );
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
            assert_face_result_constraints_are_edges(&result);
        }
    }

    /// Require an isolated interior contact to occur in all three output triangles and
    /// preserve every boundary edge.
    #[test]
    fn isolated_face_contact_is_retained_as_a_triangulation_vertex() {
        let polygon = triangle([p(0, 0, 0), p(8, 0, 0), p(0, 8, 0)], 0, 0, [0, 1, 2]);
        let decisions = crate::test_support::approximate_decisions();
        let mut arena = ArrangementPointArena::with_capacity(4).unwrap();
        let boundary = add_source_boundary(&decisions, &polygon, &mut arena).unwrap();
        let mut work = FaceWork {
            boundary,
            ..FaceWork::default()
        };
        let contact = arena
            .insert(
                &decisions,
                ArrangementPointIdentity::Construction(ConstructionVertexIdentity::PlaneTriple {
                    planes: [
                        ConstructionPlaneIdentity { mesh: 0, plane: 0 },
                        ConstructionPlaneIdentity { mesh: 1, plane: 0 },
                        ConstructionPlaneIdentity { mesh: 2, plane: 0 },
                    ],
                }),
                p(2, 2, 0),
            )
            .unwrap();
        work.contacts.push(contact);
        let result = corefine_face(&decisions, 0, &polygon, &work, &mut arena, None).unwrap();
        assert_eq!(result.contacts, [contact]);
        assert_eq!(result.triangles.len(), 3);
        assert!(
            result
                .triangles
                .iter()
                .all(|triangle| triangle.contains(&contact))
        );
        assert_face_result_constraints_are_edges(&result);
    }

    /// Insert distinct source names at points separated by a terminally unresolved
    /// expression. Strict insertion must report uncertainty and the 512-bit alias must
    /// leave a qualified receipt.
    #[test]
    fn point_aliasing_obeys_strict_and_approximate_512_terminal_policy() {
        let left = p(0, 0, 0);
        let mut symbolic_left = left.clone();
        symbolic_left.x = Real::one();
        let mut symbolic_right = left;
        symbolic_right.x = Real::one() + terminally_unresolved_zero();
        let first_identity =
            ArrangementPointIdentity::Construction(ConstructionVertexIdentity::Source {
                mesh: 0,
                vertex: 0,
            });
        let second_identity =
            ArrangementPointIdentity::Construction(ConstructionVertexIdentity::Source {
                mesh: 1,
                vertex: 0,
            });

        let strict_context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let strict = DecisionContext::new(&strict_context);
        let mut strict_arena = ArrangementPointArena::with_capacity(2).unwrap();
        strict_arena
            .insert(&strict, first_identity.clone(), symbolic_left.clone())
            .unwrap();
        assert!(matches!(
            strict_arena.insert(&strict, second_identity.clone(), symbolic_right.clone()),
            Err(HypermeshError::PredicateUndecided { .. })
        ));

        let approximate_context = MeshContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
        let approximate = DecisionContext::new(&approximate_context);
        let mut approximate_arena = ArrangementPointArena::with_capacity(2).unwrap();
        let first = approximate_arena
            .insert(&approximate, first_identity, symbolic_left)
            .unwrap();
        let second = approximate_arena
            .insert(&approximate, second_identity, symbolic_right)
            .unwrap();
        assert_eq!(first, second);
        assert_eq!(
            approximate.certainty(),
            MeshCertainty::Approximate512Consumed
        );
    }

    /// An unresolved coplanarity decision must block strict ray equality and qualify the
    /// accepted equality under the 512-bit terminal policy.
    #[test]
    fn radial_equality_obeys_strict_and_approximate_512_terminal_policy() {
        let symbolic_zero = terminally_unresolved_zero();
        let points = [
            p(0, 0, 0),
            p(1, 0, 0),
            p(0, 1, 0),
            Point3::new(Real::zero(), Real::one(), symbolic_zero),
        ];

        let strict_context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let strict = DecisionContext::new(&strict_context);
        assert!(matches!(
            same_radial_ray(&strict, &points, [0, 1], 2, 3, false),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
        assert_eq!(strict.certainty(), MeshCertainty::Certified);

        let approximate_context = MeshContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
        let approximate = DecisionContext::new(&approximate_context);
        assert!(same_radial_ray(&approximate, &points, [0, 1], 2, 3, false).unwrap());
        assert_eq!(
            approximate.certainty(),
            MeshCertainty::Approximate512Consumed
        );
    }

    /// Compare side partitions across all four-use permutations on two exact
    /// frames under both policies. A third face or coplanarity declines intact.
    #[test]
    fn retained_two_face_transverse_ring_matches_complete_radial_order() {
        let point_sets = [
            [
                p(0, 0, 0),
                p(1, 0, 0),
                p(0, 1, 0),
                p(0, 0, 1),
                p(0, -1, 0),
                p(0, 0, -1),
            ],
            [
                p(0, 0, 0),
                p(2, 1, 3),
                p(0, 1, 0),
                p(0, 0, 1),
                p(10, 3, 15),
                p(-4, -2, -9),
            ],
        ];
        let facets = (2_u32..=5)
            .map(|opposite| PendingFacet {
                vertices: [0, 1, opposite],
            })
            .collect::<Vec<_>>();
        let base_uses = [
            EdgeUse {
                edge: [0, 1],
                facet: 0,
                sheet: 0,
                opposite: 2,
            },
            EdgeUse {
                edge: [0, 1],
                facet: 1,
                sheet: 1,
                opposite: 3,
            },
            EdgeUse {
                edge: [0, 1],
                facet: 2,
                sheet: 2,
                opposite: 4,
            },
            EdgeUse {
                edge: [0, 1],
                facet: 3,
                sheet: 3,
                opposite: 5,
            },
        ];
        let contributions = [
            FacetContribution {
                face: 7,
                orientation: 1,
            },
            FacetContribution {
                face: u32::MAX,
                orientation: -1,
            },
            FacetContribution {
                face: 7,
                orientation: -1,
            },
            FacetContribution {
                face: u32::MAX,
                orientation: 1,
            },
        ];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            for points in &point_sets {
                for first in 0..4 {
                    for second in 0..4 {
                        for third in 0..4 {
                            for fourth in 0..4 {
                                if [first, second, third, fourth]
                                    .iter()
                                    .copied()
                                    .collect::<BTreeSet<_>>()
                                    .len()
                                    != 4
                                {
                                    continue;
                                }
                                let uses = [
                                    base_uses[first],
                                    base_uses[second],
                                    base_uses[third],
                                    base_uses[fourth],
                                ];
                                let mut retained = CellDisjointSets::new(8).unwrap();
                                assert!(
                                    try_assemble_two_face_transverse_ring(
                                        &decisions,
                                        points,
                                        &facets,
                                        [0, 1],
                                        &uses,
                                        &contributions,
                                        None,
                                        &mut retained,
                                    )
                                    .unwrap()
                                );
                                let mut complete = CellDisjointSets::new(8).unwrap();
                                assemble_radial_ring(
                                    &decisions,
                                    points,
                                    &facets,
                                    [0, 1],
                                    false,
                                    &uses,
                                    &mut Vec::new(),
                                    &mut Vec::new(),
                                    &contributions,
                                    &[],
                                    &[],
                                    None,
                                    &mut complete,
                                )
                                .unwrap();
                                assert_eq!(retained.into_cells(), complete.into_cells());
                            }
                        }
                    }
                }
            }
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }

        let decisions = crate::test_support::approximate_decisions();
        let mut three_faces = contributions;
        three_faces[1].face = 11;
        let mut untouched = CellDisjointSets::new(8).unwrap();
        assert!(
            !try_assemble_two_face_transverse_ring(
                &decisions,
                &point_sets[0],
                &facets,
                [0, 1],
                &[base_uses[3], base_uses[1], base_uses[0], base_uses[2]],
                &three_faces,
                None,
                &mut untouched
            )
            .unwrap()
        );
        assert_eq!(untouched.into_cells().1, 8);

        let coplanar_points = [
            p(0, 0, 0),
            p(1, 0, 0),
            p(0, 1, 0),
            p(0, 2, 0),
            p(0, -1, 0),
            p(0, -2, 0),
        ];
        let decisions = crate::test_support::approximate_decisions();
        let mut declined = CellDisjointSets::new(8).unwrap();
        assert!(
            !try_assemble_two_face_transverse_ring(
                &decisions,
                &coplanar_points,
                &facets,
                [0, 1],
                &base_uses,
                &contributions,
                None,
                &mut declined,
            )
            .unwrap()
        );
        assert_eq!(declined.into_cells().1, 8);
    }

    /// Compare the signed product schedule against the factored dot identity on every
    /// triple of vectors in the integer cube from −1 to 1, including zero directions.
    #[test]
    fn sign_only_radial_dot_matches_the_factored_exact_polynomial() {
        let mut vectors = Vec::with_capacity(27);
        let zero = Rational::from(0);
        for x in -1_i64..=1 {
            for y in -1_i64..=1 {
                for z in -1_i64..=1 {
                    vectors.push(Vector3::from_xyz(
                        Real::from(x),
                        Real::from(y),
                        Real::from(z),
                    ));
                }
            }
        }
        for direction in &vectors {
            for left in &vectors {
                for right in &vectors {
                    let factored = direction.dot(direction) * left.dot(right)
                        - direction.dot(left) * direction.dot(right);
                    let ordering =
                        exact_radial_perpendicular_dot_ordering(direction, left, right).unwrap();
                    assert_eq!(
                        ordering,
                        factored
                            .exact_rational_ref()
                            .unwrap()
                            .partial_cmp(&zero)
                            .unwrap()
                    );
                }
            }
        }
    }

    /// Distinguish equal source faces, a retained pair, an unproved pair and an
    /// out-of-range contribution during radial separation lookup.
    #[test]
    fn retained_radial_separation_requires_shared_face_or_proved_pair() {
        let contributions = [
            FacetContribution {
                face: 7,
                orientation: 1,
            },
            FacetContribution {
                face: 11,
                orientation: -1,
            },
            FacetContribution {
                face: 2,
                orientation: 1,
            },
            FacetContribution {
                face: 3,
                orientation: 1,
            },
            FacetContribution {
                face: 7,
                orientation: -1,
            },
        ];
        let separated = [
            source_face_pair_key(2, 7).unwrap(),
            source_face_pair_key(3, 9).unwrap(),
        ];

        assert!(sheets_have_retained_radial_separation(0, 2, &contributions, &separated,).unwrap());
        assert!(
            !sheets_have_retained_radial_separation(0, 3, &contributions, &separated,).unwrap()
        );
        assert!(sheets_have_retained_radial_separation(0, 4, &contributions, &[],).unwrap());
        assert!(matches!(
            sheets_have_retained_radial_separation(0, u32::MAX, &contributions, &separated,),
            Err(HypermeshError::SurfaceArrangementFailed {
                reason: "surface radial ring references an absent sheet contribution"
            })
        ));
    }
}
