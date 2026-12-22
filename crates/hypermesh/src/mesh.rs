//! Canonical owned triangle geometry and kernel polygon-soup preparation.

use std::collections::{BTreeSet, HashMap};
use std::num::NonZeroU32;
use std::sync::{
    Arc, OnceLock, Weak,
    atomic::{AtomicU8, Ordering},
};

use hyperlattice::{Aabb as ExactAabb, HomogeneousPoint3, Matrix4, Point3, Real, Vector3, Vector4};

use crate::ConstructionEvidence;
use crate::context::{CertaintyFact, DecisionContext, MeshCertainty, MeshContext, MeshOutcome};
use crate::error::{HypermeshError, HypermeshResult, add_capacity, reserve_exact, reserved};
use crate::geometry::{
    Aabb, Classification, Plane, affine_projective_point_decision, axis_ref, compare_real_decision,
};
use crate::point_interner::{PointCoordinates, PointInterner};
use crate::polygon::{
    CompactSourcePolygon, CompactSourcePolygons, ConvexPolygon, RetainedSourcePlanes,
    RetainedSourcePositions, points_require_wide_dyadic_plane_normalization,
    source_triangle_planes,
};
use crate::predicate::classify_point_decision;
use crate::storage_hash::{StorageHashMap, reserve_entries};
use crate::surface_reduction::RetainedPlaneClasses;
use crate::winding::mesh_winding_number_decision;

mod concatenation;

/// Triangle: three indices into a [`TriangleMesh`]'s position buffer.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Triangle {
    /// First vertex index.
    pub v0: usize,
    /// Second vertex index.
    pub v1: usize,
    /// Third vertex index.
    pub v2: usize,
}

impl Triangle {
    /// Constructs an input triangle.
    pub const fn new(v0: usize, v1: usize, v2: usize) -> Self {
        Self { v0, v1, v2 }
    }

    /// Returns the indices as an array.
    pub const fn indices(self) -> [usize; 3] {
        [self.v0, self.v1, self.v2]
    }
}

/// Cached position, topology and construction facts bound to their original buffers.
#[derive(Debug)]
pub(crate) struct TriangleMeshFacts {
    /// Weak position identity used to detect edits without retaining old coordinates.
    source_positions: Weak<[Point3]>,
    /// Weak index-buffer identity additionally required by topology-dependent facts.
    source_triangles: Weak<[Triangle]>,
    /// Certified bounds of the position table, including a cached empty extent.
    exact_bounds: OnceLock<Option<Arc<ExactAabb>>>,
    /// Strongest recorded certainty for closed piecewise-winding-number input.
    valid_pwn: CertaintyFact,
    /// Certified result of recognizing the indexed mesh as an axis-aligned box.
    axis_aligned_box: OnceLock<Option<Arc<ExactAabb>>>,
    /// Compact source planes prepared for reuse with these positions and triangles.
    source_polygon_planes: OnceLock<Arc<CompactSourcePolygons>>,
    /// Position-only dyadic normalization decision: unknown (0), skip (1), or apply (2).
    wide_dyadic_plane_schedule: AtomicU8,
    /// Certainty that distinct facets meet only at shared vertices or edges.
    embedded_complex: CertaintyFact,
    /// Oriented supports and class relations retained from a certified Boolean.
    plane_classes: Option<Arc<RetainedPlaneClasses>>,
}

impl TriangleMeshFacts {
    /// Bind fresh caches and the supplied arrangement evidence to these allocations.
    fn new(
        positions: &Arc<[Point3]>,
        triangles: &Arc<[Triangle]>,
        embedded_complex: Option<MeshCertainty>,
        plane_classes: Option<Arc<RetainedPlaneClasses>>,
    ) -> Self {
        let embedded = CertaintyFact::default();
        if let Some(certainty) = embedded_complex {
            embedded.record(certainty);
        }
        Self {
            source_positions: Arc::downgrade(positions),
            source_triangles: Arc::downgrade(triangles),
            exact_bounds: OnceLock::new(),
            valid_pwn: CertaintyFact::default(),
            axis_aligned_box: OnceLock::new(),
            source_polygon_planes: OnceLock::new(),
            wide_dyadic_plane_schedule: AtomicU8::new(0),
            embedded_complex: embedded,
            plane_classes,
        }
    }

    /// Test position allocation identity for position-only consumers.
    fn matches_positions(&self, positions: &Arc<[Point3]>) -> bool {
        std::ptr::eq(self.source_positions.as_ptr(), Arc::as_ptr(positions))
    }

    /// Test index allocation identity before using a topology-dependent fact.
    fn matches_triangles(&self, triangles: &Arc<[Triangle]>) -> bool {
        std::ptr::eq(self.source_triangles.as_ptr(), Arc::as_ptr(triangles))
    }

    /// Cache the deterministic normalization choice for the bound position slice.
    fn normalizes_wide_dyadic_planes(&self, positions: &[Point3]) -> bool {
        match self.wide_dyadic_plane_schedule.load(Ordering::Relaxed) {
            1 => false,
            2 => true,
            _ => {
                let normalize = points_require_wide_dyadic_plane_normalization(positions);
                // The fact is a deterministic property of immutable positions.
                // Concurrent first consumers may repeat the scan harmlessly.
                self.wide_dyadic_plane_schedule
                    .store(u8::from(normalize) + 1, Ordering::Relaxed);
                normalize
            }
        }
    }
}

/// Canonical owned triangle mesh.
///
/// This is the reusable geometry carrier accepted by Hypermesh operations and
/// produced from [`crate::BooleanMeshBatch`] results. Reusable exact construction
/// planes may be retained privately alongside geometry so iterated operations
/// do not need to expand them again from derived coordinates. Facts are bound
/// to the source buffers: replacing them or editing through `Arc::make_mut`
/// bypasses facts for the previous geometry. Construct a new mesh to cache
/// facts for edited buffers. While retained identities hold weak references,
/// `Arc::get_mut` can return `None` even without another strong owner.
#[derive(Clone, Debug)]
pub struct TriangleMesh {
    /// Vertex positions. Use `Arc::make_mut` for edits; retained identities hold weak references.
    pub positions: Arc<[Point3]>,
    /// Triangle indices. Use `Arc::make_mut` for edits; retained identities hold weak references.
    pub triangles: Arc<[Triangle]>,
    /// Position and topology facts shared with clones while buffer identities match.
    pub(crate) facts: Arc<TriangleMeshFacts>,
    /// Construction qualifications for the original geometry, requalified after mutation.
    construction: ConstructionEvidence,
}

impl PartialEq for TriangleMesh {
    /// Compare stored positions and oriented indices independently of retained evidence.
    fn eq(&self, other: &Self) -> bool {
        self.positions == other.positions && self.triangles == other.triangles
    }
}

impl TriangleMesh {
    /// Creates geometry with untracked preceding construction history.
    /// Use [`Self::from_construction`] to explicitly start a declared-coordinate
    /// claim or carry evidence at a construction boundary.
    pub fn new(positions: Vec<Point3>, triangles: Vec<Triangle>) -> Self {
        Self::from_shared_positions(positions.into(), triangles)
    }

    /// Creates a new construction claim with the supplied qualifications.
    /// This is an explicit source boundary, not proof of preceding intent.
    /// Derived operations must combine every parent's evidence and their actual
    /// consumed certainty. For existing meshes use the monotone
    /// [`Self::with_inherited_construction`] instead.
    pub fn from_construction(
        positions: Vec<Point3>,
        triangles: Vec<Triangle>,
        evidence: ConstructionEvidence,
    ) -> Self {
        Self::from_shared_construction(positions.into(), triangles, evidence)
    }

    /// Share the existing position arena across triangle rows with untracked
    /// source history. Construction defers index and surface validation.
    pub(crate) fn from_shared_positions(
        positions: Arc<[Point3]>,
        triangles: Vec<Triangle>,
    ) -> Self {
        Self::from_shared_construction(positions, triangles, ConstructionEvidence::UNTRACKED)
    }

    /// Attach the supplied provenance to indexed geometry backed by an existing
    /// position arena. Derived bounds, planes and closure facts start uncomputed.
    pub(crate) fn from_shared_construction(
        positions: Arc<[Point3]>,
        triangles: Vec<Triangle>,
        construction: ConstructionEvidence,
    ) -> Self {
        Self::from_shared_parts(positions, triangles, construction, None, None)
    }

    /// Mesh whose distinct triangles meet only in shared vertex indices or a
    /// shared edge. Only surface-arrangement output has this structure by
    /// construction, with the certainty of the arrangement's decisions; it
    /// lets a later arrangement whose policy admits that certainty skip
    /// testing the mesh against itself. Retained plane classes, one per
    /// triangle, let a later arrangement merge its coplanar triangles without
    /// retesting them.
    pub(crate) fn from_shared_embedded_complex(
        positions: Arc<[Point3]>,
        triangles: Vec<Triangle>,
        construction: ConstructionEvidence,
        certainty: MeshCertainty,
        plane_classes: Option<Arc<RetainedPlaneClasses>>,
    ) -> Self {
        Self::from_shared_parts(
            positions,
            triangles,
            construction,
            Some(certainty),
            plane_classes,
        )
    }

    /// Bind fresh fact storage to the two immutable buffers. Arrangement callers
    /// may supply the embedded-complex receipt and matching plane classes.
    fn from_shared_parts(
        positions: Arc<[Point3]>,
        triangles: Vec<Triangle>,
        construction: ConstructionEvidence,
        embedded_complex: Option<MeshCertainty>,
        plane_classes: Option<Arc<RetainedPlaneClasses>>,
    ) -> Self {
        let triangles = Arc::<[Triangle]>::from(triangles);
        let facts = Arc::new(TriangleMeshFacts::new(
            &positions,
            &triangles,
            embedded_complex,
            plane_classes,
        ));
        Self {
            positions,
            triangles,
            facts,
            construction,
        }
    }

    /// Whether the current buffers are a retained surface-arrangement output,
    /// whose distinct triangles meet only in shared vertices or edges, from
    /// certified decisions. Editing or replacing either buffer drops this
    /// fact.
    #[cfg(test)]
    pub(crate) fn is_certified_embedded_complex(&self) -> bool {
        self.embedded_complex_certainty() == Some(MeshCertainty::Certified)
    }

    /// The certainty of the retained embedded-complex fact, if any.
    #[cfg(test)]
    pub(crate) fn embedded_complex_certainty(&self) -> Option<MeshCertainty> {
        self.geometry_facts()
            .and_then(|facts| facts.embedded_complex.certainty())
    }

    /// Plane classes retained with the current buffers, if any.
    #[cfg(test)]
    pub(crate) fn retained_plane_classes(&self) -> Option<&RetainedPlaneClasses> {
        self.geometry_facts()
            .and_then(|facts| facts.plane_classes.as_deref())
    }

    /// Construction qualifications bound to the current geometry buffers.
    /// Replacing or editing either buffer exposes missing history and retains
    /// every previously known qualification. Validation cannot clear it.
    pub fn construction_evidence(&self) -> ConstructionEvidence {
        if self.geometry_facts().is_some() {
            self.construction
        } else {
            self.construction.after_buffer_mutation()
        }
    }

    /// Monotonically add dependency qualifications without changing geometry
    /// or local topology facts. This cannot certify a previously untracked mesh.
    pub fn with_inherited_construction(mut self, evidence: ConstructionEvidence) -> Self {
        self.construction = self.construction_evidence().combine(evidence);
        self
    }

    /// Retrieve position-only facts while the bound coordinate allocation matches.
    fn position_facts(&self) -> Option<&TriangleMeshFacts> {
        self.facts
            .matches_positions(&self.positions)
            .then_some(self.facts.as_ref())
    }

    /// Retrieve topology-dependent facts only when both bound allocations match.
    fn geometry_facts(&self) -> Option<&TriangleMeshFacts> {
        self.position_facts()
            .filter(|facts| facts.matches_triangles(&self.triangles))
    }

    /// Record an established PWN qualification if the mesh still owns the bound buffers.
    pub(crate) fn with_valid_pwn_certainty(self, certainty: MeshCertainty) -> Self {
        if let Some(facts) = self.geometry_facts() {
            facts.valid_pwn.record(certainty);
        }
        self
    }

    /// Returns a borrowed mesh view.
    pub fn as_ref(&self) -> TriangleMeshRef<'_> {
        TriangleMeshRef {
            positions: &self.positions,
            triangles: &self.triangles,
            native: Some(self),
        }
    }

    /// Builds caller-owned native vertex adjacency from triangle index rows.
    ///
    /// The result is deliberately not retained by the mesh carrier. Algorithms
    /// that reuse adjacency keep this value for the duration of their own
    /// operation, so one-shot queries do not permanently increase mesh memory.
    pub fn adjacency(&self) -> HypermeshResult<Vec<Vec<usize>>> {
        self.validate_triangle_indices()?;
        Ok(self.build_adjacency())
    }

    /// Returns `(position rows, directed adjacency entries)` counts without
    /// retaining or materializing the complete adjacency table.
    pub fn connectivity_counts(&self) -> HypermeshResult<(usize, usize)> {
        self.validate_triangle_indices()?;
        let mut edges = BTreeSet::new();
        for triangle in self.triangles.iter() {
            let [a, b, c] = triangle.indices();
            for [left, right] in [[a, b], [b, c], [c, a]] {
                if left != right {
                    edges.insert(if left < right {
                        [left, right]
                    } else {
                        [right, left]
                    });
                }
            }
        }
        let adjacency_entries =
            edges
                .len()
                .checked_mul(2)
                .ok_or(HypermeshError::CapacityOverflow {
                    operation: "connectivity counting",
                })?;
        Ok((self.positions.len(), adjacency_entries))
    }

    /// Build one sorted row of distinct neighbors per position from valid triangle
    /// indices. Edges enter both endpoint rows and self-edges are skipped.
    fn build_adjacency(&self) -> Vec<Vec<usize>> {
        let mut adjacency = vec![BTreeSet::new(); self.positions.len()];
        for triangle in self.triangles.iter() {
            let [a, b, c] = triangle.indices();
            for [left, right] in [[a, b], [b, c], [c, a]] {
                if left != right {
                    adjacency[left].insert(right);
                    adjacency[right].insert(left);
                }
            }
        }
        adjacency
            .into_iter()
            .map(|neighbors| neighbors.into_iter().collect())
            .collect()
    }

    /// Report the first position index outside the current arena in triangle
    /// traversal order. An empty triangle list needs no position rows.
    fn validate_triangle_indices(&self) -> HypermeshResult<()> {
        for triangle in self.triangles.iter() {
            if let Some(index) = triangle
                .indices()
                .into_iter()
                .find(|index| *index >= self.positions.len())
            {
                return Err(HypermeshError::VertexIndexOutOfBounds {
                    index,
                    vertex_count: self.positions.len(),
                });
            }
        }
        Ok(())
    }

    /// Validates the nonempty closed-PWN input contract used by Boolean operations.
    ///
    /// This proves valid indices, nondegenerate faces and balanced geometric
    /// edge multiplicities. It does not require manifoldness or nonzero enclosed
    /// winding, regularize the surface, or compute its bounds. Canonical empty
    /// geometry still belongs to the modeling layer's empty-set bridge.
    /// Qualified facts are reused only for matching position/index storage and
    /// an admissible policy. A stronger fact requires new native validation.
    /// The directed edge table and geometric position index report native
    /// storage failures if their required reservations are refused.
    pub fn validate_closed_pwn(&self, context: &MeshContext) -> HypermeshResult<MeshOutcome<()>> {
        let decisions = DecisionContext::new(context);
        self.validate_closed_pwn_decision(&decisions, 0)?;
        Ok(decisions.finish(()))
    }

    /// Validate this operand under the active decisions, retaining its original index in errors.
    pub(crate) fn validate_closed_pwn_decision(
        &self,
        decisions: &DecisionContext,
        mesh_index: usize,
    ) -> HypermeshResult<()> {
        let view = self.as_ref();
        view.validate_nonempty(mesh_index)?;
        if !self
            .geometry_facts()
            .is_some_and(|facts| facts.valid_pwn.consume(decisions))
        {
            validate_source_pwn(decisions, view, mesh_index)?;
        }
        Ok(())
    }

    /// Resolves a triangle's position rows, preserving invalid-index diagnostics.
    pub fn triangle_points(&self, triangle: Triangle) -> HypermeshResult<[&Point3; 3]> {
        let [a, b, c] = triangle.indices().map(|index| {
            self.positions
                .get(index)
                .ok_or(HypermeshError::VertexIndexOutOfBounds {
                    index,
                    vertex_count: self.positions.len(),
                })
        });
        Ok([a?, b?, c?])
    }

    /// Check that every indexed edge occurs once in each direction.
    ///
    /// The first out-of-range index returns [`HypermeshError::VertexIndexOutOfBounds`].
    /// An empty face list, a repeated index in a face or incorrect edge counts
    /// give `false`. The temporary edge table grows with distinct index pairs.
    /// A failed reservation returns a storage error without changing the mesh.
    ///
    /// This uses indices alone. Coincident positions with different indices stay
    /// distinct. Oppositely wound duplicate faces can pass, as can zero-area
    /// faces and shells sharing a single vertex. For coordinate-based pairing
    /// with unique nondegenerate faces use [`Self::has_paired_geometric_edges`].
    pub fn has_paired_indexed_edges(&self) -> HypermeshResult<bool> {
        self.validate_triangle_indices()?;
        let edges = directed_edge_uses(self.triangles.iter().map(|face| face.indices()))?;
        // A self-edge contributes to just one direction, so it cannot pair.
        Ok(!edges.is_empty() && edges.values().all(|uses| *uses == [1, 1]))
    }

    /// Test whether a nonempty index buffer uses each undirected edge once in each direction.
    /// Out-of-range indices and repeated vertices within a face fail. Coordinates, duplicate
    /// faces with opposite winding, vertex links and geometric intersections are unchecked.
    /// This legacy Boolean path uses infallible allocation. The replacement
    /// reports invalid indices and failed edge table growth separately.
    #[deprecated(
        since = "0.1.0",
        note = "use has_paired_indexed_edges and handle index and storage errors"
    )]
    pub fn is_closed_manifold(&self) -> bool {
        let mut edges = HashMap::<[usize; 2], [usize; 2]>::new();
        for triangle in self.triangles.iter() {
            let [a, b, c] = triangle.indices();
            if [a, b, c]
                .into_iter()
                .any(|index| index >= self.positions.len())
            {
                return false;
            }
            for [start, end] in [[a, b], [b, c], [c, a]] {
                if start == end {
                    return false;
                }
                let key = if start < end {
                    [start, end]
                } else {
                    [end, start]
                };
                edges.entry(key).or_default()[usize::from(start > end)] += 1;
            }
        }
        !self.triangles.is_empty() && edges.values().all(|uses| uses[0] == 1 && uses[1] == 1)
    }

    /// Check each face for valid indices, distinct canonical corners, nonzero
    /// area and uniqueness of its unordered corner triple. An empty face list
    /// passes after position canonicalization. Reversing the winding or giving
    /// coincident corners separate position rows does not make a face distinct.
    ///
    /// The receipt covers the comparisons consumed under the requested policy.
    /// An unresolved required predicate or failed reservation for the point or
    /// face index returns an error. The check stops at the first invalid face.
    pub fn has_unique_nondegenerate_triangles(
        &self,
        context: &MeshContext,
    ) -> HypermeshResult<MeshOutcome<bool>> {
        let decisions = DecisionContext::new(context);
        let unique = self.has_unique_nondegenerate_triangles_decision(&decisions)?;
        Ok(decisions.finish(unique))
    }

    /// Canonicalize positions under the active policy. Reject missing vertices,
    /// zero-area faces and repeated unordered triples of canonical vertex IDs.
    /// An unresolved required comparison propagates to the caller.
    pub(crate) fn has_unique_nondegenerate_triangles_decision(
        &self,
        decisions: &DecisionContext,
    ) -> HypermeshResult<bool> {
        let canonical_indices = canonical_position_indices(decisions, &self.positions)?;
        let mut seen = StorageHashMap::default();
        for triangle in self.triangles.iter() {
            let indices = triangle.indices();
            let [Some(a), Some(b), Some(c)] = indices.map(|index| self.positions.get(index)) else {
                return Ok(false);
            };
            let mut key = indices.map(|index| canonical_indices[index]);
            if key[0] == key[1]
                || key[1] == key[2]
                || key[0] == key[2]
                || !Plane::decide_points_are_nondegenerate(decisions, a, b, c)?
            {
                return Ok(false);
            }
            key.sort_unstable();
            if !register_face(&mut seen, key)? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Check oppositely paired geometric edges on a nonempty surface of unique,
    /// nondegenerate triangles. Vertex links and self-intersections are unchecked.
    ///
    /// Canonicalize independently indexed positions under the caller's
    /// predicate policy. A comparison that uses the 512-bit terminal qualifies
    /// the returned decision, including a rejection. An unresolved required
    /// comparison or failed reservation for canonical positions, faces or edges
    /// propagates as an error. An empty face list returns false immediately.
    pub fn has_paired_geometric_edges(
        &self,
        context: &MeshContext,
    ) -> HypermeshResult<MeshOutcome<bool>> {
        let decisions = DecisionContext::new(context);
        let closed = self.has_paired_geometric_edges_decision(&decisions)?;
        Ok(decisions.finish(closed))
    }

    /// Compatibility spelling of [`Self::has_paired_geometric_edges`].
    /// A positive result leaves vertex links and self-intersections unchecked.
    #[deprecated(
        since = "0.1.0",
        note = "use has_paired_geometric_edges; vertex links and embedding are unchecked"
    )]
    pub fn is_closed_manifold_geometry(
        &self,
        context: &MeshContext,
    ) -> HypermeshResult<MeshOutcome<bool>> {
        self.has_paired_geometric_edges(context)
    }

    /// Require a nonempty list of unique nondegenerate faces, then count both
    /// directions of every geometric edge. Each must occur once. Canonicalization
    /// and edge counting can fail before a closure decision is available.
    pub(crate) fn has_paired_geometric_edges_decision(
        &self,
        decisions: &DecisionContext,
    ) -> HypermeshResult<bool> {
        if self.triangles.is_empty()
            || !self.has_unique_nondegenerate_triangles_decision(decisions)?
        {
            return Ok(false);
        }
        let canonical_indices = canonical_position_indices(decisions, &self.positions)?;
        let edges = directed_edge_uses(
            self.triangles
                .iter()
                .map(|triangle| triangle.indices().map(|index| canonical_indices[index])),
        )?;
        Ok(edges.values().all(|uses| *uses == [1, 1]))
    }

    /// Bound all stored positions under the selected policy after checking triangle indices.
    /// An empty position table yields `None`. Shared arenas can include points used by other roots.
    pub fn exact_bounds(
        &self,
        context: &MeshContext,
    ) -> HypermeshResult<MeshOutcome<Option<ExactAabb>>> {
        let decisions = DecisionContext::new(context);
        let bounds = self.exact_bounds_decision(&decisions)?;
        Ok(decisions.finish(bounds))
    }

    /// Revalidate the index buffer before reusing position-bound extrema. On
    /// a miss, join the local comparison receipt and cache only certified bounds,
    /// including a certified empty position table.
    pub(crate) fn exact_bounds_decision(
        &self,
        decisions: &DecisionContext,
    ) -> HypermeshResult<Option<ExactAabb>> {
        // Position facts do not validate an independently mutated index buffer.
        self.validate_triangle_indices()?;
        let facts = self.position_facts();
        if let Some(bounds) = facts.and_then(|facts| facts.exact_bounds.get()) {
            return Ok(bounds.as_deref().cloned());
        }

        let local = decisions.isolated();
        let bounds = self.compute_exact_bounds_decision(&local);
        decisions.absorb(local.certainty());
        let bounds = bounds?;
        if local.certainty() == crate::MeshCertainty::Certified
            && let Some(facts) = facts
        {
            let _ = facts.exact_bounds.set(bounds.clone().map(Arc::new));
            return Ok(facts.exact_bounds.get().and_then(Option::as_deref).cloned());
        }
        Ok(bounds)
    }

    /// Scan every stored position for the per-axis extrema, preserving its scalar
    /// coordinates. An empty table yields no bounds. A required undecided order
    /// ends the scan.
    fn compute_exact_bounds_decision(
        &self,
        decisions: &DecisionContext,
    ) -> HypermeshResult<Option<ExactAabb>> {
        let Some(first) = self.positions.first().cloned() else {
            return Ok(None);
        };
        let mut bounds = ExactAabb::new(first.clone(), first);
        for point in &self.positions[1..] {
            for axis in 0..3 {
                let value = axis_ref(point, axis);
                let minimum = axis_ref(&bounds.mins, axis);
                if compare_real_decision(decisions, value, minimum)?.is_lt() {
                    *crate::geometry::axis_mut(&mut bounds.mins, axis) = value.clone();
                }
                let maximum = axis_ref(&bounds.maxs, axis);
                if compare_real_decision(decisions, value, maximum)?.is_gt() {
                    *crate::geometry::axis_mut(&mut bounds.maxs, axis) = value.clone();
                }
            }
        }
        Ok(Some(bounds))
    }

    /// Returns a caller-owned finite projection of every exact position.
    ///
    /// This is an explicit approximation boundary for renderers, exporters,
    /// diagnostics, and benchmarks. Native geometry remains exact.
    pub fn finite_positions(&self) -> Option<Vec<[f64; 3]>> {
        self.positions
            .iter()
            .map(|point| {
                Some([
                    point.x.to_f64_lossy()?,
                    point.y.to_f64_lossy()?,
                    point.z.to_f64_lossy()?,
                ])
            })
            .collect()
    }

    /// Returns geometry whose coordinates are exact promotions of
    /// this mesh's finite binary64 projection.
    ///
    /// `None` means at least one native coordinate has no finite projection.
    pub fn materialize_finite(&self) -> Option<Self> {
        let positions = self
            .finite_positions()?
            .into_iter()
            .map(|position| {
                Some(Point3::new(
                    Real::try_from(position[0]).ok()?,
                    Real::try_from(position[1]).ok()?,
                    Real::try_from(position[2]).ok()?,
                ))
            })
            .collect::<Option<Vec<_>>>()?;
        Some(Self::from_construction(
            positions,
            self.triangles.to_vec(),
            self.construction_evidence().with_coordinate_projection(),
        ))
    }

    /// Compute the [convex hull](crate::convex_hull()) of every stored position,
    /// including unused rows. Source face indices are ignored. The receipt
    /// reports this operation's decisions. The mesh also keeps inherited
    /// sampling, projection, mutation and predicate qualifications.
    pub fn convex_hull(&self, context: &MeshContext) -> HypermeshResult<MeshOutcome<Self>> {
        crate::convex_hull(context, &self.positions).map(|outcome| {
            outcome.map(|mesh| mesh.with_inherited_construction(self.construction_evidence()))
        })
    }

    /// Returns policy-certified bounds when the native rows form one complete
    /// axis-aligned box surface.
    pub fn axis_aligned_box_bounds(
        &self,
        context: &MeshContext,
    ) -> HypermeshResult<MeshOutcome<Option<ExactAabb>>> {
        let decisions = DecisionContext::new(context);
        let bounds = self.axis_aligned_box_bounds_decision(&decisions)?;
        Ok(decisions.finish(bounds))
    }

    /// Recognize a complete outward box against the current buffer identities.
    /// A successful match records its closure certainty. Both matches and misses
    /// can be cached when every comparison used by the recognizer was certified.
    pub(crate) fn axis_aligned_box_bounds_decision(
        &self,
        decisions: &DecisionContext,
    ) -> HypermeshResult<Option<ExactAabb>> {
        let facts = self.geometry_facts();
        if let Some(bounds) = facts.and_then(|facts| facts.axis_aligned_box.get()) {
            return Ok(bounds.as_deref().cloned());
        }

        let local = decisions.isolated();
        let bounds = self.compute_axis_aligned_box_bounds_decision(&local);
        decisions.absorb(local.certainty());
        let bounds = bounds?;
        if let Some(facts) = facts {
            if bounds.is_some() {
                facts.valid_pwn.record(local.certainty());
            }
            if local.certainty() == crate::MeshCertainty::Certified {
                let cached = bounds.as_ref().map(|bounds| {
                    facts
                        .exact_bounds
                        .get()
                        .and_then(Option::as_ref)
                        .cloned()
                        .unwrap_or_else(|| Arc::new(bounds.clone()))
                });
                let _ = facts.axis_aligned_box.set(cached);
                return Ok(facts
                    .axis_aligned_box
                    .get()
                    .and_then(Option::as_deref)
                    .cloned());
            }
        }
        Ok(bounds)
    }

    /// Check eight distinct corners of a box with three positive extents. Each
    /// face must consist of two outward triangles meeting along a face diagonal.
    /// Return no match on a shape mismatch and propagate bounds or predicate errors.
    fn compute_axis_aligned_box_bounds_decision(
        &self,
        decisions: &DecisionContext,
    ) -> HypermeshResult<Option<ExactAabb>> {
        if self.positions.len() != 8 || self.triangles.len() != 12 {
            return Ok(None);
        }
        let Some(bounds) = self.exact_bounds_decision(decisions)? else {
            return Ok(None);
        };
        for axis in 0..3 {
            if compare_real_decision(
                decisions,
                axis_ref(&bounds.mins, axis),
                axis_ref(&bounds.maxs, axis),
            )?
            .is_eq()
            {
                return Ok(None);
            }
        }

        let mut corners = [false; 8];
        let mut position_corners = [0_u8; 8];
        for (position_index, point) in self.positions.iter().enumerate() {
            let mut corner = 0;
            for axis in 0..3 {
                let value = axis_ref(point, axis);
                if compare_real_decision(decisions, value, axis_ref(&bounds.maxs, axis))?.is_eq() {
                    corner |= 1 << axis;
                } else if !compare_real_decision(decisions, value, axis_ref(&bounds.mins, axis))?
                    .is_eq()
                {
                    return Ok(None);
                }
            }
            if std::mem::replace(&mut corners[corner], true) {
                return Ok(None);
            }
            position_corners[position_index] = corner as u8;
        }
        if corners.iter().any(|present| !present) {
            return Ok(None);
        }

        let mut face_triangles = [0_u8; 6];
        let mut omitted_corner_xor = [0_u8; 6];
        for triangle in self.triangles.iter() {
            let [a, b, c] = triangle.indices();
            let Some(corners) = Option::zip(
                Option::zip(position_corners.get(a), position_corners.get(b)),
                position_corners.get(c),
            )
            .map(|((a, b), c)| [*a, *b, *c]) else {
                return Ok(None);
            };
            let corner_mask = corners
                .into_iter()
                .fold(0_u8, |mask, corner| mask | (1_u8 << corner));
            if corner_mask.count_ones() != 3 {
                return Ok(None);
            }
            let mut face = None;
            for axis in 0..3 {
                let side = (corners[0] >> axis) & 1;
                if corners.iter().all(|corner| ((corner >> axis) & 1) == side) {
                    face = Some((axis, side));
                    break;
                }
            }
            let Some((axis, side)) = face else {
                return Ok(None);
            };
            let first_axis = (axis + 1) % 3;
            let second_axis = (axis + 2) % 3;
            let coordinate = |corner: u8, axis| i8::from(((corner >> axis) & 1) != 0);
            let orientation = (coordinate(corners[1], first_axis)
                - coordinate(corners[0], first_axis))
                * (coordinate(corners[2], second_axis) - coordinate(corners[0], second_axis))
                - (coordinate(corners[1], second_axis) - coordinate(corners[0], second_axis))
                    * (coordinate(corners[2], first_axis) - coordinate(corners[0], first_axis));
            if orientation != if side == 0 { -1 } else { 1 } {
                return Ok(None);
            }
            let face = axis * 2 + usize::from(side);
            face_triangles[face] = face_triangles[face].saturating_add(1);
            // Each bit is set an even number of times among the four face
            // corners. XOR of three corner IDs therefore gives the omitted ID.
            omitted_corner_xor[face] ^= corners[0] ^ corners[1] ^ corners[2];
        }
        // Two triangles tile the face iff their omitted corners differ in
        // both in-plane bits. Adjacent omissions leave a gap and an overlap.
        let tiled = face_triangles == [2; 6]
            && omitted_corner_xor
                .iter()
                .all(|delta| delta.count_ones() == 2);
        Ok(tiled.then_some(bounds))
    }

    /// Applies an exact homogeneous transform under the selected predicate
    /// policy. Indices must be valid, and the homogeneous scale must have one
    /// nonzero sign on each triangle. A triangle crossing infinity cannot be
    /// represented by a finite triangle joining its transformed vertices.
    /// At a zero vertex weight, a proved direction gives
    /// [`HypermeshError::PointAtInfinity`] and the null tuple gives
    /// [`HypermeshError::InvalidHomogeneousPoint`]. An unresolved weight
    /// or direction can return [`HypermeshError::PredicateUndecided`].
    /// The affine batch path reports arithmetic and position buffer
    /// failures as [`HypermeshError::Scalar`]. Refusal of the homogeneous
    /// workspace or Cartesian result preserves [`hyperreal::Problem::Exhausted`].
    /// Projective division retains [`HypermeshError::ProjectiveScalar`].
    /// Scalar expressions, projective scratch space and mesh construction
    /// can allocate separately.
    ///
    /// ```
    /// use hyperlattice::Matrix4;
    /// use hypermesh::{HypermeshError, MeshContext, Point3, PredicatePolicy, TriangleMesh};
    ///
    /// let context = MeshContext::new(PredicatePolicy::STRICT);
    /// let mut matrix = Matrix4::identity();
    /// matrix.0[3][3] = 0.into();
    /// for (x, expected) in [(1, HypermeshError::PointAtInfinity),
    ///                       (0, HypermeshError::InvalidHomogeneousPoint)] {
    ///     let mesh = TriangleMesh::new(vec![Point3::new(x.into(), 0.into(), 0.into())], vec![]);
    ///     assert_eq!(mesh.try_transformed(&context, &matrix).unwrap_err(), expected);
    /// }
    /// ```
    pub fn try_transformed(
        &self,
        context: &MeshContext,
        matrix: &Matrix4,
    ) -> HypermeshResult<MeshOutcome<Self>> {
        let decisions = DecisionContext::new(context);
        let transformed = self.try_transformed_decision(&decisions, matrix)?;
        Ok(decisions.finish(transformed))
    }

    /// Share affine batch construction or materialize projective vertices
    /// under the caller's receipt. Each zero weight uses its own certainty.
    /// Reject mixed vertex signs before publishing a triangle, and transport
    /// reusable mesh evidence only for the recognized transform classes.
    fn try_transformed_decision(
        &self,
        decisions: &DecisionContext,
        matrix: &Matrix4,
    ) -> HypermeshResult<Self> {
        self.validate_triangle_indices()?;
        let matrix_facts = matrix.structural_facts();
        let positions = if matrix_facts.is_affine {
            matrix
                .transform_point3_batch(&self.positions)
                .map_err(|source| HypermeshError::Scalar {
                    operation: "affine transform",
                    source,
                })?
        } else {
            let mut scales = Vec::with_capacity(self.positions.len());
            let positions = self
                .positions
                .iter()
                .map(|point| {
                    let transformed = matrix.transform_vec4_point(&Vector4::new([
                        point.x.clone(),
                        point.y.clone(),
                        point.z.clone(),
                        Real::one(),
                    ]));
                    let [x, y, z, w] = transformed.0;
                    let projected = HomogeneousPoint3::new(x, y, z, w);
                    let sign = decisions.with_local_receipt(|| {
                        compare_real_decision(decisions, &projected.w, &Real::zero())
                    })?;
                    if sign.value == std::cmp::Ordering::Equal {
                        return Err(crate::geometry::zero_weight_error(
                            &projected,
                            sign.certainty,
                        ));
                    }
                    scales.push(sign.value);
                    affine_projective_point_decision(decisions, &projected)
                })
                .collect::<HypermeshResult<Vec<_>>>()?;
            // Homogeneous scale is affine on each source triangle. Equal,
            // nonzero vertex signs certify the entire triangle's finiteness.
            for (triangle_index, triangle) in self.triangles.iter().enumerate() {
                let [a, b, c] = triangle.indices();
                if scales[a] != scales[b] || scales[a] != scales[c] {
                    return Err(HypermeshError::UnboundedProjectiveTriangle { triangle_index });
                }
            }
            positions
        };
        let transformed = Self::from_construction(
            positions,
            self.triangles.to_vec(),
            self.construction_evidence()
                .with_predicate_certainty(decisions.certainty()),
        );
        let preserves_valid_pwn = matches!(
            matrix_facts.transform_kind,
            hyperlattice::Matrix4TransformKind::Identity
                | hyperlattice::Matrix4TransformKind::AffineTranslation
        ) || matrix_facts.is_affine
            && matrix_facts.transform_kind == hyperlattice::Matrix4TransformKind::SignedPermutation;
        if preserves_valid_pwn
            && let Some(certainty) = self
                .geometry_facts()
                .and_then(|facts| facts.valid_pwn.certainty())
        {
            transformed.facts.valid_pwn.record(certainty);
        }
        Ok(transformed)
    }

    /// Reverses every triangle while sharing the immutable position buffer.
    ///
    /// The returned mesh owns its derived index buffer; callers that need it
    /// repeatedly retain the returned value explicitly.
    pub fn reversed_winding(&self) -> Self {
        let mesh = Self::from_shared_construction(
            Arc::clone(&self.positions),
            self.triangles
                .iter()
                .map(|triangle| Triangle::new(triangle.v2, triangle.v1, triangle.v0))
                .collect(),
            self.construction_evidence(),
        );
        if let Some(certainty) = self
            .geometry_facts()
            .and_then(|facts| facts.valid_pwn.certainty())
        {
            mesh.facts.valid_pwn.record(certainty);
        }
        mesh
    }

    /// Applies an exact `Rz * Ry * Rx` Euler rotation in degrees.
    pub fn try_rotated_xyz_degrees(
        &self,
        context: &MeshContext,
        x: Real,
        y: Real,
        z: Real,
    ) -> HypermeshResult<MeshOutcome<Self>> {
        let decisions = DecisionContext::new(context);
        let transformed = self.try_rotated_xyz_degrees_decision(&decisions, x, y, z)?;
        Ok(decisions.finish(transformed))
    }

    /// Build the exact Euler matrix for rotation about x, then y, then z.
    /// Use the shared transform validation and carry any valid closed-surface
    /// fact with its original certainty across this proper rotation.
    fn try_rotated_xyz_degrees_decision(
        &self,
        decisions: &DecisionContext,
        x: Real,
        y: Real,
        z: Real,
    ) -> HypermeshResult<Self> {
        let degrees = [x, y, z];
        let x = degrees[0].clone().to_radians();
        let y = degrees[1].clone().to_radians();
        let z = degrees[2].clone().to_radians();
        let (sin_x, cos_x) = (x.clone().sin(), x.cos());
        let (sin_y, cos_y) = (y.clone().sin(), y.cos());
        let (sin_z, cos_z) = (z.clone().sin(), z.cos());
        let cos_z_sin_y = cos_z.clone() * sin_y.clone();
        let sin_z_sin_y = sin_z.clone() * sin_y.clone();
        let zero = Real::zero();
        let one = Real::one();
        let matrix = Matrix4::from_row_major([
            cos_z.clone() * cos_y.clone(),
            cos_z_sin_y.clone() * sin_x.clone() - sin_z.clone() * cos_x.clone(),
            cos_z_sin_y * cos_x.clone() + sin_z.clone() * sin_x.clone(),
            zero.clone(),
            sin_z.clone() * cos_y.clone(),
            sin_z_sin_y.clone() * sin_x.clone() + cos_z.clone() * cos_x.clone(),
            sin_z_sin_y * cos_x.clone() - cos_z * sin_x.clone(),
            zero.clone(),
            -sin_y,
            cos_y.clone() * sin_x,
            cos_y * cos_x,
            zero.clone(),
            zero.clone(),
            zero.clone(),
            zero,
            one,
        ]);
        let transformed = self.try_transformed_decision(decisions, &matrix)?;
        if let Some(certainty) = self
            .geometry_facts()
            .and_then(|facts| facts.valid_pwn.certainty())
        {
            transformed.facts.valid_pwn.record(certainty);
        }
        Ok(transformed)
    }

    /// Uniformly subdivides every triangle while sharing edge midpoints.
    ///
    /// Each level replaces one triangle with four consistently oriented
    /// triangles. Midpoints are indexed once per undirected edge, so adjacent
    /// input triangles remain adjacent in the result. Distinct vertex IDs
    /// stay distinct even at equal coordinates. The original construction
    /// qualifications carry through. An empty triangle buffer shares the
    /// original mesh, including any unreferenced positions.
    ///
    /// Every index must name an input position before the first split.
    /// Check the final triangle count and inline bytes before allocating
    /// intermediate levels. Temporary row reservations and midpoint division
    /// retain their failures. Scalar storage and final shared buffers can
    /// still allocate infallibly. There is no total work or memory budget.
    pub fn subdivide_triangles(&self, levels: NonZeroU32) -> HypermeshResult<Self> {
        self.validate_triangle_indices()?;
        if self.triangles.is_empty() {
            return Ok(self.clone());
        }
        let operation = "triangle subdivision";
        let count = 4_usize
            .checked_pow(levels.get())
            .and_then(|factor| self.triangles.len().checked_mul(factor))
            .ok_or(HypermeshError::CapacityOverflow { operation })?;
        add_capacity::<Triangle>(0, count, operation)?;
        let mut positions = reserved(self.positions.len(), "subdivision positions")?;
        positions.extend_from_slice(&self.positions);
        let mut triangles = std::borrow::Cow::Borrowed(self.triangles.as_ref());
        let two = Real::from(2_u8);
        for _ in 0..levels.get() {
            let mut midpoints = HashMap::<(usize, usize), usize>::new();
            // Each level fits the final count checked above.
            let mut refined = reserved(triangles.len() * 4, operation)?;
            for triangle in triangles.iter() {
                let [a, b, c] = triangle.indices();
                let mut midpoint = |left: usize, right: usize| -> HypermeshResult<usize> {
                    let edge = if left < right {
                        (left, right)
                    } else {
                        (right, left)
                    };
                    if let Some(index) = midpoints.get(&edge) {
                        return Ok(*index);
                    }
                    crate::error::reserve_more(&mut positions, 1, "subdivision positions")?;
                    reserve_entries(&mut midpoints, 1, "subdivision edge midpoints")?;
                    let left = &positions[edge.0];
                    let right = &positions[edge.1];
                    let coordinate = |a: &Real, b: &Real| {
                        ((a + b) / &two).map_err(|source| HypermeshError::Scalar {
                            operation: "subdivision midpoint",
                            source,
                        })
                    };
                    let point = Point3::new(
                        coordinate(&left.x, &right.x)?,
                        coordinate(&left.y, &right.y)?,
                        coordinate(&left.z, &right.z)?,
                    );
                    let index = positions.len();
                    positions.push(point);
                    midpoints.insert(edge, index);
                    Ok(index)
                };
                let ab = midpoint(a, b)?;
                let bc = midpoint(b, c)?;
                let ca = midpoint(c, a)?;
                refined.extend([
                    Triangle::new(a, ab, ca),
                    Triangle::new(ab, b, bc),
                    Triangle::new(ca, bc, c),
                    Triangle::new(ab, bc, ca),
                ]);
            }
            triangles = std::borrow::Cow::Owned(refined);
        }
        let mesh = Self::from_construction(
            positions,
            triangles.into_owned(),
            self.construction_evidence(),
        );
        if let Some(certainty) = self
            .geometry_facts()
            .and_then(|facts| facts.valid_pwn.certainty())
        {
            mesh.facts.valid_pwn.record(certainty);
        }
        Ok(mesh)
    }

    /// Returns exact ray/triangle intersections sorted by ray parameter.
    ///
    /// Coplanar ray/triangle overlap has no unique point and is therefore not
    /// emitted. Exact edge and vertex contacts are deduplicated by point
    /// identity after all triangle reports have been collected.
    pub fn ray_intersections(
        &self,
        context: &MeshContext,
        origin: &Point3,
        direction: &Vector3,
    ) -> HypermeshResult<MeshOutcome<Vec<(Point3, Real)>>> {
        let decisions = DecisionContext::new(context);
        let hits = self.ray_intersections_decision(&decisions, origin, direction)?;
        Ok(decisions.finish(hits))
    }

    /// Collect isolated proper and boundary hits with both a point and a ray
    /// parameter. Sort by policy comparisons and collapse adjacent equal points.
    /// Invalid indices and unresolved required predicates end the query.
    pub(crate) fn ray_intersections_decision(
        &self,
        decisions: &DecisionContext,
        origin: &Point3,
        direction: &Vector3,
    ) -> HypermeshResult<Vec<(Point3, Real)>> {
        let origin_limit =
            hyperlimit::Point3::new(origin.x.clone(), origin.y.clone(), origin.z.clone());
        let direction_limit = hyperlimit::Point3::new(
            direction.0[0].clone(),
            direction.0[1].clone(),
            direction.0[2].clone(),
        );
        let mut hits = Vec::new();
        for triangle in self.triangles.iter() {
            let [a, b, c] = triangle.indices();
            let vertex = |index| {
                self.positions
                    .get(index)
                    .ok_or(HypermeshError::VertexIndexOutOfBounds {
                        index,
                        vertex_count: self.positions.len(),
                    })
            };
            let (a, b, c) = (vertex(a)?, vertex(b)?, vertex(c)?);
            let vertices = [a, b, c].map(|point| {
                hyperlimit::Point3::new(point.x.clone(), point.y.clone(), point.z.clone())
            });
            let report = decisions.decide(
                hyperlimit::classify_ray_triangle3_intersection_report(
                    &origin_limit,
                    &direction_limit,
                    &vertices[0],
                    &vertices[1],
                    &vertices[2],
                    decisions.policy(),
                ),
                "ray-triangle intersection",
            )?;
            if !matches!(
                report.relation,
                hyperlimit::RayTriangleIntersection::Proper
                    | hyperlimit::RayTriangleIntersection::BoundaryTouch
            ) {
                continue;
            }
            if let (Some(point), Some(parameter)) = (&report.point, &report.parameter) {
                hits.push((
                    Point3::new(point.x.clone(), point.y.clone(), point.z.clone()),
                    parameter.clone(),
                ));
            }
        }
        for index in 1..hits.len() {
            let mut current = index;
            while current > 0
                && compare_real_decision(decisions, &hits[current - 1].1, &hits[current].1)?.is_gt()
            {
                hits.swap(current - 1, current);
                current -= 1;
            }
        }
        let mut unique_hits: Vec<(Point3, Real)> = Vec::with_capacity(hits.len());
        for hit in hits {
            let duplicate = if let Some((last, _)) = unique_hits.last() {
                let left = hyperlimit::Point3::new(last.x.clone(), last.y.clone(), last.z.clone());
                let right =
                    hyperlimit::Point3::new(hit.0.x.clone(), hit.0.y.clone(), hit.0.z.clone());
                decisions.decide(
                    hyperlimit::point3_equal(&left, &right, decisions.policy()),
                    "ray-hit point equality",
                )?
            } else {
                false
            };
            if !duplicate {
                unique_hits.push(hit);
            }
        }
        Ok(unique_hits)
    }

    /// Tests strict interior of the regularized nonzero-winding solid.
    ///
    /// Oriented crossings retain winding multiplicity and cancellation. Points
    /// on the represented set's boundary are excluded; internal source faces,
    /// edges and vertices follow the represented set's interior. Certified
    /// supporting bounds exclude points that cannot be strictly inside. Other
    /// source-face queries reuse the native Boolean arrangement to establish
    /// that boundary.
    ///
    /// Canonical empty geometry (both buffers empty) returns `false`. Every
    /// other input must satisfy [`Self::validate_closed_pwn`], including queries
    /// outside its bounds or on a source face. Invalid geometry returns its
    /// typed error before a containment shortcut can answer. Validation facts
    /// contribute their certainty and obey the same policy and source identity
    /// rules as explicit validation.
    ///
    /// Off-surface winding uses at most `8n + 1` candidate directions for `n`
    /// triangles. Boundary regularization uses the native arrangement. These
    /// algorithms have no total-work, heap-byte or cancellation limit; the ray
    /// count does not bound scalar expression growth or arrangement work.
    pub fn contains_point(
        &self,
        context: &MeshContext,
        point: &Point3,
    ) -> HypermeshResult<MeshOutcome<bool>> {
        let decisions = DecisionContext::new(context);
        let contains = self.contains_point_decision(&decisions, point)?;
        Ok(decisions.finish(contains))
    }

    /// Validate nonempty input before testing the bounds. If bounds construction
    /// is undecided, fall back to surface and winding tests. On a source face,
    /// regularize the boundary and consume the Boolean receipt before classifying.
    pub(crate) fn contains_point_decision(
        &self,
        decisions: &DecisionContext,
        point: &Point3,
    ) -> HypermeshResult<bool> {
        if self.positions.is_empty() && self.triangles.is_empty() {
            return Ok(false);
        }
        self.validate_closed_pwn_decision(decisions, 0)?;
        let bounds = match self.exact_bounds_decision(decisions) {
            Ok(bounds) => bounds,
            Err(HypermeshError::PredicateUndecided { .. }) => None,
            Err(error) => return Err(error),
        };
        if let Some(bounds) = bounds {
            for (coordinate, minimum, maximum) in [
                (&point.x, &bounds.mins.x, &bounds.maxs.x),
                (&point.y, &bounds.mins.y, &bounds.maxs.y),
                (&point.z, &bounds.mins.z, &bounds.maxs.z),
            ] {
                // A validated finite solid has exterior points arbitrarily
                // close to a supporting plane, so that plane has no strict
                // interior. This shortcut needs certified validation, bounds
                // and equality; approximate equality is not that proof.
                let lower = compare_real_decision(decisions, coordinate, minimum)?;
                if lower.is_lt()
                    || (lower.is_eq() && decisions.certainty() == MeshCertainty::Certified)
                {
                    return Ok(false);
                }
                let upper = compare_real_decision(decisions, coordinate, maximum)?;
                if upper.is_gt()
                    || (upper.is_eq() && decisions.certainty() == MeshCertainty::Certified)
                {
                    return Ok(false);
                }
            }
        }
        if self.point_on_surface_decision(decisions, point)? {
            let regularized = crate::boolean(
                &MeshContext::new(decisions.policy()),
                &[self.as_ref()],
                crate::BooleanProgram::Operation(crate::BooleanOp::Union),
            )?;
            decisions.absorb(regularized.certainty);
            let normalized = TriangleMesh::try_from(regularized.value)?;
            if normalized.point_on_surface_decision(decisions, point)? {
                return Ok(false);
            }
            return Ok(
                mesh_winding_number_decision(decisions, &normalized, point, || Ok(()))? != 0,
            );
        }
        Ok(mesh_winding_number_decision(decisions, self, point, || Ok(()))? != 0)
    }

    /// Scan source triangles for closed membership, including edges and vertices.
    /// Return at the first hit, invalid index or required undecided classification.
    fn point_on_surface_decision(
        &self,
        decisions: &DecisionContext,
        point: &Point3,
    ) -> HypermeshResult<bool> {
        let query = hyperlimit::Point3::new(point.x.clone(), point.y.clone(), point.z.clone());
        for triangle in self.triangles.iter() {
            let [a, b, c] = triangle.indices();
            let vertex = |index| {
                self.positions
                    .get(index)
                    .ok_or(HypermeshError::VertexIndexOutOfBounds {
                        index,
                        vertex_count: self.positions.len(),
                    })
            };
            let (a, b, c) = (vertex(a)?, vertex(b)?, vertex(c)?);
            let vertices = [a, b, c].map(|vertex| {
                hyperlimit::Point3::new(vertex.x.clone(), vertex.y.clone(), vertex.z.clone())
            });
            let location = decisions.decide(
                hyperlimit::classify_point_triangle3(
                    &vertices[0],
                    &vertices[1],
                    &vertices[2],
                    &query,
                    decisions.policy(),
                ),
                "point-triangle classification",
            )?;
            if matches!(
                location,
                hyperlimit::Triangle3Location::Inside
                    | hyperlimit::Triangle3Location::OnEdge
                    | hyperlimit::Triangle3Location::OnVertex
            ) {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Intersects consecutive polyline segments with native triangles and
    /// returns exact points in polyline order.
    pub fn polyline_intersections(
        &self,
        context: &MeshContext,
        polyline: &[Point3],
    ) -> HypermeshResult<MeshOutcome<Vec<Point3>>> {
        let decisions = DecisionContext::new(context);
        let intersections = self.polyline_intersections_decision(&decisions, polyline)?;
        Ok(decisions.finish(intersections))
    }

    /// Keep ray hits in the closed unit parameter interval for each consecutive
    /// segment. Suppress adjacent equal hits across segment boundaries under the
    /// same policy. Fewer than two points yield an empty result.
    pub(crate) fn polyline_intersections_decision(
        &self,
        decisions: &DecisionContext,
        polyline: &[Point3],
    ) -> HypermeshResult<Vec<Point3>> {
        let mut output: Vec<Point3> = Vec::new();
        for segment in polyline.windows(2) {
            let direction = &segment[1] - &segment[0];
            for (point, parameter) in
                self.ray_intersections_decision(decisions, &segment[0], &direction)?
            {
                if compare_real_decision(decisions, &parameter, &Real::zero())?.is_lt()
                    || compare_real_decision(decisions, &parameter, &Real::one())?.is_gt()
                {
                    continue;
                }
                let duplicate = if let Some(last) = output.last() {
                    let left =
                        hyperlimit::Point3::new(last.x.clone(), last.y.clone(), last.z.clone());
                    let right =
                        hyperlimit::Point3::new(point.x.clone(), point.y.clone(), point.z.clone());
                    decisions.decide(
                        hyperlimit::point3_equal(&left, &right, decisions.policy()),
                        "polyline-hit point equality",
                    )?
                } else {
                    false
                };
                if !duplicate {
                    output.push(point);
                }
            }
        }
        Ok(output)
    }

    /// Return the unsigned angle in radians between two oriented triangle normals.
    ///
    /// Both triangles index the position table. Neither adjacency nor membership
    /// in the triangle buffer is required. Out-of-range indices fail before
    /// constructing the affected normal. A certified zero squared norm gives
    /// [`HypermeshError::DegeneratePointSet`]. A terminal zero cannot establish
    /// degeneracy and gives [`HypermeshError::PredicateUndecided`].
    /// The receipt covers the norm decisions. After checked normalization,
    /// a common rational scale between the original normals proves zero
    /// or π directly. Otherwise [`Vector3::angle_to`] consumes the unit
    /// vectors. Both normalization and angle errors retain the scalar cause.
    pub fn dihedral_angle(
        &self,
        context: &MeshContext,
        first: Triangle,
        second: Triangle,
    ) -> HypermeshResult<MeshOutcome<Real>> {
        let decisions = DecisionContext::new(context);
        let normal = |triangle: Triangle| -> HypermeshResult<(Vector3, Vector3)> {
            let [a, b, c] = triangle.indices();
            let point = |index| {
                self.positions
                    .get(index)
                    .ok_or(HypermeshError::VertexIndexOutOfBounds {
                        index,
                        vertex_count: self.positions.len(),
                    })
            };
            let normal = (point(b)? - point(a)?).cross(&(point(c)? - point(a)?));
            let sign = decisions.with_local_receipt(|| {
                crate::predicate::classify_real(&decisions, &normal.dot(&normal))
            })?;
            match sign.value {
                Classification::Positive => {
                    let unit =
                        normal
                            .normalize_checked()
                            .map_err(|source| HypermeshError::Scalar {
                                operation: "dihedral normal",
                                source,
                            })?;
                    Ok((normal, unit))
                }
                Classification::On => Err(crate::geometry::zero_normal_error(
                    sign.certainty,
                    "dihedral normal nonzero",
                )),
                Classification::Negative => Err(HypermeshError::UnknownClassification),
            }
        };
        let (a, unit_a) = normal(first)?;
        let (b, unit_b) = normal(second)?;
        let angle = match Real::structural_scale_sign(&a.0, &b.0) {
            Some(hyperreal::RealSign::Positive) => Real::zero(),
            Some(hyperreal::RealSign::Negative) => Real::pi(),
            _ => unit_a
                .angle_to(&unit_b)
                .map_err(|source| HypermeshError::Scalar {
                    operation: "dihedral angle",
                    source,
                })?,
        };
        Ok(decisions.finish(angle))
    }

    /// Applies exact Laplacian smoothing to native positions.
    ///
    /// Triangle indexing is retained. Boundary preservation is intentionally
    /// not inferred here; callers requiring constrained smoothing should
    /// supply an explicit constraint set in a higher-level algorithm.
    pub fn laplacian_smooth(&self, lambda: &Real, iterations: usize) -> HypermeshResult<Self> {
        let adjacency = self.adjacency()?;
        let mut positions = self.positions.to_vec();
        let mut scratch = Vec::with_capacity(positions.len());
        for _ in 0..iterations {
            smooth_positions_once(&positions, &mut scratch, &adjacency, lambda);
            std::mem::swap(&mut positions, &mut scratch);
        }
        Ok(Self::from_construction(
            positions,
            self.triangles.to_vec(),
            self.construction_evidence(),
        ))
    }

    /// Applies alternating Laplacian shrink and inflation passes.
    ///
    /// Each iteration applies `lambda` followed by `mu`, retaining the native
    /// triangle indexing while reducing the volume loss of one-sided
    /// Laplacian smoothing.
    pub fn taubin_smooth(
        &self,
        lambda: &Real,
        mu: &Real,
        iterations: usize,
    ) -> HypermeshResult<Self> {
        let adjacency = self.adjacency()?;
        let mut positions = self.positions.to_vec();
        let mut scratch = Vec::with_capacity(positions.len());
        for _ in 0..iterations {
            smooth_positions_once(&positions, &mut scratch, &adjacency, lambda);
            std::mem::swap(&mut positions, &mut scratch);
            smooth_positions_once(&positions, &mut scratch, &adjacency, mu);
            std::mem::swap(&mut positions, &mut scratch);
        }
        Ok(Self::from_construction(
            positions,
            self.triangles.to_vec(),
            self.construction_evidence(),
        ))
    }
}

/// Replace scratch contents with one simultaneous Laplacian step using valid
/// neighbor indices for every input position. Isolated vertices keep their
/// coordinates. Other vertices move by the factor times their displacement
/// toward the arithmetic mean of the neighbors.
fn smooth_positions_once(
    positions: &[Point3],
    output: &mut Vec<Point3>,
    adjacency: &[Vec<usize>],
    factor: &Real,
) {
    output.clear();
    for (index, neighbors) in adjacency.iter().enumerate() {
        if neighbors.is_empty() {
            output.push(positions[index].clone());
            continue;
        }
        let mut sum = hyperlattice::Vector3::zero();
        for &neighbor in neighbors {
            sum = sum + positions[neighbor].to_vector();
        }
        let count = Real::from(neighbors.len() as u64);
        let average = (sum / count).expect("a nonempty adjacency row has a nonzero divisor");
        let current = positions[index].to_vector();
        output.push(Point3::origin() + current.clone() + (average - current) * factor.clone());
    }
}

/// Borrowed triangle mesh view.
#[derive(Clone, Copy, Debug)]
pub struct TriangleMeshRef<'a> {
    /// Borrowed positions.
    pub positions: &'a [Point3],
    /// Borrowed triangles.
    pub triangles: &'a [Triangle],
    /// Owning mesh used to recover evidence while both borrowed slices match its buffers.
    pub(crate) native: Option<&'a TriangleMesh>,
}

impl<'a> TriangleMeshRef<'a> {
    /// Construction summary of the owner, when this view still names both of
    /// its buffers. Bare slices expose missing preceding source history.
    pub fn construction_evidence(self) -> ConstructionEvidence {
        match self.native {
            Some(native)
                if std::ptr::eq(self.positions, native.positions.as_ref())
                    && std::ptr::eq(self.triangles, native.triangles.as_ref()) =>
            {
                native.construction_evidence()
            }
            Some(native) => native.construction_evidence().after_buffer_mutation(),
            None => ConstructionEvidence::UNTRACKED,
        }
    }

    /// Borrows position and triangle slices without retained native facts.
    pub const fn new(positions: &'a [Point3], triangles: &'a [Triangle]) -> Self {
        Self {
            positions,
            triangles,
            native: None,
        }
    }

    /// Require both buffers for operations defined on nonempty surfaces.
    fn validate_nonempty(self, mesh_index: usize) -> HypermeshResult<()> {
        if self.positions.is_empty() || self.triangles.is_empty() {
            return Err(HypermeshError::EmptyMesh { mesh_index });
        }
        Ok(())
    }

    /// Check indices and omit unused arena positions before a surface-only operation.
    /// Return a remapped owner only when needed. Original point order, triangle order,
    /// winding and construction qualifications survive. No coordinate predicate is used.
    pub(crate) fn compact_unused_positions(self) -> HypermeshResult<Option<TriangleMesh>> {
        let mut mapping = reserved(self.positions.len(), "surface position indices")?;
        mapping.resize(self.positions.len(), usize::MAX);
        for triangle in self.triangles {
            for index in triangle.indices() {
                *mapping
                    .get_mut(index)
                    .ok_or(HypermeshError::VertexIndexOutOfBounds {
                        index,
                        vertex_count: self.positions.len(),
                    })? = 0;
            }
        }
        let referenced = mapping.iter().filter(|index| **index == 0).count();
        if referenced == self.positions.len() {
            return Ok(None);
        }
        let mut positions = reserved(referenced, "referenced surface positions")?;
        for (index, point) in mapping.iter_mut().zip(self.positions) {
            if *index == 0 {
                *index = positions.len();
                positions.push(point.clone());
            }
        }
        let mut triangles = reserved(self.triangles.len(), "remapped surface triangles")?;
        triangles.extend(self.triangles.iter().map(|triangle| {
            let [a, b, c] = triangle.indices().map(|index| mapping[index]);
            Triangle::new(a, b, c)
        }));
        Ok(Some(TriangleMesh::from_construction(
            positions,
            triangles,
            self.construction_evidence(),
        )))
    }

    /// Check that the view still borrows its native owner’s complete coordinate slice.
    fn position_owner(self) -> Option<&'a TriangleMesh> {
        self.native
            .filter(|native| std::ptr::eq(self.positions, native.positions.as_ref()))
    }

    /// Require both borrowed slices and both underlying fact identities to match.
    fn geometry_facts(self) -> Option<&'a TriangleMeshFacts> {
        self.position_owner()
            .filter(|native| std::ptr::eq(self.triangles, native.triangles.as_ref()))
            .and_then(TriangleMesh::geometry_facts)
    }
}

/// Working polygon soup.
#[derive(Clone, Debug, PartialEq)]
pub struct PolygonSoup {
    /// Polygons produced from input triangles.
    pub polygons: Vec<ConvexPolygon>,
    /// Initially bounds every source position, including unused ones. After
    /// [`Self::compute_bounds_from_vertices`], bounds only polygon vertices.
    pub bounds: Aabb,
    /// Number of input meshes.
    pub num_meshes: usize,
    /// Exact number of source vertex identities referenced by the soup.
    pub(crate) source_vertex_count: usize,
    /// Per input mesh: retained proof that its distinct triangles meet only
    /// in shared vertices or edges, so no arrangement needs to test the mesh
    /// against itself.
    pub(crate) certified_embedded_inputs: Vec<bool>,
    /// Per input mesh: retained plane classes of its triangles.
    pub(crate) retained_plane_classes: Vec<Option<Arc<RetainedPlaneClasses>>>,
}

impl PolygonSoup {
    /// Replace the bounds with the extrema of the current polygon vertices.
    /// Unused source positions drop out. Empty vertex input or a failed
    /// reconstruction or comparison leaves the previous bounds in place.
    pub fn compute_bounds_from_vertices(
        &mut self,
        context: &MeshContext,
    ) -> HypermeshResult<MeshOutcome<()>> {
        let decisions = DecisionContext::new(context);
        self.compute_bounds_from_vertices_decision(&decisions)?;
        Ok(decisions.finish(()))
    }

    /// Reconstruct each polygon’s vertices under the active decisions, then
    /// install the new box only after a successful extrema scan.
    pub(crate) fn compute_bounds_from_vertices_decision(
        &mut self,
        decisions: &DecisionContext,
    ) -> HypermeshResult<()> {
        let mut vertices = Vec::new();
        for polygon in &self.polygons {
            vertices.extend(polygon.vertices_decision(decisions)?);
        }
        self.bounds = bounds_for_positions(decisions, vertices.iter())?;
        Ok(())
    }
}

/// Validate nonempty mesh views as closed oriented triangle chains under
/// the selected policy. Return one polygon per input face in operand order,
/// with its source IDs and a unit winding transition for its operand.
/// The initial bounds include unused positions. Operand views may share
/// their storage and still contribute separate polygons and winding components.
///
/// Counting the combined polygon table checks its inline byte size. Checked
/// output and source-fact reservations distinguish an unaddressable request
/// from an allocator refusal. These checks do not bound total working memory.
pub fn polygon_soup(
    context: &MeshContext,
    meshes: &[TriangleMeshRef<'_>],
) -> HypermeshResult<MeshOutcome<PolygonSoup>> {
    let decisions = DecisionContext::new(context);
    let soup = build_polygon_soup_internal(&decisions, meshes)?;
    Ok(decisions.finish(soup))
}

/// Validate a nonempty closed PWN surface and certify that its referenced vertices
/// lie in every outward face half-space. A strictly exterior vertex yields
/// [`HypermeshError::NonConvexInput`]. Invalid geometry and undecided predicates
/// propagate their errors. Multiple Boolean roots may share a position buffer.
/// Only vertices indexed by this root participate in the certificate.
///
/// The index scan uses linear temporary storage. Sparse input is compacted
/// before predicate evaluation. Dense native input can reuse and retain local
/// validation facts. The half-space check takes up to one classification per
/// face and referenced vertex.
pub fn certify_convex_mesh(
    context: &MeshContext,
    mesh: TriangleMeshRef<'_>,
) -> HypermeshResult<MeshOutcome<()>> {
    mesh.validate_nonempty(0)?;
    let compact = mesh.compact_unused_positions()?;
    certify_compact_convex_mesh(context, compact.as_ref().map_or(mesh, TriangleMesh::as_ref))
}

/// Certify a surface whose position rows have all been verified as referenced by triangles.
/// The caller supplies that index-usage guarantee. Polygon soup construction validates geometry.
pub(crate) fn certify_compact_convex_mesh(
    context: &MeshContext,
    mesh: TriangleMeshRef<'_>,
) -> HypermeshResult<MeshOutcome<()>> {
    let decisions = DecisionContext::new(context);
    let soup = build_polygon_soup_internal(&decisions, &[mesh])?;
    for polygon in &soup.polygons {
        for point in mesh.positions {
            if classify_point_decision(&decisions, point, polygon.support_plane())?
                == Classification::Positive
            {
                return Err(HypermeshError::NonConvexInput);
            }
        }
    }
    Ok(decisions.finish(()))
}

/// Prepare source polygons for Boolean arrangement or standalone validation.
/// Check nonempty views and their combined bounds before reserving face and
/// operand tables. Reuse compatible native facts under the active decisions.
/// A failure publishes no soup. Completed facts may be reused on retry.
pub(crate) fn build_polygon_soup_internal(
    decisions: &DecisionContext,
    meshes: &[TriangleMeshRef<'_>],
) -> HypermeshResult<PolygonSoup> {
    crate::trace_dispatch!("build-polygon-soup", "start");
    validate_non_empty_mesh_views(meshes)?;

    let bounds = bounds_for_positions(
        decisions,
        meshes.iter().flat_map(|mesh| mesh.positions.iter()),
    )?;
    crate::trace_dispatch!("build-polygon-soup", "bounds-computed");

    let polygon_capacity = meshes.iter().try_fold(0, |total, mesh| {
        add_capacity::<ConvexPolygon>(total, mesh.triangles.len(), "source polygons")
    })?;
    let mut polygons = reserved(polygon_capacity, "source polygons")?;
    let mut source_vertex_count = 0_usize;
    let mut certified_embedded_inputs = reserved(meshes.len(), "source embedded-complex facts")?;
    let mut retained_plane_classes = reserved(meshes.len(), "source plane-class facts")?;
    for (mesh_index, mesh) in meshes.iter().enumerate() {
        let signed_mesh_index =
            isize::try_from(mesh_index).map_err(|_| HypermeshError::CapacityOverflow {
                operation: "source polygon mesh index",
            })?;
        let position_owner = mesh.position_owner();
        let geometry_facts = mesh.geometry_facts();
        // An embedded-complex fact from approximate decisions is no proof
        // under strict policy, and an approximate operation that uses it
        // consumes the terminal.
        let embedded =
            geometry_facts.is_some_and(|facts| facts.embedded_complex.consume(decisions));
        certified_embedded_inputs.push(embedded);
        retained_plane_classes.push(
            geometry_facts
                .filter(|_| embedded)
                .and_then(|facts| facts.plane_classes.clone())
                .filter(|classes| classes.len() == mesh.triangles.len()),
        );
        let normalize_wide_dyadic = position_owner
            .and_then(TriangleMesh::position_facts)
            .map_or_else(
                || points_require_wide_dyadic_plane_normalization(mesh.positions),
                |facts| facts.normalizes_wide_dyadic_planes(mesh.positions),
            );
        let source_usage = validate_source_pwn(decisions, *mesh, mesh_index)?;
        source_vertex_count = source_vertex_count
            .checked_add(source_usage.referenced_count)
            .ok_or(HypermeshError::CapacityOverflow {
                operation: "source vertex identity count",
            })?;
        let source_positions = RetainedSourcePositions::shared_with_predicate_queries(
            position_owner.map_or_else(
                || Arc::<[Point3]>::from(mesh.positions),
                |native| Arc::clone(&native.positions),
            ),
            &source_usage.referenced,
        )?;
        drop(source_usage);
        let retained_compact = geometry_facts
            .and_then(|facts| facts.source_polygon_planes.get())
            .cloned();
        let compact = if retained_compact.is_some() {
            retained_compact
        } else if mesh.native.is_some() && decisions.certainty() == MeshCertainty::Certified {
            let compact =
                compact_source_polygons(&source_positions, mesh.triangles, normalize_wide_dyadic)
                    .map(Arc::new);
            if let Some(compact) = &compact
                && decisions.certainty() == MeshCertainty::Certified
                && let Some(facts) = geometry_facts
            {
                let _ = facts.source_polygon_planes.set(Arc::clone(compact));
            }
            compact
        } else {
            None
        };
        let retained_classes = retained_plane_classes.last().and_then(Option::as_ref);
        let retained_supports =
            retained_classes.map(|classes| move |triangle: usize| classes.support(triangle));
        // A crossing of a crease between two retained distinct planes is
        // built from those planes instead of the edge's derived endpoints.
        // Exact rational endpoints already interpolate to the same reduced
        // rational, so only meshes with other coordinates need the table.
        let creases = match retained_classes {
            Some(classes)
                if mesh
                    .positions
                    .iter()
                    .any(|point| !point.has_exact_rational_coordinates()) =>
            {
                classes.crease_partners(mesh.triangles)?
            }
            _ => None,
        };
        let source_planes = RetainedSourcePlanes::new(
            mesh.triangles.len(),
            compact,
            retained_supports
                .as_ref()
                .map(|support| support as &dyn Fn(usize) -> Plane),
            creases,
            normalize_wide_dyadic,
        )?;
        for (triangle_index, triangle) in mesh.triangles.iter().enumerate() {
            let polygon_index =
                isize::try_from(polygons.len()).map_err(|_| HypermeshError::CapacityOverflow {
                    operation: "source polygon index",
                })?;
            let vertices = triangle.indices().map(|vertex| {
                debug_assert!(u32::try_from(vertex).is_ok());
                vertex as u32
            });
            let polygon = ConvexPolygon::from_source_triangle(
                decisions,
                Arc::clone(&source_planes),
                Arc::clone(&source_positions),
                vertices,
                triangle_index,
                mesh_index,
                signed_mesh_index,
                polygon_index,
            )?;
            polygons.push(finish_source_polygon(polygon, mesh_index, meshes.len())?);
        }
    }
    crate::trace_dispatch!("build-polygon-soup", "complete");
    Ok(PolygonSoup {
        polygons,
        bounds,
        num_meshes: meshes.len(),
        source_vertex_count,
        certified_embedded_inputs,
        retained_plane_classes,
    })
}

/// Referenced source IDs for one operand, before any coincident positions are merged.
struct SourceVertexUsage {
    /// One flag per source position, set if any checked triangle uses that index.
    referenced: Vec<bool>,
    /// Number of flagged positions, used to size the source identity table for corefinement.
    referenced_count: usize,
}

/// Check triangle references and the closed oriented boundary of an operand.
/// Reuse a compatible retained PWN proof for nondegeneracy and edge balance.
/// Otherwise report single-use edges before other unbalanced edges and cache
/// success with its local certainty. Absorb consumed certainty even on failure.
fn validate_source_pwn(
    decisions: &DecisionContext,
    mesh: TriangleMeshRef<'_>,
    mesh_index: usize,
) -> HypermeshResult<SourceVertexUsage> {
    let local = decisions.isolated();
    let geometry_facts = mesh.geometry_facts();
    let certified = geometry_facts.is_some_and(|facts| facts.valid_pwn.consume(&local));
    let result = (|| {
        let usage = validate_source_triangles(&local, mesh, mesh_index, !certified)?;
        if !certified {
            let edge_balance = classify_indexed_edge_balance(&local, &mesh)?;
            if edge_balance.boundary_edges != 0 {
                return Err(HypermeshError::OpenInput {
                    mesh_index,
                    boundary_edges: edge_balance.boundary_edges,
                });
            }
            if edge_balance.unbalanced_edges != 0 {
                return Err(HypermeshError::NonPwnInput {
                    mesh_index,
                    unbalanced_edges: edge_balance.unbalanced_edges,
                });
            }
            if let Some(facts) = geometry_facts {
                // The reusable claim depends on both nondegeneracy and edge
                // balance; retain the certainty of the complete validation.
                facts.valid_pwn.record(local.certainty());
            }
        }
        Ok(usage)
    })();
    decisions.absorb(local.certainty());
    result
}

/// Check bounds and compact-ID representability in source triangle order.
/// When requested, also decide nondegeneracy under the caller’s policy.
/// Return the referenced positions or propagate the first validation,
/// predicate or capacity error.
fn validate_source_triangles(
    decisions: &DecisionContext,
    mesh: TriangleMeshRef<'_>,
    mesh_index: usize,
    validate_nondegenerate: bool,
) -> HypermeshResult<SourceVertexUsage> {
    // Source IDs index one dense position owner. Count their referenced subset
    // while validation already has every checked index, so corefinement can
    // size its final identity table without cloning and hashing all IDs first.
    let mut referenced = reserved(mesh.positions.len(), "source vertex usage")?;
    referenced.resize(mesh.positions.len(), false);
    let mut referenced_count = 0_usize;
    for (triangle_index, triangle) in mesh.triangles.iter().enumerate() {
        let indices = triangle.indices();
        let points = indices.map(|index| {
            mesh.positions
                .get(index)
                .ok_or(HypermeshError::VertexIndexOutOfBounds {
                    index,
                    vertex_count: mesh.positions.len(),
                })
        });
        let [first, second, third] = points;
        let [first, second, third] = [first?, second?, third?];
        if validate_nondegenerate
            && !Plane::decide_points_are_nondegenerate(decisions, first, second, third)?
        {
            return Err(HypermeshError::DegenerateTriangle {
                mesh_index,
                triangle_index,
            });
        }
        let vertices = indices.map(|index| {
            u32::try_from(index).map_err(|_| HypermeshError::CapacityOverflow {
                operation: "source triangle vertex ID",
            })
        });
        let [first, second, third] = vertices;
        let _ = [first?, second?, third?];
        for index in indices {
            if !referenced[index] {
                referenced[index] = true;
                referenced_count += 1;
            }
        }
    }
    Ok(SourceVertexUsage {
        referenced,
        referenced_count,
    })
}

/// Build the support and three cyclic edge planes of each checked triangle.
/// Return a lossless binary32 or binary64 table only if every position is
/// available and every coefficient is exactly representable in binary64.
fn compact_source_polygons(
    positions: &RetainedSourcePositions,
    triangles: &[Triangle],
    normalize_wide_dyadic: bool,
) -> Option<CompactSourcePolygons> {
    let rows = triangles
        .iter()
        .map(|triangle| {
            let points = triangle.indices().map(|vertex| positions.get(vertex));
            let [first, second, third] = points;
            let planes = source_triangle_planes([first?, second?, third?], normalize_wide_dyadic);
            CompactSourcePolygon::<f64>::from_planes(planes.each_ref())
        })
        .collect::<Option<Vec<_>>>()?;
    Some(CompactSourcePolygons::from_binary64_rows(rows))
}

/// Assign a +1 winding jump for this face’s operand and zero for all others.
/// The source triangle starts with an empty transition. The caller supplies
/// a mesh index strictly below the operand count. Return a storage error
/// before publishing the face if its transition cannot be allocated.
fn finish_source_polygon(
    mut polygon: ConvexPolygon,
    mesh_index: usize,
    operand_count: usize,
) -> HypermeshResult<ConvexPolygon> {
    reserve_exact(
        &mut polygon.delta_w,
        operand_count,
        "source polygon winding transition",
    )?;
    polygon.delta_w.resize(operand_count, 0);
    polygon.delta_w[mesh_index] = 1;
    Ok(polygon)
}

/// Intern all source positions in input order under the active decision policy.
/// Return one canonical ID per position. The borrowed coordinate table and
/// ID output are reserved separately and propagate their own storage causes.
fn canonical_position_indices(
    decisions: &DecisionContext,
    positions: &[Point3],
) -> HypermeshResult<Vec<usize>> {
    let exact_only = positions
        .iter()
        .all(PointCoordinates::has_exact_rational_coordinates);
    let mut interner = PointInterner::<()>::try_with_capacity(positions.len(), exact_only, false)?;
    let mut canonical_positions = reserved(positions.len(), "canonical positions")?;
    let mut canonical_indices = reserved(positions.len(), "canonical position indices")?;
    for position in positions {
        canonical_indices.push(interner.intern_cloned(
            decisions,
            &mut canonical_positions,
            &position,
            None,
        )?);
    }
    Ok(canonical_indices)
}

/// Count directed edge uses after triangle indices and nondegeneracy have
/// been checked. A balanced indexed chain closes under the index-to-point map.
/// If it is unbalanced, retry with canonical point IDs to join separately
/// indexed copies of the same position. Point interning can fail.
fn classify_indexed_edge_balance(
    decisions: &DecisionContext,
    mesh: &TriangleMeshRef<'_>,
) -> HypermeshResult<EdgeBalance> {
    // A vanishing indexed boundary stays zero under the index-to-point map,
    // even when distinct indices represent coincident points. Nondegeneracy
    // and index validity are checked by validate_source_triangles first.
    // This proves PWN closure, not embeddedness or manifoldness.
    let indexed = edge_balance(mesh.triangles.iter().map(|triangle| triangle.indices()))?;
    if indexed == EdgeBalance::default() {
        crate::trace_dispatch!("pwn-closure", "indexed");
        return Ok(indexed);
    }
    // An unbalanced indexed boundary may still close geometrically, as with
    // separately indexed copies of the vertices of adjacent faces.
    crate::trace_dispatch!("pwn-closure", "geometric");
    let canonical_indices = canonical_position_indices(decisions, mesh.positions)?;
    edge_balance(
        mesh.triangles
            .iter()
            .map(|triangle| triangle.indices().map(|index| canonical_indices[index])),
    )
}

/// Insert a sorted triple of canonical vertex IDs. Only an unseen face can
/// require table growth. A duplicate returns false even at full capacity.
fn register_face(
    seen: &mut StorageHashMap<[usize; 3], ()>,
    key: [usize; 3],
) -> HypermeshResult<bool> {
    if seen.len() == seen.capacity() {
        if seen.contains_key(&key) {
            return Ok(false);
        }
        reserve_entries(seen, 1, "geometric mesh face index")?;
    }
    Ok(seen.insert(key, ()).is_none())
}

/// Count both traversal directions for each unordered vertex pair. Grow
/// only when an unseen edge needs a slot, preserving the allocator cause
/// when the table cannot grow.
fn directed_edge_uses(
    triangles: impl Iterator<Item = [usize; 3]>,
) -> HypermeshResult<StorageHashMap<[usize; 2], [usize; 2]>> {
    let mut edge_uses: StorageHashMap<[usize; 2], [usize; 2]> = StorageHashMap::default();
    for [a, b, c] in triangles {
        for [start, end] in [[a, b], [b, c], [c, a]] {
            let (key, direction) = if start < end {
                ([start, end], 0)
            } else {
                ([end, start], 1)
            };
            if edge_uses.len() == edge_uses.capacity() {
                if let Some(uses) = edge_uses.get_mut(&key) {
                    uses[direction] += 1;
                    continue;
                }
                reserve_entries(&mut edge_uses, 1, "directed mesh edge uses")?;
            }
            edge_uses.entry(key).or_default()[direction] += 1;
        }
    }

    Ok(edge_uses)
}

/// Count single-use edges and mismatched traversal counts by unordered vertex
/// pair. Balanced multiplicities may include more than two incident triangles.
fn edge_balance(triangles: impl Iterator<Item = [usize; 3]>) -> HypermeshResult<EdgeBalance> {
    Ok(directed_edge_uses(triangles)?
        .values()
        .fold(EdgeBalance::default(), |mut balance, uses| {
            if uses[0] + uses[1] == 1 {
                balance.boundary_edges += 1;
            }
            if uses[0] != uses[1] {
                balance.unbalanced_edges += 1;
            }
            balance
        }))
}

/// Require an operand and at least one position and triangle per mesh. Report
/// the first empty mesh in operand order before constructing the polygon soup.
fn validate_non_empty_mesh_views(meshes: &[TriangleMeshRef<'_>]) -> HypermeshResult<()> {
    if meshes.is_empty() {
        return Err(HypermeshError::EmptyInput);
    }
    for (mesh_index, mesh) in meshes.iter().enumerate() {
        mesh.validate_nonempty(mesh_index)?;
    }
    Ok(())
}

/// Edge incidence counts for the vertex IDs used in this pass. A zero pair
/// certifies cancellation of the oriented triangle boundary.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub(crate) struct EdgeBalance {
    /// Undirected edges used by exactly one triangle side.
    pub(crate) boundary_edges: usize,
    /// Undirected edges whose forward and backward counts differ, including single uses.
    pub(crate) unbalanced_edges: usize,
}

/// Select per-axis extrema from the original coordinates. Compare exact
/// binary64 dyadics directly while every point qualifies, then use policy
/// comparisons for the rest of the scan. Empty input and undecided
/// comparisons propagate as errors.
fn bounds_for_positions<'a>(
    decisions: &DecisionContext,
    positions: impl IntoIterator<Item = &'a Point3>,
) -> HypermeshResult<Aabb> {
    let mut positions = positions.into_iter();
    let first = positions.next().ok_or(HypermeshError::EmptyInput)?;
    let mut min = first.clone();
    let mut max = first.clone();
    let first_coordinates = [&first.x, &first.y, &first.z];
    let mut exact_dyadic_bounds = match first_coordinates.map(Real::to_f64_exact_dyadic) {
        [Some(x), Some(y), Some(z)] => Some(([x, y, z], [x, y, z])),
        _ => None,
    };

    for position in positions {
        if let Some((min_f64, max_f64)) = &mut exact_dyadic_bounds {
            let coordinates = [&position.x, &position.y, &position.z];
            if let [Some(x), Some(y), Some(z)] = coordinates.map(Real::to_f64_exact_dyadic) {
                for (axis, value) in [x, y, z].into_iter().enumerate() {
                    if value < min_f64[axis] {
                        min_f64[axis] = value;
                        *crate::geometry::axis_mut(&mut min, axis) =
                            axis_ref(position, axis).clone();
                    }
                    if value > max_f64[axis] {
                        max_f64[axis] = value;
                        *crate::geometry::axis_mut(&mut max, axis) =
                            axis_ref(position, axis).clone();
                    }
                }
                continue;
            }
            exact_dyadic_bounds = None;
        }
        for axis in 0..3 {
            if compare_real_decision(decisions, axis_ref(position, axis), axis_ref(&min, axis))?
                .is_lt()
            {
                *crate::geometry::axis_mut(&mut min, axis) = axis_ref(position, axis).clone();
            }
            if compare_real_decision(decisions, axis_ref(position, axis), axis_ref(&max, axis))?
                .is_gt()
            {
                *crate::geometry::axis_mut(&mut max, axis) = axis_ref(position, axis).clone();
            }
        }
    }

    Ok(Aabb::new(min, max))
}

/// Check that retained mesh facts remain bound to the buffers they describe.
#[cfg(test)]
mod fact_identity_tests;

/// Qualify retained source data, policy reuse, geometric closure and native queries.
#[cfg(test)]
mod tests {
    use super::*;

    /// Reject unaddressable output before expanding intermediate levels.
    /// A face-free mesh cannot grow, even at the largest level count.
    #[test]
    fn subdivision_checks_final_storage_before_the_first_split() {
        let mesh = tetrahedron_with_independent_face_indices();
        for levels in [usize::BITS / 2 - 3, u32::MAX] {
            assert_eq!(
                mesh.subdivide_triangles(NonZeroU32::new(levels).unwrap()),
                Err(HypermeshError::CapacityOverflow {
                    operation: "triangle subdivision"
                })
            );
        }
        let empty = TriangleMesh::new(vec![Point3::origin()], vec![]);
        let result = empty.subdivide_triangles(NonZeroU32::MAX).unwrap();
        assert_eq!(empty, result);
        assert_eq!(
            result.construction_evidence(),
            empty.construction_evidence()
        );
    }

    /// Refusals of input copy and output rows preserve the mesh for a
    /// retry. Two rounds of refinement must retain the oriented closure.
    #[test]
    fn subdivision_storage_failures_leave_the_source_reusable() {
        use std::alloc::Layout;
        let mesh = tetrahedron_with_independent_face_indices();
        for (layout, operation) in [
            (
                Layout::array::<Point3>(mesh.positions.len()).unwrap(),
                "subdivision positions",
            ),
            (
                Layout::array::<Triangle>(4 * mesh.triangles.len()).unwrap(),
                "triangle subdivision",
            ),
        ] {
            let result = crate::test_allocation::refuse(Some(layout), 0, || {
                mesh.subdivide_triangles(NonZeroU32::MIN)
            });
            crate::test_support::assert_refusal(result, operation);
        }
        let levels = NonZeroU32::new(2).unwrap();
        let refined = mesh.subdivide_triangles(levels).unwrap();
        assert_eq!(refined.triangles.len(), 16 * mesh.triangles.len());
        assert_eq!(
            refined.construction_evidence(),
            mesh.construction_evidence()
        );
        let strict = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        assert!(refined.has_paired_geometric_edges(&strict).unwrap().value);
        assert_eq!(
            mesh.subdivide_triangles(NonZeroU32::MIN)
                .unwrap()
                .subdivide_triangles(NonZeroU32::MIN)
                .unwrap(),
            refined
        );
    }

    /// A strict caller declines a qualified closure receipt. An approximate
    /// caller consumes it, and a subsequently certified fact works under strict policy.
    #[test]
    fn approximate_pwn_facts_obey_later_operation_policy() {
        let mesh = tetrahedron_with_independent_face_indices()
            .with_valid_pwn_certainty(MeshCertainty::Approximate512Consumed);

        let strict_context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let strict = DecisionContext::new(&strict_context);
        assert!(!mesh.facts.valid_pwn.consume(&strict));
        assert_eq!(strict.certainty(), MeshCertainty::Certified);

        let approximate_context = MeshContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
        let approximate = DecisionContext::new(&approximate_context);
        assert!(mesh.facts.valid_pwn.consume(&approximate));
        assert_eq!(
            approximate.certainty(),
            MeshCertainty::Approximate512Consumed
        );

        mesh.facts.valid_pwn.record(MeshCertainty::Certified);
        let upgraded_strict = DecisionContext::new(&strict_context);
        assert!(mesh.facts.valid_pwn.consume(&upgraded_strict));
        assert_eq!(upgraded_strict.certainty(), MeshCertainty::Certified);
    }

    /// A fresh strict validation can certify the closed tetrahedron and replace
    /// a weaker cached closure receipt.
    #[test]
    fn strict_soup_validation_upgrades_an_approximate_cached_pwn_fact() {
        let mesh = tetrahedron_with_independent_face_indices();
        mesh.facts
            .valid_pwn
            .record(MeshCertainty::Approximate512Consumed);

        let strict_context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let strict = DecisionContext::new(&strict_context);
        build_polygon_soup_internal(&strict, &[mesh.as_ref()]).unwrap();

        assert_eq!(
            mesh.facts.valid_pwn.certainty(),
            Some(MeshCertainty::Certified)
        );
        assert_eq!(strict.certainty(), MeshCertainty::Certified);
    }

    /// Inspect cache admission under qualified and certified decisions. Check
    /// replayed coefficients, soup equality and inherited terminal consumption.
    #[test]
    fn native_mesh_retains_only_certified_source_polygon_geometry() {
        let mesh = tetrahedron_with_independent_face_indices();
        assert!(mesh.facts.source_polygon_planes.get().is_none());

        let approximate_context = MeshContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
        let approximate = DecisionContext::new(&approximate_context);
        approximate.absorb(MeshCertainty::Approximate512Consumed);
        build_polygon_soup_internal(&approximate, &[mesh.as_ref()]).unwrap();
        assert!(mesh.facts.source_polygon_planes.get().is_none());

        let strict_context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let strict = DecisionContext::new(&strict_context);
        let first = build_polygon_soup_internal(&strict, &[mesh.as_ref()]).unwrap();
        assert_eq!(
            first.polygons[0].source_plane_materialization_counts(),
            Some((true, mesh.triangles.len(), mesh.triangles.len()))
        );
        let cached = mesh
            .facts
            .source_polygon_planes
            .get()
            .expect("certified native geometry is retained");
        assert_eq!(cached.len(), mesh.triangles.len());

        let second = build_polygon_soup_internal(&strict, &[mesh.as_ref()]).unwrap();
        assert_eq!(first, second);
        assert!(matches!(
            cached.as_ref(),
            CompactSourcePolygons::Binary32(_)
        ));
        let cached_support = match cached.as_ref() {
            CompactSourcePolygons::Binary32(polygons) => polygons[0].planes[0].map(f64::from),
            CompactSourcePolygons::Binary64(polygons) => polygons[0].planes[0],
        };
        assert_eq!(
            cached_support,
            crate::polygon::exact_dyadic_plane_coefficients(second.polygons[0].support_plane(),)
                .unwrap()
        );

        let consumed = DecisionContext::new(&approximate_context);
        consumed.absorb(MeshCertainty::Approximate512Consumed);
        assert_eq!(
            build_polygon_soup_internal(&consumed, &[mesh.as_ref()]).unwrap(),
            first
        );
        assert_eq!(consumed.certainty(), MeshCertainty::Approximate512Consumed);
    }

    /// Compare native and borrowed source storage, triangle indices and bounds.
    /// Inversion reverses the cycle and preserves its position owner and bounds.
    #[test]
    fn source_polygon_vertex_cycles_share_one_checked_position_owner() {
        use crate::polygon::RetainedVertexCycle;

        let mesh = tetrahedron_with_independent_face_indices();
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let native =
            build_polygon_soup_internal(&DecisionContext::new(&context), &[mesh.as_ref()]).unwrap();
        for (polygon, triangle) in native.polygons.iter().zip(mesh.triangles.iter()) {
            let Some(RetainedVertexCycle::SourceTriangle {
                positions,
                vertices,
                ..
            }) = &polygon.known_vertices
            else {
                panic!("native source face must retain an indexed vertex cycle");
            };
            assert!(Arc::ptr_eq(positions.owner(), &mesh.positions));
            assert_eq!(*vertices, triangle.indices().map(|index| index as u32));
            assert!(polygon.approx_bounds.is_none());
            let points = triangle.indices().map(|index| &mesh.positions[index]);
            let expected = crate::polygon::ApproxBounds::for_points(&context, &points)
                .unwrap()
                .value;
            assert_eq!(polygon.retained_bounds(), Some(expected.borrowed()));
        }

        let borrowed = TriangleMeshRef::new(&mesh.positions, &mesh.triangles);
        let borrowed =
            build_polygon_soup_internal(&DecisionContext::new(&context), &[borrowed]).unwrap();
        let Some(RetainedVertexCycle::SourceTriangle {
            positions: shared, ..
        }) = &borrowed.polygons[0].known_vertices
        else {
            panic!("borrowed source face must retain an indexed vertex cycle");
        };
        assert!(!Arc::ptr_eq(shared.owner(), &mesh.positions));
        for polygon in &borrowed.polygons[1..] {
            let Some(RetainedVertexCycle::SourceTriangle { positions, .. }) =
                &polygon.known_vertices
            else {
                panic!("borrowed source face must retain an indexed vertex cycle");
            };
            assert!(Arc::ptr_eq(positions, shared));
        }

        let inverted = native.polygons[0].inverted();
        assert_eq!(
            inverted.retained_bounds(),
            native.polygons[0].retained_bounds()
        );
        let Some(RetainedVertexCycle::SourceTriangle {
            positions,
            vertices,
            ..
        }) = inverted.known_vertices
        else {
            panic!("inversion must preserve an indexed source cycle");
        };
        assert!(Arc::ptr_eq(positions.owner(), &mesh.positions));
        let [first, second, third] = mesh.triangles[0].indices().map(|index| index as u32);
        assert_eq!(vertices, [third, second, first]);
    }

    /// Exercise exact compact binary64 planes and the uncached general-rational
    /// path, rebuilding both soups to check the resulting geometry.
    #[test]
    fn source_polygon_plane_storage_uses_only_lossless_tiers() {
        /// Apply the same exact offset on all three axes while retaining the
        /// independent face indices of the tetrahedron fixture.
        fn translated_tetrahedron(offset: &Real) -> TriangleMesh {
            let mesh = tetrahedron_with_independent_face_indices();
            let positions = mesh
                .positions
                .iter()
                .map(|point| Point3::new(&point.x + offset, &point.y + offset, &point.z + offset))
                .collect();
            TriangleMesh::new(positions, mesh.triangles.to_vec())
        }

        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let binary64 = translated_tetrahedron(&Real::try_from(1.0 + 2f64.powi(-30)).unwrap());
        let decisions = DecisionContext::new(&context);
        let first = build_polygon_soup_internal(&decisions, &[binary64.as_ref()]).unwrap();
        assert!(
            binary64
                .facts
                .source_polygon_planes
                .get()
                .is_some_and(|planes| matches!(
                    planes.as_ref(),
                    CompactSourcePolygons::Binary64(_)
                ))
        );
        let decisions = DecisionContext::new(&context);
        assert_eq!(
            build_polygon_soup_internal(&decisions, &[binary64.as_ref()]).unwrap(),
            first
        );

        let one_third = Real::new(Rational::fraction(1, 3).unwrap());
        let general = translated_tetrahedron(&one_third);
        let decisions = DecisionContext::new(&context);
        let first = build_polygon_soup_internal(&decisions, &[general.as_ref()]).unwrap();
        assert!(general.facts.source_polygon_planes.get().is_none());
        let decisions = DecisionContext::new(&context);
        assert_eq!(
            build_polygon_soup_internal(&decisions, &[general.as_ref()]).unwrap(),
            first
        );
        assert!(general.facts.source_polygon_planes.get().is_none());
    }

    /// Read support and edge planes separately from a borrowed triangle,
    /// checking exact coefficients and the materialization counts after each read.
    #[test]
    fn borrowed_source_planes_materialize_only_on_exact_demand() {
        let mesh = tetrahedron_with_independent_face_indices();
        let borrowed = TriangleMeshRef::new(&mesh.positions, &mesh.triangles);
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        let soup = build_polygon_soup_internal(&decisions, &[borrowed]).unwrap();
        let polygon = &soup.polygons[0];
        assert_eq!(
            polygon.source_plane_materialization_counts(),
            Some((false, 0, 0))
        );

        let points = mesh.triangles[0]
            .indices()
            .map(|vertex| &mesh.positions[vertex]);
        let expected = source_triangle_planes(points, false);
        assert_eq!(polygon.support_plane(), &expected[0]);
        assert_eq!(
            polygon.source_plane_materialization_counts(),
            Some((false, 1, 0))
        );
        assert_eq!(polygon.edge_planes(), &expected[1..]);
        assert_eq!(
            polygon.source_plane_materialization_counts(),
            Some((false, 1, 1))
        );

        let mut projective = polygon.clone();
        projective.clear_known_vertices();
        assert_eq!(projective.support_plane(), &expected[0]);
        assert_eq!(projective.edge_planes(), &expected[1..]);
    }

    /// Move a previously cached mesh to operand one and compare winding rows
    /// and source identities against a fresh two-operand borrowed build.
    #[test]
    fn retained_source_planes_are_restamped_for_each_operand_position() {
        let cached = tetrahedron_with_independent_face_indices();
        let other = tetrahedron_with_independent_face_indices();
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let first = DecisionContext::new(&context);
        build_polygon_soup_internal(&first, &[cached.as_ref()]).unwrap();
        assert!(cached.facts.source_polygon_planes.get().is_some());

        let retained = DecisionContext::new(&context);
        let retained =
            build_polygon_soup_internal(&retained, &[other.as_ref(), cached.as_ref()]).unwrap();
        let borrowed = DecisionContext::new(&context);
        let borrowed = build_polygon_soup_internal(
            &borrowed,
            &[
                TriangleMeshRef::new(&other.positions, &other.triangles),
                TriangleMeshRef::new(&cached.positions, &cached.triangles),
            ],
        )
        .unwrap();
        assert_eq!(retained, borrowed);
        for (retained, borrowed) in retained.polygons.iter().zip(&borrowed.polygons) {
            assert_eq!(retained.known_identities, borrowed.known_identities);
        }
        for polygon in &retained.polygons[other.triangles.len()..] {
            assert_eq!(polygon.mesh_index, 1);
            assert_eq!(polygon.delta_w, [0, 1]);
        }
    }

    /// Two separately indexed tetrahedra contribute 24 referenced source IDs.
    /// An unused position adds no identity and leaves the soup certified.
    #[test]
    fn polygon_soup_counts_only_referenced_source_vertex_identities() {
        let first = tetrahedron_with_independent_face_indices();
        let mut positions = first.positions.to_vec();
        positions.push(Point3::new(
            Real::from(17_u8),
            Real::from(19_u8),
            Real::from(23_u8),
        ));
        let with_unused = TriangleMesh::new(positions, first.triangles.to_vec());
        let second = tetrahedron_with_independent_face_indices();
        let decisions = crate::test_support::approximate_decisions();
        let soup =
            build_polygon_soup_internal(&decisions, &[with_unused.as_ref(), second.as_ref()])
                .unwrap();

        // Each tetrahedron intentionally uses three separate source IDs per
        // face even though exact coordinates alias to four numeric points.
        assert_eq!(soup.source_vertex_count, 24);
        assert_eq!(soup.polygons.len(), 8);
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    /// A borrowed build leaves the owning mesh’s plane cache uninitialized.
    #[test]
    fn borrowed_mesh_view_does_not_publish_source_polygon_geometry() {
        let mesh = tetrahedron_with_independent_face_indices();
        let borrowed = TriangleMeshRef::new(&mesh.positions, &mesh.triangles);
        build_polygon_soup_internal(&crate::test_support::approximate_decisions(), &[borrowed])
            .unwrap();
        assert!(mesh.facts.source_polygon_planes.get().is_none());
    }

    /// Copy the three corners per outward face so twelve source IDs represent
    /// four geometric points on a closed unit tetrahedron.
    fn tetrahedron_with_independent_face_indices() -> TriangleMesh {
        let points = [
            Point3::new(Real::zero(), Real::zero(), Real::zero()),
            Point3::new(Real::one(), Real::zero(), Real::zero()),
            Point3::new(Real::zero(), Real::one(), Real::zero()),
            Point3::new(Real::zero(), Real::zero(), Real::one()),
        ];
        let faces = [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];
        let mut positions = Vec::new();
        let mut triangles = Vec::new();
        for face in faces {
            let base = positions.len();
            positions.extend(face.map(|index| points[index].clone()));
            triangles.push(Triangle::new(base, base + 1, base + 2));
        }
        TriangleMesh::new(positions, triangles)
    }

    /// Refuse the initial edge table and its first resize. The shared diagonal of
    /// the two triangles cancels and the four boundary edges survive on retry.
    #[test]
    fn edge_count_reservation_can_be_retried() {
        let triangles = [[0, 1, 2], [0, 2, 3]];
        for skip in [0, 1] {
            let error =
                crate::test_allocation::refuse(None, skip, || edge_balance(triangles.into_iter()))
                    .unwrap_err();
            assert!(matches!(
                error,
                HypermeshError::ReservationFailed {
                    operation: "directed mesh edge uses",
                    ..
                }
            ));
            assert_eq!(
                edge_balance(triangles.into_iter()).unwrap(),
                EdgeBalance {
                    boundary_edges: 4,
                    unbalanced_edges: 4
                }
            );
        }
    }

    /// Refuse initial storage and a later resize. A duplicate in a full table
    /// needs no allocation; both refusals leave previous membership intact.
    #[test]
    fn face_index_refusal_preserves_membership_and_retry() {
        use crate::test_allocation::{refuse, try_refuse};
        use crate::test_support::assert_refusal;
        let mut seen = StorageHashMap::default();
        let first = [0, 1, 2];
        assert_refusal(
            refuse(None, 0, || register_face(&mut seen, first)),
            "geometric mesh face index",
        );
        assert!(seen.is_empty());
        assert!(register_face(&mut seen, first).unwrap());
        let capacity = seen.capacity();
        for index in 1..capacity {
            assert!(register_face(&mut seen, [index, index + 1, index + 2]).unwrap());
        }
        let next = [capacity, capacity + 1, capacity + 2];
        assert_eq!(
            try_refuse(None, 0, || register_face(&mut seen, first)),
            (Ok(false), None)
        );
        assert_refusal(
            refuse(None, 0, || register_face(&mut seen, next)),
            "geometric mesh face index",
        );
        assert_eq!(seen.len(), capacity);
        assert!(register_face(&mut seen, next).unwrap());
        for index in 0..=capacity {
            assert!(!register_face(&mut seen, [index, index + 1, index + 2]).unwrap());
        }
    }

    /// Reversed winding and distinct source rows still describe one geometric
    /// face. Exercise both public queries on the pair and on the empty mesh.
    #[test]
    fn opposite_faces_with_separate_rows_fail_geometric_uniqueness() {
        let tetra = tetrahedron_with_independent_face_indices();
        let face = &tetra.positions[..3];
        let mesh = TriangleMesh::new(
            [face, face].concat(),
            vec![Triangle::new(0, 1, 2), Triangle::new(5, 4, 3)],
        );
        let empty = TriangleMesh::new(vec![], vec![]);
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let ctx = MeshContext::new(policy);
            for (input, unique, closed) in [
                (&mesh, false, false),
                (&empty, true, false),
                (&tetra, true, true),
            ] {
                let quality = input.has_unique_nondegenerate_triangles(&ctx).unwrap();
                let closure = input.has_paired_geometric_edges(&ctx).unwrap();
                assert_eq!(
                    (quality.value, quality.certainty),
                    (unique, MeshCertainty::Certified)
                );
                assert_eq!(
                    (closure.value, closure.certainty),
                    (closed, MeshCertainty::Certified)
                );
            }
        }
    }

    /// The storage index does not reorder nondegeneracy proofs. Both public
    /// queries visit four faces on the tetrahedron and a fifth on duplication.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn geometric_face_index_preserves_predicate_counts() {
        use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
        let tetra = tetrahedron_with_independent_face_indices();
        let mut faces = tetra.triangles.to_vec();
        faces.push(Triangle::new(2, 1, 0));
        let duplicate = TriangleMesh::new(tetra.positions.to_vec(), faces);
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let ctx = MeshContext::new(policy);
            for (input, expected, count) in [(&tetra, true, 8), (&duplicate, false, 10)] {
                reset();
                let results = with_recording(|| {
                    [
                        input.has_unique_nondegenerate_triangles(&ctx).unwrap(),
                        input.has_paired_geometric_edges(&ctx).unwrap(),
                    ]
                });
                for result in results {
                    assert_eq!(
                        (result.value, result.certainty),
                        (expected, MeshCertainty::Certified)
                    );
                }
                let trace = take_trace();
                assert_eq!(
                    trace.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                    count
                );
            }
        }
    }

    /// Both canonical position tables must report an addressable allocation
    /// refusal. Retry geometric closure on the same separately indexed faces.
    #[test]
    fn canonical_position_reservations_preserve_the_geometric_query() {
        let mesh = tetrahedron_with_independent_face_indices();
        let ctx = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let layout = std::alloc::Layout::array::<usize>(mesh.positions.len()).unwrap();
        for (skip, stage) in ["canonical positions", "canonical position indices"]
            .into_iter()
            .enumerate()
        {
            let error = crate::test_allocation::refuse(Some(layout), skip, || {
                mesh.has_paired_geometric_edges(&ctx)
            })
            .unwrap_err();
            assert!(
                matches!(error, HypermeshError::ReservationFailed {operation, ..} if operation == stage)
            );
            let closed = mesh.has_paired_geometric_edges(&ctx).unwrap();
            assert!(closed.value);
            assert_eq!(closed.certainty, MeshCertainty::Certified);
        }
    }

    /// Check geometric closure across private face indices, then add a duplicate
    /// face and require both uniqueness and geometric edge checks to fail.
    #[test]
    fn exact_triangle_quality_canonicalizes_positions_and_rejects_duplicate_faces() {
        let mesh = tetrahedron_with_independent_face_indices();
        assert!(
            mesh.has_unique_nondegenerate_triangles_decision(
                &crate::test_support::approximate_decisions()
            )
            .unwrap()
        );
        assert!(
            mesh.has_paired_geometric_edges_decision(&crate::test_support::approximate_decisions())
                .unwrap()
        );
        assert!(!mesh.has_paired_indexed_edges().unwrap());

        let mut triangles = mesh.triangles.to_vec();
        triangles.push(triangles[0]);
        let duplicate = TriangleMesh::new(mesh.positions.to_vec(), triangles);
        assert!(
            !duplicate
                .has_unique_nondegenerate_triangles_decision(
                    &crate::test_support::approximate_decisions()
                )
                .unwrap()
        );
        assert!(
            !duplicate
                .has_paired_geometric_edges_decision(&crate::test_support::approximate_decisions())
                .unwrap()
        );
    }

    /// Alternate structurally distinct sums of pi and e on coincident corners
    /// and require the geometric closure and triangle quality queries to succeed.
    #[test]
    fn geometric_closure_uses_numeric_point_equality() {
        let mesh = tetrahedron_with_independent_face_indices();
        let left = Real::pi() + Real::e();
        let equivalent_left = Real::e() + Real::pi();
        assert_ne!(left, equivalent_left);
        let positions = mesh
            .positions
            .iter()
            .enumerate()
            .map(|(index, point)| {
                let offset = if index % 2 == 0 {
                    left.clone()
                } else {
                    equivalent_left.clone()
                };
                Point3::new(&point.x + offset, point.y.clone(), point.z.clone())
            })
            .collect();
        let mesh = TriangleMesh::new(positions, mesh.triangles.to_vec());

        assert!(
            mesh.has_unique_nondegenerate_triangles_decision(
                &crate::test_support::approximate_decisions()
            )
            .unwrap()
        );
        assert!(
            mesh.has_paired_geometric_edges_decision(&crate::test_support::approximate_decisions())
                .unwrap()
        );
    }

    /// Check that repeated reversals of the source allocate independent index
    /// buffers with the same winding and share the original position buffer.
    #[test]
    fn reversed_winding_shares_positions_without_retaining_derived_indices() {
        let mesh = TriangleMesh::new(
            vec![
                Point3::new(Real::zero(), Real::zero(), Real::zero()),
                Point3::new(Real::one(), Real::zero(), Real::zero()),
                Point3::new(Real::zero(), Real::one(), Real::zero()),
            ],
            vec![Triangle::new(0, 1, 2)],
        );

        let reversed = mesh.reversed_winding();
        let retained = mesh.reversed_winding();
        assert!(Arc::ptr_eq(&mesh.positions, &reversed.positions));
        assert!(!Arc::ptr_eq(&reversed.triangles, &retained.triangles));
        assert_eq!(reversed, retained);
        assert_eq!(mesh.triangles[0], Triangle::new(0, 1, 2));
        assert_eq!(reversed.triangles[0], Triangle::new(2, 1, 0));
    }

    /// Bound the inline mesh-fact header to 80 bytes plus its two weak buffer
    /// identities, using the current target’s pointer sizes.
    #[test]
    fn mesh_fact_header_stays_compact() {
        // Source identities are required for correctness with public buffer
        // edits. Keep the previous 80-byte budget for the remaining facts.
        let identities =
            std::mem::size_of::<Weak<[Point3]>>() + std::mem::size_of::<Weak<[Triangle]>>();
        assert!(
            std::mem::size_of::<TriangleMeshFacts>() <= 80 + identities,
            "cold mesh facts occupy {} bytes",
            std::mem::size_of::<TriangleMeshFacts>(),
        );
    }
    use hyperlattice::Rational;

    /// After two dyadic points, an x coordinate of one third forces general
    /// comparisons. The final y minimum and z maximum come from that point.
    #[test]
    fn bounds_exact_dyadic_scan_falls_back_for_later_general_rational() {
        let one_third = Real::new(Rational::fraction(1, 3).unwrap());
        let points = [
            Point3::new(Real::from(4), Real::from(-2), Real::from(8)),
            Point3::new(Real::from(-3), Real::from(5), Real::from(1)),
            Point3::new(one_third.clone(), Real::from(-7), Real::from(9)),
        ];

        assert_eq!(
            bounds_for_positions(&crate::test_support::approximate_decisions(), &points).unwrap(),
            Aabb::new(
                Point3::new(Real::from(-3), Real::from(-7), Real::from(1)),
                Point3::new(Real::from(4), Real::from(5), Real::from(9)),
            ),
        );
    }

    /// A tetrahedron with private vertices on every face must close geometrically
    /// and remain a valid input to polygon soup construction.
    #[test]
    fn indexed_edge_balance_canonicalizes_coincident_input_vertices() {
        let geometric = [
            Point3::new(Real::zero(), Real::zero(), Real::zero()),
            Point3::new(Real::one(), Real::zero(), Real::zero()),
            Point3::new(Real::zero(), Real::one(), Real::zero()),
            Point3::new(Real::zero(), Real::zero(), Real::one()),
        ];
        let faces = [[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]];
        let mut positions = Vec::new();
        let mut triangles = Vec::new();
        for face in faces {
            let start = positions.len();
            positions.extend(face.map(|index| geometric[index].clone()));
            triangles.push(Triangle::new(start, start + 1, start + 2));
        }
        let mesh = TriangleMesh::new(positions, triangles);

        assert_eq!(
            classify_indexed_edge_balance(
                &crate::test_support::approximate_decisions(),
                &mesh.as_ref()
            ),
            Ok(EdgeBalance::default())
        );
        crate::test_support::approximate_polygon_soup(&[mesh.as_ref()])
            .expect("closed coincident-index tetrahedron");
    }

    /// Require ray and containment queries to return the offending index and
    /// position count when a face references a missing position.
    #[test]
    fn exact_native_queries_reject_invalid_triangle_indices() {
        let mesh = TriangleMesh::new(
            vec![
                Point3::new(Real::zero(), Real::zero(), Real::zero()),
                Point3::new(Real::one(), Real::zero(), Real::zero()),
                Point3::new(Real::zero(), Real::one(), Real::zero()),
            ],
            vec![Triangle::new(0, 1, 3)],
        );
        let expected = HypermeshError::VertexIndexOutOfBounds {
            index: 3,
            vertex_count: 3,
        };

        assert_eq!(
            mesh.ray_intersections_decision(
                &crate::test_support::approximate_decisions(),
                &Point3::new(Real::zero(), Real::zero(), Real::one()),
                &Vector3::from_xyz(Real::zero(), Real::zero(), -Real::one()),
            ),
            Err(expected.clone()),
        );
        assert_eq!(
            mesh.contains_point_decision(
                &crate::test_support::approximate_decisions(),
                &Point3::new(
                    Real::from(Rational::fraction(1, 4).unwrap()),
                    Real::from(Rational::fraction(1, 4).unwrap()),
                    Real::zero(),
                )
            ),
            Err(expected),
        );
    }
}
