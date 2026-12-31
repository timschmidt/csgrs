//! Compact exact Boolean output carriers and topology evidence.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Weak};

use hyperlattice::Point3;

use crate::ConstructionEvidence;
use crate::context::MeshCertainty;
use crate::error::{HypermeshError, HypermeshResult, reserved};
use crate::mesh::{MeshRows, Triangle, TriangleMesh};
use crate::surface_reduction::RetainedPlaneClasses;

/// Input triangle whose plane carries an output triangle.
///
/// Boolean output merges coplanar pieces of the selected boundary and
/// retriangulates them without the vertices the set does not need, so one
/// output triangle can cover parts of several coplanar input triangles. It
/// names the least `(mesh, triangle)` with positive-area overlap in the
/// selected face. Point and edge contacts do not count. This row identifies
/// one contributor, even when the output spans several. Its certainty is
/// qualified by the enclosing operation. Raw batches can carry arbitrary
/// rows because [validation](BooleanMeshBatch::validate) checks only their count.
///
/// The derived ordering compares mesh, triangle, then signed orientation.
/// The default row has zero in every field and serves as a placeholder.
/// Arrangement output supplies a signed orientation.
#[derive(Clone, Copy, Debug, Default, Eq, Ord, PartialEq, PartialOrd)]
pub struct TriangleSource {
    /// Source mesh index.
    pub mesh: isize,
    /// Global source triangle index across the ordered input mesh streams.
    pub triangle: isize,
    /// `+1` when output orientation matches the source and `-1` when inverted.
    pub orientation: i8,
}

/// One boundary selected from a shared exact surface arrangement.
/// Cloning copies both row tables. Equality also compares exterior truth.
/// The default represents an empty bounded selection.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BooleanMeshResult {
    /// Compact indices into [`BooleanMeshBatch::vertices`]. Each index must be
    /// smaller than the shared vertex count, including in multi-root batches.
    pub triangles: Vec<[u32; 3]>,
    /// Source provenance parallel to `triangles`.
    pub sources: Vec<TriangleSource>,
    /// Whether the unbounded exterior cell belongs to this result.
    ///
    /// Such a result has a finite oriented boundary, but cannot be represented
    /// by a standalone finite [`TriangleMesh`].
    pub exterior_inside: bool,
}

/// Boolean boundaries materialized from one shared exact arrangement.
///
/// Every result indexes the same compact vertex arena, so requesting several
/// expressions does not duplicate exact coordinate storage. Cloning shares the
/// vertex and result buffers and preserves their associated evidence. Equality
/// compares those stored rows independently of the evidence.
#[derive(Clone, Debug)]
pub struct BooleanMeshBatch {
    /// Exact vertices used by at least one requested result. Use `Arc::make_mut`
    /// to edit; doing so invalidates the retained construction identity.
    pub vertices: Arc<MeshRows<Point3>>,
    /// Requested results in program-root order. Use `Arc::make_mut` to edit.
    pub results: Arc<[BooleanMeshResult]>,
    /// Identity of the position arena at construction, retained without owning its contents.
    source_vertices: Weak<MeshRows<Point3>>,
    /// Identity of the root rows paired with that arena when evidence was recorded.
    source_results: Weak<[BooleanMeshResult]>,
    /// Inherited source qualifications attached to that buffer pair.
    construction: ConstructionEvidence,
    /// Set only for surface-arrangement output, to the certainty of its
    /// decisions, and honored only while both buffers are unchanged: each
    /// result's distinct triangles then meet only in shared vertex indices or
    /// a shared edge.
    embedded_complex: Option<MeshCertainty>,
    /// Per result, under the same condition: the plane classes of its
    /// triangles, recorded only from certified arrangements.
    plane_classes: Vec<Option<Arc<RetainedPlaneClasses>>>,
}

impl Default for BooleanMeshBatch {
    /// Construct an untracked batch with zero rows and zero vertices.
    fn default() -> Self {
        Self::new(Vec::new(), Vec::new())
    }
}

impl PartialEq for BooleanMeshBatch {
    /// Compare stored vertices and result rows, including triangle provenance and exterior flags.
    fn eq(&self, other: &Self) -> bool {
        self.vertices == other.vertices && self.results == other.results
    }
}

/// Materialize the one bounded root required by single-result modeling operations.
///
/// ```
/// use hypermesh::{BooleanMeshBatch, BooleanMeshResult, HypermeshError, TriangleMesh};
///
/// let row = BooleanMeshResult::default();
/// let batch = BooleanMeshBatch::new(vec![], vec![row.clone()]);
/// assert!(TriangleMesh::try_from(batch)?.triangles.is_empty());
///
/// let two_roots = BooleanMeshBatch::new(vec![], vec![row.clone(), row]);
/// assert_eq!(TriangleMesh::try_from(two_roots).unwrap_err(),
///            HypermeshError::ExpectedSingleBooleanOutput { actual: 2 });
/// # Ok::<(), HypermeshError>(())
/// ```
impl TryFrom<BooleanMeshBatch> for TriangleMesh {
    /// Reports root-count, compact-carrier or unbounded-output failures.
    type Error = HypermeshError;

    /// Accept one row, including a canonical empty boundary. Preserve the construction
    /// qualifications and eligible topology facts of [`BooleanMeshBatch::into_triangle_meshes`].
    fn try_from(batch: BooleanMeshBatch) -> HypermeshResult<Self> {
        let actual = batch.results.len();
        if actual != 1 {
            return Err(HypermeshError::ExpectedSingleBooleanOutput { actual });
        }
        Ok(batch
            .into_triangle_meshes()?
            .pop()
            .expect("one mesh per bounded result row"))
    }
}

impl BooleanMeshBatch {
    /// Constructs a raw batch with untracked source history. Carrier validation
    /// is deferred to [`Self::validate`] or [`Self::into_triangle_meshes`].
    pub fn new(vertices: Vec<Point3>, results: Vec<BooleanMeshResult>) -> Self {
        Self::from_construction(vertices, results, ConstructionEvidence::UNTRACKED)
    }

    /// Bind explicit source qualifications to new buffers without an embedded-complex proof.
    pub(crate) fn from_construction(
        vertices: Vec<Point3>,
        results: Vec<BooleanMeshResult>,
        construction: ConstructionEvidence,
    ) -> Self {
        Self::from_parts(vertices, results, construction, None, Vec::new())
    }

    /// Output of one surface arrangement whose decisions had `certainty`.
    /// Its facets meet only in shared arrangement vertices or edges, as
    /// those decisions found them, and every result selects a subset of those
    /// facets over one deduplicated vertex arena. Each result may retain the
    /// plane classes of its triangles.
    pub(crate) fn from_arrangement(
        vertices: Vec<Point3>,
        results: Vec<BooleanMeshResult>,
        construction: ConstructionEvidence,
        certainty: MeshCertainty,
        plane_classes: Vec<Option<Arc<RetainedPlaneClasses>>>,
    ) -> Self {
        Self::from_parts(
            vertices,
            results,
            construction,
            Some(certainty),
            plane_classes,
        )
    }

    /// Allocate shared geometry buffers and bind evidence to both identities.
    fn from_parts(
        vertices: Vec<Point3>,
        results: Vec<BooleanMeshResult>,
        construction: ConstructionEvidence,
        embedded_complex: Option<MeshCertainty>,
        plane_classes: Vec<Option<Arc<RetainedPlaneClasses>>>,
    ) -> Self {
        let vertices = MeshRows::share(vertices);
        let results: Arc<[BooleanMeshResult]> = results.into();
        Self {
            source_vertices: Arc::downgrade(&vertices),
            source_results: Arc::downgrade(&results),
            vertices,
            results,
            construction,
            embedded_complex,
            plane_classes,
        }
    }

    /// Check both buffer identities before consuming their retained qualifications or plane classes.
    fn buffers_unchanged(&self) -> bool {
        std::ptr::eq(self.source_vertices.as_ptr(), Arc::as_ptr(&self.vertices))
            && std::ptr::eq(self.source_results.as_ptr(), Arc::as_ptr(&self.results))
    }

    /// Retained qualifications, with missing history exposed after buffer edits.
    pub fn construction_evidence(&self) -> ConstructionEvidence {
        if self.buffers_unchanged() {
            self.construction
        } else {
            self.construction.after_buffer_mutation()
        }
    }

    /// Merge dependency qualifications, accounting for edits to either buffer first.
    pub(crate) fn with_inherited_construction(mut self, evidence: ConstructionEvidence) -> Self {
        self.construction = self.construction_evidence().combine(evidence);
        self
    }

    /// Checks carrier dimensions and compact indices without evaluating any
    /// geometric predicates.
    pub fn validate(&self) -> HypermeshResult<()> {
        for result in self.results.iter() {
            if result.triangles.len() != result.sources.len() {
                return Err(HypermeshError::TriangleSourceCountMismatch {
                    triangles: result.triangles.len(),
                    sources: result.sources.len(),
                });
            }
            if let Some(&index) = result
                .triangles
                .iter()
                .flatten()
                .find(|&&index| index as usize >= self.vertices.len())
            {
                return Err(HypermeshError::VertexIndexOutOfBounds {
                    index: index as usize,
                    vertex_count: self.vertices.len(),
                });
            }
        }
        Ok(())
    }

    /// Consumes bounded results as reusable triangle meshes while sharing the
    /// exact position allocation across the nonempty returned meshes.
    /// Empty results have neither positions nor triangles, so they remain
    /// canonical empty geometry even when other batch rows use vertices.
    ///
    /// Construction qualifications survive this conversion, including empty
    /// rows. Per-triangle source mappings remain available only on the batch;
    /// this summary is not a replacement for those mappings.
    ///
    /// After checking carrier dimensions, indices and exterior flags, reserve the
    /// mesh rows and each nonempty row's triangle indices. A valid-size reservation
    /// that fails preserves the collection error in [`HypermeshError::ReservationFailed`].
    pub fn into_triangle_meshes(self) -> HypermeshResult<Vec<TriangleMesh>> {
        self.validate()?;
        for (output, result) in self.results.iter().enumerate() {
            if result.exterior_inside {
                return Err(HypermeshError::UnboundedBooleanOutput { output });
            }
        }

        let evidence = self.construction_evidence();
        let embedded_complex = self.embedded_complex.filter(|_| self.buffers_unchanged());
        let plane_classes = self.plane_classes;
        let positions = self.vertices;
        let mut meshes = reserved(self.results.len(), "Boolean triangle mesh results")?;
        for (index, result) in self.results.iter().enumerate() {
            if result.triangles.is_empty() {
                meshes.push(TriangleMesh::from_construction(
                    Vec::new(),
                    Vec::new(),
                    evidence,
                ));
                continue;
            }
            let mut triangles = reserved(result.triangles.len(), "Boolean triangle mesh indices")?;
            triangles.extend(
                result
                    .triangles
                    .iter()
                    .map(|&[a, b, c]| Triangle::new(a as usize, b as usize, c as usize)),
            );
            let positions = Arc::clone(&positions);
            meshes.push(if let Some(certainty) = embedded_complex {
                let classes = plane_classes
                    .get(index)
                    .cloned()
                    .flatten()
                    .filter(|classes| classes.len() == triangles.len());
                TriangleMesh::from_shared_embedded_complex(
                    positions, triangles, evidence, certainty, classes,
                )
            } else {
                TriangleMesh::from_shared_construction(positions, triangles, evidence)
            });
        }
        Ok(meshes)
    }
}

/// Indexed edge and face counts for one Boolean result. Neither closure
/// test examines coordinates, index bounds, vertex links, source rows or
/// exterior truth. Even a passing result can contain a pinched vertex.
/// The default starts each count at zero. Equality compares all counts.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct BooleanMeshClosureEvidence {
    /// Number of undirected edges used by exactly one triangle.
    pub boundary_edges: usize,
    /// Number of edge classes whose forward and reverse uses do not cancel.
    pub unbalanced_edges: usize,
    /// Number of undirected edges used by more than two triangles.
    pub non_manifold_edges: usize,
    /// Number of triangles with repeated vertex indices.
    pub degenerate_triangles: usize,
    /// Number of unoriented triangle-index triples repeated after their first use.
    pub duplicate_triangles: usize,
}

impl BooleanMeshClosureEvidence {
    /// Returns true when the boundary is directionally balanced and every
    /// triangle is a distinct nondegenerate index triple. Balanced edges
    /// with more than two uses are permitted.
    pub const fn has_no_boundary(self) -> bool {
        self.boundary_edges == 0
            && self.unbalanced_edges == 0
            && self.degenerate_triangles == 0
            && self.duplicate_triangles == 0
    }

    /// Returns true when every edge has exactly two opposite uses and every
    /// triangle is a distinct nondegenerate index triple.
    pub const fn is_closed(self) -> bool {
        self.has_no_boundary() && self.non_manifold_edges == 0
    }
}

/// Count edge incidences and repeated unoriented index triples. A triangle
/// with a repeated index contributes only to the degeneracy count. Each other
/// triangle, including a duplicate, contributes its three directed edge uses.
/// Temporary ordered tables grow with the unique edges and triangle triples.
/// The arrangement materializer also checks geometric nondegeneracy.
pub fn boolean_mesh_closure_evidence(result: &BooleanMeshResult) -> BooleanMeshClosureEvidence {
    let mut evidence = BooleanMeshClosureEvidence::default();
    let mut edge_uses = BTreeMap::<[u32; 2], [usize; 2]>::new();
    let mut triangles = BTreeSet::<[u32; 3]>::new();

    for &triangle in &result.triangles {
        if triangle[0] == triangle[1] || triangle[1] == triangle[2] || triangle[0] == triangle[2] {
            evidence.degenerate_triangles += 1;
            continue;
        }
        let mut key = triangle;
        key.sort_unstable();
        if !triangles.insert(key) {
            evidence.duplicate_triangles += 1;
        }
        for edge in [
            [triangle[0], triangle[1]],
            [triangle[1], triangle[2]],
            [triangle[2], triangle[0]],
        ] {
            let canonical = if edge[0] < edge[1] {
                edge
            } else {
                [edge[1], edge[0]]
            };
            edge_uses.entry(canonical).or_default()[usize::from(edge != canonical)] += 1;
        }
    }

    for uses in edge_uses.values() {
        let total = uses[0] + uses[1];
        if total == 1 {
            evidence.boundary_edges += 1;
        } else if total > 2 {
            evidence.non_manifold_edges += 1;
        }
        if uses[0] != uses[1] {
            evidence.unbalanced_edges += 1;
        }
    }
    evidence
}

/// Test whether every edge has exactly two opposite uses and every index triple is
/// distinct and nondegenerate by index. An empty boundary passes. This check uses
/// neither vertex coordinates nor vertex links and admits vertex-only shell contacts.
pub fn boolean_mesh_is_closed(result: &BooleanMeshResult) -> bool {
    boolean_mesh_closure_evidence(result).is_closed()
}

#[cfg(test)]
/// Regression fixtures for compact indices, provenance validation and retained proof identity.
mod tests {
    use super::*;
    use hyperlattice::Real;

    /// Construct an integer coordinate triple for the shared-arena fixtures.
    fn point(x: i64, y: i64, z: i64) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    #[test]
    /// Check independent bounded results retain a single position allocation in root order.
    fn bounded_results_convert_with_one_shared_position_allocation() {
        let source = TriangleSource {
            mesh: 0,
            triangle: 0,
            orientation: 1,
        };
        let vertices = vec![
            point(0, 0, 0),
            point(1, 0, 0),
            point(0, 1, 0),
            point(0, 0, 1),
        ];
        let address = vertices.as_ptr();
        let batch = BooleanMeshBatch::new(
            vertices,
            vec![
                BooleanMeshResult {
                    triangles: vec![[0, 1, 2]],
                    sources: vec![source],
                    exterior_inside: false,
                },
                BooleanMeshResult {
                    triangles: vec![[0, 3, 1]],
                    sources: vec![source],
                    exterior_inside: false,
                },
            ],
        );
        assert_eq!(batch.vertices.as_ptr(), address);
        let meshes = batch.into_triangle_meshes().unwrap();
        assert_eq!(meshes[0].positions.as_ptr(), address);
        assert!(Arc::ptr_eq(&meshes[0].positions, &meshes[1].positions));
        assert_eq!(meshes[0].triangles[0], Triangle::new(0, 1, 2));
        assert_eq!(meshes[1].triangles[0], Triangle::new(0, 3, 1));
    }

    /// Build a closed unit cube translated by the given integer along x.
    fn unit_box(offset: i64) -> TriangleMesh {
        let corner = |x: i64, y: i64, z: i64| point(x + offset, y, z);
        TriangleMesh::new(
            vec![
                corner(0, 0, 0),
                corner(1, 0, 0),
                corner(1, 1, 0),
                corner(0, 1, 0),
                corner(0, 0, 1),
                corner(1, 0, 1),
                corner(1, 1, 1),
                corner(0, 1, 1),
            ],
            [
                [4, 5, 6],
                [4, 6, 7],
                [0, 3, 2],
                [0, 2, 1],
                [1, 2, 6],
                [1, 6, 5],
                [0, 4, 7],
                [0, 7, 3],
                [3, 7, 6],
                [3, 6, 2],
                [0, 1, 5],
                [0, 5, 4],
            ]
            .into_iter()
            .map(|[a, b, c]| Triangle::new(a, b, c))
            .collect(),
        )
    }

    /// Union adjacent unit cubes under STRICT to produce reusable arrangement evidence.
    fn arrangement_union() -> BooleanMeshBatch {
        let context = crate::MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let outcome = crate::boolean(
            &context,
            &[unit_box(0).as_ref(), unit_box(1).as_ref()],
            crate::BooleanProgram::Operation(crate::BooleanOp::Union),
        )
        .unwrap();
        assert_eq!(outcome.certainty, MeshCertainty::Certified);
        outcome.value
    }

    #[test]
    /// Check which retained facts survive cloning, mutation and rebuilding from raw rows.
    fn only_unedited_arrangement_output_retains_the_embedded_complex_fact() {
        let meshes = arrangement_union().into_triangle_meshes().unwrap();
        assert!(meshes[0].is_certified_embedded_complex());
        // Clones share the bound fact; transforms and edits build new buffers.
        assert!(meshes[0].clone().is_certified_embedded_complex());
        let mut edited = meshes[0].clone();
        Arc::make_mut(&mut edited.triangles).swap(0, 1);
        assert!(!edited.is_certified_embedded_complex());

        // Caller-assembled carriers make no structural claim, even when they
        // contain exactly the arrangement's rows.
        let batch = arrangement_union();
        let rebuilt = BooleanMeshBatch::new(batch.vertices.to_vec(), batch.results.to_vec());
        assert!(!rebuilt.into_triangle_meshes().unwrap()[0].is_certified_embedded_complex());
        let mut edited_batch = arrangement_union();
        Arc::make_mut(&mut edited_batch.results)[0]
            .triangles
            .swap(0, 1);
        assert!(!edited_batch.into_triangle_meshes().unwrap()[0].is_certified_embedded_complex());
        assert!(!unit_box(0).is_certified_embedded_complex());
    }

    /// Check row cardinality before single-root materialization and preserve canonical empty geometry.
    #[test]
    fn single_root_conversion_requires_exactly_one_bounded_row() {
        for actual in [0, 2] {
            let batch =
                BooleanMeshBatch::new(Vec::new(), vec![BooleanMeshResult::default(); actual]);
            assert_eq!(
                TriangleMesh::try_from(batch).unwrap_err(),
                HypermeshError::ExpectedSingleBooleanOutput { actual }
            );
        }
        let batch = BooleanMeshBatch::new(Vec::new(), vec![BooleanMeshResult::default()]);
        let empty = TriangleMesh::try_from(batch).unwrap();
        assert!(empty.positions.is_empty() && empty.triangles.is_empty());
        let exterior = BooleanMeshResult {
            exterior_inside: true,
            ..Default::default()
        };
        let batch = BooleanMeshBatch::new(Vec::new(), vec![exterior]);
        assert_eq!(
            TriangleMesh::try_from(batch).unwrap_err(),
            HypermeshError::UnboundedBooleanOutput { output: 0 }
        );
    }

    #[test]
    /// Check unbounded output, parallel source dimensions and compact index bounds independently.
    fn conversion_rejects_every_malformed_carrier_path() {
        let vertices = vec![point(0, 0, 0), point(1, 0, 0), point(0, 1, 0)];
        let result = |triangles, sources, exterior_inside| BooleanMeshResult {
            triangles,
            sources,
            exterior_inside,
        };
        assert_eq!(
            BooleanMeshBatch::new(vertices.clone(), vec![result(Vec::new(), Vec::new(), true)],)
                .into_triangle_meshes()
                .unwrap_err(),
            HypermeshError::UnboundedBooleanOutput { output: 0 }
        );
        assert_eq!(
            BooleanMeshBatch::new(
                vertices.clone(),
                vec![result(vec![[0, 1, 2]], Vec::new(), false)],
            )
            .into_triangle_meshes()
            .unwrap_err(),
            HypermeshError::TriangleSourceCountMismatch {
                triangles: 1,
                sources: 0,
            }
        );
        assert_eq!(
            BooleanMeshBatch::new(
                vertices,
                vec![result(
                    vec![[0, 1, 3]],
                    vec![TriangleSource::default()],
                    false,
                )],
            )
            .into_triangle_meshes()
            .unwrap_err(),
            HypermeshError::VertexIndexOutOfBounds {
                index: 3,
                vertex_count: 3,
            }
        );
    }

    #[test]
    /// Distinguish a closed tetrahedron from reversed duplicates and repeated vertex indices.
    fn closure_evidence_reports_degenerate_duplicate_and_open_topology() {
        let closed = BooleanMeshResult {
            triangles: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
            sources: vec![TriangleSource::default(); 4],
            exterior_inside: false,
        };
        assert!(boolean_mesh_closure_evidence(&closed).is_closed());

        let malformed = BooleanMeshResult {
            triangles: vec![[0, 1, 2], [2, 1, 0], [0, 0, 1]],
            sources: vec![TriangleSource::default(); 3],
            exterior_inside: false,
        };
        let evidence = boolean_mesh_closure_evidence(&malformed);
        assert_eq!(evidence.duplicate_triangles, 1);
        assert_eq!(evidence.degenerate_triangles, 1);
        assert!(!evidence.has_no_boundary());
    }
}
