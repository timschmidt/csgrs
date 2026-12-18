//! Hyperreal-owned mesh geometry and explicit render exports.

use std::fmt;
use std::sync::{
    Arc, RwLock,
    atomic::{AtomicUsize, Ordering},
};

use hyperlattice::Point3;
use hyperlimit::{
    Certainty, OrientedPlane3Evidence, PlaneSide, PredicateOutcome, PredicatePolicy, Sign,
    classify_point_oriented_plane_with_evidence, orient3, oriented_plane3_evidence,
};

use crate::error::{Error, Result};
/// Adds display color without changing the exact position of a vertex.
///
pub use crate::render::Color3;
/// Determines whether complete triples in an exact mesh support orientation queries.
///
pub use crate::render::Primitive;
/// Holds the finite coordinates produced by lossy mesh export.
///
pub use crate::render::RenderVertex64;

/// One exact scene vertex.
#[derive(Clone, Debug, PartialEq)]
pub struct ExactVertex {
    /// Hyperreal-owned position.
    pub position: Point3,
    /// Render color.
    pub color: Color3,
}

impl ExactVertex {
    /// Construct one exact vertex.
    pub const fn new(position: Point3, color: Color3) -> Self {
        Self { position, color }
    }
}

/// Sign of Hyperlimit's oriented tetrahedron determinant for the ordered triangle
/// and query point. For counterclockwise XY vertices, a point above the plane
/// has negative sign. A zero determinant can also arise from a degenerate triangle.
/// Each decided sign carries the certainty allowed by the query policy.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TriangleOrientation {
    /// The query point is on the negative side of the oriented triangle plane.
    Negative(
        /// Receipt for the predicate decision, including any approximate terminal.
        Certainty,
    ),
    /// The policy classified the determinant as zero.
    Coplanar(
        /// Receipt for the predicate decision, including any approximate terminal.
        Certainty,
    ),
    /// The query point is on the positive side of the oriented triangle plane.
    Positive(
        /// Receipt for the predicate decision, including any approximate terminal.
        Certainty,
    ),
    /// The exact predicate could not decide under the selected policy.
    Unknown,
}

impl TriangleOrientation {
    /// Keep the direct determinant sign and certainty. An undecided outcome maps to the public unknown case.
    fn from_outcome(outcome: PredicateOutcome<Sign>) -> Self {
        match outcome {
            PredicateOutcome::Decided {
                value: Sign::Negative,
                certainty,
                ..
            } => Self::Negative(certainty),
            PredicateOutcome::Decided {
                value: Sign::Zero,
                certainty,
                ..
            } => Self::Coplanar(certainty),
            PredicateOutcome::Decided {
                value: Sign::Positive,
                certainty,
                ..
            } => Self::Positive(certainty),
            PredicateOutcome::Unknown { .. } => Self::Unknown,
        }
    }

    /// Translate the equivalent plane-side outcome into the same sign convention as direct orientation.
    fn from_plane_outcome(outcome: PredicateOutcome<PlaneSide>) -> Self {
        match outcome {
            PredicateOutcome::Decided {
                value: PlaneSide::Below,
                certainty,
                ..
            } => Self::Negative(certainty),
            PredicateOutcome::Decided {
                value: PlaneSide::On,
                certainty,
                ..
            } => Self::Coplanar(certainty),
            PredicateOutcome::Decided {
                value: PlaneSide::Above,
                certainty,
                ..
            } => Self::Positive(certainty),
            PredicateOutcome::Unknown { .. } => Self::Unknown,
        }
    }
}

/// Number of directly indexed slots shared across unchanged mesh clones.
const TRIANGLE_ORIENTATION_CACHE_SLOTS: usize = 4;
/// Initial query marker outside the indices of complete triangles in a vertex vector.
const NO_TRIANGLE_INDEX: usize = usize::MAX;

impl TriangleOrientationCache {
    /// Evaluate the ordered tetrahedron directly on a cold triangle query.
    fn orient(
        policy: PredicatePolicy,
        triangle: [&Point3; 3],
        point: &Point3,
    ) -> PredicateOutcome<Sign> {
        orient3(triangle[0], triangle[1], triangle[2], point, policy)
    }

    /// Classify the current point against retained triangle evidence under the current policy.
    fn classify_plane(
        policy: PredicatePolicy,
        point: &Point3,
        evidence: &OrientedPlane3Evidence,
    ) -> PredicateOutcome<PlaneSide> {
        classify_point_oriented_plane_with_evidence(point, evidence, policy)
    }
}

#[derive(Debug)]
/// Reusable oriented-plane evidence bound to a specific triangle in this mesh.
struct CachedTriangleOrientation {
    /// Triangle row whose ordered vertices produced the plane evidence.
    triangle_index: usize,
    /// Plane and filter evidence independent of the query point.
    evidence: OrientedPlane3Evidence,
}

impl CachedTriangleOrientation {
    /// Derive the retained plane from the same ordered vertices used by direct orientation.
    fn new(triangle_index: usize, a: &Point3, b: &Point3, c: &Point3) -> Self {
        Self {
            triangle_index,
            evidence: oriented_plane3_evidence(a, b, c),
        }
    }
}

#[derive(Debug)]
/// Track reuse within one bucket and protect the triangle-to-plane association during replacement.
struct TriangleOrientationCacheSlot {
    /// Most recent miss index in this slot. A repeat can justify deriving reusable evidence.
    last_query: AtomicUsize,
    /// Currently retained triangle and evidence, read together to check the index.
    orientation: RwLock<Option<CachedTriangleOrientation>>,
}

impl TriangleOrientationCacheSlot {
    /// Start with no previous query and no derived plane.
    fn new() -> Self {
        Self {
            last_query: AtomicUsize::new(NO_TRIANGLE_INDEX),
            orientation: RwLock::new(None),
        }
    }
}

#[derive(Debug)]
/// Bounded storage for plane evidence derived from this mesh’s unchanged triangle vertices.
struct TriangleOrientationCache {
    /// Indexed by triangle number modulo the slot count. Collisions can replace an older plane.
    slots: [TriangleOrientationCacheSlot; TRIANGLE_ORIENTATION_CACHE_SLOTS],
}

impl TriangleOrientationCache {
    /// Initialize each slot with an independent empty record.
    fn new() -> Self {
        Self {
            slots: std::array::from_fn(|_| TriangleOrientationCacheSlot::new()),
        }
    }

    /// Use matching evidence when present. After a miss, orient directly on first use
    /// and build a reusable plane when the same slot sees the index again.
    fn classify(
        &self,
        triangle_index: usize,
        triangle: [&Point3; 3],
        point: &Point3,
        policy: PredicatePolicy,
    ) -> TriangleOrientation {
        let slot = &self.slots[triangle_index % TRIANGLE_ORIENTATION_CACHE_SLOTS];
        if let Some(orientation) = self.classify_cached(triangle_index, point, policy) {
            return orientation;
        }
        let previous = slot.last_query.swap(triangle_index, Ordering::Relaxed);
        if previous != triangle_index {
            return TriangleOrientation::from_outcome(Self::orient(policy, triangle, point));
        }
        let mut cached = slot
            .orientation
            .write()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if cached
            .as_ref()
            .is_none_or(|cached| cached.triangle_index != triangle_index)
        {
            *cached = Some(CachedTriangleOrientation::new(
                triangle_index,
                triangle[0],
                triangle[1],
                triangle[2],
            ));
        }
        let cached = cached.as_ref().expect("cache entry was initialized");
        TriangleOrientation::from_plane_outcome(Self::classify_plane(
            policy,
            point,
            &cached.evidence,
        ))
    }

    /// Return a policy-specific decision only for a matching cached triangle. A cached
    /// plane is evaluated anew for the supplied query point.
    fn classify_cached(
        &self,
        triangle_index: usize,
        point: &Point3,
        policy: PredicatePolicy,
    ) -> Option<TriangleOrientation> {
        let cached = self.slots[triangle_index % TRIANGLE_ORIENTATION_CACHE_SLOTS]
            .orientation
            .read()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let cached = cached.as_ref()?;
        (cached.triangle_index == triangle_index).then(|| {
            TriangleOrientation::from_plane_outcome(Self::classify_plane(
                policy,
                point,
                &cached.evidence,
            ))
        })
    }
}

/// Hyperreal-owned colored mesh.
pub struct ExactMesh {
    /// Grouping that determines whether triples can be queried as triangles.
    primitive: Primitive,
    /// Ordered source positions and render colors, including any incomplete trailing primitive.
    vertices: Vec<ExactVertex>,
    /// Derived plane evidence shared by clones until their vertex lists diverge.
    triangle_orientation_cache: Arc<TriangleOrientationCache>,
}

impl Clone for ExactMesh {
    /// Clone the vertex list and share its derived planes until the copies diverge.
    fn clone(&self) -> Self {
        Self {
            primitive: self.primitive,
            vertices: self.vertices.clone(),
            triangle_orientation_cache: Arc::clone(&self.triangle_orientation_cache),
        }
    }
}

impl fmt::Debug for ExactMesh {
    /// Show the draw primitive and source vertices. Derived cache state is omitted.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("ExactMesh")
            .field("primitive", &self.primitive)
            .field("vertices", &self.vertices)
            .finish()
    }
}

impl PartialEq for ExactMesh {
    /// Compare the draw primitive and ordered colored vertices independently of query history.
    fn eq(&self, other: &Self) -> bool {
        self.primitive == other.primitive && self.vertices == other.vertices
    }
}

impl ExactMesh {
    /// Clear derived planes before mutable vertex access and preserve the cache of unchanged clones.
    fn invalidate_triangle_orientation_cache(&mut self) {
        if let Some(cache) = Arc::get_mut(&mut self.triangle_orientation_cache) {
            *cache = TriangleOrientationCache::new();
        } else {
            self.triangle_orientation_cache = Arc::new(TriangleOrientationCache::new());
        }
    }

    /// Construct a mesh from exact vertices.
    pub fn new(primitive: Primitive, vertices: Vec<ExactVertex>) -> Self {
        Self {
            primitive,
            vertices,
            triangle_orientation_cache: Arc::new(TriangleOrientationCache::new()),
        }
    }

    /// Construct an empty mesh.
    pub fn empty(primitive: Primitive) -> Self {
        Self::new(primitive, Vec::new())
    }

    /// Return the render primitive.
    pub const fn primitive(&self) -> Primitive {
        self.primitive
    }

    /// Borrow exact vertices.
    pub fn vertices(&self) -> &[ExactVertex] {
        &self.vertices
    }

    /// Mutably borrow exact vertices.
    pub fn vertices_mut(&mut self) -> &mut Vec<ExactVertex> {
        self.invalidate_triangle_orientation_cache();
        &mut self.vertices
    }

    /// Append one exact vertex.
    pub fn push(&mut self, vertex: ExactVertex) {
        if Arc::strong_count(&self.triangle_orientation_cache) > 1 {
            self.triangle_orientation_cache = Arc::new(TriangleOrientationCache::new());
        }
        self.vertices.push(vertex);
    }

    /// Return the number of vertices.
    pub fn vertex_count(&self) -> usize {
        self.vertices.len()
    }

    /// Return the number of full triangles in the mesh.
    pub fn triangle_count(&self) -> usize {
        if self.primitive == Primitive::Triangles {
            self.vertices.len() / 3
        } else {
            0
        }
    }

    /// Lossily export exact vertices to finite f64 render vertices.
    pub fn to_render_vertices64(&self) -> Result<Vec<RenderVertex64>> {
        self.vertices
            .iter()
            .map(|vertex| {
                let position =
                    vertex
                        .position
                        .to_f64_array_lossy()
                        .ok_or(Error::NonFiniteProjection {
                            value: "vertex position",
                        })?;
                RenderVertex64::new(position, vertex.color)
            })
            .collect()
    }

    /// Lossily export a flat `xyz rgb` f64 buffer.
    pub fn to_xyz_rgb_f64(&self) -> Result<Vec<f64>> {
        let mut out = Vec::with_capacity(self.vertices.len() * 6);
        for vertex in &self.vertices {
            let position =
                vertex
                    .position
                    .to_f64_array_lossy()
                    .ok_or(Error::NonFiniteProjection {
                        value: "vertex position",
                    })?;
            out.extend_from_slice(&position);
            out.extend(vertex.color.to_array().map(f64::from));
        }
        Ok(out)
    }

    /// Classify the point against a complete triangle under the supplied policy.
    /// Returns a mesh error for line primitives or an out-of-range triangle index.
    /// The returned sign retains the certainty of the underlying predicate.
    pub fn triangle_orientation_against(
        &self,
        triangle_index: usize,
        point: &Point3,
        policy: PredicatePolicy,
    ) -> Result<TriangleOrientation> {
        self.triangle_orientation_against_impl(triangle_index, point, policy)
    }

    /// Check for reusable plane evidence, then validate the primitive and triangle index
    /// before reading its three source vertices on a miss.
    fn triangle_orientation_against_impl(
        &self,
        triangle_index: usize,
        point: &Point3,
        policy: PredicatePolicy,
    ) -> Result<TriangleOrientation> {
        if let Some(orientation) =
            self.triangle_orientation_cache
                .classify_cached(triangle_index, point, policy)
        {
            return Ok(orientation);
        }
        if self.primitive != Primitive::Triangles {
            return Err(Error::RequiresTriangles);
        }
        let triangle_count = self.triangle_count();
        if triangle_index >= triangle_count {
            return Err(Error::TriangleIndexOutOfBounds {
                index: triangle_index,
                triangle_count,
            });
        }
        let base = triangle_index * 3;
        let a = &self.vertices[base].position;
        let b = &self.vertices[base + 1].position;
        let c = &self.vertices[base + 2].position;
        let triangle = [a, b, c];
        Ok(self
            .triangle_orientation_cache
            .classify(triangle_index, triangle, point, policy))
    }
}

#[cfg(test)]
/// Check exact orientation, render export and reuse of planes across queries and edits.
mod tests {
    use hyperlattice::Point3;
    use hyperreal::Real;

    use super::*;

    /// Lift integer coordinates exactly for the mesh fixtures.
    fn p(x: i32, y: i32, z: i32) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    #[test]
    /// Verify XYZ and color channel order in the flat binary64 export.
    fn exports_vertices_to_f64_at_boundary() {
        let red = Color3::new(1.0, 0.0, 0.0).unwrap();
        let mesh = ExactMesh::new(Primitive::Lines, vec![ExactVertex::new(p(1, 2, 3), red)]);

        assert_eq!(
            mesh.to_xyz_rgb_f64().unwrap(),
            vec![1.0, 2.0, 3.0, 1.0, 0.0, 0.0]
        );
    }

    #[test]
    /// Check the determinant sign above a counterclockwise triangle and replay queries on both sides.
    fn triangle_orientation_uses_hyperlimit() {
        let color = Color3::new(0.0, 1.0, 0.0).unwrap();
        let mesh = ExactMesh::new(
            Primitive::Triangles,
            vec![
                ExactVertex::new(p(0, 0, 0), color),
                ExactVertex::new(p(1, 0, 0), color),
                ExactVertex::new(p(0, 1, 0), color),
            ],
        );

        assert!(matches!(
            mesh.triangle_orientation_against(0, &p(0, 0, 1), PredicatePolicy::STRICT)
                .unwrap(),
            TriangleOrientation::Negative(Certainty::Exact | Certainty::Filtered)
        ));

        for query in [p(0, 0, 1), p(0, 0, -1), p(0, 0, 0)] {
            assert_eq!(
                mesh.triangle_orientation_against(0, &query, PredicatePolicy::APPROXIMATE_512)
                    .unwrap(),
                TriangleOrientation::from_outcome(orient3(
                    &mesh.vertices()[0].position,
                    &mesh.vertices()[1].position,
                    &mesh.vertices()[2].position,
                    &query,
                    PredicatePolicy::APPROXIMATE_512,
                ))
            );
            assert_ne!(
                mesh.triangle_orientation_against(0, &query, PredicatePolicy::STRICT)
                    .unwrap(),
                TriangleOrientation::Unknown
            );
        }
    }

    /// A symbolic zero height on the XY plane requires the authorized terminal.
    /// A cached plane must reevaluate certainty when the policy changes.
    #[test]
    fn triangle_orientation_preserves_terminal_certainty_on_plane_reuse() {
        let zero = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin();
        let mesh = ExactMesh::new(
            Primitive::Triangles,
            [p(0, 0, 0), p(1, 0, 0), p(0, 1, 0)]
                .map(|p| ExactVertex::new(p, Color3::GREEN))
                .into(),
        );
        let query = Point3::new(Real::one(), Real::one(), zero);
        let classify = |policy| {
            mesh.triangle_orientation_against(0, &query, policy)
                .unwrap()
        };
        assert_eq!(
            classify(PredicatePolicy::STRICT),
            TriangleOrientation::Unknown
        );
        assert_eq!(
            classify(PredicatePolicy::APPROXIMATE_512),
            TriangleOrientation::Coplanar(Certainty::Approximate)
        );
        assert_eq!(
            classify(PredicatePolicy::STRICT),
            TriangleOrientation::Unknown
        );
    }

    #[test]
    /// Reverse one triangle after warming its plane and retain the original orientation in a clone.
    fn mutable_vertex_access_invalidates_orientation_reuse() {
        let color = Color3::new(0.0, 1.0, 0.0).unwrap();
        let mut mesh = ExactMesh::new(
            Primitive::Triangles,
            vec![
                ExactVertex::new(p(0, 0, 0), color),
                ExactVertex::new(p(1, 0, 0), color),
                ExactVertex::new(p(0, 1, 0), color),
            ],
        );
        let query = p(0, 0, 1);

        let before = mesh
            .triangle_orientation_against(0, &query, PredicatePolicy::STRICT)
            .unwrap();
        assert_eq!(
            mesh.triangle_orientation_against(0, &query, PredicatePolicy::STRICT)
                .unwrap(),
            before
        );
        let unchanged_clone = mesh.clone();
        mesh.vertices_mut()[2].position = p(0, -1, 0);
        let after = mesh
            .triangle_orientation_against(0, &query, PredicatePolicy::STRICT)
            .unwrap();

        assert_ne!(after, before);
        assert_eq!(
            unchanged_clone
                .triangle_orientation_against(0, &query, PredicatePolicy::STRICT)
                .unwrap(),
            before
        );
    }

    #[test]
    /// Alternate triangle indices zero and four and require the shared slot to return to zero.
    fn colliding_orientation_cache_entries_are_replaceable() {
        let color = Color3::GREEN;
        let mut vertices = Vec::new();
        for offset in 0..5 {
            vertices.extend([
                ExactVertex::new(p(offset * 2, 0, 0), color),
                ExactVertex::new(p(offset * 2 + 1, 0, 0), color),
                ExactVertex::new(p(offset * 2, 1, 0), color),
            ]);
        }
        let mesh = ExactMesh::new(Primitive::Triangles, vertices);
        let query = p(0, 0, 1);

        for triangle_index in [0, 0, 4, 4, 0, 0] {
            mesh.triangle_orientation_against(triangle_index, &query, PredicatePolicy::STRICT)
                .unwrap();
        }

        let cached = mesh.triangle_orientation_cache.slots[0]
            .orientation
            .read()
            .unwrap();
        assert_eq!(cached.as_ref().map(|entry| entry.triangle_index), Some(0));
    }
}
