//! Convex polygon representation backed by hyperreal planes.

use hyperlattice::{HomogeneousPoint3, Point3, Rational, Real, intersect_three_planes};
use hyperreal::RationalLinearForm4Query;
use std::sync::{Arc, OnceLock};

use crate::context::{DecisionContext, MeshCertainty, MeshContext, MeshOutcome};
use crate::error::{HypermeshError, HypermeshResult, PolygonInputError, reserved};
use crate::geometry::{
    Classification, Plane, affine_projective_point_decision, axis_ref, cross_arrays,
    retain_exact_axis_plane_coordinate, sub_points,
};
use crate::mesh::MeshRows;
use crate::predicate::{
    Point3PredicateQuery, classify_homogeneous_plane_form_decision, compare_real_decision,
};
use crate::winding::WindingNumberTransitionVector;

/// Operation-local name for a supporting plane used by intersection witnesses.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub(crate) struct ConstructionPlaneIdentity {
    /// Namespace of the plane number, including the reserved pairwise-face namespace.
    pub(crate) mesh: u32,
    /// Plane number within that namespace.
    pub(crate) plane: u32,
}

/// Source or construction supports defining an edge line independently of traversal.
#[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub(crate) enum ConstructionEdgeIdentity {
    /// An authored mesh edge named by its two vertex indices.
    Source {
        /// Mesh owning the endpoint indices.
        mesh: u32,
        /// Source indices in canonical order.
        endpoints: [u32; 2],
    },
    /// The common line of two distinct supports in a cut.
    Split {
        /// Supporting plane identities in canonical order.
        planes: [ConstructionPlaneIdentity; 2],
    },
}

/// Name of an authored or constructed point used to share exact incidence evidence.
#[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub(crate) enum ConstructionVertexIdentity {
    /// Authored vertex in its mesh's coordinate table.
    Source {
        /// Mesh owning the vertex table.
        mesh: u32,
        /// Index of the position in that table.
        vertex: u32,
    },
    /// Intersection of an authored edge line and a cutting plane.
    SourceEdgePlane {
        /// Mesh owning the source edge.
        mesh: u32,
        /// Canonical pair of source vertex indices.
        endpoints: [u32; 2],
        /// Plane used to cut the edge.
        plane: ConstructionPlaneIdentity,
    },
    /// Point named by the three supports used in its construction.
    PlaneTriple {
        /// Sorted plane identities shared across construction orderings.
        planes: [ConstructionPlaneIdentity; 3],
    },
}

impl ConstructionEdgeIdentity {
    /// Add the cutting plane to an edge's existing witness. The caller
    /// establishes a point intersection before using the resulting name.
    pub(crate) fn intersection_identity(
        &self,
        plane: ConstructionPlaneIdentity,
    ) -> ConstructionVertexIdentity {
        match self {
            Self::Source { mesh, endpoints } => ConstructionVertexIdentity::SourceEdgePlane {
                mesh: *mesh,
                endpoints: *endpoints,
                plane,
            },
            Self::Split { planes: existing } => {
                let mut planes = [existing[0], existing[1], plane];
                planes.sort_unstable();
                ConstructionVertexIdentity::PlaneTriple { planes }
            }
        }
    }
}

/// Convert an operation-local index to its stored width or report the named overflow.
fn compact_construction_index(value: usize, operation: &'static str) -> HypermeshResult<u32> {
    u32::try_from(value).map_err(|_| crate::error::HypermeshError::CapacityOverflow { operation })
}

/// Axis-aligned box with exact scalar endpoints. As a spatial extent it
/// requires componentwise ordered minima and maxima. Extrema computed by a
/// predicate-bearing operation carry that operation’s certainty.
#[derive(Clone, Debug, PartialEq)]
pub struct ApproxBounds {
    /// Minimum coordinate by axis.
    pub min: Point3,
    /// Maximum coordinate by axis.
    pub max: Point3,
}

/// Borrowed exact extrema whose coordinates may share another geometry owner.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct ApproxBoundsRef<'a> {
    /// Lower endpoint of each coordinate interval in x, y, z order.
    pub(crate) min: [&'a Real; 3],
    /// Upper endpoint of each coordinate interval in x, y, z order.
    pub(crate) max: [&'a Real; 3],
}

impl ApproxBoundsRef<'_> {
    /// Clone the six selected scalar endpoints into two points without recomputing
    /// extrema.
    pub(crate) fn to_owned(self) -> ApproxBounds {
        ApproxBounds::new(
            Point3::new(
                self.min[0].clone(),
                self.min[1].clone(),
                self.min[2].clone(),
            ),
            Point3::new(
                self.max[0].clone(),
                self.max[1].clone(),
                self.max[2].clone(),
            ),
        )
    }
}

/// Sparse query index reserved for a source position unused by all input triangles.
const NO_RETAINED_SOURCE_PREDICATE_QUERY: u32 = u32::MAX;

/// Generate zero-based sparse IDs with an exclusive upper bound. A count of
/// u32::MAX uses every ID below the absence sentinel. With u32 source IDs,
/// one more referenced position can occur only in a fully referenced prefix,
/// which uses dense storage and does not need this range.
fn sparse_predicate_query_ids(count: usize) -> HypermeshResult<std::ops::Range<u32>> {
    Ok(0..compact_construction_index(count, "retained source point predicate query index")?)
}

#[derive(Debug)]
/// Lookup from immutable mesh position IDs to prepared rational plane-filter queries.
enum RetainedSourcePredicateQueries {
    /// Referenced positions form a prefix. Each source ID directly indexes its query.
    Dense(
        /// Prepared queries in source order, ending at the last referenced position.
        Box<[RationalLinearForm4Query]>,
    ),
    /// Unused source positions retain no query. The compact index preserves
    /// direct source-ID lookup without storing a 32-byte query for each one.
    Indexed {
        /// Map through the last referenced source position, with a sentinel for interior gaps.
        indices: Box<[u32]>,
        /// Prepared queries in increasing order of the referenced source position IDs.
        queries: Box<[RationalLinearForm4Query]>,
    },
}

#[derive(Debug)]
/// One exact position owner shared by every retained face of a source mesh.
///
/// The sized wrapper keeps the `Arc` stored in each indexed face thin while
/// the inner slice remains the canonical native or copied borrowed owner.
pub(crate) struct RetainedSourcePositions {
    /// Canonical position rows also used when a predicate needs the full exact
    /// expression.
    positions: Arc<MeshRows<Point3>>,
    /// Optional fast filter for all referenced rows. A missing schedule uses ordinary
    /// predicates.
    predicate_queries: Option<RetainedSourcePredicateQueries>,
}

impl RetainedSourcePositions {
    #[cfg(test)]
    /// Share positions without preparing a rational query schedule in this test fixture.
    pub(crate) fn shared(positions: Arc<MeshRows<Point3>>) -> Arc<Self> {
        Arc::new(Self {
            positions,
            predicate_queries: None,
        })
    }

    /// Prepare one certified query per referenced position. Trailing unused rows
    /// keep their source IDs and coordinates without consuming index storage.
    /// A refused query or indirection table retains the native reservation error.
    ///
    /// This schedule is representation-driven: if any referenced point cannot
    /// supply Hyperreal's certified rational filter query, it retains no
    /// partial schedule and every predicate uses the ordinary exact cascade.
    pub(crate) fn shared_with_predicate_queries(
        positions: Arc<MeshRows<Point3>>,
        referenced: &[bool],
    ) -> HypermeshResult<Arc<Self>> {
        if positions.len() != referenced.len() {
            return Err(HypermeshError::SurfaceArrangementFailed {
                reason: "source position and usage schedules differ",
            });
        }
        let span = referenced
            .iter()
            .rposition(|&used| used)
            .map_or(0, |last| last + 1);
        let referenced = &referenced[..span];
        let referenced_count = referenced.iter().filter(|&&used| used).count();
        let mut queries = reserved(referenced_count, "retained source point predicate queries")?;
        for (point, &used) in positions.iter().zip(referenced) {
            if !used {
                continue;
            }
            let Some(query) = Point3PredicateQuery::new(point).rational_filter_query() else {
                return Ok(Arc::new(Self {
                    positions,
                    predicate_queries: None,
                }));
            };
            queries.push(query);
        }
        debug_assert_eq!(queries.len(), referenced_count);
        let predicate_queries = if queries.is_empty() {
            None
        } else if queries.len() == span {
            Some(RetainedSourcePredicateQueries::Dense(
                queries.into_boxed_slice(),
            ))
        } else {
            let ids = sparse_predicate_query_ids(queries.len())?;
            let mut indices = reserved(span, "retained source point predicate query indices")?;
            indices.resize(span, NO_RETAINED_SOURCE_PREDICATE_QUERY);
            let used_positions = referenced.iter().enumerate().filter(|(_, used)| **used);
            for ((position, _), query) in used_positions.zip(ids) {
                indices[position] = query;
            }
            Some(RetainedSourcePredicateQueries::Indexed {
                indices: indices.into_boxed_slice(),
                queries: queries.into_boxed_slice(),
            })
        };
        Ok(Arc::new(Self {
            positions,
            predicate_queries,
        }))
    }

    /// Borrow the exact position for a source ID, returning None beyond the shared
    /// arena.
    pub(crate) fn get(&self, index: usize) -> Option<&Point3> {
        self.positions.get(index)
    }

    /// Count all stored source positions, including rows unused by faces.
    pub(crate) fn len(&self) -> usize {
        self.positions.len()
    }

    /// Look up the prepared filter for this source ID, if both the schedule and row
    /// exist.
    fn predicate_query(&self, index: usize) -> Option<&RationalLinearForm4Query> {
        match self.predicate_queries.as_ref()? {
            RetainedSourcePredicateQueries::Dense(queries) => queries.get(index),
            RetainedSourcePredicateQueries::Indexed { indices, queries } => {
                let query = *indices.get(index)?;
                (query != NO_RETAINED_SOURCE_PREDICATE_QUERY)
                    .then(|| queries.get(query as usize))
                    .flatten()
            }
        }
    }

    #[cfg(test)]
    /// Expose the shared position owner so tests can check allocation identity.
    pub(crate) fn owner(&self) -> &Arc<MeshRows<Point3>> {
        &self.positions
    }
}

/// Lossless primitive encodings of one source triangle's support and edges.
///
/// These are exact representations, not predicate results: admission requires
/// every coefficient to survive a lossless binary round trip.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CompactSourcePolygon<T> {
    /// Support coefficients followed by three cyclic edge-plane coefficient rows, each
    /// in (a,b,c,d) order.
    pub(crate) planes: [[T; 4]; 4],
}

impl CompactSourcePolygon<f64> {
    /// Encode all sixteen coefficients only if each admits an exact finite dyadic
    /// binary64 value.
    pub(crate) fn from_planes(planes: [&Plane; 4]) -> Option<Self> {
        let [support, first, second, third] = planes.map(exact_dyadic_plane_coefficients);
        Some(Self {
            planes: [support?, first?, second?, third?],
        })
    }
}

impl CompactSourcePolygon<f32> {
    /// Narrow the entire triangle row only when promotion recovers every original
    /// coefficient.
    fn from_binary64(wide: CompactSourcePolygon<f64>) -> Option<Self> {
        let [support, first, second, third] = wide.planes.map(|plane| {
            let [a, b, c, d] = plane.map(exact_binary32);
            Some([a?, b?, c?, d?])
        });
        Some(Self {
            planes: [support?, first?, second?, third?],
        })
    }
}

#[derive(Debug)]
/// Uniform lossless coefficient width selected for an entire source mesh.
pub(crate) enum CompactSourcePolygons {
    /// Every row fits the narrower binary format exactly.
    Binary32(
        /// Narrow dyadic plane rows in source face order.
        Box<[CompactSourcePolygon<f32>]>,
    ),
    /// At least one coefficient required retaining the wider input rows.
    Binary64(
        /// Wide dyadic plane rows in source face order.
        Box<[CompactSourcePolygon<f64>]>,
    ),
}

impl CompactSourcePolygons {
    /// Attempt lossless narrowing of every input row together. One mismatch preserves
    /// the original binary64 table.
    pub(crate) fn from_binary64_rows(rows: Vec<CompactSourcePolygon<f64>>) -> Self {
        let binary32 = rows
            .iter()
            .copied()
            .map(CompactSourcePolygon::<f32>::from_binary64)
            .collect::<Option<Vec<_>>>();
        match binary32 {
            Some(rows) => Self::Binary32(rows.into_boxed_slice()),
            None => Self::Binary64(rows.into_boxed_slice()),
        }
    }

    /// Count source triangle rows independently of their coefficient width.
    pub(crate) fn len(&self) -> usize {
        match self {
            Self::Binary32(polygons) => polygons.len(),
            Self::Binary64(polygons) => polygons.len(),
        }
    }

    /// Reconstruct the indexed plane as exact dyadic scalars. Requires a valid face and
    /// a slot in 0..4.
    fn plane(&self, face: usize, plane: usize) -> Plane {
        let coefficients = match self {
            Self::Binary32(polygons) => polygons[face].planes[plane].map(f64::from),
            Self::Binary64(polygons) => polygons[face].planes[plane],
        };
        plane_from_exact_dyadic_coefficients(coefficients)
    }
}

/// For a finite admitted coefficient, require equality after a binary32 round trip.
fn exact_binary32(value: f64) -> Option<f32> {
    let narrowed = value as f32;
    (f64::from(narrowed) == value).then_some(narrowed)
}

/// Read the oriented normal and offset only when all four values fit exact dyadic
/// binary64 storage.
pub(crate) fn exact_dyadic_plane_coefficients(plane: &Plane) -> Option<[f64; 4]> {
    let [a, b, c, d] = [
        &plane.normal.x,
        &plane.normal.y,
        &plane.normal.z,
        &plane.offset,
    ]
    .map(Real::to_f64_exact_dyadic);
    Some([a?, b?, c?, d?])
}

/// Promote four previously admitted finite binary coefficients into an exact plane.
fn plane_from_exact_dyadic_coefficients([a, b, c, d]: [f64; 4]) -> Plane {
    Plane::from_coefficients(
        Real::try_from(a).expect("retained exact-dyadic coefficient is finite"),
        Real::try_from(b).expect("retained exact-dyadic coefficient is finite"),
        Real::try_from(c).expect("retained exact-dyadic coefficient is finite"),
        Real::try_from(d).expect("retained exact-dyadic coefficient is finite"),
    )
}

#[derive(Debug)]
/// Per-face lazy storage shared by all consumers of the same retained source triangle.
struct SourceTrianglePlaneCache {
    /// Oriented support, initialized from a supplied plane or the original triangle
    /// positions.
    support: OnceLock<Box<Plane>>,
    /// The three cyclic edge planes, initialized together on first demand.
    edges: OnceLock<Box<[Plane; 3]>>,
}

#[derive(Debug)]
/// Eager exact planes reconstructed from a lossless primitive source row.
struct SourceTrianglePlanes {
    /// The plane through the face, oriented with its winding.
    support: Plane,
    /// The bounding plane at each edge in source vertex order.
    edges: [Plane; 3],
}

#[derive(Debug)]
/// Schedule for obtaining exact planes by source face index.
enum SourcePlaneStorage {
    /// Lossless primitive rows are cheap to reconstruct and serve dense exact
    /// consumers without an atomic lazy-cache probe on every plane access.
    Eager(
        /// One initialized support and edge cycle per source face.
        Box<[SourceTrianglePlanes]>,
    ),
    /// General `Real` planes retain source expressions and are materialized
    /// only for faces reached by the conservative candidate schedule.
    Lazy(
        /// Independent initialization slots for each source face.
        Box<[SourceTrianglePlaneCache]>,
    ),
}

/// One operation-local plane owner shared by every face of a source mesh.
///
/// Source positions remain the canonical geometry. General `Real` support and
/// edge planes are constructed only when a consuming arrangement path demands
/// them. Native lossless primitive rows eagerly reconstruct the same exact
/// planes without repeating source arithmetic or adding lazy-cache probes to
/// their dense fast path.
#[derive(Debug)]
pub(crate) struct RetainedSourcePlanes {
    /// Plane rows or lazy slots indexed by the immutable source face ID.
    storage: SourcePlaneStorage,
    /// Select positive coefficient normalization when constructing lazy edge planes.
    normalize_wide_dyadic: bool,
    /// Per face and cyclic edge, the face across that edge whose retained
    /// support is a distinct plane, or [`NO_CREASE`].
    creases: Option<Box<[[u32; 3]]>>,
}

/// Marks a source edge with no retained crease partner.
pub(crate) const NO_CREASE: u32 = u32::MAX;

impl RetainedSourcePlanes {
    /// `supports`, when present, gives each triangle's exact support plane,
    /// oriented with its winding, retained from the arrangement that made
    /// the mesh. It replaces the plane through the triangle's vertices, which
    /// is the same plane but is rebuilt from derived coordinates. Lossless
    /// primitive rows take precedence: their planes are exact and cheap.
    ///
    /// `creases`, when present with `supports`, names for each triangle edge
    /// `[v_i, v_(i+1)]` a triangle that also contains both endpoints and whose
    /// support was decided to be a distinct plane, or [`NO_CREASE`]. The two
    /// supports then meet exactly in the edge's line.
    pub(crate) fn new(
        face_count: usize,
        compact: Option<Arc<CompactSourcePolygons>>,
        supports: Option<&dyn Fn(usize) -> Plane>,
        creases: Option<Box<[[u32; 3]]>>,
        normalize_wide_dyadic: bool,
    ) -> HypermeshResult<Arc<Self>> {
        if compact
            .as_deref()
            .is_some_and(|compact| compact.len() != face_count)
        {
            return Err(crate::error::HypermeshError::SurfaceArrangementFailed {
                reason: "retained source-plane and triangle counts differ",
            });
        }
        if let Some(creases) = &creases
            && (supports.is_none()
                || creases.len() != face_count
                || creases.iter().enumerate().any(|(face, partners)| {
                    partners.iter().any(|&partner| {
                        partner != NO_CREASE
                            && (partner as usize >= face_count || partner as usize == face)
                    })
                }))
        {
            return Err(crate::error::HypermeshError::SurfaceArrangementFailed {
                reason: "retained crease rows do not match the source triangles",
            });
        }
        let storage = compact.map_or_else(
            || {
                SourcePlaneStorage::Lazy(
                    (0..face_count)
                        .map(|face| SourceTrianglePlaneCache {
                            support: supports.map_or_else(OnceLock::new, |support| {
                                OnceLock::from(Box::new(support(face)))
                            }),
                            edges: OnceLock::new(),
                        })
                        .collect(),
                )
            },
            |compact| {
                SourcePlaneStorage::Eager(
                    (0..face_count)
                        .map(|face| SourceTrianglePlanes {
                            support: compact.plane(face, 0),
                            edges: [
                                compact.plane(face, 1),
                                compact.plane(face, 2),
                                compact.plane(face, 3),
                            ],
                        })
                        .collect(),
                )
            },
        );
        Ok(Arc::new(Self {
            storage,
            normalize_wide_dyadic,
            creases,
        }))
    }

    /// The retained supports of `face` and of its crease partner across
    /// `edge`, ordered by face index so that both triangles of one crease
    /// name the same two planes. Both planes contain the edge, and they are
    /// distinct by a retained certified fact.
    fn crease_supports(&self, face: usize, edge: usize) -> Option<[&Plane; 2]> {
        let partner = *self.creases.as_deref()?.get(face)?.get(edge)?;
        if partner == NO_CREASE {
            return None;
        }
        let partner = partner as usize;
        let [low, high] = if face < partner {
            [face, partner]
        } else {
            [partner, face]
        };
        Some([self.retained_support(low)?, self.retained_support(high)?])
    }

    /// A support plane already held for `face`, without constructing one.
    fn retained_support(&self, face: usize) -> Option<&Plane> {
        match &self.storage {
            SourcePlaneStorage::Eager(planes) => Some(&planes.get(face)?.support),
            SourcePlaneStorage::Lazy(cache) => cache.get(face)?.support.get().map(Box::as_ref),
        }
    }

    /// Count the source faces with allocated plane rows or lazy slots.
    fn len(&self) -> usize {
        match &self.storage {
            SourcePlaneStorage::Eager(planes) => planes.len(),
            SourcePlaneStorage::Lazy(cache) => cache.len(),
        }
    }

    /// Identify eagerly reconstructed planes originating from exactly encoded primitive
    /// rows.
    fn has_lossless_primitive_storage(&self) -> bool {
        matches!(&self.storage, SourcePlaneStorage::Eager(_))
    }

    #[inline]
    /// Return the support of a valid source face. Read the supplied vertices only on a
    /// lazy miss.
    fn support<'point>(&self, face: usize, points: impl FnOnce() -> [&'point Point3; 3]) -> &Plane {
        match &self.storage {
            SourcePlaneStorage::Eager(planes) => &planes[face].support,
            SourcePlaneStorage::Lazy(cache) => {
                let support = &cache[face].support;
                if let Some(support) = support.get() {
                    return support;
                }
                let [first, second, third] = points();
                support
                    .get_or_init(|| Box::new(Plane::from_points(first, second, third)))
                    .as_ref()
            }
        }
    }

    #[inline]
    /// Return three cyclic edge planes. A lazy miss obtains the vertices and reuses the
    /// face support.
    fn edges<'point>(&self, face: usize, points: impl FnOnce() -> [&'point Point3; 3]) -> &[Plane] {
        match &self.storage {
            SourcePlaneStorage::Eager(planes) => &planes[face].edges,
            SourcePlaneStorage::Lazy(cache) => {
                let edges = &cache[face].edges;
                if let Some(edges) = edges.get() {
                    return edges.as_slice();
                }
                let points @ [first, second, third] = points();
                edges
                    .get_or_init(|| {
                        Box::new(source_triangle_edge_planes(
                            [first, second, third],
                            self.support(face, || points),
                            self.normalize_wide_dyadic,
                        ))
                    })
                    .as_slice()
            }
        }
    }

    #[cfg(test)]
    /// Count initialized support and edge rows independently and identify eager storage
    /// for tests.
    fn materialization_counts(&self) -> (bool, usize, usize) {
        match &self.storage {
            SourcePlaneStorage::Eager(planes) => (true, planes.len(), planes.len()),
            SourcePlaneStorage::Lazy(cache) => (
                false,
                cache
                    .iter()
                    .filter(|face| face.support.get().is_some())
                    .count(),
                cache
                    .iter()
                    .filter(|face| face.edges.get().is_some())
                    .count(),
            ),
        }
    }

    #[cfg(debug_assertions)]
    /// Check whether a valid face already has both support and edge rows without
    /// initializing them.
    fn face_is_materialized(&self, face: usize) -> bool {
        match &self.storage {
            SourcePlaneStorage::Eager(planes) => face < planes.len(),
            SourcePlaneStorage::Lazy(cache) => cache
                .get(face)
                .is_some_and(|face| face.support.get().is_some() && face.edges.get().is_some()),
        }
    }
}

/// A triangle or quad with immutable coordinates and policy-bound extremum indices.
#[derive(Clone, Debug)]
pub(crate) enum RetainedVertexCycle {
    /// Standalone triangle or quad in traversal order.
    Owned {
        /// Immutable authored coordinates.
        vertices: Arc<[Point3]>,
        /// Local indices selecting the six axis extrema.
        extrema: VertexExtrema,
    },
    /// One indexed triangle in a shared source-mesh position owner.
    SourceTriangle {
        /// Shared immutable source coordinates.
        positions: Arc<RetainedSourcePositions>,
        /// Triangle indices into the shared positions.
        vertices: [u32; 3],
        /// Local indices into the three triangle vertices.
        extrema: VertexExtrema,
    },
}

/// Six two-bit vertex indices and the qualification of their ordering proofs.
#[derive(Clone, Copy, Debug)]
pub(crate) struct VertexExtrema(
    /// Low twelve bits select vertices, with the terminal receipt in bit twelve.
    u16,
);

impl VertexExtrema {
    /// Bit above the six vertex indices recording use of the approximate terminal.
    const QUALIFIED: u16 = 1 << 12;

    /// Pack minima in xyz order followed by maxima in xyz order.
    fn new(vertices: [usize; 6], certainty: MeshCertainty) -> Self {
        let mut packed = if certainty == MeshCertainty::Certified {
            0
        } else {
            Self::QUALIFIED
        };
        for (slot, vertex) in vertices.into_iter().enumerate() {
            debug_assert!(vertex < 4);
            packed |= (vertex as u16) << (slot * 2);
        }
        Self(packed)
    }

    /// Construct indices on a triangle or quad and isolate the certainty of this selection.
    fn for_points(decisions: &DecisionContext, points: &[&Point3]) -> HypermeshResult<Self> {
        let indices = decisions.with_local_receipt(|| bounds_indices(decisions, points))?;
        Ok(Self::new(indices.value, indices.certainty))
    }

    /// Read the local vertex index for an axis minimum or maximum.
    fn get(self, slot: usize) -> usize {
        usize::from((self.0 >> (slot * 2)) & 3)
    }

    /// Recover the weakest ordering decision consumed by extrema selection.
    fn certainty(self) -> MeshCertainty {
        if self.0 & Self::QUALIFIED == 0 {
            MeshCertainty::Certified
        } else {
            MeshCertainty::Approximate512Consumed
        }
    }

    /// Reverse all six vertex indices while preserving the ordering receipt.
    fn reversed(self, len: usize) -> Self {
        Self::new(
            std::array::from_fn(|slot| len - 1 - self.get(slot)),
            self.certainty(),
        )
    }
}

impl RetainedVertexCycle {
    /// Build a small immutable cycle and the initial caller-visible box from one selection.
    fn owned<const N: usize>(
        decisions: &DecisionContext,
        points: [&Point3; N],
    ) -> HypermeshResult<(Self, Box<ApproxBounds>)> {
        let extrema = VertexExtrema::for_points(decisions, &points)?;
        let cycle = Self::Owned {
            vertices: Arc::new(points.map(Clone::clone)),
            extrema,
        };
        let bounds = Box::new(cycle.bounds().to_owned());
        Ok((cycle, bounds))
    }

    /// Number of vertices in traversal order.
    pub(crate) fn len(&self) -> usize {
        match self {
            Self::Owned { vertices, .. } => vertices.len(),
            Self::SourceTriangle { .. } => 3,
        }
    }

    /// Resolve a local vertex index against the immutable coordinate owner.
    pub(crate) fn get(&self, index: usize) -> Option<&Point3> {
        match self {
            Self::Owned { vertices, .. } => vertices.get(index),
            Self::SourceTriangle {
                positions,
                vertices,
                ..
            } => positions.get(*vertices.get(index)? as usize),
        }
    }

    /// Iterate the validated cycle in either traversal direction.
    pub(crate) fn iter(&self) -> impl DoubleEndedIterator<Item = &Point3> + ExactSizeIterator {
        (0..self.len()).map(|index| {
            self.get(index)
                .expect("retained vertex indices are validated at input preparation")
        })
    }

    /// Reverse traversal and transport extremum indices to that order.
    fn reversed(&self) -> Self {
        let extrema = self.extrema().reversed(self.len());
        match self {
            Self::Owned { vertices, .. } => Self::Owned {
                vertices: Arc::from(vertices.iter().rev().cloned().collect::<Vec<_>>()),
                extrema,
            },
            Self::SourceTriangle {
                positions,
                vertices: [first, second, third],
                ..
            } => Self::SourceTriangle {
                positions: Arc::clone(positions),
                vertices: [*third, *second, *first],
                extrema,
            },
        }
    }

    /// Read the same compact selector from either coordinate owner.
    fn extrema(&self) -> VertexExtrema {
        match self {
            Self::Owned { extrema, .. } | Self::SourceTriangle { extrema, .. } => *extrema,
        }
    }

    /// Borrow six selected coordinates without a separate box allocation.
    fn bounds(&self) -> ApproxBoundsRef<'_> {
        ApproxBoundsRef {
            min: std::array::from_fn(|axis| self.bound(axis, false)),
            max: std::array::from_fn(|axis| self.bound(axis, true)),
        }
    }

    /// Resolve the selected minimum or maximum on one Cartesian axis.
    fn bound(&self, axis: usize, maximum: bool) -> &Real {
        let index = self.extrema().get(axis + usize::from(maximum) * 3);
        axis_ref(
            self.get(index).expect("validated local extremum index"),
            axis,
        )
    }
}

#[derive(Clone, Debug, PartialEq)]
/// Vertex and edge identities retained together in boundary traversal order.
pub(crate) enum RetainedIdentityCycles {
    /// Generate the three vertex and undirected edge identities from compact source
    /// indices.
    SourceTriangle {
        /// Operand ID in the construction that assigned these source indices.
        mesh: u32,
        /// Position IDs in triangle traversal order.
        vertices: [u32; 3],
    },
    /// Explicit identity rows for a boundary whose vertices or edges have individual
    /// construction records.
    Owned {
        /// Identity of each vertex in boundary order.
        vertices: Arc<[ConstructionVertexIdentity]>,
        /// Identity of the outgoing edge at each vertex.
        edges: Arc<[ConstructionEdgeIdentity]>,
    },
}

#[derive(Clone, Copy, Debug)]
/// Borrow the vertex identities of a compact source triangle or an explicit boundary
/// cycle.
pub(crate) struct KnownVertexIdentityCycle<'a>(
    /// Shared vertex and edge identity owner.
    &'a RetainedIdentityCycles,
);

impl<'a> KnownVertexIdentityCycle<'a> {
    /// Count the three source vertices or the stored explicit identity rows.
    pub(crate) fn len(self) -> usize {
        match self.0 {
            RetainedIdentityCycles::SourceTriangle { .. } => 3,
            RetainedIdentityCycles::Owned { vertices, .. } => vertices.len(),
        }
    }

    /// Construct or clone the identity at this boundary index. An out-of-cycle lookup
    /// returns None.
    pub(crate) fn get(self, index: usize) -> Option<ConstructionVertexIdentity> {
        match self.0 {
            RetainedIdentityCycles::SourceTriangle { mesh, vertices } => {
                Some(ConstructionVertexIdentity::Source {
                    mesh: *mesh,
                    vertex: *vertices.get(index)?,
                })
            }
            RetainedIdentityCycles::Owned { vertices, .. } => vertices.get(index).cloned(),
        }
    }

    /// Traverse the vertex identities once from the current first row without allocating
    /// an expanded table.
    pub(crate) fn iter(self) -> KnownVertexIdentityIter<'a> {
        KnownVertexIdentityIter {
            cycle: self,
            indices: 0..self.len(),
        }
    }
}

/// Double-ended traversal that materializes one vertex identity per consumed row.
pub(crate) struct KnownVertexIdentityIter<'a> {
    /// Borrowed identity representation used to resolve each index.
    cycle: KnownVertexIdentityCycle<'a>,
    /// Half-open range of unconsumed vertex indices.
    indices: std::ops::Range<usize>,
}

impl Iterator for KnownVertexIdentityIter<'_> {
    /// Owned identity of the selected boundary vertex.
    type Item = ConstructionVertexIdentity;

    /// Consume the next vertex from the front of the remaining range.
    fn next(&mut self) -> Option<Self::Item> {
        self.cycle.get(self.indices.next()?)
    }

    /// Both bounds equal the remaining number of vertex identities.
    fn size_hint(&self) -> (usize, Option<usize>) {
        self.indices.size_hint()
    }
}

impl DoubleEndedIterator for KnownVertexIdentityIter<'_> {
    /// Consume the last remaining vertex in reverse traversal.
    fn next_back(&mut self) -> Option<Self::Item> {
        self.cycle.get(self.indices.next_back()?)
    }
}

impl ExactSizeIterator for KnownVertexIdentityIter<'_> {}

impl<'a> IntoIterator for KnownVertexIdentityCycle<'a> {
    /// Owned source or constructed vertex identity yielded by this cycle.
    type Item = ConstructionVertexIdentity;
    /// Iterator borrowing the source identity storage.
    type IntoIter = KnownVertexIdentityIter<'a>;

    /// Start a traversal over the whole cycle in stored vertex order.
    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

#[derive(Clone, Copy, Debug)]
/// Borrow the outgoing edge identities associated with a retained boundary.
pub(crate) struct KnownEdgeIdentityCycle<'a>(
    /// Shared vertex and edge identity owner.
    &'a RetainedIdentityCycles,
);

impl<'a> KnownEdgeIdentityCycle<'a> {
    /// Count the three source edges or the explicit outgoing edge records.
    pub(crate) fn len(self) -> usize {
        match self.0 {
            RetainedIdentityCycles::SourceTriangle { .. } => 3,
            RetainedIdentityCycles::Owned { edges, .. } => edges.len(),
        }
    }

    /// Resolve a compact triangle edge from its sorted endpoint IDs, or clone the
    /// explicit edge at this index.
    pub(crate) fn get(self, index: usize) -> Option<ConstructionEdgeIdentity> {
        match self.0 {
            RetainedIdentityCycles::SourceTriangle { mesh, vertices } => {
                let mut endpoints = [
                    *vertices.get(index)?,
                    vertices[(index + 1) % vertices.len()],
                ];
                endpoints.sort_unstable();
                Some(ConstructionEdgeIdentity::Source {
                    mesh: *mesh,
                    endpoints,
                })
            }
            RetainedIdentityCycles::Owned { edges, .. } => edges.get(index).cloned(),
        }
    }

    /// Traverse outgoing edge identities in boundary order without expanding a source
    /// triangle descriptor.
    pub(crate) fn iter(self) -> KnownEdgeIdentityIter<'a> {
        KnownEdgeIdentityIter {
            cycle: self,
            indices: 0..self.len(),
        }
    }
}

/// Double-ended traversal of the remaining outgoing edge identities.
pub(crate) struct KnownEdgeIdentityIter<'a> {
    /// Borrowed source or explicit boundary used to resolve edge IDs.
    cycle: KnownEdgeIdentityCycle<'a>,
    /// Half-open range of unconsumed outgoing edge indices.
    indices: std::ops::Range<usize>,
}

impl Iterator for KnownEdgeIdentityIter<'_> {
    /// Owned identity of the selected boundary edge.
    type Item = ConstructionEdgeIdentity;

    /// Consume the outgoing edge at the front of the remaining range.
    fn next(&mut self) -> Option<Self::Item> {
        self.cycle.get(self.indices.next()?)
    }

    /// Both bounds equal the remaining number of outgoing edges.
    fn size_hint(&self) -> (usize, Option<usize>) {
        self.indices.size_hint()
    }
}

impl DoubleEndedIterator for KnownEdgeIdentityIter<'_> {
    /// Consume the edge at the back of the remaining range.
    fn next_back(&mut self) -> Option<Self::Item> {
        self.cycle.get(self.indices.next_back()?)
    }
}

impl ExactSizeIterator for KnownEdgeIdentityIter<'_> {}

impl<'a> IntoIterator for KnownEdgeIdentityCycle<'a> {
    /// Owned source or constructed edge identity yielded by the cycle.
    type Item = ConstructionEdgeIdentity;
    /// Iterator borrowing the edge identity representation.
    type IntoIter = KnownEdgeIdentityIter<'a>;

    /// Begin with the outgoing edge at index zero and traverse the full cycle.
    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

impl PartialEq for KnownEdgeIdentityCycle<'_> {
    /// Compare lengths and corresponding identities in stored order, including the
    /// choice of first edge.
    fn eq(&self, other: &Self) -> bool {
        self.len() == other.len() && self.iter().eq(other.iter())
    }
}

impl RetainedIdentityCycles {
    /// Borrow the vertex projection of the paired boundary identity records.
    fn vertices(&self) -> KnownVertexIdentityCycle<'_> {
        KnownVertexIdentityCycle(self)
    }

    /// Borrow the edge projection of the paired boundary identity records.
    fn edges(&self) -> KnownEdgeIdentityCycle<'_> {
        KnownEdgeIdentityCycle(self)
    }
}

impl ApproxBounds {
    /// Store the supplied coordinate endpoints without checking their order.
    pub const fn new(min: Point3, max: Point3) -> Self {
        Self { min, max }
    }

    /// Borrow each endpoint from its owning point without materializing coordinates.
    pub(crate) fn borrowed(&self) -> ApproxBoundsRef<'_> {
        ApproxBoundsRef {
            min: [&self.min.x, &self.min.y, &self.min.z],
            max: [&self.max.x, &self.max.y, &self.max.z],
        }
    }

    /// Select minima and maxima under the supplied policy. Empty input returns
    /// [`HypermeshError::EmptyInput`]. A required undecided comparison returns
    /// a predicate error. The successful receipt covers all three axes.
    pub fn for_points(
        context: &MeshContext,
        points: &[&Point3],
    ) -> HypermeshResult<MeshOutcome<Self>> {
        let decisions = DecisionContext::new(context);
        let bounds = Self::for_points_decision(&decisions, points)?;
        Ok(decisions.finish(bounds))
    }

    /// Select and copy the six coordinates in an enclosing decision context.
    pub(crate) fn for_points_decision(
        decisions: &DecisionContext,
        points: &[&Point3],
    ) -> HypermeshResult<Self> {
        let indices = bounds_indices(decisions, points)?;
        Ok(ApproxBoundsRef {
            min: std::array::from_fn(|axis| axis_ref(points[indices[axis]], axis)),
            max: std::array::from_fn(|axis| axis_ref(points[indices[axis + 3]], axis)),
        }
        .to_owned())
    }
}

/// Self-contained oriented half-spaces of an authored or clipped polygon.
#[derive(Clone, Debug)]
struct OwnedPolygonPlanes {
    /// Common supporting plane with orientation consistent with boundary traversal.
    support: Plane,
    /// Cyclic edge supports whose nonpositive half-spaces contain the polygon.
    edges: Vec<Plane>,
}

/// A quad can select one additional boundary vertex on a straight side.
/// A half-space cut can retain this vertex, but cannot create another one.
#[derive(Clone, Debug)]
struct SubdividedBoundary {
    /// Oriented support and cyclic edge planes of the current piece.
    planes: OwnedPolygonPlanes,
    /// Edge starting at the selected vertex in this cycle.
    outgoing: usize,
    /// Exact affine point originally supplied by the author.
    point: Point3,
}

/// Source-backed or independently owned half-spaces and required corner selection.
#[derive(Clone, Debug)]
enum PolygonPlanes {
    /// All corners are determined by their incident supports.
    Owned(
        /// Shared allocation holding the complete plane cycle.
        Arc<OwnedPolygonPlanes>,
    ),
    /// One corner has an explicit affine selection on the boundary.
    Subdivided(
        /// Shared plane cycle and the source selection it requires.
        Arc<SubdividedBoundary>,
    ),
    /// Lazily materialized planes of a validated input triangle.
    SourceTriangle {
        /// Shared plane tables for the source mesh.
        owner: Arc<RetainedSourcePlanes>,
        /// Row for this source face.
        face: u32,
    },
}

impl PolygonPlanes {
    /// Store a cycle without any independent affine corner selection.
    fn owned(support: Plane, edges: Vec<Plane>) -> Self {
        Self::Owned(Arc::new(OwnedPolygonPlanes { support, edges }))
    }

    /// Retain the selected corner on cycles that need it. A one-past-end
    /// outgoing index produced while walking a clip wraps to the first edge.
    fn with_selection(support: Plane, edges: Vec<Plane>, corner: Option<(usize, &Point3)>) -> Self {
        match corner {
            Some((outgoing, point)) => {
                debug_assert!(!edges.is_empty() && outgoing <= edges.len());
                let outgoing = if outgoing == edges.len() { 0 } else { outgoing };
                Self::Subdivided(Arc::new(SubdividedBoundary {
                    planes: OwnedPolygonPlanes { support, edges },
                    outgoing,
                    point: point.clone(),
                }))
            }
            None => Self::owned(support, edges),
        }
    }
}

/// Plane-bounded convex polygon.
#[derive(Clone, Debug)]
pub struct ConvexPolygon {
    /// Oriented support and edge cycle, with an optional selected corner or a shared
    /// source face.
    planes: PolygonPlanes,
    /// Source mesh index.
    pub mesh_index: isize,
    /// Source polygon index.
    pub polygon_index: isize,
    /// Winding transition vector.
    pub delta_w: WindingNumberTransitionVector,
    /// Optional caller-visible bounds hint. Editing coordinates here does not
    /// change the polygon or its indexed extent. Clearing an owned polygon’s
    /// hint requests fresh bounds during hierarchy construction.
    pub approx_bounds: Option<Box<ApproxBounds>>,
    /// Exact vertices retained when supplied directly by the input owner.
    ///
    /// Arrangement-derived polygons clear this cache when their edge cycle
    /// changes.
    pub(crate) known_vertices: Option<RetainedVertexCycle>,
    /// Construction identities for boundary incidence reuse when available.
    pub(crate) known_identities: Option<RetainedIdentityCycles>,
}

impl PartialEq for ConvexPolygon {
    /// Compare the plane cycle, selected corner, labels, winding and effective bounds in
    /// stored order.
    fn eq(&self, other: &Self) -> bool {
        self.support_plane() == other.support_plane()
            && self.edge_planes() == other.edge_planes()
            && self.selected_corner() == other.selected_corner()
            && self.mesh_index == other.mesh_index
            && self.polygon_index == other.polygon_index
            && self.delta_w == other.delta_w
            && self
                .approx_bounds
                .as_deref()
                .map(ApproxBounds::borrowed)
                .or_else(|| self.retained_bounds())
                == other
                    .approx_bounds
                    .as_deref()
                    .map(ApproxBounds::borrowed)
                    .or_else(|| other.retained_bounds())
    }
}

impl ConvexPolygon {
    /// Returns the exact supporting plane, constructing a retained source
    /// plane on first demand when necessary.
    #[inline]
    pub fn support_plane(&self) -> &Plane {
        match &self.planes {
            PolygonPlanes::Owned(planes) => &planes.support,
            PolygonPlanes::Subdivided(boundary) => &boundary.planes.support,
            PolygonPlanes::SourceTriangle { owner, face } => owner.support(*face as usize, || {
                self.retained_source_triangle_points()
                    .expect("an unmaterialized source plane retains its checked source vertices")
            }),
        }
    }

    /// For a source triangle, the two retained support planes that meet
    /// exactly in the line of its edge `[v_edge, v_(edge+1)]`: its own and
    /// that of a neighbour across the edge decided to lie in a distinct
    /// plane. Other polygons and edges without such a fact return `None`.
    pub(crate) fn crease_supports(&self, edge: usize) -> Option<[&Plane; 2]> {
        match &self.planes {
            PolygonPlanes::SourceTriangle { owner, face } => {
                owner.crease_supports(*face as usize, edge)
            }
            PolygonPlanes::Owned(_) | PolygonPlanes::Subdivided(_) => None,
        }
    }

    /// Identify retained source faces whose plane rows came from exact primitive
    /// coefficients.
    pub(crate) fn support_plane_has_lossless_primitive_storage(&self) -> bool {
        match &self.planes {
            PolygonPlanes::SourceTriangle { owner, .. } => owner.has_lossless_primitive_storage(),
            PolygonPlanes::Owned(_) | PolygonPlanes::Subdivided(_) => false,
        }
    }

    /// Returns the exact interior-facing edge planes, constructing a retained
    /// source edge cycle on first demand when necessary.
    #[inline]
    pub fn edge_planes(&self) -> &[Plane] {
        match &self.planes {
            PolygonPlanes::Owned(planes) => planes.edges.as_slice(),
            PolygonPlanes::Subdivided(boundary) => &boundary.planes.edges,
            PolygonPlanes::SourceTriangle { owner, face } => owner.edges(*face as usize, || {
                self.retained_source_triangle_points().expect(
                    "an unmaterialized source edge cycle retains its checked source vertices",
                )
            }),
        }
    }

    /// Borrow the first three retained vertices for source-plane construction, if
    /// available.
    fn retained_source_triangle_points(&self) -> Option<[&Point3; 3]> {
        let vertices = self.known_vertices.as_ref()?;
        Some([vertices.get(0)?, vertices.get(1)?, vertices.get(2)?])
    }

    #[cfg(test)]
    /// Expose plane initialization counts for shared source faces without forcing
    /// construction.
    pub(crate) fn source_plane_materialization_counts(&self) -> Option<(bool, usize, usize)> {
        match &self.planes {
            PolygonPlanes::SourceTriangle { owner, .. } => Some(owner.materialization_counts()),
            PolygonPlanes::Owned(_) | PolygonPlanes::Subdivided(_) => None,
        }
    }

    /// Outgoing edge and exact authored point of a surviving boundary subdivision.
    pub(crate) fn selected_corner(&self) -> Option<(usize, &Point3)> {
        match &self.planes {
            PolygonPlanes::Subdivided(boundary) => Some((boundary.outgoing, &boundary.point)),
            _ => None,
        }
    }

    /// Construct one split fragment with its original labels and winding
    /// transition. Reserve the copied winding rows before publishing the
    /// fragment. Only the selected corner transported by this clip survives.
    pub(crate) fn clipped_fragment(
        &self,
        edges: Vec<Plane>,
        corner: Option<(usize, &Point3)>,
    ) -> HypermeshResult<Self> {
        let mut delta_w = reserved(self.delta_w.len(), "polygon clip winding transition")?;
        delta_w.extend_from_slice(&self.delta_w);
        Ok(Self {
            planes: PolygonPlanes::with_selection(self.support_plane().clone(), edges, corner),
            mesh_index: self.mesh_index,
            polygon_index: self.polygon_index,
            delta_w,
            approx_bounds: None,
            known_vertices: None,
            known_identities: None,
        })
    }

    /// Replace the old cycle with supports that uniquely select every corner.
    pub(crate) fn replace_edge_planes(&mut self, edges: Vec<Plane>) {
        self.planes = PolygonPlanes::owned(self.support_plane().clone(), edges);
        self.clear_known_vertices();
        self.known_identities = None;
    }

    /// Publish an empty boundary on this support and release old corner evidence.
    pub(crate) fn clear_edge_planes(&mut self) {
        self.replace_edge_planes(Vec::new());
    }

    /// Releases an exact retained vertex cycle after its plane carrier has
    /// been made self-sufficient by `edge_planes` or `replace_edge_planes`.
    pub(crate) fn clear_known_vertices(&mut self) {
        #[cfg(debug_assertions)]
        if let PolygonPlanes::SourceTriangle { owner, face } = &self.planes {
            debug_assert!(owner.face_is_materialized(*face as usize));
        }
        self.known_vertices = None;
        self.approx_bounds = None;
    }

    /// Coordinate owner available for compact traversal. Clearing the optional
    /// box on an owned polygon requests separately materialized bounds.
    fn bounds_cycle(&self) -> Option<&RetainedVertexCycle> {
        let cycle = self.known_vertices.as_ref()?;
        if matches!(cycle, RetainedVertexCycle::Owned { .. }) && self.approx_bounds.is_none() {
            return None;
        }
        Some(cycle)
    }

    /// Borrow extrema from the immutable geometry behind the optional bounds hint.
    pub(crate) fn retained_bounds(&self) -> Option<ApproxBoundsRef<'_>> {
        Some(self.bounds_cycle()?.bounds())
    }

    /// Borrow a selected coordinate for compact node overlap tests.
    pub(crate) fn retained_bound(&self, axis: usize, maximum: bool) -> Option<&Real> {
        Some(self.bounds_cycle()?.bound(axis, maximum))
    }

    /// Weakest predicate used to select the retained extrema, when available.
    pub(crate) fn bounds_certainty(&self) -> Option<MeshCertainty> {
        Some(self.bounds_cycle()?.extrema().certainty())
    }

    /// Constructs an empty polygon carrier.
    pub fn empty() -> Self {
        Self {
            planes: PolygonPlanes::owned(
                Plane::from_coefficients(Real::zero(), Real::zero(), Real::zero(), Real::zero()),
                Vec::new(),
            ),
            mesh_index: -1,
            polygon_index: -1,
            delta_w: Vec::new(),
            approx_bounds: None,
            known_vertices: None,
            known_identities: None,
        }
    }

    /// Returns the number of vertices.
    pub fn vertex_count(&self) -> usize {
        self.known_vertices
            .as_ref()
            .map_or_else(|| self.edge_planes().len(), RetainedVertexCycle::len)
    }

    /// Check direct equality with a retained position without materializing plane
    /// intersections.
    pub(crate) fn has_retained_vertex(&self, point: &Point3) -> bool {
        self.known_vertices
            .as_ref()
            .is_some_and(|vertices| vertices.iter().any(|vertex| vertex == point))
    }

    /// Borrow vertex construction identities when the boundary carries them.
    pub(crate) fn known_vertex_identities(&self) -> Option<KnownVertexIdentityCycle<'_>> {
        self.known_identities
            .as_ref()
            .map(RetainedIdentityCycles::vertices)
    }

    /// Return compact source mesh and position IDs only for a source-triangle
    /// descriptor.
    pub(crate) fn known_source_triangle_identity(&self) -> Option<(u32, [u32; 3])> {
        match self.known_identities.as_ref()? {
            RetainedIdentityCycles::SourceTriangle { mesh, vertices } => Some((*mesh, *vertices)),
            RetainedIdentityCycles::Owned { .. } => None,
        }
    }

    /// Returns the certified rational filter query retained by an authored
    /// source vertex. Owned/constructed cycles keep using local predicate
    /// scheduling because they have no shared dense source-ID domain.
    pub(crate) fn known_vertex_predicate_query(
        &self,
        index: usize,
    ) -> Option<&RationalLinearForm4Query> {
        let RetainedVertexCycle::SourceTriangle {
            positions,
            vertices,
            ..
        } = self.known_vertices.as_ref()?
        else {
            return None;
        };
        let source = *vertices.get(index)? as usize;
        positions.predicate_query(source)
    }

    /// Borrow outgoing edge construction identities when the boundary carries them.
    pub(crate) fn known_edge_identities(&self) -> Option<KnownEdgeIdentityCycle<'_>> {
        self.known_identities
            .as_ref()
            .map(RetainedIdentityCycles::edges)
    }

    /// Returns true when this polygon has at least three vertices and a
    /// non-zero support normal.
    pub fn is_valid(&self, context: &MeshContext) -> HypermeshResult<MeshOutcome<bool>> {
        let decisions = DecisionContext::new(context);
        let valid = self.vertex_count() >= 3 && self.support_plane().decide_is_valid(&decisions)?;
        Ok(decisions.finish(valid))
    }

    /// Intersect the support and edge planes `i` and `i+1` cyclically to
    /// obtain the end of edge `i`. The weight is the signed determinant of
    /// their three normals. A strictly convex corner in consistent traversal
    /// has positive weight. An explicitly selected straight-through corner
    /// and its retained images use the authored affine point at unit weight.
    ///
    /// # Panics
    ///
    /// Panics when `i` is outside the edge cycle, including an empty polygon.
    pub fn vertex(&self, i: usize) -> HomogeneousPoint3 {
        let support = self.support_plane();
        let edges = self.edge_planes();
        let edge = &edges[i];
        let next = (i + 1) % edges.len();
        if let Some((outgoing, point)) = self.selected_corner()
            && next == outgoing
        {
            return HomogeneousPoint3::new(
                point.x.clone(),
                point.y.clone(),
                point.z.clone(),
                Real::one(),
            );
        }
        intersect_three_planes(support, edge, &edges[next])
    }

    /// Return the exact selected endpoint of edge `i` or reconstruct it from
    /// the incident planes under the caller’s policy. An index outside the
    /// cycle returns [`HypermeshError::VertexIndexOutOfBounds`].
    /// Plane reconstruction requires a finite homogeneous representative.
    /// A zero tuple from dependent planes cannot select a unique point.
    pub fn vertex_point(
        &self,
        context: &MeshContext,
        i: usize,
    ) -> HypermeshResult<MeshOutcome<Point3>> {
        let decisions = DecisionContext::new(context);
        let point = self.vertex_point_decision(&decisions, i)?;
        Ok(decisions.finish(point))
    }

    /// Recover an exact authored selection directly. For a plane-determined
    /// point, divide its cofactors and retain known axis-plane coordinates.
    pub(crate) fn vertex_point_decision(
        &self,
        decisions: &DecisionContext,
        i: usize,
    ) -> HypermeshResult<Point3> {
        let count = self.vertex_count();
        if i >= count {
            return Err(HypermeshError::VertexIndexOutOfBounds {
                index: i,
                vertex_count: count,
            });
        }
        let next = (i + 1) % count;
        if let Some((outgoing, point)) = self.selected_corner()
            && next == outgoing
        {
            return Ok(point.clone());
        }
        let support = self.support_plane();
        let edges = self.edge_planes();
        let intersection = intersect_three_planes(support, &edges[i], &edges[next]);
        let mut point = affine_projective_point_decision(decisions, &intersection)?;
        for plane in [support, &edges[i], &edges[next]] {
            retain_exact_axis_plane_coordinate(&mut point, plane);
        }
        Ok(point)
    }

    /// Return all affine vertices in cycle order. A refused output table
    /// retains the native reservation error. Reconstruction errors propagate
    /// before any partial vertex list reaches the caller.
    pub fn vertices(&self, context: &MeshContext) -> HypermeshResult<MeshOutcome<Vec<Point3>>> {
        let decisions = DecisionContext::new(context);
        let vertices = self.vertices_decision(&decisions)?;
        Ok(decisions.finish(vertices))
    }

    /// Reserve the counted affine rows once, then copy retained positions or
    /// materialize plane-selected endpoints under the caller's decision context.
    pub(crate) fn vertices_decision(
        &self,
        decisions: &DecisionContext,
    ) -> HypermeshResult<Vec<Point3>> {
        let count = self.vertex_count();
        let mut points = reserved(count, "polygon affine vertices")?;
        if let Some(vertices) = &self.known_vertices {
            points.extend(vertices.iter().cloned());
        } else {
            for index in 0..count {
                points.push(self.vertex_point_decision(decisions, index)?);
            }
        }
        Ok(points)
    }

    /// Returns a polygon with inverted support orientation and vertex winding.
    ///
    /// Edge planes retain their interior-facing halfspaces: polygon interior
    /// remains on every edge's non-positive side after orientation reversal.
    /// With retained vertices or identities, edge i joins reversed vertices i
    /// and i+1 (cyclically). A plane-only cycle reverses its plane list.
    pub fn inverted(&self) -> Self {
        let mut result = self.clone();
        let mut edges = self.edge_planes().to_vec();
        let reverse_vertices = self.known_vertices.is_some() || self.known_identities.is_some();
        if reverse_vertices {
            // Reversing the source vertices keeps the closing edge in the last slot.
            if let Some((_, open)) = edges.split_last_mut() {
                open.reverse();
            }
        } else {
            edges.reverse();
        }
        let corner = self.selected_corner().map(|(outgoing, point)| {
            let reversed = if reverse_vertices {
                edges.len() - 1 - outgoing
            } else {
                // The incoming edge becomes outgoing when all edge planes reverse.
                (edges.len() - outgoing) % edges.len()
            };
            (reversed, point)
        });
        result.planes =
            PolygonPlanes::with_selection(self.support_plane().inverted(), edges, corner);
        result.known_vertices = self
            .known_vertices
            .as_ref()
            .map(RetainedVertexCycle::reversed);
        result.known_identities = self.known_identities.as_ref().map(|identities| {
            let vertices = Arc::from(identities.vertices().iter().rev().collect::<Vec<_>>());
            let edges = identities.edges();
            let count = edges.len();
            let edges = Arc::from(
                (0..count)
                    .map(|index| {
                        edges
                            .get((count + count - 2 - index) % count)
                            .expect("known edge identity indices are retained")
                    })
                    .collect::<Vec<_>>(),
            );
            RetainedIdentityCycles::Owned { vertices, edges }
        });
        result
    }

    /// Retain compact source mesh and vertex indices for triangle identity tests.
    /// An out-of-range index leaves the current identities intact.
    #[inline]
    #[cfg(test)]
    pub(crate) fn set_source_triangle_edge_identities(
        &mut self,
        mesh: usize,
        vertices: [usize; 3],
    ) -> HypermeshResult<()> {
        let [first, second, third] = vertices;
        let mesh = compact_construction_index(mesh, "source triangle mesh ID")?;
        let vertices = [
            compact_construction_index(first, "source triangle vertex ID")?,
            compact_construction_index(second, "source triangle vertex ID")?,
            compact_construction_index(third, "source triangle vertex ID")?,
        ];
        self.known_identities = Some(RetainedIdentityCycles::SourceTriangle { mesh, vertices });
        Ok(())
    }

    /// Test membership in the closed polygon for a finite homogeneous point.
    /// Positive and negative nonzero scales represent the same affine query.
    /// An empty boundary contains no finite points. A certified zero weight with a
    /// nonzero direction returns [`HypermeshError::PointAtInfinity`]. The all-zero
    /// tuple returns [`HypermeshError::InvalidHomogeneousPoint`]. An unresolved
    /// direction at zero weight, or a terminal zero weight, returns a predicate error.
    pub fn contains_point(
        &self,
        context: &MeshContext,
        point: &HomogeneousPoint3,
    ) -> HypermeshResult<MeshOutcome<bool>> {
        self.point_membership(context, point, true)
    }

    /// Test membership in the polygon’s relative interior, excluding its
    /// edges and vertices. Finite-weight validation and certainty follow
    /// [`Self::contains_point`].
    pub fn contains_point_strictly(
        &self,
        context: &MeshContext,
        point: &HomogeneousPoint3,
    ) -> HypermeshResult<MeshOutcome<bool>> {
        self.point_membership(context, point, false)
    }

    /// An edge excludes a finite point when its homogeneous expression has
    /// the same nonzero sign as the weight. This gives affine sidedness
    /// without division. Support incidence needs only the numerator zero.
    fn point_membership(
        &self,
        context: &MeshContext,
        point: &HomogeneousPoint3,
        include_boundary: bool,
    ) -> HypermeshResult<MeshOutcome<bool>> {
        let decisions = DecisionContext::new(context);
        let weight = match point.w.immediate_sign() {
            Some(sign) => Classification::from_real_sign(sign),
            None => crate::predicate::classify_real(&decisions, &point.w)?,
        };
        if weight == Classification::On {
            return Err(crate::geometry::zero_weight_error(
                point,
                decisions.certainty(),
            ));
        }
        if self.vertex_count() == 0
            || classify_homogeneous_plane_form_decision(&decisions, point, self.support_plane())?
                != Classification::On
        {
            return Ok(decisions.finish(false));
        }
        for edge in self.edge_planes() {
            let sign = classify_homogeneous_plane_form_decision(&decisions, point, edge)?;
            if sign == weight || (sign == Classification::On && !include_boundary) {
                return Ok(decisions.finish(false));
            }
        }
        Ok(decisions.finish(true))
    }
}

/// Construct the oriented face and retain its three exact positions and labels.
/// Supply noncollinear points for a finite plane-defined triangle. The
/// constructor checks the opposite vertex against each oriented edge plane
/// and propagates predicate failures. A turn classified as zero rejects
/// the triangle with [`PolygonInputError::Degenerate`].
pub fn convex_triangle(
    context: &MeshContext,
    p0: &Point3,
    p1: &Point3,
    p2: &Point3,
    mesh_index: isize,
    polygon_index: isize,
) -> HypermeshResult<MeshOutcome<ConvexPolygon>> {
    let decisions = DecisionContext::new(context);
    let normalize_wide_dyadic = points_require_wide_dyadic_plane_normalization([p0, p1, p2]);
    let polygon = convex_triangle_decision(
        &decisions,
        p0,
        p1,
        p2,
        mesh_index,
        polygon_index,
        normalize_wide_dyadic,
    )?;
    Ok(decisions.finish(polygon))
}

/// Construct the authored triangle's plane cycle and retain the input
/// positions, extrema and labels under the caller's decision context.
pub(crate) fn convex_triangle_decision(
    decisions: &DecisionContext,
    p0: &Point3,
    p1: &Point3,
    p2: &Point3,
    mesh_index: isize,
    polygon_index: isize,
    normalize_wide_dyadic: bool,
) -> HypermeshResult<ConvexPolygon> {
    let support = Plane::from_points(p0, p1, p2);
    let edges = Vec::from([
        triangle_edge_plane(decisions, p0, p1, p2, &support, normalize_wide_dyadic)?,
        triangle_edge_plane(decisions, p1, p2, p0, &support, normalize_wide_dyadic)?,
        triangle_edge_plane(decisions, p2, p0, p1, &support, normalize_wide_dyadic)?,
    ]);
    ConvexPolygon::from_triangle_planes(
        decisions,
        [p0, p1, p2],
        support,
        edges,
        mesh_index,
        polygon_index,
    )
}

impl ConvexPolygon {
    /// Attach three previously constructed edge supports to an authored
    /// triangle and compute bounds from the supplied positions.
    pub(crate) fn from_triangle_planes(
        decisions: &DecisionContext,
        [p0, p1, p2]: [&Point3; 3],
        support: Plane,
        edges: Vec<Plane>,
        mesh_index: isize,
        polygon_index: isize,
    ) -> HypermeshResult<Self> {
        debug_assert_eq!(edges.len(), 3);
        let (vertices, bounds) = RetainedVertexCycle::owned(decisions, [p0, p1, p2])?;
        Ok(Self {
            planes: PolygonPlanes::owned(support, edges),
            mesh_index,
            polygon_index,
            delta_w: Vec::new(),
            approx_bounds: Some(bounds),
            known_vertices: Some(vertices),
            known_identities: None,
        })
    }

    #[allow(clippy::too_many_arguments)]
    /// Bind a validated source face to shared position and plane tables.
    /// Check compact IDs, fetch the three indexed points and certify their
    /// extrema under the active decisions. Soup construction supplies the
    /// operand winding transition after this returns.
    pub(crate) fn from_source_triangle(
        decisions: &DecisionContext,
        source_planes: Arc<RetainedSourcePlanes>,
        positions: Arc<RetainedSourcePositions>,
        vertices: [u32; 3],
        face: usize,
        mesh_index: usize,
        signed_mesh_index: isize,
        polygon_index: isize,
    ) -> HypermeshResult<Self> {
        let mesh = compact_construction_index(mesh_index, "source triangle mesh ID")?;
        let compact_face = compact_construction_index(face, "source triangle plane-cache ID")?;
        if face >= source_planes.len() {
            return Err(crate::error::HypermeshError::SurfaceArrangementFailed {
                reason: "source triangle has no retained plane-cache row",
            });
        }
        let points = vertices.map(|vertex| {
            positions.get(vertex as usize).ok_or(
                crate::error::HypermeshError::VertexIndexOutOfBounds {
                    index: vertex as usize,
                    vertex_count: positions.len(),
                },
            )
        });
        let [p0, p1, p2] = points;
        let [p0, p1, p2] = [p0?, p1?, p2?];
        let extrema = VertexExtrema::for_points(decisions, &[p0, p1, p2])?;
        Ok(Self {
            planes: PolygonPlanes::SourceTriangle {
                owner: Arc::clone(&source_planes),
                face: compact_face,
            },
            mesh_index: signed_mesh_index,
            polygon_index,
            delta_w: Vec::new(),
            approx_bounds: None,
            known_vertices: Some(RetainedVertexCycle::SourceTriangle {
                positions,
                vertices,
                extrema,
            }),
            known_identities: Some(RetainedIdentityCycles::SourceTriangle { mesh, vertices }),
        })
    }
}

/// Construct a quad from four corners supplied in convex boundary order.
/// Three consecutive noncollinear corners define the common support. One
/// straight-through corner is retained at its authored position, including
/// when it belongs to the initial triple. Collapsed cycles, noncoplanar
/// vertices and inconsistent turns return
/// [`HypermeshError::InvalidPolygon`]. Required undecided signs return a
/// predicate error. Policy-qualified signs contribute to the receipt.
pub fn convex_quad(
    context: &MeshContext,
    p0: &Point3,
    p1: &Point3,
    p2: &Point3,
    p3: &Point3,
    mesh_index: isize,
    polygon_index: isize,
) -> HypermeshResult<MeshOutcome<ConvexPolygon>> {
    let decisions = DecisionContext::new(context);
    let normalize_wide_dyadic = points_require_wide_dyadic_plane_normalization([p0, p1, p2, p3]);
    let polygon = convex_quad_decision(
        &decisions,
        [p0, p1, p2, p3],
        mesh_index,
        polygon_index,
        normalize_wide_dyadic,
    )?;
    Ok(decisions.finish(polygon))
}

/// Build the support, test fourth-corner incidence, and retain the ordered
/// vertices and bounds using the same decision context as the edge planes.
pub(crate) fn convex_quad_decision(
    decisions: &DecisionContext,
    points: [&Point3; 4],
    mesh_index: isize,
    polygon_index: isize,
    normalize_wide_dyadic: bool,
) -> HypermeshResult<ConvexPolygon> {
    let planes = quad_boundary(decisions, points, normalize_wide_dyadic)?;
    let (vertices, bounds) = RetainedVertexCycle::owned(decisions, points)?;
    Ok(ConvexPolygon {
        planes,
        mesh_index,
        polygon_index,
        delta_w: Vec::new(),
        approx_bounds: Some(bounds),
        known_vertices: Some(vertices),
        known_identities: None,
    })
}

/// Choose an oriented support from a noncollinear consecutive triple.
/// If both leading triples collapse, all points are collinear or the
/// middle edge is zero. A valid four-edge face has at most one flat turn.
fn quad_boundary(
    decisions: &DecisionContext,
    points: [&Point3; 4],
    normalize_wide_dyadic: bool,
) -> HypermeshResult<PolygonPlanes> {
    for start in 0..2 {
        let [a, b, c, d] = [0, 1, 2, 3].map(|i| points[(start + i) % 4]);
        let support = Plane::from_points(a, b, c);
        if crate::predicate::classify_point_decision(decisions, d, &support)? != Classification::On
        {
            return Err(HypermeshError::InvalidPolygon {
                reason: PolygonInputError::NonCoplanar,
                certainty: decisions.certainty(),
            });
        }
        let (first, turn) = checked_edge_turn(decisions, a, b, c, &support, normalize_wide_dyadic)?;
        if turn == Classification::On {
            continue;
        }
        let mut corner = None;
        let mut edges = Vec::with_capacity(4);
        edges.push(first);
        for offset in 1..4 {
            let i = (start + offset) % 4;
            let j = (i + 1) % 4;
            let (edge, turn) = checked_edge_turn(
                decisions,
                points[i],
                points[j],
                points[(j + 1) % 4],
                &support,
                normalize_wide_dyadic,
            )?;
            if turn == Classification::On {
                if corner.is_some() {
                    return Err(HypermeshError::InvalidPolygon {
                        reason: PolygonInputError::Degenerate,
                        certainty: decisions.certainty(),
                    });
                }
                corner = Some((j, points[j]));
            }
            edges.push(edge);
        }
        edges.rotate_right(start);
        return Ok(PolygonPlanes::with_selection(support, edges, corner));
    }
    Err(HypermeshError::InvalidPolygon {
        reason: PolygonInputError::Degenerate,
        certainty: decisions.certainty(),
    })
}

/// Construct one support followed by the three cyclic edge planes of a
/// validated source triangle. Its winding fixes the interior half-spaces.
pub(crate) fn source_triangle_planes(
    points @ [first, second, third]: [&Point3; 3],
    normalize_wide_dyadic: bool,
) -> [Plane; 4] {
    let support = Plane::from_points(first, second, third);
    let edges = source_triangle_edge_planes(points, &support, normalize_wide_dyadic);
    let [first, second, third] = edges;
    [support, first, second, third]
}

/// Use each directed source edge and the common normal to construct its
/// support. The opposite source vertex has a negative edge expression.
fn source_triangle_edge_planes(
    [first, second, third]: [&Point3; 3],
    support: &Plane,
    normalize_wide_dyadic: bool,
) -> [Plane; 3] {
    // For n = (b-a) x (c-a), ((b-a) x n) . (c-a) = -(n . n).
    // A validated source triangle therefore puts its opposite vertex on the
    // negative side of each cyclic edge plane by construction. This algebraic
    // invariant fixes orientation without a second numeric predicate.
    [
        oriented_edge_plane(first, second, support, normalize_wide_dyadic),
        oriented_edge_plane(second, third, support, normalize_wide_dyadic),
        oriented_edge_plane(third, first, support, normalize_wide_dyadic),
    ]
}

/// Require a nonzero turn for an authored triangle edge.
fn triangle_edge_plane(
    decisions: &DecisionContext,
    a: &Point3,
    b: &Point3,
    opposite: &Point3,
    support: &Plane,
    normalize_wide_dyadic: bool,
) -> HypermeshResult<Plane> {
    let (plane, turn) =
        checked_edge_turn(decisions, a, b, opposite, support, normalize_wide_dyadic)?;
    if turn == Classification::On {
        return Err(HypermeshError::InvalidPolygon {
            reason: PolygonInputError::Degenerate,
            certainty: decisions.certainty(),
        });
    }
    Ok(plane)
}

/// Construct the edge plane and classify the turn at b. Its expression
/// at the next corner is minus the signed turn dotted with the support normal.
fn checked_edge_turn(
    decisions: &DecisionContext,
    a: &Point3,
    b: &Point3,
    opposite: &Point3,
    support: &Plane,
    normalize_wide_dyadic: bool,
) -> HypermeshResult<(Plane, Classification)> {
    let plane = oriented_edge_plane(a, b, support, normalize_wide_dyadic);
    let turn = crate::predicate::classify_point_decision(decisions, opposite, &plane)?;
    if turn == Classification::Positive {
        return Err(HypermeshError::InvalidPolygon {
            reason: PolygonInputError::NonConvex,
            certainty: decisions.certainty(),
        });
    }
    Ok((plane, turn))
}

/// Construct an edge plane through the two endpoints with normal
/// (b−a) × support.normal. Positive normalization preserves the half-space.
fn oriented_edge_plane(
    a: &Point3,
    b: &Point3,
    support: &Plane,
    normalize_wide_dyadic: bool,
) -> Plane {
    let edge = sub_points(b, a);
    let support_normal = [
        support.normal.x.clone(),
        support.normal.y.clone(),
        support.normal.z.clone(),
    ];
    let normal = cross_arrays(&edge, &support_normal);
    Plane::from_normal_and_point(normal, a, normalize_wide_dyadic)
}

/// Select plane normalization for exact dyadic displacements whose nonzero numerator
/// magnitudes share a divisor wider than a machine word.
pub(crate) fn points_require_wide_dyadic_plane_normalization<'a>(
    points: impl IntoIterator<Item = &'a Point3>,
) -> bool {
    crate::trace_dispatch!("wide-plane-normalization", "affine-content-scan");
    let mut points = points.into_iter();
    let Some(anchor) = points.next() else {
        return false;
    };
    let [Some(anchor_x), Some(anchor_y), Some(anchor_z)] =
        [&anchor.x, &anchor.y, &anchor.z].map(Real::exact_rational_ref)
    else {
        return false;
    };
    let anchors = [anchor_x, anchor_y, anchor_z];
    // A common wide numerator factor in exact dyadic displacements is an
    // affine, translation-invariant scale. Removing it from derived edge
    // planes pays back across many predicates. A wide denominator by itself
    // is merely coordinate resolution and does not justify normalization.
    let mut content: Option<Rational> = None;
    for point in points {
        let [Some(x), Some(y), Some(z)] =
            [&point.x, &point.y, &point.z].map(Real::exact_rational_ref)
        else {
            return false;
        };
        for (coordinate, anchor) in [x, y, z].into_iter().zip(anchors) {
            let Some(displacement_numerator) =
                coordinate.dyadic_difference_numerator_magnitude(anchor)
            else {
                return false;
            };
            if displacement_numerator.is_zero() {
                continue;
            }
            let common = match content {
                Some(content) => content.numerator_magnitude_gcd(&displacement_numerator),
                None => displacement_numerator,
            };
            if common.numerator().bits() <= u64::from(usize::BITS) {
                return false;
            }
            content = Some(common);
        }
    }
    content.is_some()
}

/// Select six source indices with pairwise comparisons in traversal order.
/// Empty input has no extrema. Unresolved required comparisons propagate.
fn bounds_indices(decisions: &DecisionContext, points: &[&Point3]) -> HypermeshResult<[usize; 6]> {
    if points.is_empty() {
        return Err(HypermeshError::EmptyInput);
    }
    let mut result = [0; 6];
    for axis in 0..3 {
        let compare = |left: usize, right: usize| {
            compare_real_decision(
                decisions,
                axis_ref(points[left], axis),
                axis_ref(points[right], axis),
            )
        };
        let (mut min, mut max) = (0, 0);
        if points.len() > 1 {
            match compare(1, 0)? {
                std::cmp::Ordering::Less => min = 1,
                std::cmp::Ordering::Greater => max = 1,
                std::cmp::Ordering::Equal => {}
            }
        }
        for left in (2..points.len()).step_by(2) {
            let right = left + 1;
            let (small, large) = if right == points.len() {
                (left, left)
            } else {
                match compare(right, left)? {
                    std::cmp::Ordering::Less => (right, left),
                    std::cmp::Ordering::Greater => (left, right),
                    std::cmp::Ordering::Equal => (left, left),
                }
            };
            if compare(small, min)?.is_lt() {
                min = small;
            }
            if compare(large, max)?.is_gt() {
                max = large;
            }
        }
        result[axis] = min;
        result[axis + 3] = max;
    }
    Ok(result)
}

/// Source-plane admission, identity replay and orientation controls for retained polygons.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::approximate_convex_triangle;
    /// Embed three fixture integers as exact affine coordinates.
    fn point(x: i64, y: i64, z: i64) -> Point3 {
        Point3::new(Real::from(x), Real::from(y), Real::from(z))
    }

    #[test]
    /// Check record widths and reconstruct all three vertex and undirected edge identities.
    fn source_triangle_identities_expand_from_compact_descriptor() {
        let mut polygon =
            approximate_convex_triangle(&point(0, 0, 0), &point(1, 0, 0), &point(0, 1, 0), 3, 7);
        polygon
            .set_source_triangle_edge_identities(3, [9, 2, 5])
            .unwrap();

        assert_eq!(std::mem::size_of::<ConstructionPlaneIdentity>(), 8);
        assert_eq!(std::mem::size_of::<ConstructionEdgeIdentity>(), 20);
        assert_eq!(std::mem::size_of::<ConstructionVertexIdentity>(), 28);
        assert_eq!(std::mem::size_of::<RetainedIdentityCycles>(), 32);
        assert_eq!(std::mem::size_of::<VertexExtrema>(), 2);
        assert_eq!(std::mem::size_of::<RetainedVertexCycle>(), 24);
        #[cfg(target_pointer_width = "64")]
        {
            assert_eq!(std::mem::size_of::<PolygonPlanes>(), 16);
            assert_eq!(std::mem::size_of::<SourceTrianglePlaneCache>(), 32);
            assert_eq!(std::mem::size_of::<ConvexPolygon>(), 128);
        }
        assert_eq!(
            polygon
                .known_vertex_identities()
                .unwrap()
                .iter()
                .collect::<Vec<_>>(),
            [9, 2, 5].map(|vertex| ConstructionVertexIdentity::Source { mesh: 3, vertex })
        );
        assert_eq!(
            polygon
                .known_edge_identities()
                .unwrap()
                .iter()
                .collect::<Vec<_>>(),
            [[2, 9], [2, 5], [5, 9]]
                .map(|endpoints| { ConstructionEdgeIdentity::Source { mesh: 3, endpoints } })
        );
    }

    #[test]
    /// Check dense and sparse lookup, missing scalar filters and a mismatched usage schedule.
    fn retained_source_predicate_queries_follow_referenced_vertex_ids() {
        let positions: Arc<MeshRows<Point3>> =
            MeshRows::share([point(0, 0, 0), point(1, 0, 0), point(0, 1, 0)]);
        let dense = RetainedSourcePositions::shared_with_predicate_queries(
            Arc::clone(&positions),
            &[true, true, true],
        )
        .unwrap();
        assert!(matches!(
            dense.predicate_queries,
            Some(RetainedSourcePredicateQueries::Dense(ref queries)) if queries.len() == 3
        ));
        assert!((0..3).all(|vertex| dense.predicate_query(vertex).is_some()));

        let indexed = RetainedSourcePositions::shared_with_predicate_queries(
            Arc::clone(&positions),
            &[true, false, true],
        )
        .unwrap();
        assert!(matches!(
            indexed.predicate_queries,
            Some(RetainedSourcePredicateQueries::Indexed {
                ref indices,
                ref queries,
            }) if **indices == [0, NO_RETAINED_SOURCE_PREDICATE_QUERY, 1]
                && queries.len() == 2
        ));
        assert!(indexed.predicate_query(0).is_some());
        assert!(indexed.predicate_query(1).is_none());
        assert!(indexed.predicate_query(2).is_some());
        assert!(indexed.predicate_query(3).is_none());

        let unavailable = RetainedSourcePositions::shared_with_predicate_queries(
            MeshRows::share([
                point(0, 0, 0),
                Point3::new(Real::pi(), Real::zero(), Real::zero()),
            ]),
            &[true, true],
        )
        .unwrap();
        assert!(unavailable.predicate_queries.is_none());
        assert!(unavailable.predicate_query(0).is_none());

        assert!(matches!(
            RetainedSourcePositions::shared_with_predicate_queries(positions, &[true, false]),
            Err(crate::HypermeshError::SurfaceArrangementFailed {
                reason: "source position and usage schedules differ"
            })
        ));
    }

    /// Exercise the last assignable ID without allocating the corresponding query table.
    #[test]
    fn sparse_query_ids_exclude_the_absence_sentinel() {
        let count = u32::MAX as usize;
        assert_eq!(
            sparse_predicate_query_ids(count).unwrap().next_back(),
            Some(NO_RETAINED_SOURCE_PREDICATE_QUERY - 1)
        );
        if let Some(too_many) = count.checked_add(1) {
            assert_eq!(
                sparse_predicate_query_ids(too_many),
                Err(HypermeshError::CapacityOverflow {
                    operation: "retained source point predicate query index"
                })
            );
        }
    }

    /// Refuse the prepared filter rows and their sparse source-ID table separately.
    /// Each refusal must retain the allocator cause and leave the source usable for retry.
    #[test]
    fn retained_query_reservations_preserve_source_and_retry() {
        use std::{alloc::Layout, error::Error};
        let positions: Arc<MeshRows<Point3>> =
            MeshRows::share((0..11).map(|i| point(i, 0, 0)).collect::<Vec<_>>());
        let mut used = [false; 11];
        used[3] = true;
        used[10] = true;
        let prepare =
            || RetainedSourcePositions::shared_with_predicate_queries(positions.clone(), &used);
        for (layout, expected) in [
            (
                Layout::array::<RationalLinearForm4Query>(2).unwrap(),
                "retained source point predicate queries",
            ),
            (
                Layout::array::<u32>(11).unwrap(),
                "retained source point predicate query indices",
            ),
        ] {
            let error = crate::test_allocation::refuse(Some(layout), 0, prepare).unwrap_err();
            assert!(
                matches!(&error, HypermeshError::ReservationFailed { operation, .. } if *operation == expected),
                "{error}"
            );
            assert!(
                error
                    .source()
                    .unwrap()
                    .is::<std::collections::TryReserveError>()
            );
            let retry = prepare().unwrap();
            assert!(Arc::ptr_eq(&retry.positions, &positions));
            for (i, present) in used.iter().enumerate() {
                assert_eq!(retry.predicate_query(i).is_some(), *present);
            }
            // The exact form x - 5 separates the two retained source rows.
            let coefficients = [1, 0, 0, -5].map(Real::from);
            let filter =
                hyperreal::RationalLinearForm4Filter::from_reals(coefficients.each_ref()).unwrap();
            assert_eq!(
                filter.sign(retry.predicate_query(3).unwrap()),
                Some(hyperreal::RealSign::Negative)
            );
            assert_eq!(
                filter.sign(retry.predicate_query(10).unwrap()),
                Some(hyperreal::RealSign::Positive)
            );
        }
    }

    /// Trailing unused positions retain their coordinates but never require sparse
    /// indirection. A missing position inside the referenced prefix still does.
    #[test]
    fn retained_query_schedule_excludes_unused_suffix() {
        let positions: Arc<MeshRows<Point3>> =
            MeshRows::share((0..5).map(|i| point(i, 0, 0)).collect::<Vec<_>>());
        for usage in [
            [true, true, true, false, false],
            [true, false, true, false, false],
            [false; 5],
        ] {
            let retained =
                RetainedSourcePositions::shared_with_predicate_queries(positions.clone(), &usage)
                    .unwrap();
            match &retained.predicate_queries {
                Some(RetainedSourcePredicateQueries::Dense(rows)) => {
                    assert_eq!(usage, [true, true, true, false, false]);
                    assert_eq!(rows.len(), 3);
                }
                Some(RetainedSourcePredicateQueries::Indexed { indices, queries }) => {
                    assert_eq!(usage, [true, false, true, false, false]);
                    assert_eq!(**indices, [0, NO_RETAINED_SOURCE_PREDICATE_QUERY, 1]);
                    assert_eq!(queries.len(), 2);
                }
                None => assert_eq!(usage, [false; 5]),
            }
            for (i, present) in usage.iter().enumerate() {
                assert_eq!(retained.get(i), positions.get(i));
                assert_eq!(retained.predicate_query(i).is_some(), *present);
            }
            assert!(retained.predicate_query(usage.len()).is_none());
        }
    }

    #[test]
    /// Test interior membership after reversal and recover the original quad on double reversal.
    fn inverted_polygon_preserves_interior_edge_halfspaces() {
        let context = crate::test_support::APPROXIMATE_CONTEXT;
        let polygon = convex_quad(
            &context,
            &point(-2, -1, 0),
            &point(3, -1, 0),
            &point(3, 2, 0),
            &point(-2, 2, 0),
            0,
            0,
        )
        .unwrap()
        .into_value();
        let inverted = polygon.inverted();
        let interior =
            HomogeneousPoint3::new(Real::zero(), Real::zero(), Real::zero(), Real::one());

        assert!(
            inverted
                .contains_point_strictly(&context, &interior)
                .unwrap()
                .into_value()
        );
        assert_eq!(inverted.inverted(), polygon);
    }

    #[test]
    /// Check the negative opposite-vertex sign and the constructed edge plane under both policies.
    fn source_edge_orientation_is_fixed_by_the_valid_triangle_identity() {
        let points = [point(-3, 2, 5), point(7, -1, 4), point(2, 9, -6)];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            assert!(
                Plane::decide_points_are_nondegenerate(
                    &decisions, &points[0], &points[1], &points[2],
                )
                .unwrap()
            );
            let planes = source_triangle_planes([&points[0], &points[1], &points[2]], false);
            for edge in 0..3 {
                let first = &points[edge];
                let second = &points[(edge + 1) % 3];
                let opposite = &points[(edge + 2) % 3];
                assert_eq!(
                    crate::predicate::classify_point_decision(
                        &decisions,
                        opposite,
                        &planes[edge + 1],
                    )
                    .unwrap(),
                    Classification::Negative
                );
                assert_eq!(
                    triangle_edge_plane(&decisions, first, second, opposite, &planes[0], false)
                        .unwrap(),
                    planes[edge + 1]
                );
            }
            assert_eq!(decisions.certainty(), crate::MeshCertainty::Certified);
        }
    }

    #[test]
    /// Reject a compact row count mismatch and an absent source-face cache slot.
    fn retained_source_planes_reject_misaligned_compact_rows() {
        let positions = RetainedSourcePositions::shared(MeshRows::share([
            point(0, 0, 0),
            point(1, 0, 0),
            point(0, 1, 0),
        ]));
        let compact = Arc::new(CompactSourcePolygons::Binary64(
            vec![CompactSourcePolygon {
                planes: [[0.0; 4]; 4],
            }]
            .into_boxed_slice(),
        ));
        let error = RetainedSourcePlanes::new(2, Some(compact), None, None, false).unwrap_err();
        assert!(matches!(
            error,
            crate::HypermeshError::SurfaceArrangementFailed {
                reason: "retained source-plane and triangle counts differ"
            }
        ));

        let source_planes = RetainedSourcePlanes::new(1, None, None, None, false).unwrap();
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        let error = ConvexPolygon::from_source_triangle(
            &decisions,
            source_planes,
            positions,
            [0, 1, 2],
            1,
            0,
            0,
            0,
        )
        .unwrap_err();
        assert!(matches!(
            error,
            crate::HypermeshError::SurfaceArrangementFailed {
                reason: "source triangle has no retained plane-cache row"
            }
        ));
    }

    #[test]
    /// Check crease row shape, partner validity and canonical ordering of the two support planes.
    fn retained_crease_rows_need_supports_and_name_present_faces() {
        let support = |face: usize| {
            Plane::axis_aligned(
                2,
                Real::from(i64::try_from(face).expect("small face index")),
            )
        };
        let support = &support as &dyn Fn(usize) -> Plane;
        // Face 0 and face 1 meet across their first edges.
        let rows = |first: u32, second: u32| {
            Some(
                vec![
                    [first, NO_CREASE, NO_CREASE],
                    [second, NO_CREASE, NO_CREASE],
                ]
                .into_boxed_slice(),
            )
        };
        for (supports, creases) in [
            (None, rows(1, 0)),
            (Some(support), rows(2, 0)),
            (Some(support), rows(0, 0)),
            (
                Some(support),
                Some(vec![[1, NO_CREASE, NO_CREASE]].into_boxed_slice()),
            ),
        ] {
            let error = RetainedSourcePlanes::new(2, None, supports, creases, false).unwrap_err();
            assert!(matches!(
                error,
                crate::HypermeshError::SurfaceArrangementFailed {
                    reason: "retained crease rows do not match the source triangles"
                }
            ));
        }
        let planes = RetainedSourcePlanes::new(2, None, Some(support), rows(1, 0), false).unwrap();
        // Both faces of one crease name the same two planes in face order.
        for face in [0, 1] {
            let [low, high] = planes.crease_supports(face, 0).unwrap();
            assert_eq!((low, high), (&support(0), &support(1)));
            assert!(planes.crease_supports(face, 1).is_none());
        }
    }

    #[test]
    /// Require the exact normalized plane coefficients for a triangle scaled by 1 + 2^-2048.
    fn wide_dyadic_triangle_uses_primitive_support_and_edge_planes() {
        let denominator = Rational::new(2)
            .powi(2048_i64.into())
            .expect("fixture exponent is positive");
        let scale = Real::from((&denominator + Rational::one()) / denominator);
        let p0 = Point3::new(Real::zero(), Real::zero(), Real::zero());
        let p1 = Point3::new(scale.clone(), Real::zero(), Real::zero());
        let p2 = Point3::new(Real::zero(), scale.clone(), Real::zero());

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let outcome = convex_triangle(&MeshContext::new(policy), &p0, &p1, &p2, 0, 0)
                .expect("the exact triangle is nondegenerate");
            assert_eq!(outcome.certainty, crate::MeshCertainty::Certified);
            let polygon = outcome.value;
            assert_eq!(
                polygon.support_plane().clone(),
                Plane::new(
                    Point3::new(Real::zero(), Real::zero(), Real::one()),
                    Real::zero(),
                )
            );
            assert_eq!(
                polygon.edge_planes(),
                [
                    Plane::new(
                        Point3::new(Real::zero(), Real::from(-1), Real::zero()),
                        Real::zero(),
                    ),
                    Plane::new(
                        Point3::new(Real::one(), Real::one(), Real::zero()),
                        -scale.clone(),
                    ),
                    Plane::new(
                        Point3::new(Real::from(-1), Real::zero(), Real::zero()),
                        Real::zero(),
                    ),
                ]
            );
        }
    }

    #[test]
    /// Check that a translated common numerator factor enables normalization and fine resolution alone does not.
    fn wide_plane_schedule_requires_affine_numerator_content() {
        let denominator = Rational::new(2)
            .powi(2048_i64.into())
            .expect("fixture exponent is positive");
        let scale = Real::from((&denominator + Rational::one()) / &denominator);
        let translation = Real::from(
            (&denominator + Rational::from(3_u8)) / (&denominator * Rational::from(2_u8)),
        );
        let p0 = Point3::new(translation.clone(), Real::zero(), Real::zero());
        let p1 = Point3::new(
            translation.clone() + scale.clone(),
            Real::zero(),
            Real::zero(),
        );
        let p2 = Point3::new(
            translation + scale.clone() * Real::from(3_u8),
            scale,
            Real::zero(),
        );
        assert!(points_require_wide_dyadic_plane_normalization([
            &p0, &p1, &p2
        ]));

        let resolution_only = Real::from(Rational::one() / &denominator);
        let unrelated = Point3::new(resolution_only.clone(), Real::zero(), Real::zero());
        let unrelated_2 = Point3::new(
            resolution_only * Real::from(3_u8),
            Real::one(),
            Real::zero(),
        );
        assert!(!points_require_wide_dyadic_plane_normalization([
            &Point3::origin(),
            &unrelated,
            &unrelated_2,
        ]));
    }

    #[cfg(target_pointer_width = "64")]
    #[test]
    /// Reject an unrepresentable position ID before installing identities on a polygon.
    fn compact_source_triangle_identity_overflow_is_rejected_before_mutation() {
        let mut polygon = ConvexPolygon::empty();
        assert!(
            polygon
                .set_source_triangle_edge_identities(0, [0, 1, usize::MAX])
                .is_err()
        );
        assert!(polygon.known_identities.is_none());
    }
}
