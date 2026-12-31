#![allow(clippy::too_many_arguments, clippy::type_complexity)]
#![allow(clippy::arc_with_non_send_sync)]

//! Exact `hyperreal::Real` triangle-mesh geometry and Boolean operations.
//!
//! [`boolean()`] validates a non-empty slice of finite closed
//! piecewise-winding-number mesh views, constructs one exact source-face and
//! radial-cell arrangement, evaluates a [`BooleanProgram`], and returns a
//! closure-certified [`BooleanMeshBatch`]. All requested roots share the same
//! compact exact vertex arena and do not repeat corefinement.
//!
//! [`MeshContext`] selects the policy for mesh decisions. Under
//! [`PredicatePolicy::STRICT`], a required sign must be certified. Under
//! [`PredicatePolicy::APPROXIMATE_512`], the operation may consume a
//! terminal decision at precision exponent -512. The [`MeshOutcome`] reports
//! which occurred. The batch also carries the inputs’ [`ConstructionEvidence`].
//! [`HypermeshError::PredicateUndecided`] names the required decision and
//! retains a Hyperlimit refinement request when available. A request for
//! further refinement alone cannot establish resource exhaustion.
//!
//! Cell truth selects the Boolean boundary. Output certification rejects
//! degenerate, duplicate, open, or directionally unbalanced triangles.
//! Reduction can remove a vertex inside a plane or along a straight crease
//! when incident facets establish a removable neighborhood and strict
//! retriangulation and source attribution succeed. Corners and non-manifold contacts stay. Expressions
//! containing the exterior cell remain representable as oriented finite
//! boundaries and are marked by
//! [`BooleanMeshResult::exterior_inside`]; converting such a result to a finite
//! [`TriangleMesh`] is a typed error.

#![deny(dead_code)]
#![warn(missing_docs)]

mod trace;
/// Route internal dispatch labels to the current thread only when tracing is compiled in.
pub(crate) use trace::trace_dispatch;
mod boolean;
mod construction;
pub mod context;
mod storage_hash;
mod surface_arrangement;
mod surface_reduction;
#[cfg(test)]
mod test_allocation;
#[cfg(test)]
mod test_support;
#[cfg(test)]
mod test_uncertainty;

pub mod bvh;
pub mod clip;
pub mod convex_hull;
pub mod error;
pub mod geometry;
pub mod gpu;
pub mod intersection;
pub mod mesh;
pub mod minkowski;
pub mod output;
mod point_interner;
pub mod polygon;
mod predicate;
pub mod section;
pub mod surface_nets;
pub mod winding;

/// Evaluate ordered Boolean outputs over one arrangement of closed oriented mesh views.
/// Check the operation receipt and the batch’s inherited construction evidence
/// separately.
///
pub use boolean::boolean;
/// Index polygon extents with their build certainty for repeated spatial queries.
pub use bvh::ExactBvh;
/// Classify point indices using a snapshot hierarchy, with linear checks when its stored
/// evidence cannot be reused.
pub use bvh::ExactPointBvh;
/// Pair a polygon’s source index with extrema selected under the hierarchy’s build
/// policy.
pub use bvh::PolygonBounds;
/// Track inherited sampling, projection, mutation and predicate qualifications across
/// mesh operations.
///
pub use construction::ConstructionEvidence;
/// Distinguish fully certified local decisions from consumption of the permitted 512-bit
/// terminal.
pub use context::MeshCertainty;
/// Select the predicate policy for a mesh operation.
pub use context::MeshContext;
/// Carry the completed value and weakest predicate certainty consumed during this call.
pub use context::MeshOutcome;
/// Build an outward triangulated hull from a full-dimensional point set under the
/// selected policy.
pub use convex_hull::convex_hull;
/// Use caller-proved coplanarity groups to avoid rediscovering incidences during hull
/// construction.
pub use convex_hull::convex_hull_with_coplanar_groups;
/// Supply hull construction with a coordinate and generator identity row for every input
/// site.
pub use convex_hull::convex_hull_with_retained_facts;
/// Distinguish geometric rejection, unresolved predicates and resource failures in mesh
/// routines.
pub use error::HypermeshError;
/// Propagate a mesh failure while leaving successful predicate receipts with their
/// values.
pub use error::HypermeshResult;
/// Represent closed Cartesian extents, including a zero span on any axis. Construction
/// alone leaves endpoint order unchecked.
pub use geometry::Aabb;
/// Read a negative, on-plane or positive decision together with its operation receipt.
pub use geometry::Classification;
/// Store oriented normal coefficients and offset without imposing unit length.
pub use geometry::Plane;
/// Evaluate the signed homogeneous plane form directly, including the supplied weight.
pub use geometry::classify_homogeneous_plane_form;
/// Evaluate affine sidedness using the mesh policy and return its local certainty.
pub use geometry::classify_point;
/// Stage exact position and normal rows with flat triangle indices before display
/// conversion.
pub use gpu::ExactGpuMeshBuffers;
/// Keep one render corner’s exact position and normal together.
pub use gpu::ExactGpuVertex;
/// Use separate binary32 position and normal streams for triangle-list rendering.
pub use gpu::GpuMeshBuffersF32;
/// Use separate binary64 position and normal streams for triangle-list rendering.
pub use gpu::GpuMeshBuffersF64;
/// Locate malformed indices, storage errors and failed render attribute conversions.
pub use gpu::GpuMeshError;
/// Identify whether a failed display conversion involved a position or a normal.
pub use gpu::GpuVertexAttribute;
/// Store position and normal together in each binary32 render row.
pub use gpu::InterleavedGpuMeshBuffersF32;
/// Store position and normal together in each binary64 render row.
pub use gpu::InterleavedGpuMeshBuffersF64;
/// Validate triangle indices and convert exact rows into separate finite binary32 display
/// arrays.
pub use gpu::approximate_gpu_mesh_f32;
/// Validate triangle indices and convert exact rows into separate finite binary64 display
/// arrays.
pub use gpu::approximate_gpu_mesh_f64;
/// Convert checked triangle data directly to paired binary32 display attributes.
pub use gpu::approximate_interleaved_gpu_mesh_f32;
/// Convert checked triangle data directly to paired binary64 display attributes.
pub use gpu::approximate_interleaved_gpu_mesh_f64;
/// Supply Cartesian vertex coordinates for exact mesh construction and queries.
///
pub use hyperlattice::Point3;
/// Represent mesh coordinates and retained arithmetic expressions used by geometric
/// predicates.
///
pub use hyperlattice::Real;
/// Represent three-component directions and displacements in mesh calculations.
///
pub use hyperlattice::Vector3;
/// Choose whether a required unresolved decision may use Hyperlimit’s approximate
/// terminal.
///
pub use hyperlimit::PredicatePolicy;
/// Report one point of polygon contact with the other polygon’s local index.
pub use intersection::IntersectionPoint;
/// Report the two endpoints of a shared segment and the other polygon’s local index.
pub use intersection::IntersectionSegment;
/// Identify the other polygon in a positive-area coplanar overlap without materializing
/// its boundary.
pub use intersection::OverlapInfo;
/// Distinguish disjoint polygons, point and segment contacts, and coplanar area overlap.
pub use intersection::PairwiseIntersection;
/// Classify closed convex polygon intersection and attach the supplied counterpart index
/// to contacts.
pub use intersection::intersect_polygons;
/// Fixed-length position and triangle tables with copy-on-write ownership.
pub use mesh::MeshRows;
/// Keep source polygons, operand winding transitions and bounds together for arrangement
/// construction.
pub use mesh::PolygonSoup;
/// Address three position rows in face traversal order.
pub use mesh::Triangle;
/// Own indexed positions and faces together with their construction qualifications.
pub use mesh::TriangleMesh;
/// Borrow an indexed mesh as one ordered operand without copying the coordinate table.
pub use mesh::TriangleMeshRef;
/// Test all referenced positions against the outward face half-spaces of a validated
/// nonempty closed surface.
pub use mesh::certify_convex_mesh;
/// Validate oriented triangle chains and prepare labeled polygons in operand order.
pub use mesh::polygon_soup;
/// Set decomposition and pair-count limits and an optional cooperative cancellation flag.
pub use minkowski::MinkowskiOptions;
/// Convexify the sums of two point sets. An empty factor gives the canonical empty mesh.
pub use minkowski::minkowski_hull;
/// Form the regularized geometric sum of bounded solids using nonzero winding membership.
pub use minkowski::minkowski_sum;
/// Apply explicit collection limits and cooperative cancellation to a solid sum.
pub use minkowski::minkowski_sum_with_options;
/// Share one exact vertex arena across the requested Boolean roots and retain their
/// construction evidence.
pub use output::BooleanMeshBatch;
/// Inspect edge multiplicities and repeated or collapsed index triples independently of
/// coordinates.
pub use output::BooleanMeshClosureEvidence;
/// Read one root’s triangles, source rows and exterior membership in its containing
/// batch.
pub use output::BooleanMeshResult;
/// Identify the least input triangle covering positive area of the selected
/// facet and report their relative orientation.
pub use output::TriangleSource;
/// Count unmatched or multiply used edges and defective index triples in one Boolean
/// result.
pub use output::boolean_mesh_closure_evidence;
/// Check distinct index triples and two opposite uses per edge. Vertex links and geometry
/// require separate checks.
pub use output::boolean_mesh_is_closed;
/// Hold exact scalar extrema selected under a build policy, including possibly qualified
/// comparisons.
pub use polygon::ApproxBounds;
/// Retain a support plane, edge cycle and source labels for convex face operations.
pub use polygon::ConvexPolygon;
/// Build a coplanar convex cycle in supplied order, retaining a valid straight-through
/// corner.
pub use polygon::convex_quad;
/// Check a noncollinear triple and construct its oriented support and boundary planes.
pub use polygon::convex_triangle;
/// Collect the one-sided limits, residual wires and coplanar faces at a horizontal slice.
pub use section::MeshSectionZ;
/// Follow a directed list of section segment indices with its closure decision.
pub use section::SectionChain3;
/// Retain a section position and the source construction that produced it.
pub use section::SectionPoint3;
/// Distinguish an original vertex from an interpolated point on an indexed edge.
pub use section::SectionPointSource;
/// Locate an oriented slice segment on its originating triangle.
pub use section::SectionSegment3;
/// Select the upper, lower or both one-sided limits for a face contribution.
pub use section::SectionSide;
/// Report rejected grids, construction failures and storage diagnostics during sampled
/// mesh extraction.
pub use surface_nets::SurfaceNetsError;
/// Describe sample dimensions, scalar values and the placement of the grid in space.
pub use surface_nets::SurfaceNetsGrid;
/// Pair a sampled mesh proposal with its active cell count and retain sampling evidence
/// on the mesh.
pub use surface_nets::SurfaceNetsOutput;
/// Extract a sampled proposal with final-layer face ownership reserved for the adjacent
/// chunk.
pub use surface_nets::surface_nets;
/// Include final-layer faces with four incident cells while leaving the outer grid
/// boundary uncapped.
pub use surface_nets::surface_nets_standalone;
/// Combine operand membership and earlier truth nodes in a shared Boolean program.
pub use winding::BooleanExpression;
/// Select a variadic operation on nonzero winding membership, with difference taking its
/// first operand as the minuend.
pub use winding::BooleanOp;
/// Request one operation or an ordered selection of expression roots from one surface
/// arrangement.
pub use winding::BooleanProgram;
/// Record the signed component changes for crossing an oriented face.
pub use winding::WindingNumberTransitionVector;
/// Track one integer winding per input operand.
pub use winding::WindingNumberVector;
/// Keep front and back winding rows together at a polygon.
pub use winding::WindingPair;
/// Select original orientation, reversed orientation or omission from the two side
/// memberships.
pub use winding::classify_polygon_output;
/// Apply a signed winding transition with checked dimensions, multiplication and
/// addition.
pub use winding::propagate_wnv;
