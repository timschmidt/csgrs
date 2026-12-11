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
//! deterministic 512-bit terminal decision. The [`MeshOutcome`] reports
//! which occurred. The batch also carries the inputs’ [`ConstructionEvidence`].
//!
//! Cell truth selects the Boolean boundary. Output certification rejects
//! degenerate, duplicate, open, or directionally unbalanced triangles.
//! Reduction can remove a vertex inside a plane or along a straight crease
//! when incident facets establish a removable neighborhood and strict
//! retriangulation succeeds. Corners and non-manifold contacts stay. Expressions
//! containing the exterior cell remain representable as oriented finite
//! boundaries and are marked by
//! [`BooleanMeshResult::exterior_inside`]; converting such a result to a finite
//! [`TriangleMesh`] is a typed error.

#![deny(dead_code)]
#![warn(missing_docs)]

mod trace;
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

pub use boolean::boolean;
pub use bvh::{ExactBvh, ExactPointBvh, PolygonBounds};
pub use construction::ConstructionEvidence;
pub use context::{MeshCertainty, MeshContext, MeshOutcome};
pub use convex_hull::{
    convex_hull, convex_hull_with_coplanar_groups, convex_hull_with_retained_facts,
};
pub use error::{HypermeshError, HypermeshResult};
pub use geometry::{Aabb, Classification, Plane, classify_point, classify_projective_point};
pub use gpu::{
    ExactGpuMeshBuffers, ExactGpuVertex, GpuMeshBuffersF32, GpuMeshBuffersF64, GpuMeshError,
    GpuVertexAttribute, InterleavedGpuMeshBuffersF32, InterleavedGpuMeshBuffersF64,
    approximate_gpu_mesh_f32, approximate_gpu_mesh_f64, approximate_interleaved_gpu_mesh_f32,
    approximate_interleaved_gpu_mesh_f64,
};
pub use hyperlattice::{Point3, Real, Vector3};
pub use hyperlimit::PredicatePolicy;
pub use intersection::{
    IntersectionPoint, IntersectionSegment, OverlapInfo, PairwiseIntersection, intersect_polygons,
};
pub use mesh::{
    PolygonSoup, Triangle, TriangleMesh, TriangleMeshRef, certify_convex_mesh, polygon_soup,
};
pub use minkowski::{MinkowskiOptions, minkowski_hull, minkowski_sum, minkowski_sum_with_options};
pub use output::{
    BooleanMeshBatch, BooleanMeshClosureEvidence, BooleanMeshResult, TriangleSource,
    boolean_mesh_closure_evidence, boolean_mesh_is_closed,
};
pub use polygon::{ApproxBounds, ConvexPolygon, convex_quad, convex_triangle};
pub use section::{
    MeshSectionZ, SectionChain3, SectionPoint3, SectionPointSource, SectionSegment3, SectionSide,
};
pub use surface_nets::{
    SurfaceNetsError, SurfaceNetsGrid, SurfaceNetsOutput, surface_nets, surface_nets_standalone,
};
pub use winding::{
    BooleanExpression, BooleanOp, BooleanProgram, WindingNumberTransitionVector,
    WindingNumberVector, WindingPair, classify_polygon_output, propagate_wnv,
};
