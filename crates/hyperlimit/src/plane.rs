//! Plane classification helpers.
//!
//! This facade re-exports the shared plane carrier, retained evidence and report
//! validation types. Concise names refer directly to policy-taking implementations
//! in the geometry layer. The crate-private names support internal composition;
//! no separate plane formula, validation pass or policy default is added here.

/// The signed equation uses addition of the offset after the dot product.
///
pub use crate::geometry::Plane3;
/// Repeated queries can reuse this plane without recomputing its coefficients.
///
pub use crate::geometry::plane::OrientedPlane3Evidence;
/// Borrows the plane whose coefficients supply the filters and fallback.
///
pub use crate::geometry::plane::Plane3Evidence;
/// Exact extrema survive even when corner selection requires approximation.
///
pub use crate::geometry::plane::PlaneAabbReport;
/// Source replay checks the recorded axis orders and available support points.
///
pub use crate::geometry::plane::PlaneAabbReportValidationError;
/// A complete triple touching the plane on only one side counts as straddling.
///
pub use crate::geometry::plane::TrianglePlaneRelation;
/// Each vertex keeps its side receipt or its original refinement need.
///
pub use crate::geometry::plane::TrianglePlaneReport;
/// Local consistency is weaker than agreement with a given pair of triangles.
///
pub use crate::geometry::plane::TrianglePlaneReportValidationError;
/// Two evaluations and any required product corrections give the range.
///
pub use crate::geometry::plane::classify_plane_aabb3_report_with_policy as classify_plane_aabb3_report;
/// Contact and crossing share the intersecting label.
///
pub use crate::geometry::plane::classify_plane_aabb3_with_policy as classify_plane_aabb3;
/// An unresolved starting side prevents testing the second endpoint.
///
pub use crate::geometry::plane::classify_plane_segment_with_policy as classify_plane_segment;
/// All three point evaluations run before their results are combined.
///
pub use crate::geometry::plane::classify_plane_triangle_with_policy as classify_plane_triangle;
/// The fallback evaluates the owned explicit plane.
///
pub use crate::geometry::plane::classify_point_oriented_plane_with_evidence_and_policy as classify_point_oriented_plane_with_evidence;
/// Exchanging two defining points reverses the strict sides.
///
pub use crate::geometry::plane::classify_point_oriented_plane_with_policy as classify_point_oriented_plane;
/// The retained borrow binds each filter to the equation it evaluates.
///
pub use crate::geometry::plane::classify_point_plane_with_evidence_and_policy as classify_point_plane_with_evidence;
/// The plane equation alone determines the sign even for a zero normal.
///
pub use crate::geometry::plane::classify_point_plane_with_policy as classify_point_plane;
/// The report keeps all three outcomes even if the first is unresolved.
///
pub use crate::geometry::plane::classify_triangle_against_oriented_plane_with_policy as classify_triangle_against_oriented_plane;
/// Collinear defining points may yield a zero normal.
///
pub use crate::geometry::plane::oriented_plane3_evidence;
/// Filter availability does not establish that the plane is nondegenerate.
///
pub use crate::geometry::plane::plane3_evidence;
/// The first unresolved side blocks the aggregate, even if other sides differ.
///
pub use crate::geometry::plane::triangle_plane_relation_from_sides;
/// Share plane tests with batch callers and the unfiltered convex halfspace scan.
pub(crate) use crate::geometry::plane::{
    classify_point_oriented_plane_with_policy, classify_point_plane_with_policy,
    classify_point_plane_without_filter_with_policy,
};
