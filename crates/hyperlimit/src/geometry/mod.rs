//! Predicate inputs, structural summaries and retained geometric evidence.
//!
//! Point and homogeneous storage are re-exported from Hyperlattice; Hyperlimit
//! owns predicate policy, classification and the associated reports. Structural
//! summaries expose only proven facts or explicit unknowns and must remain tied
//! to the source geometry when reused. Public record fields do not enforce that
//! association automatically.

/// Zero-support summaries for planar displacements, segments, triangles and boxes.
pub mod facts;
/// Shared homogeneous carriers with predicate-layer incidence and construction adapters.
pub mod homogeneous;
/// Oriented plane inputs, reusable predicate evidence and report validation.
pub mod plane;
/// Shared point carriers and point facts owned by Hyperlattice.
pub mod point;

/// The extent summary alone does not determine overlap with another box.
///
pub use self::facts::Aabb2Facts;
/// The axis selects one component of an endpoint difference.
///
pub use self::facts::CoordinateAxis2;
/// Unknown components must still be resolved before concluding coincidence.
///
pub use self::facts::Point2DisplacementFacts;
/// Endpoint facts alone cannot decide contact with another segment.
///
pub use self::facts::Segment2Facts;
/// Structural information can reveal a collapsed determinant before sign resolution.
///
pub use self::facts::Triangle2Facts;
/// Edge names are relative to the supplied vertex order.
///
pub use self::facts::TriangleEdge2;
/// Reversing corners does not require constructing new minimum and maximum points.
///
pub use self::facts::aabb2_facts;
/// Only zero information survives the coordinate subtractions.
///
pub use self::facts::point2_displacement_facts;
/// The summary describes the supplied pair independently of other geometry.
///
pub use self::facts::segment2_facts;
/// The returned facts do not decide the triangle's winding.
///
pub use self::facts::triangle2_facts;
/// An affine intersection requires more than the presence of a line tuple.
///
pub use self::homogeneous::HomogeneousLine3;
/// A nonzero tuple with zero weight represents a point at infinity.
///
pub use self::homogeneous::HomogeneousPoint3;
/// Scaling the tuple can change the sign while preserving incidence.
///
pub use self::homogeneous::classify_homogeneous_point_plane_with_policy;
/// Containment in the plane may produce the all-zero tuple.
///
pub use self::homogeneous::intersect_homogeneous_line_plane;
/// A zero common determinant prevents direct affine division.
///
pub use self::homogeneous::intersect_three_planes;
/// Parallel normals can produce a zero direction.
///
pub use self::homogeneous::intersect_two_planes;
/// Predicate signs depend on the orientation of the supplied coefficients.
///
pub use self::plane::Plane3;
/// The facts apply to the coefficients from which they were derived.
///
pub use self::plane::Plane3Facts;
/// Planar predicates borrow the same coordinates used for construction.
///
pub use self::point::Point2;
/// These facts describe the point before any displacement is taken.
///
pub use self::point::Point2Facts;
/// Plane and distance queries use a common spatial point representation.
///
pub use self::point::Point3;
/// A changed coordinate requires a new structural inspection.
///
pub use self::point::Point3Facts;
/// This view is available only when the coordinate scale can be shared.
///
pub use self::point::PointSharedScaleView;
