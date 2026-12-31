//! Orientation and lifted-circle/sphere predicate facade.
//!
//! Re-export the shared geometric point carriers, retained predicate records and
//! policy-taking implementations under concise operation names. Internal callers
//! also retain the explicit `*_with_policy` names; both paths refer to the same
//! implementation and do not introduce another dispatch or arithmetic kernel.

/// The same point can serve as an endpoint, turn query or lifted circle input.
///
pub use crate::geometry::Point2;
/// Spatial turns and lifted sphere tests use a common coordinate carrier.
///
pub use crate::geometry::Point3;
/// The lift multiplies the sum of squared query coordinates.
///
pub use crate::predicates::orient::Circle2Polynomial;
/// The ordered triple stays with its filters, even when the sites are collinear.
///
pub use crate::predicates::orient::Incircle2Evidence;
/// Retains the ordered rows and coefficients even for coplanar sites.
///
pub use crate::predicates::orient::Insphere3Evidence;
/// Only the fixed polynomial contributes to this scheduling information.
///
pub use crate::predicates::orient::LiftedPolynomialFacts;
/// The record alone cannot establish that the endpoints are distinct.
///
pub use crate::predicates::orient::Line2Orientation;
/// Unsupported coordinates leave the ordinary precision path available.
///
pub use crate::predicates::orient::Line2OrientationQuery;
/// Scheduling hints do not establish geometric nondegeneracy.
///
pub use crate::predicates::orient::PredicateFacts;
/// The lift uses the sum of squares of all three query coordinates.
///
pub use crate::predicates::orient::Sphere3Polynomial;
/// Uses the endpoints held by the line for every filter and fallback.
///
pub use crate::predicates::orient::classify_point_line_with_orientation_and_policy as classify_point_line_with_orientation;
/// Tests the borrowed query point against the retained endpoints.
///
pub use crate::predicates::orient::classify_point_line_with_orientation_and_query_and_policy as classify_point_line_with_orientation_and_query;
/// Coincident defining points can yield zero orientation for every query.
///
pub use crate::predicates::orient::classify_point_line_with_policy as classify_point_line;
/// Repeated or collinear defining points still yield polynomial coefficients.
///
pub use crate::predicates::orient::incircle2_evidence;
/// Evaluates a new query using the ordered rows carried by the evidence.
///
pub use crate::predicates::orient::incircle2d_with_evidence_and_policy as incircle2_with_evidence;
/// Reversing the defining triangle reverses the determinant sign.
///
pub use crate::predicates::orient::incircle2d_with_policy as incircle2;
/// The ordered vertices determine the polynomial even for a degenerate tetrahedron.
///
pub use crate::predicates::orient::insphere3_evidence;
/// The filters and rational fallback share the same ordered quadruple.
///
pub use crate::predicates::orient::insphere3d_with_evidence_and_policy as insphere3_with_evidence;
/// Permuting the defining rows by a single swap reverses the sign.
///
pub use crate::predicates::orient::insphere3d_with_policy as insphere3;
/// Reversing the line requires deriving evidence for the new order.
///
pub use crate::predicates::orient::line2_orientation;
/// The schedule remains associated with the point from which it was derived.
///
pub use crate::predicates::orient::line2_orientation_query;
/// A zero sign may also result from a repeated point.
///
pub use crate::predicates::orient::orient2d_with_policy as orient2;
/// The origin followed by the three standard basis points has negative orientation.
///
pub use crate::predicates::orient::orient3d_with_policy as orient3;
/// Keep explicit policy names for composing turns and lifted tests in batches.
pub(crate) use crate::predicates::orient::{
    classify_point_line_with_policy, incircle2d_with_policy, insphere3d_with_policy,
    orient2d_with_policy, orient3d_with_policy,
};
