//! Hyperreal-backed exact predicates with structural Real awareness.
//!
//! `hyperlimit` is intentionally positioned between Real semantics and
//! application geometry code. It asks `hyperreal::Real` for facts such as known
//! sign, exact zero, rational structure, and refinement capability before
//! escalating a predicate.
//!
//! Under [`PredicatePolicy::STRICT`], a decided predicate has an exact or
//! certified decision path; input expressions need not be eagerly canonicalized.
//! Structural facts, predicate filters, exact arithmetic and scalar refinement
//! may establish a result. Cases beyond the enabled capabilities return explicit
//! [`PredicateOutcome::Unknown`].
//!
//! [`PredicatePolicy::APPROXIMATE_512`] additionally permits a qualified terminal
//! after the shared sign resolver's certification attempts fail. Its enclosure
//! rule may report zero without proving equality, so retain [`Certainty`] with
//! the value. Selecting this policy does not make already-certified results
//! approximate. [`Escalation`] records dispatch metadata, separately from the
//! decision's certainty. Neither field certifies input topology or source fidelity.
//!
//! Most root exports use concise operation names for policy-taking internal
//! functions. Retained facts and reports let geometric consumers reuse evidence;
//! each operation's own input and evidence-validation contract still applies.
//! The fixed refinement precision is not a total work, memory or cancellation
//! budget, and Unknown is not a proof of mathematical undecidability.
//!
//! The default `std` feature supplies standard-error integration. `parallel`
//! enables Rayon batch entry points, `dispatch-trace` enables shared scalar and
//! predicate instrumentation, and `serde` supports [`PredicateRefinement`] and
//! forwards serialization to the scalar and lattice dependencies.
//! Disabling default features does not declare
//! this crate `no_std`. For internal helper documentation, build with
//! `cargo doc -p hyperlimit --no-deps --document-private-items`;
//! test-only modules still require a separate source review.

/// Feature-gated dispatch event recording, shared with Hyperreal.
mod trace;
/// Expose the selected event recorder to predicate and construction modules.
pub(crate) use trace::trace_dispatch;

/// Serial and optionally parallel predicate batches and their case records.
mod batch;
/// Geometric relation vocabulary and convenience queries over decided values.
mod classify;
/// Static-message predicate diagnostics, separate from unresolved outcomes.
pub mod error;
/// Geometric inputs, retained facts and construction helpers for predicates.
mod geometry;
/// Orientation and lifted-circle/sphere predicate facade.
mod orient;
/// Plane classification and retained-evidence facade.
mod plane;
/// Signs, local outcome receipts, policy choices and dispatch metadata.
mod predicate;
/// Geometric predicate implementations grouped by mathematical operation.
mod predicates;
/// Scalar sign conversion and traced arithmetic adapters.
mod real;
/// Ordered sign resolution, composite policy replay and structural term filters.
mod resolve;
#[cfg(test)]
/// Shared symbolic fixtures for private regression tests.
mod test_support;

/// Carries the scalar sign proof consulted before predicate escalation, or an unresolved result.
///
pub use hyperreal::CertifiedRealSign;
/// Summarizes known restrictions on applying scalar functions to a coordinate.
///
pub use hyperreal::DomainFacts;
/// Separates established domain membership, exclusion and missing information.
///
pub use hyperreal::DomainStatus;
/// Records whether structural inspection recognizes a constant expression.
///
pub use hyperreal::ExpressionDegree;
/// Guides arithmetic selection using the cost class of a stored rational.
///
pub use hyperreal::RationalStorageClass;
/// Represents exact predicate inputs, including symbolic values whose signs can remain unknown.
///
pub use hyperreal::Real;
/// Describes the denominator structure available to a shared rational kernel.
///
pub use hyperreal::RealExactSetDenominatorKind;
/// Groups binary denominator shifts for choosing a fixed-width arithmetic path.
///
pub use hyperreal::RealExactSetDyadicExponentClass;
/// Summarizes sign information shared across inputs for predicate scheduling.
///
pub use hyperreal::RealExactSetSignPattern;
/// Identifies how Hyperreal established a sign used by a predicate.
///
pub use hyperreal::RealSignCertificate;
/// Tracks categories of symbolic input for choosing a decision path.
///
pub use hyperreal::SymbolicDependencyMask;
/// Identifies recognized zero and signed units for short arithmetic paths.
///
pub use hyperreal::ZeroOneMinusOneStatus;

/// Supplies a center, squared radius and two points on an infinite line.
///
pub use batch::CircleLine2Case;
/// Pairs a center and squared radius with both endpoints of a closed segment.
///
pub use batch::CircleSegment2Case;
/// Places the query last after the ordered triple defining the lifted determinant.
///
pub use batch::Incircle2dCase as Incircle2Case;
/// Supplies four ordered sphere inputs followed by the point to test.
///
pub use batch::Insphere3dCase as Insphere3Case;
/// Orders the two directed line endpoints before the planar query.
///
pub use batch::Orient2dCase as Orient2Case;
/// Orders the three plane inputs before the spatial query.
///
pub use batch::Orient3dCase as Orient3Case;
/// Pairs a query point with explicit normal and offset coefficients.
///
pub use batch::PointPlaneCase;
/// Places the ray origin and direction before the triangle vertices.
///
pub use batch::RayTriangle3IntersectionCase;
/// Groups four endpoints into two successive closed segments in space.
///
pub use batch::Segment3IntersectionCase;
/// Places both segment endpoints before the three triangle vertices.
///
pub use batch::SegmentTriangle3IntersectionCase;
#[cfg(feature = "parallel")]
/// Schedules independent infinite-line tests on Rayon and restores case order.
///
pub use batch::classify_circle_line2_batch_parallel_with_policy as classify_circle_line2_batch_parallel;
/// Returns one relation per infinite line, retaining degenerate and unknown outcomes.
///
pub use batch::classify_circle_line2_batch_with_policy as classify_circle_line2_batch;
#[cfg(feature = "parallel")]
/// Preserves input order across parallel tests of closed segments and circles.
///
pub use batch::classify_circle_segment2_batch_parallel_with_policy as classify_circle_segment2_batch_parallel;
/// Tests each closed segment against its circle and retains the input order.
///
pub use batch::classify_circle_segment2_batch_with_policy as classify_circle_segment2_batch;
#[cfg(feature = "parallel")]
/// Returns directed line sides in case order across Rayon workers.
///
pub use batch::classify_point_line_batch_parallel_with_policy as classify_point_line_batch_parallel;
/// Locates each third point relative to the directed line through the first two.
///
pub use batch::classify_point_line_batch_with_policy as classify_point_line_batch;
#[cfg(feature = "parallel")]
/// Tests queries against ordered plane triples in parallel with per-case certainty.
///
pub use batch::classify_point_oriented_plane_batch_parallel_with_policy as classify_point_oriented_plane_batch_parallel;
/// Uses each ordered triple to classify the fourth point with its own receipt.
///
pub use batch::classify_point_oriented_plane_batch_with_policy as classify_point_oriented_plane_batch;
#[cfg(feature = "parallel")]
/// Applies one policy to explicit plane equations in parallel, retaining case order.
///
pub use batch::classify_point_plane_batch_parallel_with_policy as classify_point_plane_batch_parallel;
/// Evaluates explicit plane equations in order, preserving unresolved cases.
///
pub use batch::classify_point_plane_batch_with_policy as classify_point_plane_batch;
#[cfg(feature = "parallel")]
/// Keeps each ray outcome at its input index across parallel triangle tests.
///
pub use batch::classify_ray_triangle3_intersection_batch_parallel_with_policy as classify_ray_triangle3_intersection_batch_parallel;
/// Classifies rays from origins and direction vectors, keeping coplanar outcomes.
///
pub use batch::classify_ray_triangle3_intersection_batch_with_policy as classify_ray_triangle3_intersection_batch;
#[cfg(feature = "parallel")]
/// Runs closed segment and triangle queries in parallel without filtering unknowns.
///
pub use batch::classify_segment_triangle3_intersection_batch_parallel_with_policy as classify_segment_triangle3_intersection_batch_parallel;
/// Retains one outcome per closed segment and triangle pair in input order.
///
pub use batch::classify_segment_triangle3_intersection_batch_with_policy as classify_segment_triangle3_intersection_batch;
#[cfg(feature = "parallel")]
/// Keeps spatial segment pairs in input order across parallel classifications.
///
pub use batch::classify_segment3_intersection_batch_parallel_with_policy as classify_segment3_intersection_batch_parallel;
/// Distinguishes skew and coplanar separation for each spatial segment pair.
///
pub use batch::classify_segment3_intersection_batch_with_policy as classify_segment3_intersection_batch;
#[cfg(feature = "parallel")]
/// Runs oriented circle tests on Rayon with a separate outcome per query.
///
pub use batch::incircle2d_batch_parallel_with_policy as incircle2_batch_parallel;
/// Keeps an oriented lifted sign or an unresolved outcome for each planar quadruple.
///
pub use batch::incircle2d_batch_with_policy as incircle2_batch;
#[cfg(feature = "parallel")]
/// Runs lifted sphere tests in parallel, preserving defining-point order and query order.
///
pub use batch::insphere3d_batch_parallel_with_policy as insphere3_batch_parallel;
/// Returns raw lifted determinant outcomes for ordered groups of five points.
///
pub use batch::insphere3d_batch_with_policy as insphere3_batch;
#[cfg(feature = "parallel")]
/// Returns planar turn signs in input order across parallel evaluations.
///
pub use batch::orient2d_batch_parallel_with_policy as orient2_batch_parallel;
/// Computes signed turns in order under one policy, retaining individual certainty.
///
pub use batch::orient2d_batch_with_policy as orient2_batch;
#[cfg(feature = "parallel")]
/// Applies one policy to spatial orientation tests on Rayon, retaining each receipt.
///
pub use batch::orient3d_batch_parallel_with_policy as orient3_batch_parallel;
/// Keeps a separate signed volume decision for each ordered quadruple.
///
pub use batch::orient3d_batch_with_policy as orient3_batch;
/// Distinguishes separation, contact and overlap of closed rectangles.
///
pub use classify::Aabb2Intersection;
/// Locates a planar point with a separate label for the rectangle boundary.
///
pub use classify::Aabb2PointLocation;
/// Summarizes axis interval comparisons for two closed spatial boxes.
///
pub use classify::Aabb3Intersection;
/// Separates box boundary membership from strict interior membership.
///
pub use classify::Aabb3PointLocation;
/// Compares the nearest box distance with the ball radius, including equality.
///
pub use classify::AabbSphereIntersection;
/// Distinguishes a collapsed line definition from ordinary circle contact.
///
pub use classify::CircleLineRelation;
/// Classifies segment contact by distance, including endpoints on the circle.
///
pub use classify::CircleSegmentRelation;
/// Records separation, endpoint contact or overlap even for singleton intervals.
///
pub use classify::ClosedIntervalIntersection;
/// Describes membership under the caller's convexity and orientation assumptions.
///
pub use classify::ConvexPointLocation;
/// Labels the common solution set of closed nonpositive plane inequalities.
///
pub use classify::HalfspaceFeasibility;
/// Interprets an ordered planar turn as right, on or left.
///
pub use classify::LineSide;
/// Reports whether box extrema lie strictly on one side or meet the plane.
///
pub use classify::PlaneAabbRelation;
/// Distinguishes endpoint contact, crossing and a segment wholly in the plane.
///
pub use classify::PlaneSegmentRelation;
/// Interprets the signed plane expression relative to zero.
///
pub use classify::PlaneSide;
/// Separates splitting and boundary contact from full triangle coplanarity.
///
pub use classify::PlaneTriangleRelation;
/// Distinguishes collinear extension points from segment endpoints and interior.
///
pub use classify::PointSegmentLocation;
/// Separates coplanarity from isolated ray contact and disjointness.
///
pub use classify::RayTriangleIntersection;
/// Records which ordered endpoint or interval portion contains the value.
///
pub use classify::RealIntervalLocation;
/// Summarizes cyclic turn consistency without establishing ring simplicity.
///
pub use classify::RingConvexity;
/// Separates edge contact from the inside and outside parity classes.
///
pub use classify::RingPointLocation;
/// Distinguishes skew separation from coplanar segment relations.
///
pub use classify::Segment3Intersection;
/// Separates proper crossings from endpoint and collinear contact in the plane.
///
pub use classify::SegmentIntersection;
/// Distinguishes proper hits and boundary contact from the coplanar case.
///
pub use classify::SegmentTriangleIntersection;
/// Compares center separation with the sum of radii for closed balls.
///
pub use classify::SphereIntersection;
/// Locates a query by its radial distance from the given center.
///
pub use classify::SpherePointLocation;
/// Reports conservative plane separation from retained directional bounds.
///
pub use classify::SupportDopPlaneRelation;
/// Separates proved slab exclusion from possible overlap of the enclosed shapes.
///
pub use classify::SupportDopRelation;
/// Distinguishes face, edge and vertex contact and flags degenerate tetrahedra.
///
pub use classify::TetrahedronLocation;
/// Separates off-plane points from in-plane triangle locations and degeneracy.
///
pub use classify::Triangle3Location;
/// Distinguishes vertex and edge contact from planar triangle interior.
///
pub use classify::TriangleLocation;
/// Separates coplanar contact and overlap from spatial intersections and degeneracy.
///
pub use classify::TriangleTriangleIntersection;
/// Summarizes known zero extents independently of corner order.
///
pub use geometry::Aabb2Facts;
/// Selects a planar coordinate for displacement and extent queries.
///
pub use geometry::CoordinateAxis2;
/// Carries direction and moment even when two planes fail to determine an affine line.
///
pub use geometry::HomogeneousLine3;
/// Retains the common weight for incidence tests before affine division.
///
pub use geometry::HomogeneousPoint3;
/// Summarizes coefficient structure for repeated plane evaluations.
///
pub use geometry::Plane3Facts;
/// Records which coordinate differences can already be proved zero.
///
pub use geometry::Point2DisplacementFacts;
/// Describes planar coordinate structure for predicate scheduling.
///
pub use geometry::Point2Facts;
/// Summarizes the three coordinate inputs used by spatial filters.
///
pub use geometry::Point3Facts;
/// Borrows coordinates with a checked common denominator.
///
pub use geometry::PointSharedScaleView;
/// Caches displacement information for repeated segment queries.
///
pub use geometry::Segment2Facts;
/// Records edge support and structural zeros in a planar orientation determinant.
///
pub use geometry::Triangle2Facts;
/// Identifies a local vertex pair when querying triangle facts.
///
pub use geometry::TriangleEdge2;
/// Inspects two corners for zero extents without sorting them.
///
pub use geometry::aabb2_facts;
/// Tests plane incidence at arbitrary homogeneous weight, including zero.
///
pub use geometry::classify_homogeneous_point_plane_with_policy as classify_homogeneous_point_plane;
/// Constructs a homogeneous intersection tuple without requiring a finite crossing.
///
pub use geometry::intersect_homogeneous_line_plane;
/// Uses signed minors to retain a common weight even for dependent planes.
///
pub use geometry::intersect_three_planes;
/// Builds a direction and moment from plane coefficients without checking rank.
///
pub use geometry::intersect_two_planes;
/// Inspects the zero structure of the difference between two planar points.
///
pub use geometry::point2_displacement_facts;
/// Collects endpoint displacement facts without making an incidence decision.
///
pub use geometry::segment2_facts;
/// Summarizes three edge displacements and their role in the orientation test.
///
pub use geometry::triangle2_facts;
/// Borrows the linear, lifted and constant terms used in a circle query.
///
pub use orient::Circle2Polynomial;
/// Retains a polynomial and optional filters tied to an ordered planar triple.
///
pub use orient::Incircle2Evidence;
/// Caches lifted coefficients and filter data for repeated queries on one quadruple.
///
pub use orient::Insphere3Evidence;
/// Describes coefficient structure for evaluating a fixed lifted determinant.
///
pub use orient::LiftedPolynomialFacts;
/// Stores filters for one ordered endpoint pair, leaving source tracking to the caller.
///
pub use orient::Line2Orientation;
/// Caches a possible fixed-width path for one unchanged planar point.
///
pub use orient::Line2OrientationQuery;
/// Supplies exact planar coordinates to orientation and distance predicates.
///
pub use orient::Point2;
/// Carries spatial coordinates for incidence, orientation and distance queries.
///
pub use orient::Point3;
/// Summarizes the fixed inputs of a reusable predicate independently of its query.
///
pub use orient::PredicateFacts;
/// Exposes borrowed coefficients for evaluating the lifted spatial query row.
///
pub use orient::Sphere3Polynomial;
/// Maps a directed planar turn to a side while preserving its certainty.
///
pub use orient::classify_point_line;
/// Reuses filters associated with the same ordered line endpoints.
///
pub use orient::classify_point_line_with_orientation;
/// Uses retained schedules for both the directed line and the unchanged query point.
///
pub use orient::classify_point_line_with_orientation_and_query;
/// Tests an oriented circumcircle with positive inside sign for counterclockwise input.
///
pub use orient::incircle2;
/// Expands the lifted determinant for future queries without constructing a center.
///
pub use orient::incircle2_evidence;
/// Evaluates new points against the same ordered triple used to prepare the evidence.
///
pub use orient::incircle2_with_evidence;
/// Returns the oriented lifted sign for a query after four sphere inputs.
///
pub use orient::insphere3;
/// Prepares five coefficients for repeated sphere tests without division.
///
pub use orient::insphere3_evidence;
/// Reuses evidence that the caller must associate with the original ordered quadruple.
///
pub use orient::insphere3_with_evidence;
/// Builds filters for a directed line without requiring distinct endpoints.
///
pub use orient::line2_orientation;
/// Prepares one planar point for reuse across line-side tests.
///
pub use orient::line2_orientation_query;
/// Derives the line filters afresh while trusting the supplied fixed-input facts.
///
pub use orient::line2_orientation_with_facts;
/// Returns a positive sign for counterclockwise triples and retains unresolved turns.
///
pub use orient::orient2;
/// Signs the determinant of the first three points translated by the fourth.
///
pub use orient::orient3;
/// Owns the explicit plane and filters derived from an ordered point triple.
///
pub use plane::OrientedPlane3Evidence;
/// Defines a signed linear expression with a possibly unnormalized normal.
///
pub use plane::Plane3;
/// Caches filters and facts for one unchanged set of plane coefficients.
///
pub use plane::Plane3Evidence;
/// Records support corners and extremal evaluations behind a box classification.
///
pub use plane::PlaneAabbReport;
/// Identifies inconsistencies in the retained extrema or their replay.
///
pub use plane::PlaneAabbReportValidationError;
/// Combines triangle vertex sides, treating one-sided contact as straddling.
///
pub use plane::TrianglePlaneRelation;
/// Stores optional vertex sides and a relation without per-vertex certainty.
///
pub use plane::TrianglePlaneReport;
/// Identifies a side reduction or source replay mismatch.
///
pub use plane::TrianglePlaneReportValidationError;
/// Classifies a closed box from the range of a plane expression.
///
pub use plane::classify_plane_aabb3;
/// Retains the corner selection and evaluations used to test box separation.
///
pub use plane::classify_plane_aabb3_report;
/// Tests endpoint sides to distinguish crossing from contact and coplanarity.
///
pub use plane::classify_plane_segment;
/// Combines three vertex decisions to separate boundary contact from splitting.
///
pub use plane::classify_plane_triangle;
/// Maps the ordered spatial orientation sign directly to a plane side.
///
pub use plane::classify_point_oriented_plane;
/// Tests a point using a prepared plane derived from an ordered vertex triple.
///
pub use plane::classify_point_oriented_plane_with_evidence;
/// Signs the explicit normal dot product plus offset under the given policy.
///
pub use plane::classify_point_plane;
/// Uses retained filters whose source coefficients must still match the plane.
///
pub use plane::classify_point_plane_with_evidence;
/// Summarizes three orientation queries, discarding individual certainty receipts.
///
pub use plane::classify_triangle_against_oriented_plane;
/// Constructs the plane with the negated edge cross product to match spatial orientation.
///
pub use plane::oriented_plane3_evidence;
/// Prepares filters and structural data without checking that the normal is nonzero.
///
pub use plane::plane3_evidence;
/// Combines the three side labels, returning unknown if any side is missing.
///
pub use plane::triangle_plane_relation_from_sides;
/// Distinguishes exact and certified filter decisions from approximate terminals.
///
pub use predicate::Certainty;
/// Suggests an evaluation path based on geometry without establishing a sign.
///
pub use predicate::DeterminantScheduleHint;
/// Indicates the reported decision stage independently of numerical certainty.
///
pub use predicate::Escalation;
/// Identifies the determinant method chosen for exact evaluation.
///
pub use predicate::ExactPredicateKernel;
/// Carries a decision with local certainty and stage or an unresolved request.
///
pub use predicate::PredicateOutcome;
/// Controls whether an approximate terminal may follow certification attempts.
///
pub use predicate::PredicatePolicy;
/// Keeps the capability and stage together when an operation needs a decision.
///
pub use predicate::PredicateRefinement;
/// Describes what an unresolved predicate may need to proceed.
///
pub use predicate::RefinementNeed;
/// Labels the three sign classes, with zero requiring a certified receipt to prove equality.
///
pub use predicate::Sign;
/// Distinguishes available sign information from an unresolved scalar sign.
///
pub use predicate::SignKnowledge;
/// Includes rectangle edge and corner contact after ordering each axis.
///
pub use predicates::aabb::aabb2s_intersect_with_policy as aabb2s_intersect;
/// Includes touching boxes and collapsed axes while retaining uncertainty.
///
pub use predicates::aabb::aabb3s_intersect_with_policy as aabb3s_intersect;
/// Compares rectangle extents after collecting structural facts for both inputs.
///
pub use predicates::aabb::classify_aabb2_intersection_with_policy as classify_aabb2_intersection;
/// Skips structural scans and decides dimension from the corners, ignoring snapshot values.
///
pub use predicates::aabb::classify_aabb2_intersection_with_policy_and_facts as classify_aabb2_intersection_with_facts;
/// Orders spatial box corners per axis and includes lower-dimensional contact.
///
pub use predicates::aabb::classify_aabb3_intersection_with_policy as classify_aabb3_intersection;
/// Separates rectangle boundary from interior with either ordering of the corners.
///
pub use predicates::aabb::classify_point_aabb2_with_policy as classify_point_aabb2;
/// Locates a spatial query after normalizing each pair of box coordinates.
///
pub use predicates::aabb::classify_point_aabb3_with_policy as classify_point_aabb3;
/// Checks inclusive rectangle overlap on borrowed, already ordered bounds.
///
pub use predicates::aabb::ordered_aabb2s_intersect_coordinates_with_policy as ordered_aabb2s_intersect_coordinates;
/// Checks nesting of two closed boxes whose axis bounds must already be ordered.
///
pub use predicates::aabb::ordered_aabb3_contains_with_policy as ordered_aabb3_contains;
/// Tests closed spatial boxes directly from preordered coordinate arrays.
///
pub use predicates::aabb::ordered_aabb3s_intersect_coordinates_with_policy as ordered_aabb3s_intersect_coordinates;
/// Tests contact or overlap of two boxes given ordered minimum and maximum points.
///
pub use predicates::aabb::ordered_aabb3s_intersect_with_policy as ordered_aabb3s_intersect;
/// Includes rectangle edges in membership and accepts reversed corners.
///
pub use predicates::aabb::point_in_aabb2_with_policy as point_in_aabb2;
/// Tests closed box membership including collapsed coordinate intervals.
///
pub use predicates::aabb::point_in_aabb3_with_policy as point_in_aabb3;
/// Uses preordered planar coordinates for an inclusive membership decision.
///
pub use predicates::aabb::point_in_ordered_aabb2_coordinates_with_policy as point_in_ordered_aabb2_coordinates;
/// Requires strict membership only along axes with positive extent.
///
pub use predicates::aabb::point_in_ordered_aabb3_relative_interior_with_policy as point_in_ordered_aabb3_relative_interior;
/// Tests the inclusive coordinate bounds of three vertices as a preliminary filter.
///
pub use predicates::aabb::point_in_triangle2_aabb_with_policy as point_in_triangle2_aabb;
/// Combines plane tests using the nonpositive side of every constraint.
///
pub use predicates::convex::classify_point_convex_planes3_with_policy as classify_point_convex_planes3;
/// Uses signed area and cyclic edge turns for a consistently ordered convex boundary.
///
pub use predicates::convex::classify_point_convex_polygon2_with_policy as classify_point_convex_polygon2;
/// Specifies which two coordinates survive planar reduction.
///
pub use predicates::coplanar::CoplanarProjection;
/// Retains projected contact labels without the original predicate receipts.
///
pub use predicates::coplanar::CoplanarTriangleClassification;
/// Summarizes projected edge and vertex contact under a coplanarity assumption.
///
pub use predicates::coplanar::CoplanarTriangleRelation;
/// Reports inconsistent retained labels or a mismatch on replay.
///
pub use predicates::coplanar::CoplanarTriangleValidationError;
/// Labels spatial collinearity with certainty supplied by the enclosing outcome.
///
pub use predicates::coplanar::TriangleDegeneracy;
/// Orders nonzero planar directions by counterclockwise turn from a reference.
///
pub use predicates::coplanar::ccw_projected_turn_less_with_policy as ccw_projected_turn_less;
/// Chooses the first nonzero projected turn, skipping unresolved planes.
///
pub use predicates::coplanar::choose_coplanar_projection_with_policy as choose_coplanar_projection;
/// Reduces contacts for triangles already known to lie in one plane.
///
pub use predicates::coplanar::classify_coplanar_triangle_points_with_policy as classify_coplanar_triangle_points;
/// Looks up two coplanar triangles and reports unknown for invalid indices.
///
pub use predicates::coplanar::classify_coplanar_triangles_with_policy as classify_coplanar_triangles;
/// Tests only the chosen projection of the query against the projected triangle.
///
pub use predicates::coplanar::classify_point_projected_triangle3_with_policy as classify_point_projected_triangle3;
/// Looks for a nonzero turn among the three coordinate projections.
///
pub use predicates::coplanar::classify_triangle3_degeneracy_with_policy as classify_triangle3_degeneracy;
/// Combines supplied contact labels with overlap taking priority over touch.
///
pub use predicates::coplanar::derive_coplanar_triangle_relation;
/// Interpolates in space at a projected crossing without enforcing segment bounds.
///
pub use predicates::coplanar::intersect_segment_with_projected_line3_with_policy as intersect_segment_with_projected_line3;
/// Averages spatial coordinates using an exact rational half.
///
pub use predicates::coplanar::midpoint3;
/// Constructs the signed planar determinant before any sign decision.
///
pub use predicates::coplanar::orient2d_value;
/// Drops one coordinate while retaining the other two exactly.
///
pub use predicates::coplanar::project_point3;
/// Projects three vertices in order even if the image collapses.
///
pub use predicates::coplanar::project_triangle3;
/// Forms an affine parameter from two projected line determinants.
///
pub use predicates::coplanar::projected_line_parameter3_with_policy as projected_line_parameter3;
/// Conditionally negates doubled projected area, discarding comparison certainty.
///
pub use predicates::coplanar::projected_polygon_area2_abs_value_with_policy as projected_polygon_area2_abs_value;
/// Signs the doubled shoelace area in the selected coordinate plane.
///
pub use predicates::coplanar::projected_polygon_area2_sign_with_policy as projected_polygon_area2_sign;
/// Computes a signed doubled area expression without deciding its sign.
///
pub use predicates::coplanar::projected_polygon_area2_value;
/// Recovers a candidate affine parameter from one usable projected coordinate.
///
pub use predicates::coplanar::projected_segment_parameter3_with_policy as projected_segment_parameter3;
/// Forms an unnormalized planar displacement from spatial endpoints.
///
pub use predicates::coplanar::projected_vector3;
/// Compares a squared radius with the squared distance to the closest box point.
///
pub use predicates::distance::classify_aabb3_sphere_intersection_with_policy as classify_aabb3_sphere_intersection;
/// Tests infinite-line contact using a squared radius and handles coincident inputs.
///
pub use predicates::distance::classify_circle_line2_with_policy as classify_circle_line2;
/// Uses endpoint distances to classify segment contact with a circle boundary.
///
pub use predicates::distance::classify_circle_segment2_with_policy as classify_circle_segment2;
/// Compares the query's squared radial distance with a supplied squared radius.
///
pub use predicates::distance::classify_point_sphere3_with_policy as classify_point_sphere3;
/// Tests two closed balls using their radii and returns unknown for negative input.
///
pub use predicates::distance::classify_sphere3_intersection_with_policy as classify_sphere3_intersection;
/// Scales a squared threshold by the direction norm squared for a spatial line.
///
pub use predicates::distance::compare_point_line3_distance_squared_with_policy as compare_point_line3_distance_squared;
/// Compares a squared plane evaluation with a threshold scaled by the normal.
///
pub use predicates::distance::compare_point_plane_distance_squared_with_policy as compare_point_plane_distance_squared;
/// Selects endpoint or interior distance before testing a planar squared threshold.
///
pub use predicates::distance::compare_point_segment2_distance_squared_with_policy as compare_point_segment2_distance_squared;
/// Includes endpoints and collapsed segments in a spatial distance comparison.
///
pub use predicates::distance::compare_point_segment3_distance_squared_with_policy as compare_point_segment3_distance_squared;
/// Compares the distance to a closed triangle against a squared threshold.
///
pub use predicates::distance::compare_point_triangle3_distance_squared_with_policy as compare_point_triangle3_distance_squared;
/// Orders two planar distances from one anchor using only squared quantities.
///
pub use predicates::distance::compare_point2_distance_squared_with_policy as compare_point2_distance_squared;
/// Orders two spatial distances from the same point without taking square roots.
///
pub use predicates::distance::compare_point3_distance_squared_with_policy as compare_point3_distance_squared;
/// Describes a closed intersection of directional slabs that may be unbounded.
///
pub use predicates::dop::SupportDop3;
/// Retains the visited slab prefix used for a conservative box decision.
///
pub use predicates::dop::SupportDopAabb3Report;
/// Pairs one directional slab with the selected projection interval of a query box.
///
pub use predicates::dop::SupportDopAabb3SlabReport;
/// Describes conflicts between box report fields or with replayed source data.
///
pub use predicates::dop::SupportDopAabb3ValidationError;
/// Defines an integer projection whose scale also sets the units of its bounds.
///
pub use predicates::dop::SupportDopAxis3;
/// Records the claimed reason for a margin on directional bounds.
///
pub use predicates::dop::SupportDopExpansionKind;
/// Associates one declared margin in projection units with the slab set.
///
pub use predicates::dop::SupportDopExpansionReport;
/// Keeps the feasibility systems behind a plane test on directional bounds.
///
pub use predicates::dop::SupportDopPlane3Report;
/// Identifies inconsistent feasibility records or failures of plane report replay.
///
pub use predicates::dop::SupportDopPlane3ValidationError;
/// Counts rebuilt, extended and unchanged directions after updating support points.
///
pub use predicates::dop::SupportDopRefreshReport;
/// Describes rejected directional inputs or inconsistent support witnesses.
///
pub use predicates::dop::SupportDopValidationError;
/// Bounds one unnormalized projection between two inclusive limits.
///
pub use predicates::dop::SupportSlab3;
/// Stores an indexed point copy and projection for checking a claimed extremum.
///
pub use predicates::dop::SupportWitness3;
/// Pairs directional bounds with source witnesses and declared expansion metadata.
///
pub use predicates::dop::WitnessedSupportDop3;
/// Retains both extremal point records along one integer direction.
///
pub use predicates::dop::WitnessedSupportSlab3;
/// Selects directional bounds from points and keeps the construction outcome.
///
pub use predicates::dop::support_dop3_from_points_with_policy as support_dop3_from_points;
/// Legacy zero-margin construction returning field diagnostics without the witness-selection receipt.
///
#[expect(deprecated, reason = "one-release compatibility re-export")]
pub use predicates::dop::witnessed_support_dop3_from_points_with_policy as witnessed_support_dop3_from_points;
/// Tries a ball sign test whose returned decision may still be approximate.
///
pub use predicates::filters::certified_ball_sign_with_policy as certified_ball_sign;
/// Looks for a uniform sign at both endpoints under the selected policy.
///
pub use predicates::filters::certified_interval_sign_with_policy as certified_interval_sign;
/// Reports uncertainty for an invalid ball radius and preserves sign qualification.
///
pub use predicates::filters::classify_ball_sign_with_policy as classify_ball_sign;
/// Pairs a feasibility claim with available witness or contradiction data.
///
pub use predicates::halfspace::HalfspaceFeasibilityReport;
/// Stores multipliers for checking a contradiction among plane inequalities.
///
pub use predicates::halfspace::HalfspaceInfeasibilityCertificate;
/// Searches for feasible points using the origin and active plane subsets.
///
pub use predicates::halfspace::classify_halfspace_feasibility3_with_policy as classify_halfspace_feasibility3;
/// Orders both endpoint pairs before testing interval separation or contact.
///
pub use predicates::interval::classify_closed_interval_intersection_with_policy as classify_closed_interval_intersection;
/// Locates a scalar relative to sorted bounds, identifying endpoint equality.
///
pub use predicates::interval::classify_real_closed_interval_with_policy as classify_real_closed_interval;
/// Includes isolated points of contact in closed interval intersection.
///
pub use predicates::interval::closed_intervals_intersect_with_policy as closed_intervals_intersect;
/// Accepts either bound order and includes equality with either endpoint.
///
pub use predicates::interval::real_in_closed_interval_with_policy as real_in_closed_interval;
/// Tests for a nonzero orientation of a full simplex while preserving certainty.
///
pub use predicates::nd::affine_independent_d_with_policy as affine_independent_d;
/// Signs a lifted determinant for an ordered simplex followed by a query point.
///
pub use predicates::nd::insphere_d_with_policy as insphere_d;
/// Uses differences from the first vertex as columns in arbitrary dimension.
///
pub use predicates::nd::orient_d_with_policy as orient_d;
/// Uses a shared rational path when available to decide two scalar signs.
///
pub use predicates::order::classify_real_sign_pair_with_policy as classify_real_sign_pair;
/// Resolves a scalar sign under the chosen escalation policy.
///
pub use predicates::order::classify_real_sign_with_policy as classify_real_sign;
/// Compares x before y and stops on an unresolved first comparison.
///
pub use predicates::order::compare_point2_lexicographic_with_policy as compare_point2_lexicographic;
/// Orders coordinates by x, then y, then z while preserving uncertainty.
///
pub use predicates::order::compare_point3_lexicographic_with_policy as compare_point3_lexicographic;
/// Orders scalar values with explicit certainty or an unresolved outcome.
///
pub use predicates::order::compare_reals_with_policy as compare_reals;
/// Tests both planar coordinates for equality under the chosen policy.
///
pub use predicates::order::point2_equal_with_policy as point2_equal;
/// Decides spatial coordinate equality with the comparison qualification attached.
///
pub use predicates::order::point3_equal_with_policy as point3_equal;
/// Checks bound order before restricting a scalar and reports unknown for reversed bounds.
///
pub use predicates::order::real_clamp_with_policy as real_clamp;
/// Tests whether the left value is at least the right, preserving uncertainty.
///
pub use predicates::order::real_ge_with_policy as real_ge;
/// Tests whether the left value is at most the right, preserving uncertainty.
///
pub use predicates::order::real_le_with_policy as real_le;
/// Borrows the greater value, choosing the left reference on a decided tie.
///
pub use predicates::order::real_max_with_policy as real_max;
/// Borrows the lesser value, choosing the left reference on a decided tie.
///
pub use predicates::order::real_min_with_policy as real_min;
/// Requires a nonzero decision before division and retains its qualification.
///
pub use predicates::order::reciprocal_real_with_policy as reciprocal_real;
/// Summarizes cyclic edge structure alongside area and turn information.
///
pub use predicates::ring::Ring2Facts;
/// Separates shoelace and local turn outcomes from structural counts.
///
pub use predicates::ring::Ring2Report;
/// Records boundary and crossing decisions for one visited ring edge.
///
pub use predicates::ring::RingEvenOddEdgeReport;
/// Retains the visited edges supporting a parity classification.
///
pub use predicates::ring::RingEvenOddReport;
/// Identifies inconsistent parity metadata or a mismatch on source replay.
///
pub use predicates::ring::RingEvenOddValidationError;
/// Borrows a cyclic walk for qualified turn decisions and structural reports.
///
pub use predicates::ring::RingView;
/// Checks indices before retaining the edge decisions for a parity query.
///
pub use predicates::ring::classify_point_indexed_ring_even_odd_report_with_policy as classify_point_indexed_ring_even_odd_report;
/// Classifies by parity in index order, returning unknown for invalid references.
///
pub use predicates::ring::classify_point_indexed_ring_even_odd_with_policy as classify_point_indexed_ring_even_odd;
/// Keeps the boundary and crossing decisions separately from their outer receipt.
///
pub use predicates::ring::classify_point_ring_even_odd_report_with_policy as classify_point_ring_even_odd_report;
/// Tests each edge for boundary contact before counting ray crossings.
///
pub use predicates::ring::classify_point_ring_even_odd_with_policy as classify_point_ring_even_odd;
/// Checks vertex references before signing the indexed shoelace sum.
///
pub use predicates::ring::indexed_ring_area_sign_with_policy as indexed_ring_area_sign;
/// Distinguishes invalid indices from undecided local turns.
///
pub use predicates::ring::indexed_ring_convexity_with_policy as indexed_ring_convexity;
/// Summarizes an ordered index sequence only after validating every reference.
///
pub use predicates::ring::indexed_ring2_facts_with_policy as indexed_ring2_facts;
/// Includes boundary points and preserves invalid-index uncertainty.
///
pub use predicates::ring::point_in_indexed_ring_even_odd_with_policy as point_in_indexed_ring_even_odd;
/// Converts parity and boundary contact to inclusive membership with its receipt.
///
pub use predicates::ring::point_in_ring_even_odd_with_policy as point_in_ring_even_odd;
/// Signs twice the oriented area, allowing a repeated closing point.
///
pub use predicates::ring::ring_area_sign_with_policy as ring_area_sign;
/// Examines local turns without checking the ring for self-intersections.
///
pub use predicates::ring::ring_convexity_with_policy as ring_convexity;
/// Collects raw cyclic edge counts and policy-dependent ring summaries.
///
pub use predicates::ring::ring2_facts_with_policy as ring2_facts;
/// Uses an admissible turn outcome supplied for the same segment and query.
///
pub use predicates::segment::classify_point_segment_with_known_orientation_and_policy as classify_point_segment_with_known_orientation;
/// Classifies segment contact using filters for the original ordered endpoints.
///
pub use predicates::segment::classify_point_segment_with_orientation_and_policy as classify_point_segment_with_orientation;
/// Relies on matching evidence for both segment direction and query coordinates.
///
pub use predicates::segment::classify_point_segment_with_orientation_and_query_and_policy as classify_point_segment_with_orientation_and_query;
/// Tests collinearity before separating extensions, endpoints and segment interior.
///
pub use predicates::segment::classify_point_segment_with_policy as classify_point_segment;
/// Trusts retained displacement facts to shortcut collapsed segments.
///
pub use predicates::segment::classify_point_segment_with_policy_and_facts as classify_point_segment_with_facts;
/// Locates a point on or off a spatial segment, handling coincident endpoints.
///
pub use predicates::segment::classify_point_segment3_with_policy as classify_point_segment3;
/// Consumes four ordered turn outcomes tied to the same two planar segments.
///
pub use predicates::segment::classify_segment_intersection_with_known_orientations_and_policy as classify_segment_intersection_with_known_orientations;
/// Distinguishes endpoint contact, overlap and proper crossing of closed segments.
///
pub use predicates::segment::classify_segment_intersection_with_policy as classify_segment_intersection;
/// Uses retained segment facts to reduce known collapses to point queries.
///
pub use predicates::segment::classify_segment_intersection_with_policy_and_facts as classify_segment_intersection_with_facts;
/// Handles collapsed and parallel segments as well as skew spatial lines.
///
pub use predicates::segment::classify_segment3_intersection_with_policy as classify_segment3_intersection;
/// Uses strict policy to seek an optional intersection of two infinite lines.
///
pub use predicates::segment::construct_line_intersection_point;
/// Returns only a point when successful, merging unresolved and absent intersections.
///
pub use predicates::segment::construct_line_intersection_point_with_policy;
/// Distinguishes a unique planar line crossing from no unique point and uncertainty.
///
pub use predicates::segment::intersect_supporting_lines2;
/// Checks inclusive membership with retained evidence for the same line.
///
pub use predicates::segment::point_on_segment_with_orientation_and_policy as point_on_segment_with_orientation;
/// Reuses matching line and point schedules for closed segment membership.
///
pub use predicates::segment::point_on_segment_with_orientation_and_query_and_policy as point_on_segment_with_orientation_and_query;
/// Includes both endpoints in planar membership and keeps the decision receipt.
///
pub use predicates::segment::point_on_segment_with_policy as point_on_segment;
/// Uses trusted endpoint facts to test membership in a closed planar segment.
///
pub use predicates::segment::point_on_segment_with_policy_and_facts as point_on_segment_with_facts;
/// Includes endpoint contact and preserves uncertainty for a spatial segment.
///
pub use predicates::segment::point_on_segment3_with_policy as point_on_segment3;
/// Labels a failed crossing construction without its original decision receipt.
///
pub use predicates::segment_plane::SegmentPlaneConstructionFailure;
/// Retains endpoint expressions and event data without their predicate certainty.
///
pub use predicates::segment_plane::SegmentPlaneIntersection;
/// Keeps the first plane value and the difference of endpoint values for division.
///
pub use predicates::segment_plane::SegmentPlaneParameterRatio;
/// Labels contact or construction status from the available endpoint sides.
///
pub use predicates::segment_plane::SegmentPlaneRelation;
/// Describes mismatched event fields, parameter checks or source reconstruction.
///
pub use predicates::segment_plane::SegmentPlaneValidationError;
/// Interpolates from supplied plane evaluations without checking for opposite signs.
///
pub use predicates::segment_plane::construct_segment_plane_crossing_from_values_with_policy as construct_segment_plane_crossing_from_values;
/// Evaluates an affine combination even for parameters outside the segment.
///
pub use predicates::segment_plane::interpolate_point3;
/// Builds an event from two spatial turns without retaining their qualification.
///
pub use predicates::segment_plane::intersect_segment_with_oriented_plane_with_policy as intersect_segment_with_oriented_plane;
/// Trusts supplied sides and expressions to describe the same plane and segment.
///
pub use predicates::segment_plane::intersect_segment_with_plane_values_with_policy as intersect_segment_with_plane_values;
/// Uses explicit plane evaluations and keeps side labels without certainty.
///
pub use predicates::segment_plane::intersect_segment_with_plane_with_policy as intersect_segment_with_plane;
/// Computes the signed linear expression without dividing by the normal length.
///
pub use predicates::segment_plane::point_plane_value;
/// Uses one coordinate to recover a parameter, merging failure and uncertainty.
///
pub use predicates::segment_plane::segment_parameter_from_axis_with_policy as segment_parameter_from_axis;
/// Records a ray's plane candidate even when it misses the finite triangle.
///
pub use predicates::triangle::RayTriangleIntersectionReport;
/// Keeps the two plane expressions defining a transverse ray parameter.
///
pub use predicates::triangle::RayTriangleParameterRatio;
/// Flags inconsistent ray data or replay, including unresolved parameter checks.
///
pub use predicates::triangle::RayTriangleValidationError;
/// Pairs the segment's plane event with the candidate's triangle location.
///
pub use predicates::triangle::SegmentTriangleIntersectionReport;
/// Describes inconsistent segment contact labels or failed source replay.
///
pub use predicates::triangle::SegmentTriangleValidationError;
/// Keeps the winding normal and component decisions for fixed ordered vertices.
///
pub use predicates::triangle::Triangle3Orientation;
/// Uses oriented volume signs to distinguish interior and boundary features.
///
pub use predicates::triangle::classify_point_tetrahedron_with_policy as classify_point_tetrahedron;
/// Reuses an admissible turn for the same ordered planar triangle.
///
pub use predicates::triangle::classify_point_triangle_with_orientation;
/// Tests a closed planar triangle of either winding after checking degeneracy.
///
pub use predicates::triangle::classify_point_triangle_with_policy as classify_point_triangle;
/// Trusts structural triangle facts to skip tests for a known collapse.
///
pub use predicates::triangle::classify_point_triangle_with_policy_and_facts as classify_point_triangle_with_facts;
/// Uses a retained normal associated with the original spatial vertex order.
///
pub use predicates::triangle::classify_point_triangle3_with_orientation;
/// Tests degeneracy and coplanarity before spatial edge containment.
///
pub use predicates::triangle::classify_point_triangle3_with_policy as classify_point_triangle3;
/// Retains a unique forward plane candidate for testing against the finite triangle.
///
pub use predicates::triangle::classify_ray_triangle3_intersection_report_with_policy as classify_ray_triangle3_intersection_report;
/// Projects a ray report to its contact label with the aggregate decision receipt.
///
pub use predicates::triangle::classify_ray_triangle3_intersection_with_policy as classify_ray_triangle3_intersection;
/// Keeps the segment's plane construction alongside the finite triangle decision.
///
pub use predicates::triangle::classify_segment_triangle3_intersection_report_with_policy as classify_segment_triangle3_intersection_report;
/// Classifies closed segment contact and distinguishes coplanarity without clipping.
///
pub use predicates::triangle::classify_segment_triangle3_intersection_with_policy as classify_segment_triangle3_intersection;
/// Builds an ordered edge cross product and records its component sign outcome.
///
pub use predicates::triangle::triangle3_orientation;
/// Signs the winding normal's dot product with a reference direction.
///
pub use predicates::triangle::triangle3_winding_normal_sign_with_policy as triangle3_winding_normal_sign;
/// Stores triangle contact labels whose qualification resides in the outer outcome.
///
pub use predicates::triangle_triangle::TriangleTriangleClassification;
/// Reports conflicting triangle labels or differences from source replay.
///
pub use predicates::triangle_triangle::TriangleTriangleValidationError;
/// Combines two spatial triangle tests under one policy with a strict first attempt.
///
pub use predicates::triangle_triangle::classify_triangle_triangle3_points_with_policy as classify_triangle_triangle3_points;
/// Accepts six borrowed vertices and preserves the combined triangle decision.
///
pub use predicates::triangle_triangle::classify_triangle_triangle3_with_policy as classify_triangle_triangle3;
/// Adapts Hyperreal signs and refinement to the predicate layer.
///
pub use real::RealPredicateExt;
