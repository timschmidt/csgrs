//! Exact physics shape carriers and first query reports.
//!
//! Boxes use inclusive bounds and a corner support map. Mesh carriers retain
//! the supplied facet order. Constructing one checks only nonemptiness.
//!
//! Plane queries use signed plane numerators. Scaling the normal scales the
//! numerators, so their magnitudes are distances only for a unit normal.
//! Ray relations use strict scalar comparisons. Point/triangle queries test
//! the oriented edge half-spaces after checking the supporting plane.

use core::cmp::Ordering;

use hyperlattice::{Point3, Vector3};
use hyperlimit::{Aabb3Intersection, Aabb3PointLocation, PlaneSide, PredicateOutcome};
use hyperreal::{Real, RealSign};

use crate::parameter::decided_parameter;
use crate::{PhysicsError, PhysicsResult, STRICT_PREDICATE_POLICY};

/// Triangle with exact 3D vertices.
#[derive(Clone, Debug, PartialEq)]
pub struct Triangle3 {
    /// Oriented facet corners in traversal order.
    vertices: [Vector3; 3],
}

/// Nonempty facet list intended to bound a closed oriented solid. Construction checks only nonemptiness.
#[derive(Clone, Debug, PartialEq)]
pub struct ClosedTriangleMesh3 {
    /// Authored facet sequence retained for integration and mesh conversion.
    triangles: Vec<Triangle3>,
}

/// Exact axis-aligned box with inclusive, componentwise ordered bounds.
/// Queries recheck that order because either public corner can be edited.
#[derive(Clone, Debug, PartialEq)]
pub struct AxisAlignedBox3 {
    /// Minimum corner.
    pub min: Vector3,
    /// Maximum corner.
    pub max: Vector3,
}

/// Exact ray with origin and direction.
#[derive(Clone, Debug, PartialEq)]
pub struct Ray3 {
    /// Ray origin.
    pub origin: Vector3,
    /// Direction in units of displacement per ray parameter. Queries require a nonzero vector.
    pub direction: Vector3,
}

/// Exact segment with start/end points.
#[derive(Clone, Debug, PartialEq)]
pub struct Segment3 {
    /// Start point.
    pub start: Vector3,
    /// End point.
    pub end: Vector3,
}

/// Exact plane represented by one point and an oriented normal. Queries require a nonzero normal.
#[derive(Clone, Debug, PartialEq)]
pub struct Plane3 {
    /// A point on the plane.
    pub point: Vector3,
    /// A positive multiple preserves the oriented plane. Unit length is optional.
    pub normal: Vector3,
}

/// Shape variants understood by the first exact physics boundary.
#[derive(Clone, Debug, PartialEq)]
pub enum PhysicsShape3 {
    /// Closed oriented triangle surface.
    ClosedTriangleMesh(
        /// Nonempty facets supplied for mesh queries.
        ClosedTriangleMesh3,
    ),
    /// Exact axis-aligned box.
    AxisAlignedBox(
        /// Box whose current corners are checked on use.
        Box<AxisAlignedBox3>,
    ),
}

/// Point relation to a box.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BoxPointClassification {
    /// Point is strictly inside.
    Inside,
    /// Point lies on at least one boundary plane and outside none.
    Boundary,
    /// Point is outside.
    Outside,
    /// Reserved for unresolved classification. The strict box query returns an error on uncertainty.
    Unknown,
}

/// Shape classification facts.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ShapeClassificationReport3 {
    /// Human-readable shape family.
    pub family: &'static str,
    /// Whether this family guarantees convexity. Mesh instances are not tested.
    pub convex: bool,
    /// Whether this family guarantees axis alignment.
    pub axis_aligned: bool,
    /// Whether support mapping is exact and implemented.
    pub exact_support_map: bool,
}

/// Exact support-map report for convex shapes.
#[derive(Clone, Debug, PartialEq)]
pub struct SupportMapReport3 {
    /// Direction queried.
    pub direction: Vector3,
    /// Exact support point.
    pub support_point: Vector3,
    /// Whether the direction was the zero vector.
    pub zero_direction: bool,
}

/// Point relation to an oriented plane.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PlanePointClassification {
    /// Point is on the positive-normal side.
    Positive,
    /// Point is on the negative-normal side.
    Negative,
    /// Point lies on the plane.
    OnPlane,
}

/// Ray relation to a plane.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RayPlaneClassification {
    /// Ray origin lies on the plane.
    OriginOnPlane,
    /// Ray starts off the plane and meets it at a strictly positive parameter.
    ForwardIntersection,
    /// Plane intersection lies behind the ray origin.
    BehindOrigin,
    /// Ray is parallel and not on the plane.
    Parallel,
}

/// Segment relation to a plane.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SegmentPlaneClassification {
    /// Both segment endpoints lie on the plane.
    Coplanar,
    /// Start point lies on the plane.
    StartOnPlane,
    /// End point lies on the plane.
    EndOnPlane,
    /// Segment endpoints are on opposite sides.
    Crosses,
    /// Both endpoints are positive.
    PositiveSide,
    /// Both endpoints are negative.
    NegativeSide,
}

/// Point relation to a triangle.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TrianglePointClassification {
    /// Point is strictly inside the triangle.
    Inside,
    /// Point lies on a triangle edge or vertex.
    Boundary,
    /// Point is coplanar but outside the triangle.
    Outside,
    /// Point is not on the triangle plane.
    OffPlane,
    /// Triangle is degenerate and no orientation predicate is available.
    DegenerateTriangle,
}

/// Exact point/plane query report.
#[derive(Clone, Debug, PartialEq)]
pub struct PlanePointReport3 {
    /// Exact signed distance numerator `(point - plane.point) dot normal`.
    pub signed_distance: Real,
    /// Certified classification.
    pub classification: PlanePointClassification,
}

/// Exact ray/plane query report.
#[derive(Clone, Debug, PartialEq)]
pub struct RayPlaneReport3 {
    /// Signed plane numerator at the origin, scaled by the normal length.
    pub origin_signed_distance: Real,
    /// Exact direction denominator `direction dot normal`.
    pub direction_dot_normal: Real,
    /// Zero for any on-plane origin, including a contained ray. Otherwise the
    /// signed intersection parameter, or `None` for a parallel ray.
    pub parameter: Option<Real>,
    /// Certified classification.
    pub classification: RayPlaneClassification,
}

/// Exact segment/plane query report.
#[derive(Clone, Debug, PartialEq)]
pub struct SegmentPlaneReport3 {
    /// Plane numerator at the start, in units scaled by the normal length.
    pub start_signed_distance: Real,
    /// Plane numerator at the end, in units scaled by the normal length.
    pub end_signed_distance: Real,
    /// Certified classification.
    pub classification: SegmentPlaneClassification,
}

/// Exact point/triangle query report.
#[derive(Clone, Debug, PartialEq)]
pub struct TrianglePointReport3 {
    /// Exact plane signed-distance numerator.
    pub plane_signed_distance: Real,
    /// Edge-orientation signs in vertex order, present for a coplanar point on a nondegenerate support plane.
    pub edge_signs: Option<[RealSign; 3]>,
    /// Certified classification.
    pub classification: TrianglePointClassification,
}

impl Triangle3 {
    /// Creates a triangle from three exact vertices.
    pub const fn new(vertices: [Vector3; 3]) -> Self {
        Self { vertices }
    }

    /// Returns vertices in `[a, b, c]` order.
    pub const fn vertices(&self) -> &[Vector3; 3] {
        &self.vertices
    }

    /// Classify an exact point under strict policy. A single nonzero winding-normal
    /// component certifies nondegeneracy. Coplanar reports require all three edge
    /// signs. An unresolved required predicate identifies the operand and refinement need.
    pub fn classify_point(&self, point: &Vector3) -> PhysicsResult<TrianglePointReport3> {
        let [a, b, c] = self.vertices();
        let ab = b - a;
        let ac = c - a;
        let normal = ab.cross(&ac);
        let plane_signed_distance = (point - a).dot(&normal);
        let (edge_signs, classification) = if vector_is_zero("triangle_normal", &normal)? {
            (None, TrianglePointClassification::DegenerateTriangle)
        } else if sign("triangle_plane_numerator", &plane_signed_distance)? != RealSign::Zero {
            (None, TrianglePointClassification::OffPlane)
        } else {
            // These are the same oriented edge-halfspace predicates used by
            // HyperLimit's 3D triangle classifier. Retaining their signs here
            // lets the report derive its coarse classification without
            // immediately rebuilding the normal and all three expressions.
            let edge_signs = [
                sign(
                    "triangle_edge_ab",
                    &(b - a).cross(&(point - a)).dot(&normal),
                )?,
                sign(
                    "triangle_edge_bc",
                    &(c - b).cross(&(point - b)).dot(&normal),
                )?,
                sign(
                    "triangle_edge_ca",
                    &(a - c).cross(&(point - c)).dot(&normal),
                )?,
            ];
            let classification = if edge_signs.contains(&RealSign::Negative) {
                TrianglePointClassification::Outside
            } else if edge_signs.contains(&RealSign::Zero) {
                TrianglePointClassification::Boundary
            } else {
                TrianglePointClassification::Inside
            };
            (Some(edge_signs), classification)
        };
        Ok(TrianglePointReport3 {
            plane_signed_distance,
            edge_signs,
            classification,
        })
    }
}

impl ClosedTriangleMesh3 {
    /// Creates a closed triangle mesh carrier.
    ///
    /// An empty list returns `EmptyTriangleMesh`. The caller supplies the
    /// evidence for closure and orientation required by solid mass reports.
    pub fn new(triangles: Vec<Triangle3>) -> PhysicsResult<Self> {
        if triangles.is_empty() {
            return Err(PhysicsError::EmptyTriangleMesh);
        }
        Ok(Self { triangles })
    }

    /// Returns the mesh triangles.
    pub fn triangles(&self) -> &[Triangle3] {
        &self.triangles
    }

    /// Returns the number of triangle facets.
    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }

    /// Lowers this physics mesh carrier into hypermesh exact topology storage.
    ///
    /// Emit three position rows per facet in traversal order and run the
    /// strict Hypermesh polygon-soup conversion before returning the mesh.
    /// Shared coordinate values can occupy separate rows. Storage grows
    /// linearly with the facet count. The expanded row count must fit the native
    /// vertex ID space. An addressable staging table refused by the allocator
    /// returns a native reservation error identifying the table and its cause.
    /// Scalar clones and conversion into shared mesh storage can still allocate
    /// infallibly. Native polygon-soup validation errors propagate.
    pub fn to_hypermesh_exact(&self) -> hypermesh::HypermeshResult<hypermesh::TriangleMesh> {
        let count = self.triangle_count();
        let mut positions =
            hypermesh::error::reserved(native_position_count(count)?, "physics facet positions")?;
        let mut triangles = hypermesh::error::reserved(count, "physics facet triangles")?;
        for triangle in &self.triangles {
            let base = positions.len();
            for vertex in triangle.vertices() {
                positions.push(Point3::new(
                    vertex[0].clone(),
                    vertex[1].clone(),
                    vertex[2].clone(),
                ));
            }
            triangles.push(hypermesh::Triangle::new(base, base + 1, base + 2));
        }
        let mesh = hypermesh::TriangleMesh::new(positions, triangles);
        hypermesh::polygon_soup(&crate::STRICT_MESH_CONTEXT, &[mesh.as_ref()])?;
        Ok(mesh)
    }
}

/// Count three native rows per facet and check their last zero-based source
/// vertex ID before allocating. A zero count requests an empty position table.
fn native_position_count(facets: usize) -> hypermesh::HypermeshResult<usize> {
    let rows = facets
        .checked_mul(3)
        .ok_or(hypermesh::HypermeshError::CapacityOverflow {
            operation: "physics facet positions",
        })?;
    u32::try_from(rows.saturating_sub(1)).map_err(|_| {
        hypermesh::HypermeshError::CapacityOverflow {
            operation: "source triangle vertex ID",
        }
    })?;
    Ok(rows)
}

impl AxisAlignedBox3 {
    /// Creates an inclusive box after certifying componentwise order. Equal endpoints are valid.
    pub fn new(min: Vector3, max: Vector3) -> PhysicsResult<Self> {
        let bounds = Self { min, max };
        bounds.validate_bounds()?;
        Ok(bounds)
    }

    /// Certify the current public bounds before a query. A proved reversal is invalid,
    /// while an undecided comparison propagates as an unknown shape query.
    pub(crate) fn validate_bounds(&self) -> PhysicsResult<()> {
        for axis in 0..3 {
            if !leq(&self.min[axis], &self.max[axis])? {
                return Err(PhysicsError::InvalidAxisAlignedBox);
            }
        }
        Ok(())
    }

    /// Classifies a point against the inclusive box.
    pub fn classify_point(&self, point: &Vector3) -> PhysicsResult<BoxPointClassification> {
        self.validate_bounds()?;
        match decide(hyperlimit::classify_point_aabb3(
            &point3_from_vector(&self.min),
            &point3_from_vector(&self.max),
            &point3_from_vector(point),
            crate::STRICT_PREDICATE_POLICY,
        ))? {
            Aabb3PointLocation::Outside => Ok(BoxPointClassification::Outside),
            Aabb3PointLocation::Boundary => Ok(BoxPointClassification::Boundary),
            Aabb3PointLocation::Inside => Ok(BoxPointClassification::Inside),
        }
    }

    /// Returns true when two inclusive AABBs are certified disjoint.
    pub fn certified_disjoint(&self, other: &Self) -> PhysicsResult<bool> {
        self.validate_bounds()?;
        other.validate_bounds()?;
        Ok(matches!(
            decide(hyperlimit::classify_aabb3_intersection(
                &point3_from_vector(&self.min),
                &point3_from_vector(&self.max),
                &point3_from_vector(&other.min),
                &point3_from_vector(&other.max),
                crate::STRICT_PREDICATE_POLICY,
            ))?,
            Aabb3Intersection::Disjoint
        ))
    }

    /// Returns an exact support point in the requested direction.
    ///
    /// For a zero direction, this returns the minimum corner and marks
    /// `zero_direction` so GJK-style callers cannot mistake the point for a
    /// unique support witness.
    pub fn support_map(&self, direction: Vector3) -> PhysicsResult<SupportMapReport3> {
        self.validate_bounds()?;
        let mut zero_direction = true;
        let support_point = Vector3::new([
            choose_support_axis(
                &self.min[0],
                &self.max[0],
                &direction[0],
                &mut zero_direction,
            )?,
            choose_support_axis(
                &self.min[1],
                &self.max[1],
                &direction[1],
                &mut zero_direction,
            )?,
            choose_support_axis(
                &self.min[2],
                &self.max[2],
                &direction[2],
                &mut zero_direction,
            )?,
        ]);
        Ok(SupportMapReport3 {
            direction,
            support_point,
            zero_direction,
        })
    }
}

impl Ray3 {
    /// Retain the origin and direction for validation when queried.
    pub const fn new(origin: Vector3, direction: Vector3) -> Self {
        Self { origin, direction }
    }
}

impl Segment3 {
    /// Creates an exact segment carrier.
    pub const fn new(start: Vector3, end: Vector3) -> Self {
        Self { start, end }
    }
}

impl Plane3 {
    /// Retain the point and normal for validation when queried.
    pub const fn new(point: Vector3, normal: Vector3) -> Self {
        Self { point, normal }
    }

    /// Compute the signed numerator and classify the point under the strict policy.
    /// An on-plane result requires separate evidence for a nonzero normal.
    /// An unresolved side identifies the point numerator in `UndecidedParameter`.
    pub fn classify_point(&self, point: &Vector3) -> PhysicsResult<PlanePointReport3> {
        let signed_distance = (point - &self.point).dot(&self.normal);
        let predicate_plane = self.predicate_plane();
        let classification = match plane_side(
            "point_plane_numerator",
            &predicate_plane,
            point,
            &signed_distance,
        )? {
            PlaneSide::Above => PlanePointClassification::Positive,
            PlaneSide::Below => PlanePointClassification::Negative,
            PlaneSide::On => {
                require_nonzero_vector(
                    "plane_normal",
                    &self.normal,
                    PhysicsError::ZeroPlaneNormal,
                )?;
                PlanePointClassification::OnPlane
            }
        };
        Ok(PlanePointReport3 {
            signed_distance,
            classification,
        })
    }

    /// Classify the ray using its current direction and plane normal. Zero defining vectors
    /// are invalid. A required undecided comparison retains its refinement receipt.
    /// For an isolated intersection the parameter solves the plane equation in ray units.
    pub fn classify_ray(&self, ray: &Ray3) -> PhysicsResult<RayPlaneReport3> {
        let origin_signed_distance = (&ray.origin - &self.point).dot(&self.normal);
        let direction_dot_normal = ray.direction.dot(&self.normal);
        let classification = classify_ray_plane(
            &self.normal,
            &ray.direction,
            &origin_signed_distance,
            &direction_dot_normal,
        )?;
        let parameter = match classification {
            RayPlaneClassification::OriginOnPlane => Some(Real::zero()),
            RayPlaneClassification::Parallel => None,
            RayPlaneClassification::ForwardIntersection | RayPlaneClassification::BehindOrigin => {
                Some(crate::error::scalar_result(
                    "ray-plane intersection parameter",
                    -origin_signed_distance.clone() / direction_dot_normal.clone(),
                )?)
            }
        };
        Ok(RayPlaneReport3 {
            origin_signed_distance,
            direction_dot_normal,
            parameter,
            classification,
        })
    }

    /// Classify the two endpoints against the oriented plane under the strict policy.
    /// Coincident endpoints are valid. A coplanar result requires a nonzero normal.
    /// The first unresolved side identifies its endpoint in `UndecidedParameter`.
    pub fn classify_segment(&self, segment: &Segment3) -> PhysicsResult<SegmentPlaneReport3> {
        let start_signed_distance = (&segment.start - &self.point).dot(&self.normal);
        let end_signed_distance = (&segment.end - &self.point).dot(&self.normal);
        let predicate_plane = self.predicate_plane();
        let start = plane_side(
            "start_plane_numerator",
            &predicate_plane,
            &segment.start,
            &start_signed_distance,
        )?;
        let end = plane_side(
            "end_plane_numerator",
            &predicate_plane,
            &segment.end,
            &end_signed_distance,
        )?;
        let classification = match (start, end) {
            (PlaneSide::On, PlaneSide::On) => {
                require_nonzero_vector(
                    "plane_normal",
                    &self.normal,
                    PhysicsError::ZeroPlaneNormal,
                )?;
                SegmentPlaneClassification::Coplanar
            }
            (PlaneSide::On, _) => SegmentPlaneClassification::StartOnPlane,
            (_, PlaneSide::On) => SegmentPlaneClassification::EndOnPlane,
            (PlaneSide::Above, PlaneSide::Above) => SegmentPlaneClassification::PositiveSide,
            (PlaneSide::Below, PlaneSide::Below) => SegmentPlaneClassification::NegativeSide,
            (PlaneSide::Above, PlaneSide::Below) | (PlaneSide::Below, PlaneSide::Above) => {
                SegmentPlaneClassification::Crosses
            }
        };
        Ok(SegmentPlaneReport3 {
            start_signed_distance,
            end_signed_distance,
            classification,
        })
    }

    /// Convert the point form to the coefficient equation with constant term `-point·normal`.
    fn predicate_plane(&self) -> hyperlimit::Plane3 {
        hyperlimit::Plane3::new(
            point3_from_vector(&self.normal),
            -self.point.dot(&self.normal),
        )
    }
}

impl PhysicsShape3 {
    /// Wraps a closed triangle mesh shape.
    pub const fn closed_triangle_mesh(mesh: ClosedTriangleMesh3) -> Self {
        Self::ClosedTriangleMesh(mesh)
    }

    /// Wraps an exact axis-aligned box.
    pub fn axis_aligned_box(aabb: AxisAlignedBox3) -> Self {
        Self::AxisAlignedBox(Box::new(aabb))
    }

    /// Returns cheap retained shape facts for dispatch.
    pub fn classification_report(&self) -> ShapeClassificationReport3 {
        match self {
            Self::ClosedTriangleMesh(_) => ShapeClassificationReport3 {
                family: "closed-triangle-mesh",
                convex: false,
                axis_aligned: false,
                exact_support_map: false,
            },
            Self::AxisAlignedBox(_) => ShapeClassificationReport3 {
                family: "axis-aligned-box",
                convex: true,
                axis_aligned: true,
                exact_support_map: true,
            },
        }
    }
}

/// Classify the ray from its two plane numerators, without constructing an intersection.
/// A nonzero direction dot product proves both defining vectors nonzero. A nonzero
/// origin numerator proves the normal nonzero. Where these witnesses are absent,
/// check vector equality directly before publishing a geometric relation.
pub(crate) fn classify_ray_plane(
    normal: &Vector3,
    direction: &Vector3,
    origin_numerator: &Real,
    direction_dot: &Real,
) -> PhysicsResult<RayPlaneClassification> {
    let zero = Real::zero();
    let side = hyperlimit::compare_reals(origin_numerator, &zero, STRICT_PREDICATE_POLICY);
    let approach = hyperlimit::compare_reals(direction_dot, &zero, STRICT_PREDICATE_POLICY);
    if !matches!(approach.value(), Some(Ordering::Less | Ordering::Greater)) {
        if !matches!(side.value(), Some(Ordering::Less | Ordering::Greater)) {
            require_nonzero_vector("plane_normal", normal, PhysicsError::ZeroPlaneNormal)?;
        }
        require_nonzero_vector("ray_direction", direction, PhysicsError::ZeroRayDirection)?;
    }
    let side = decided_parameter("origin_plane_numerator", side)?;
    if side == Ordering::Equal {
        return Ok(RayPlaneClassification::OriginOnPlane);
    }
    let approach = decided_parameter("direction_dot_normal", approach)?;
    Ok(if approach == Ordering::Equal {
        RayPlaneClassification::Parallel
    } else if side == approach {
        RayPlaneClassification::BehindOrigin
    } else {
        RayPlaneClassification::ForwardIntersection
    })
}

/// Use the kernel's coefficient-form plane predicate first. If it is unresolved,
/// the report's equivalent translated dot product can still certify the side.
fn plane_side(
    parameter: &'static str,
    plane: &hyperlimit::Plane3,
    point: &Vector3,
    numerator: &Real,
) -> PhysicsResult<PlaneSide> {
    if let Some(side) =
        hyperlimit::classify_point_plane(&point3_from_vector(point), plane, STRICT_PREDICATE_POLICY)
            .value()
    {
        return Ok(side);
    }
    Ok(match sign(parameter, numerator)? {
        RealSign::Positive => PlaneSide::Above,
        RealSign::Negative => PlaneSide::Below,
        RealSign::Zero => PlaneSide::On,
    })
}

/// Deciding equality requires three zeros. One certified nonzero coordinate suffices
/// for inequality even when another coordinate needs more precision.
fn vector_is_zero(parameter: &'static str, vector: &Vector3) -> PhysicsResult<bool> {
    decided_parameter(
        parameter,
        hyperlimit::point3_equal(
            &point3_from_vector(vector),
            &Point3::origin(),
            STRICT_PREDICATE_POLICY,
        ),
    )
}

/// A single certified nonzero coordinate suffices. Preserve the predicate's
/// refinement request when equality to the zero vector remains undecided.
fn require_nonzero_vector(
    parameter: &'static str,
    vector: &Vector3,
    invalid: PhysicsError,
) -> PhysicsResult<()> {
    if vector_is_zero(parameter, vector)? {
        Err(invalid)
    } else {
        Ok(())
    }
}

/// Maximize one support coordinate. Ties choose the minimum and preserve the incoming zero flag.
fn choose_support_axis(
    min: &Real,
    max: &Real,
    direction: &Real,
    zero_direction: &mut bool,
) -> PhysicsResult<Real> {
    match decide(hyperlimit::compare_reals(
        direction,
        &Real::zero(),
        STRICT_PREDICATE_POLICY,
    ))? {
        Ordering::Greater => {
            *zero_direction = false;
            Ok(max.clone())
        }
        Ordering::Less => {
            *zero_direction = false;
            Ok(min.clone())
        }
        Ordering::Equal => Ok(min.clone()),
    }
}

/// Compare a required report scalar to zero and retain its strict refusal with the operand name.
fn sign(parameter: &'static str, value: &Real) -> PhysicsResult<RealSign> {
    Ok(
        match decided_parameter(
            parameter,
            hyperlimit::compare_reals(value, &Real::zero(), STRICT_PREDICATE_POLICY),
        )? {
            Ordering::Less => RealSign::Negative,
            Ordering::Equal => RealSign::Zero,
            Ordering::Greater => RealSign::Positive,
        },
    )
}

/// Admit ordered or equal bounds and propagate undecidable order.
fn leq(left: &Real, right: &Real) -> PhysicsResult<bool> {
    Ok(!matches!(
        hyperlimit::compare_reals(left, right, crate::STRICT_PREDICATE_POLICY)
            .value()
            .ok_or(PhysicsError::UnknownShapeQuery)?,
        core::cmp::Ordering::Greater
    ))
}

/// Extract a strict shape decision or return the general shape-query diagnostic.
fn decide<T>(outcome: PredicateOutcome<T>) -> PhysicsResult<T> {
    outcome.value().ok_or(PhysicsError::UnknownShapeQuery)
}

/// Copy Cartesian coordinates into the predicate kernel without changing scalar values.
fn point3_from_vector(vector: &Vector3) -> hyperlimit::Point3 {
    hyperlimit::Point3::new(vector[0].clone(), vector[1].clone(), vector[2].clone())
}

#[cfg(test)]
/// Exercise the address-space and native index limits without constructing oversized meshes.
mod tests {
    use super::native_position_count;
    use hypermesh::HypermeshError;

    /// Count empty input and the last complete facet addressable on this platform.
    #[test]
    fn expanded_positions_fit_native_indices_and_platform_counts() {
        assert_eq!(native_position_count(0), Ok(0));
        let last = u32::MAX as usize / 3;
        assert_eq!(native_position_count(last), Ok(last * 3));
        let operation = if usize::BITS > 32 {
            "source triangle vertex ID"
        } else {
            "physics facet positions"
        };
        assert_eq!(
            native_position_count(last + 1),
            Err(HypermeshError::CapacityOverflow { operation })
        );
        assert_eq!(
            native_position_count(usize::MAX),
            Err(HypermeshError::CapacityOverflow {
                operation: "physics facet positions"
            })
        );
    }
}
