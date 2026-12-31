//! Classification enums for geometry helpers.
//!
//! These are relation labels, not geometry carriers or standalone proof objects.
//! Keep the producing predicate's certainty and input-domain contract with each
//! label. Conversions and Boolean helpers only inspect variants; they neither
//! validate source geometry nor recover a discarded receipt. In particular,
//! coplanarity can defer a planar overlap decision, and an identical segment
//! label does not distinguish a positive-length segment from a point-segment.

use crate::predicate::Sign;

/// Side of an oriented line in 2D.
///
/// Interpreting the labels as line incidence requires distinct defining
/// endpoints. A decided zero orientation maps to On even for coincident
/// endpoints; this does not validate a line. Retain the producer's certainty.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LineSide {
    /// Point lies to the right of the oriented line.
    Right,
    /// Point lies on the line.
    On,
    /// Point lies to the left of the oriented line.
    Left,
}

impl From<Sign> for LineSide {
    /// Map negative/zero/positive orientation to right/on/left without a certainty receipt.
    fn from(sign: Sign) -> Self {
        match sign {
            Sign::Negative => Self::Right,
            Sign::Zero => Self::On,
            Sign::Positive => Self::Left,
        }
    }
}

/// Side of an oriented plane.
///
/// Below and above refer to the sign of `normal . point + offset`, not a
/// world-coordinate height. Reversing the plane orientation exchanges them.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PlaneSide {
    /// Point lies below the oriented plane.
    Below,
    /// Point lies on the plane.
    On,
    /// Point lies above the oriented plane.
    Above,
}

/// Which squared quantity was compared with a scalar threshold by
/// [`crate::compare_point_plane_distance_squared`].
///
/// Retain the enclosing predicate receipt. An approximate normal test
/// can select the residual branch for a geometrically nonzero normal.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PlaneDistanceComparison {
    /// Squared Euclidean distance to a plane with a nonzero normal.
    /// The ordering compares the distance squared with the threshold.
    Distance(
        /// Ordering after scaling the threshold by the squared normal length.
        core::cmp::Ordering,
    ),
    /// The normal tested zero. Compare the squared plane expression
    /// directly, without normalization. For a certified zero normal
    /// this is the squared offset, even for an inconsistent equation.
    /// It gives no distance to a geometric plane.
    ZeroNormalResidual(
        /// Ordering against the unscaled threshold.
        core::cmp::Ordering,
    ),
}

/// Relation between a closed 3D AABB and an oriented plane.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PlaneAabbRelation {
    /// The entire box lies below the plane.
    Below,
    /// The entire box lies above the plane.
    Above,
    /// The box intersects or touches the plane.
    Intersecting,
}

/// Relation between a closed 3D segment and an oriented plane.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PlaneSegmentRelation {
    /// Both segment endpoints are below the plane.
    Below,
    /// Both segment endpoints are above the plane.
    Above,
    /// Both segment endpoints lie on the plane.
    Coplanar,
    /// The segment crosses the plane with endpoints on opposite sides.
    Crossing,
    /// Exactly one endpoint lies on the plane.
    EndpointTouch,
}

/// Relation between a 3D triangle and an oriented plane.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PlaneTriangleRelation {
    /// All triangle vertices are below the plane.
    Below,
    /// All triangle vertices are above the plane.
    Above,
    /// All triangle vertices lie on the plane.
    Coplanar,
    /// The triangle has vertices strictly on both sides of the plane.
    Split,
    /// The triangle touches the plane at one or two vertices, while all
    /// remaining vertices are on the same strict side.
    BoundaryTouch,
}

impl From<[PlaneSide; 3]> for PlaneTriangleRelation {
    /// Reduce three ordered vertex labels for one plane. Strict opposite
    /// signs imply a split even when the third vertex is on the plane.
    /// This uses only the labels. Keep their producing receipt separately.
    fn from(sides: [PlaneSide; 3]) -> Self {
        use PlaneSide::{Above, Below, On};
        match sides {
            [Below, Below, Below] => Self::Below,
            [Above, Above, Above] => Self::Above,
            [On, On, On] => Self::Coplanar,
            _ if sides.contains(&Below) && sides.contains(&Above) => Self::Split,
            _ => Self::BoundaryTouch,
        }
    }
}

impl From<Sign> for PlaneSide {
    /// Map the signed plane expression to below/on/above without rechecking geometry.
    fn from(sign: Sign) -> Self {
        match sign {
            Sign::Negative => Self::Below,
            Sign::Zero => Self::On,
            Sign::Positive => Self::Above,
        }
    }
}

/// Location of a point relative to a 2D triangle.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TriangleLocation {
    /// The triangle vertices are collinear.
    Degenerate,
    /// The point lies outside the triangle.
    Outside,
    /// The point lies strictly inside the triangle.
    Inside,
    /// The point lies on one triangle edge and is not a vertex.
    OnEdge,
    /// The point lies on a triangle vertex.
    OnVertex,
}

/// Location of a point relative to a 3D triangle.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Triangle3Location {
    /// The triangle vertices are collinear or otherwise degenerate.
    Degenerate,
    /// The point is not on the triangle's supporting plane.
    OffPlane,
    /// The point lies on the supporting plane but outside the triangle.
    Outside,
    /// The point lies in the triangle's relative interior within its supporting plane.
    Inside,
    /// The point lies on one triangle edge and is not a vertex.
    OnEdge,
    /// The point lies on a triangle vertex.
    OnVertex,
}

/// Location of a point relative to a 3D tetrahedron.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TetrahedronLocation {
    /// The tetrahedron vertices are coplanar or otherwise degenerate.
    Degenerate,
    /// The point lies outside the tetrahedron.
    Outside,
    /// The point lies strictly inside the tetrahedron.
    Inside,
    /// The point lies on one tetrahedron face and is not on an edge.
    OnFace,
    /// The point lies on one tetrahedron edge and is not a vertex.
    OnEdge,
    /// The point lies on a tetrahedron vertex.
    OnVertex,
}

/// Relation between a 2D circle boundary and an infinite line.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CircleLineRelation {
    /// The line does not meet the circle boundary.
    Disjoint,
    /// The line touches the circle boundary at one point.
    Tangent,
    /// The line crosses the circle boundary at two points.
    Secant,
    /// The supplied endpoints coincide, so they do not define a line.
    /// The classifier returns this label without deciding the point/circle relation.
    DegenerateLine,
}

/// Position of a closed segment relative to a circle and its open disk.
///
/// The classification is independent of traversal. Inside and outside
/// mean strictly nearer and farther than the radius. A zero radius gives
/// a singleton boundary and an empty interior. Retain the predicate
/// receipt before treating a label as proof. No contact point is constructed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CircleSegmentRelation {
    /// Every point of the segment is strictly outside the closed disk.
    Disjoint,
    /// Both endpoints lie strictly inside the disk, so the entire segment
    /// lies inside. This includes a collapsed segment in the open disk.
    ContainedInside,
    /// Both endpoints are the same boundary point.
    BoundaryPoint,
    /// One endpoint lies on the circle and the other strictly inside.
    /// Only the boundary endpoint meets the circle.
    BoundaryToInside,
    /// One endpoint lies on the circle and the other strictly outside.
    /// The segment may leave immediately or meet the circle again. The
    /// endpoint tests alone decide neither tangency nor a second contact.
    BoundaryToOutside,
    /// Two distinct boundary endpoints enclose a segment inside the disk.
    Chord,
    /// One endpoint lies strictly inside and the other strictly outside.
    /// There is exactly one crossing in the open segment.
    InsideToOutside,
    /// Both endpoints lie outside and the open segment enters the disk
    /// and leaves it again at two distinct boundary points.
    TwoCrossings,
    /// Both endpoints lie outside and the minimum distance equals the
    /// radius. The single contact is in the open segment. At radius zero
    /// this is point incidence without a circle tangent.
    InteriorTouch,
}

/// Location of a point relative to an oriented convex region.
///
/// Interpret these labels with the producer's input contract and certainty.
/// Polygon, plane and support slab classifiers require a nonconstant tight
/// constraint for boundary contact. They do not validate convexity or topology.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ConvexPointLocation {
    /// Too few polygon vertices, a decided zero area, an empty plane or slab
    /// list, or a visited inverted slab. The area decision can be approximate.
    Degenerate,
    /// The point lies outside at least one convex halfspace.
    Outside,
    /// The point meets a supporting boundary and no constraint excludes it.
    Boundary,
    /// The point strictly satisfies each nonconstant boundary constraint.
    Inside,
}

impl ConvexPointLocation {
    /// Returns whether the point is inside the closed convex region.
    pub const fn is_inside_or_boundary(self) -> bool {
        matches!(self, Self::Inside | Self::Boundary)
    }
}

/// Feasibility status for a closed intersection of oriented plane halfspaces.
///
/// Halfspaces use `normal . point + offset <= 0`. This status alone contains
/// neither a witness nor a nonnegative-multiplier infeasibility certificate;
/// preserve the report and its outcome qualification for downstream replay.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum HalfspaceFeasibility {
    /// At least one exact point satisfies every halfspace.
    Feasible,
    /// No exact point satisfies every halfspace.
    Infeasible,
}

/// Relation between a query interval and a retained support k-DOP slab set.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SupportDopRelation {
    /// The retained slab set is empty or a visited interval is inverted.
    Degenerate,
    /// At least one support axis separates the query from the k-DOP.
    Separated,
    /// No support axis separates the query, and at least one tested interval
    /// touches only at a slab boundary.
    BoundaryTouch,
    /// Each tested upper endpoint is strictly above the opposing lower
    /// endpoint. A singleton strictly inside a slab qualifies, so positive
    /// overlap width also requires both projected intervals to have width.
    ///
    /// A certified result only establishes these projection relations.
    /// Different axes can admit different points. Establish a common
    /// point separately and retain the source enclosure's qualification.
    ConservativeOverlap,
}

impl SupportDopRelation {
    /// Keep either overlap label as a candidate. Both a separating
    /// projection and a degenerate input return false. Distinguish
    /// these variants before inferring separation.
    pub const fn may_intersect(self) -> bool {
        !matches!(self, Self::Degenerate | Self::Separated)
    }
}

/// Relation between a retained support k-DOP and an oriented plane.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SupportDopPlaneRelation {
    /// The retained slab set is empty, invalid, or infeasible.
    Degenerate,
    /// Every feasible retained-DOP point lies below the oriented plane.
    Below,
    /// Every feasible retained-DOP point lies above the oriented plane.
    Above,
    /// The retained-DOP point set has at least one point on the plane.
    ///
    /// This includes strict crossings and tangential/coplanar contact. The
    /// report-bearing API keeps side feasibility witnesses when callers need to
    /// distinguish those cases at a higher object layer.
    Intersecting,
}

impl SupportDopPlaneRelation {
    /// Returns whether the retained DOP may touch or cross the plane.
    pub const fn intersects_plane(self) -> bool {
        matches!(self, Self::Intersecting)
    }
}

/// Relation of two closed balls by center distance and sum of radii.
///
/// This includes both interiors. A ball contained in another can have
/// disjoint boundary spheres. Keep the predicate receipt with this label.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BallIntersection {
    /// The center distance exceeds the sum of the radii.
    Disjoint,
    /// The distance equals the sum. The balls share one point, including
    /// the case of two coincident balls of radius zero.
    ExternalContact,
    /// The distance is strictly less than the sum. This includes containment
    /// and internal tangency. Positive intersection volume also requires
    /// both radii to be positive.
    StrictOverlap,
}

impl BallIntersection {
    /// Include every common point, even a singleton intersection.
    pub const fn intersects(self) -> bool {
        !matches!(self, Self::Disjoint)
    }
}

/// Location of a point relative to a closed segment in 2D or 3D.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PointSegmentLocation {
    /// The point is not on the segment's supporting line.
    OffLine,
    /// The point is collinear with the segment but outside its closed interval.
    CollinearOutside,
    /// The point equals one of the segment endpoints.
    OnEndpoint,
    /// The point lies strictly inside the segment interval.
    OnSegment,
}

impl PointSegmentLocation {
    /// Returns whether the location is on the closed segment.
    pub const fn is_on_segment(self) -> bool {
        matches!(self, Self::OnEndpoint | Self::OnSegment)
    }
}

/// Classification of two closed 2D segments.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SegmentIntersection {
    /// The segments have no points in common.
    Disjoint,
    /// The segments cross at one point interior to both segments.
    Proper,
    /// The segments touch at a shared endpoint or at an endpoint lying on the
    /// other segment.
    EndpointTouch,
    /// The segments are collinear and overlap over a positive-length interval,
    /// but they are not identical as closed endpoint pairs.
    CollinearOverlap,
    /// The segments have the same two endpoints, in either order, including
    /// two identical degenerate point-segments.
    Identical,
}

impl SegmentIntersection {
    /// Returns whether the closed segments have no point in common.
    pub const fn is_disjoint(self) -> bool {
        matches!(self, Self::Disjoint)
    }

    /// Returns whether the closed segments have at least one common point.
    pub const fn intersects(self) -> bool {
        !self.is_disjoint()
    }

    /// Returns whether the segments cross at one point interior to both
    /// segments.
    ///
    /// This is the proper-crossing case in the standard four-orientation
    /// segment classifier used throughout computational geometry.
    pub const fn is_proper_crossing(self) -> bool {
        matches!(self, Self::Proper)
    }

    /// Test the endpoint contact label. Certification depends on the
    /// original predicate receipt.
    pub const fn is_endpoint_touch(self) -> bool {
        matches!(self, Self::EndpointTouch)
    }

    /// Group partial collinear overlap with equality in either traversal.
    ///
    /// Two identical point-segments satisfy this test. For positive length,
    /// require [`Self::CollinearOverlap`] or establish that at least one
    /// segment in an [`Self::Identical`] pair has distinct endpoints.
    /// Keep the original predicate receipt with either conclusion.
    pub const fn is_collinear_overlap_or_identical(self) -> bool {
        matches!(self, Self::CollinearOverlap | Self::Identical)
    }
}

/// Classification of two closed 3D segments.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Segment3Intersection {
    /// The segments are not coplanar and therefore cannot intersect.
    SkewDisjoint,
    /// The segments are coplanar but have no points in common.
    CoplanarDisjoint,
    /// The segments cross at one point interior to both segments.
    Proper,
    /// The segments touch at a shared endpoint, or one endpoint lies on the
    /// other segment.
    EndpointTouch,
    /// The segments are collinear and overlap over a positive-length interval,
    /// but they are not identical as closed endpoint pairs.
    CollinearOverlap,
    /// The segments have the same two endpoints, in either order. Two equal
    /// degenerate point-segments are also classified as identical.
    Identical,
}

/// Intersection relation between a closed 3D segment and a triangle.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SegmentTriangleIntersection {
    /// The segment and triangle have no point in common.
    Disjoint,
    /// The segment crosses the relative interior of the triangle at an
    /// interior point of the segment.
    Proper,
    /// The segment touches a triangle edge, vertex, or touches the triangle at
    /// one of the segment endpoints.
    BoundaryTouch,
    /// Both endpoints tested on the supporting plane. The classifier
    /// stops before testing contact within that plane.
    Coplanar,
}

impl SegmentTriangleIntersection {
    /// Keep every candidate except [`Self::Disjoint`]. A coplanar segment
    /// can miss the triangle entirely. Resolve that case in the plane
    /// before claiming contact. The label carries no certainty receipt.
    pub const fn may_intersect(self) -> bool {
        !matches!(self, Self::Disjoint)
    }
}

/// Intersection relation between a 3D ray and a triangle.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RayTriangleIntersection {
    /// The ray and triangle have no point in common.
    Disjoint,
    /// The ray intersects the relative interior of the triangle at positive
    /// ray parameter.
    Proper,
    /// The ray touches a triangle edge or vertex, or starts on the triangle.
    BoundaryTouch,
    /// The ray lies on the triangle's supporting plane; overlap with the triangle
    /// has not been decided and the sets may be disjoint.
    Coplanar,
}

impl RayTriangleIntersection {
    /// Keep every candidate except [`Self::Disjoint`]. A coplanar ray
    /// can point away from the triangle. Test the forward half-line in
    /// the plane before claiming contact and retain the predicate receipt.
    pub const fn may_intersect(self) -> bool {
        !matches!(self, Self::Disjoint)
    }
}

/// Intersection relation between two closed 3D triangles.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TriangleTriangleIntersection {
    /// At least one input triangle is degenerate, so no two-triangle area
    /// relation is asserted.
    Degenerate,
    /// The closed triangles have no point in common.
    Disjoint,
    /// The triangles lie in distinct planes and meet.
    ///
    /// This includes transverse line-segment intersections. Downstream
    /// arrangement builders can refine the retained edge reports into exact
    /// split events.
    NonCoplanarIntersection,
    /// The noncoplanar classifier reports boundary contact.
    BoundaryTouch,
    /// The triangles are coplanar and their planar projections are disjoint.
    CoplanarDisjoint,
    /// The coplanar triangles have exactly one common point.
    CoplanarTouching,
    /// The triangles are coplanar and overlap with positive projected area or
    /// a positive-length edge interval.
    CoplanarOverlapping,
}

impl TriangleTriangleIntersection {
    /// Return true for every reported contact. False also covers a
    /// degenerate input, where this classifier gives no contact decision.
    pub const fn intersects(self) -> bool {
        !matches!(
            self,
            Self::Degenerate | Self::Disjoint | Self::CoplanarDisjoint
        )
    }

    /// Returns whether the relation needs a downstream arrangement/split builder.
    pub const fn needs_construction(self) -> bool {
        matches!(
            self,
            Self::NonCoplanarIntersection
                | Self::BoundaryTouch
                | Self::CoplanarTouching
                | Self::CoplanarOverlapping
        )
    }
}

/// Location of a point relative to a closed 2D polygon ring.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RingPointLocation {
    /// The point lies outside the ring according to the selected ring rule.
    Outside,
    /// The point lies on a ring edge or vertex.
    Boundary,
    /// The point lies inside the ring according to the selected ring rule.
    Inside,
}

impl RingPointLocation {
    /// Returns whether the location is inside or on the ring boundary.
    pub const fn is_inside_or_boundary(self) -> bool {
        matches!(self, Self::Boundary | Self::Inside)
    }
}

/// Local turn consistency for a polygonal ring under the producer's policy.
///
/// This summarizes cyclic orientation signs, not polygon validity or absence
/// of self-intersections. [`crate::RingView::turns`] carries the qualification
/// separately. A bare label under an approximate policy cannot establish
/// that all consumed turns were certified.
/// Later visibility, containment and intersection still need their predicates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RingConvexity {
    /// Fewer than three vertices after removing a structurally repeated closing
    /// vertex, or every decided local turn is zero.
    Degenerate,
    /// Every decided nonzero local turn has the same sign and no turn is unknown.
    LocallyConvex,
    /// Visited nonzero turns contain both signs; the scan can stop before later turns.
    MixedTurns,
    /// A bare summary lost the reason a visited turn remained unresolved.
    /// Qualified queries return the outer [`crate::PredicateOutcome::Unknown`].
    Unknown,
}

/// Location of a [`hyperreal::Real`] value relative to a closed Real interval.
///
/// The classifier first compares the endpoints. An approximate order
/// requires testing both against the value. If both comparisons report
/// equality, AtLowerEndpoint takes precedence. Preserve the receipt
/// before using any endpoint match as an incidence proof.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RealIntervalLocation {
    /// The value is strictly below the interval's lower endpoint.
    Below,
    /// The value equals the interval's lower endpoint.
    AtLowerEndpoint,
    /// The value is strictly between the interval endpoints.
    Interior,
    /// The value equals the interval's upper endpoint.
    AtUpperEndpoint,
    /// The value is strictly above the interval's upper endpoint.
    Above,
}

impl RealIntervalLocation {
    /// Returns whether the value lies in the closed interval.
    pub const fn is_inside_or_boundary(self) -> bool {
        matches!(
            self,
            Self::AtLowerEndpoint | Self::Interior | Self::AtUpperEndpoint
        )
    }
}

/// Intersection relation between two closed Real intervals.
///
/// The current classifier's Overlapping variant also includes a zero-length
/// interval strictly inside another. Inspect source extents separately before
/// inferring positive-length intersection; retain the producer's certainty.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ClosedIntervalIntersection {
    /// The closed intervals have no value in common.
    Disjoint,
    /// One normalized upper endpoint equals the other's lower endpoint.
    Touching,
    /// Neither normalized interval ends at or before the other's start.
    /// For positive-length inputs this implies more than one common value;
    /// a contained singleton interval also receives this label.
    Overlapping,
}

impl ClosedIntervalIntersection {
    /// Returns whether the intervals have at least one value in common.
    pub const fn intersects(self) -> bool {
        !matches!(self, Self::Disjoint)
    }
}

/// Location of a point relative to a closed 2D axis-aligned box.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Aabb2PointLocation {
    /// The point lies outside the box.
    Outside,
    /// The point lies on a box edge or corner.
    Boundary,
    /// The point lies strictly inside the box.
    Inside,
}

impl Aabb2PointLocation {
    /// Returns whether the location is inside or on the box boundary.
    pub const fn is_inside_or_boundary(self) -> bool {
        matches!(self, Self::Boundary | Self::Inside)
    }
}

/// Location of a point relative to a closed 3D axis-aligned box.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Aabb3PointLocation {
    /// The point lies outside the box.
    Outside,
    /// The point lies on a box face, edge, or corner.
    Boundary,
    /// The point lies strictly inside the box.
    Inside,
}

impl Aabb3PointLocation {
    /// Returns whether the location is inside or on the box boundary.
    pub const fn is_inside_or_boundary(self) -> bool {
        matches!(self, Self::Boundary | Self::Inside)
    }
}

/// Intersection relation between two closed 2D axis-aligned boxes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Aabb2Intersection {
    /// The boxes have no point in common.
    Disjoint,
    /// The intersection has zero area, including a point or segment strictly inside a box.
    Touching,
    /// The boxes overlap with positive area.
    Overlapping,
}

impl Aabb2Intersection {
    /// Returns whether the boxes have at least one point in common.
    pub const fn intersects(self) -> bool {
        !matches!(self, Self::Disjoint)
    }
}

/// Intersection relation between two closed 3D axis-aligned boxes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Aabb3Intersection {
    /// The boxes are disjoint on at least one axis.
    Disjoint,
    /// The boxes intersect, but at least one axis has zero-width overlap.
    Touching,
    /// The boxes overlap with positive extent on all three axes.
    Overlapping,
}

impl Aabb3Intersection {
    /// Returns whether the boxes intersect inclusively.
    pub const fn intersects(self) -> bool {
        !matches!(self, Self::Disjoint)
    }

    /// Returns whether a broad-phase user must keep this pair for narrow phase.
    pub const fn needs_narrow_phase(self) -> bool {
        self.intersects()
    }
}

#[cfg(test)]
/// Direct variant-query witnesses; source geometry and degeneracy are not constructed here.
mod tests {
    use super::SegmentIntersection;

    #[test]
    /// Include both kinds of identity in the same endpoint-pair grouping.
    fn segment_intersection_policy_helpers_cover_identical_overlap() {
        assert!(SegmentIntersection::Disjoint.is_disjoint());
        assert!(!SegmentIntersection::Disjoint.intersects());
        assert!(SegmentIntersection::Proper.is_proper_crossing());
        assert!(SegmentIntersection::EndpointTouch.is_endpoint_touch());
        assert!(SegmentIntersection::CollinearOverlap.is_collinear_overlap_or_identical());
        assert!(SegmentIntersection::Identical.is_collinear_overlap_or_identical());
        assert!(SegmentIntersection::Identical.intersects());
    }
}
