//! Fixed integer witnesses shared by the spatial triangle latency and memory runs.
//! All three paths check the same Boolean on every iteration. These fixtures
//! avoid the external oracle's known domain failures and cannot establish
//! equivalence on arbitrary triangles.

use crate::{certified, triangles};
use hyperlimit::{
    Point3, PredicatePolicy, RayTriangleIntersection, SegmentTriangleIntersection, Sign,
    Triangle3Location, classify_point_triangle3, classify_ray_triangle3_intersection,
    classify_segment_triangle3_intersection, classify_triangle_triangle3, orient3,
};

/// A single fixed comparison. Discriminants are the operation numbers of
/// the direct and retained C++ triangle queries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(i32)]
pub enum TriangleBenchmark {
    /// D lies strictly below the plane ABC.
    Coplanar = 0,
    /// D belongs to the closed triangle on edge AB.
    Contains = 1,
    /// D belongs to the finite edge AC.
    OnEdge = 2,
    /// D lies strictly inside the triangle in its own plane.
    Inside = 3,
    /// The finite segment DE pierces the relative interior of ABC.
    Segment = 4,
    /// The line DE pierces ABC behind D, outside the segment and forward ray.
    Line = 5,
    /// Edge DE of triangle DEF pierces ABC.
    Triangle = 6,
}

impl TriangleBenchmark {
    /// Resolve a current operation ID. The archived numbered IDs denote other
    /// workloads and are deliberately absent from this catalog.
    pub fn from_id(id: &str) -> Option<Self> {
        Some(match id {
            "geometry3.triangle_is_coplanar" => Self::Coplanar,
            "geometry3.triangle_contains" => Self::Contains,
            "geometry3.triangle_on_edge" => Self::OnEdge,
            "geometry3.triangle_inside" => Self::Inside,
            "geometry3.triangle_intersects_segment" => Self::Segment,
            "geometry3.triangle_intersects_line" => Self::Line,
            "geometry3.triangle_intersects_triangle" => Self::Triangle,
            _ => return None,
        })
    }

    /// Six packed XYZ triples in A–F order. ABC is the nonnegative part
    /// of z = 0 satisfying 17x + 13y ≤ 221. The transverse line cuts the
    /// plane at (3,4,0), where the left side is 103.
    pub const fn coordinates(self) -> [i64; 18] {
        let [x, y, z] = match self {
            Self::Contains => [3, 0, 0],
            Self::OnEdge => [0, 4, 0],
            Self::Inside => [3, 4, 0],
            Self::Line => [3, 4, 2],
            Self::Coplanar | Self::Segment | Self::Triangle => [3, 4, -2],
        };
        [0, 0, 0, 13, 0, 0, 0, 17, 0, x, y, z, 3, 4, 19, 19, 19, 3]
    }

    /// Number of scalars the native predicate consumes from the shared
    /// six-point fixture. Unused points must never be passed to CORE.
    pub(super) const fn coordinate_count(self) -> usize {
        match self {
            Self::Coplanar | Self::Contains | Self::OnEdge | Self::Inside => 12,
            Self::Segment | Self::Line => 15,
            Self::Triangle => 18,
        }
    }

    /// Prepare integer inputs once for the direct adapter. Each invocation
    /// checks the expected native Boolean and panics on error or mismatch.
    pub fn oracle_runner(self) -> impl Fn() -> bool {
        let c = self.coordinates();
        move || {
            let observed = match self {
                Self::Coplanar => triangles::coplanar(c[..12].try_into().unwrap()),
                Self::Contains => triangles::reports_containment(c[..12].try_into().unwrap()),
                Self::OnEdge => triangles::on_edge(c[..12].try_into().unwrap()),
                Self::Inside => triangles::reports_interior(c[..12].try_into().unwrap()),
                Self::Segment => triangles::reports_segment_hit(c[..15].try_into().unwrap()),
                Self::Line => triangles::reports_line_hit(c[..15].try_into().unwrap()),
                Self::Triangle => triangles::reports_triangle_hit(c),
            }
            .unwrap();
            assert_eq!(observed, self.expected(), "{self:?}");
            observed
        }
    }

    /// Independent Boolean implied by the authored integer coordinates.
    pub const fn expected(self) -> bool {
        !matches!(self, Self::Coplanar)
    }

    /// Lift each packed integer triple directly into an exact point.
    fn points(self) -> [Point3; 6] {
        let coords = self.coordinates();
        std::array::from_fn(|i| {
            let j = 3 * i;
            Point3::new(coords[j].into(), coords[j + 1].into(), coords[j + 2].into())
        })
    }

    /// Retain exact input points and return the operation used by both Rust
    /// measurement paths. A mismatch, refusal or approximate terminal fails
    /// the run, even under a policy allowing the terminal.
    pub fn hyper_runner(self, policy: PredicatePolicy) -> impl Fn() -> bool {
        let points = self.points();
        move || {
            let result = self.evaluate(&points, policy);
            assert_eq!(result, self.expected(), "{self:?}");
            result
        }
    }

    /// Reduce native predicates to the Boolean the external operation asks for.
    /// All benchmark triangles are nondegenerate. Linear probes are transverse,
    /// so a coplanar candidate would be a broken fixture, not a hit.
    fn evaluate(self, points: &[Point3; 6], policy: PredicatePolicy) -> bool {
        let [a, b, c, d, e, f] = points;
        match self {
            Self::Coplanar => certified(orient3(a, b, c, d, policy)) == Sign::Zero,
            Self::Contains | Self::OnEdge | Self::Inside => {
                let location = certified(classify_point_triangle3(a, b, c, d, policy));
                match location {
                    Triangle3Location::Inside => self != Self::OnEdge,
                    Triangle3Location::OnEdge | Triangle3Location::OnVertex => self != Self::Inside,
                    Triangle3Location::Outside => false,
                    Triangle3Location::OffPlane | Triangle3Location::Degenerate => {
                        panic!("invalid planar point fixture: {location:?}")
                    }
                }
            }
            Self::Segment => match certified(classify_segment_triangle3_intersection(
                d, e, a, b, c, policy,
            )) {
                SegmentTriangleIntersection::Proper
                | SegmentTriangleIntersection::BoundaryTouch => true,
                SegmentTriangleIntersection::Disjoint => false,
                SegmentTriangleIntersection::Coplanar => panic!("expected transverse segment"),
            },
            Self::Line => {
                // The two opposite rays from D cover the whole line, including D.
                let hit = |direction| match certified(classify_ray_triangle3_intersection(
                    d, &direction, a, b, c, policy,
                )) {
                    RayTriangleIntersection::Proper | RayTriangleIntersection::BoundaryTouch => {
                        true
                    }
                    RayTriangleIntersection::Disjoint => false,
                    RayTriangleIntersection::Coplanar => panic!("expected transverse line"),
                };
                hit((e - d).into()) || hit((d - e).into())
            }
            Self::Triangle => certified(classify_triangle_triangle3(a, b, c, d, e, f, policy))
                .relation
                .intersects(),
        }
    }
}

#[cfg(test)]
/// Guard the distinction between a complete line and a bounded probe, and
/// the distinction between a certified Boolean and an unresolved decision.
mod tests {
    use super::*;
    use hyperlimit::{Certainty, Escalation, PredicateOutcome, RefinementNeed};

    /// A hit outside DE survives reversal, while translating the same line
    /// beyond the triangle's x extent removes the hit in both directions.
    #[test]
    fn line_is_unbounded_in_both_directions() {
        let mut points = TriangleBenchmark::Line.points();
        for _ in 0..2 {
            assert!(TriangleBenchmark::Line.evaluate(&points, PredicatePolicy::STRICT));
            assert!(!TriangleBenchmark::Segment.evaluate(&points, PredicatePolicy::STRICT));
            points.swap(3, 4);
        }
        points[3] = Point3::new(30.into(), 4.into(), 2.into());
        points[4] = Point3::new(30.into(), 4.into(), 19.into());
        assert!(!TriangleBenchmark::Line.evaluate(&points, PredicatePolicy::STRICT));
    }

    /// Even the expected Boolean must carry a certified decision.
    #[test]
    #[should_panic(expected = "uncertified benchmark: Decided")]
    fn rejects_terminal() {
        certified(PredicateOutcome::Decided {
            value: true,
            certainty: Certainty::Approximate,
            stage: Escalation::Refined,
        });
    }

    /// An unresolved predicate cannot be counted as a miss.
    #[test]
    #[should_panic(expected = "uncertified benchmark: Unknown")]
    fn rejects_unknown() {
        certified(PredicateOutcome::<bool>::Unknown {
            needed: RefinementNeed::Unsupported,
            stage: Escalation::Undecided,
        });
    }
}
