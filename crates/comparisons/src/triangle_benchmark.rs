//! Fixed integer witnesses shared by the spatial triangle latency and memory runs.
//! The three paths require the same Boolean on every iteration. Agreement
//! does not establish that CORE witnessed the contact. In the triangle pair,
//! CORE treats the first disjoint edge's dimension −1 as true, while a
//! different edge proves the actual hit. Run native calls serially.
//! No work limit or recovery from native termination is provided.

use crate::{certified, distance_benchmark::p3, triangles};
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

/// Exact triangle and query sites prepared before timing.
struct Inputs {
    /// Counterclockwise ABC in the plane z = 0.
    triangle: [Point3; 3],
    /// Query point or first site of the second operand.
    d: Point3,
    /// Second site for a segment, a line or a triangle.
    e: Option<Point3>,
    /// Third site only when comparing two triangles.
    f: Option<Point3>,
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

    /// Borrow exactly the XYZ triples consumed by this query, in A–F order.
    /// Point tests use 12 integers, line and segment tests 15, triangle pairs 18.
    /// ABC is the part of z = 0 with x, y ≥ 0 and 17x + 13y ≤ 221. The
    /// transverse line cuts it at (3,4,0), where the left side is 103.
    pub const fn coordinates(self) -> &'static [i64] {
        match self {
            Self::Coplanar => &[0, 0, 0, 13, 0, 0, 0, 17, 0, 3, 4, -2],
            Self::Contains => &[0, 0, 0, 13, 0, 0, 0, 17, 0, 3, 0, 0],
            Self::OnEdge => &[0, 0, 0, 13, 0, 0, 0, 17, 0, 0, 4, 0],
            Self::Inside => &[0, 0, 0, 13, 0, 0, 0, 17, 0, 3, 4, 0],
            Self::Segment => &[0, 0, 0, 13, 0, 0, 0, 17, 0, 3, 4, -2, 3, 4, 19],
            Self::Line => &[0, 0, 0, 13, 0, 0, 0, 17, 0, 3, 4, 2, 3, 4, 19],
            Self::Triangle => &[0, 0, 0, 13, 0, 0, 0, 17, 0, 3, 4, -2, 3, 4, 19, 19, 19, 3],
        }
    }

    /// Prepare integer inputs once for the direct adapter. Each invocation
    /// checks the expected native Boolean and panics on error or mismatch.
    pub fn oracle_runner(self) -> impl Fn() -> bool {
        let c = self.coordinates();
        move || {
            let observed = match self {
                Self::Coplanar => triangles::coplanar(c.try_into().unwrap()),
                Self::Contains => triangles::reports_containment(c.try_into().unwrap()),
                Self::OnEdge => triangles::on_edge(c.try_into().unwrap()),
                Self::Inside => triangles::reports_interior(c.try_into().unwrap()),
                Self::Segment => triangles::reports_segment_hit(c.try_into().unwrap()),
                Self::Line => triangles::reports_line_hit(c.try_into().unwrap()),
                Self::Triangle => triangles::reports_triangle_hit(c.try_into().unwrap()),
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

    /// Lift each supplied triple once. Shorter probes have no unused sites.
    fn points(self) -> Inputs {
        let ([a, b, c, d, tail @ ..], []) = self.coordinates().as_chunks::<3>() else {
            unreachable!("expected ABC and at least one complete query site")
        };
        let point = |&[x, y, z]: &[i64; 3]| p3(x, y, z);
        Inputs {
            triangle: [a, b, c].map(point),
            d: point(d),
            e: tail.first().map(point),
            f: tail.get(1).map(point),
        }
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
    /// so a coplanar candidate would signal a broken fixture.
    fn evaluate(self, points: &Inputs, policy: PredicatePolicy) -> bool {
        let Inputs {
            triangle: [a, b, c],
            d,
            e,
            f,
        } = points;
        match (self, e, f) {
            (Self::Coplanar, None, None) => certified(orient3(a, b, c, d, policy)) == Sign::Zero,
            (Self::Contains | Self::OnEdge | Self::Inside, None, None) => {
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
            (Self::Segment, Some(e), None) => match certified(
                classify_segment_triangle3_intersection(d, e, a, b, c, policy),
            ) {
                SegmentTriangleIntersection::Proper
                | SegmentTriangleIntersection::BoundaryTouch => true,
                SegmentTriangleIntersection::Disjoint => false,
                SegmentTriangleIntersection::Coplanar => panic!("expected transverse segment"),
            },
            (Self::Line, Some(e), None) => {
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
            (Self::Triangle, Some(e), Some(f)) => {
                certified(classify_triangle_triangle3(a, b, c, d, e, f, policy))
                    .relation
                    .intersects()
            }
            _ => unreachable!("wrong triangle fixture arity"),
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
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let mut points = TriangleBenchmark::Line.points();
            for hit in [true, false] {
                if !hit {
                    points.d = p3(30, 4, 2);
                    points.e = Some(p3(30, 4, 19));
                }
                for _ in 0..2 {
                    assert_eq!(TriangleBenchmark::Line.evaluate(&points, policy), hit);
                    assert!(!TriangleBenchmark::Segment.evaluate(&points, policy));
                    std::mem::swap(&mut points.d, points.e.as_mut().unwrap());
                }
            }
        }
    }

    /// CORE T9. Both rays stay at z = 1. Three directions parallel to
    /// triangle edges and the oblique control must all be certified misses.
    #[test]
    fn lines_in_a_separate_parallel_plane_miss() {
        for (dx, dy) in [(0, 1), (1, -1), (1, 0), (1, 1)] {
            let points = Inputs {
                triangle: [p3(0, 0, 0), p3(6, 0, 0), p3(0, 6, 0)],
                d: p3(1, 1, 1),
                e: Some(p3(1 + dx, 1 + dy, 1)),
                f: None,
            };
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                assert!(!TriangleBenchmark::Line.evaluate(&points, policy));
                assert!(!TriangleBenchmark::Segment.evaluate(&points, policy));
            }
        }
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
