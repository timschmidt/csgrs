//! Integer witnesses for discrete line, segment and plane comparisons.
//!
//! Each ID fixes a coordinate sequence and one expected result. The one-shot
//! adapter and retained spatial constructor use the prefix required by each
//! query. Hyper and retained fixtures prepare geometry outside the timed loop.
//! Scalar signs and orientations use −1, 0 and 1. A dimension of −1 denotes the
//! empty intersection. Native exceptions have distinct statuses and cannot pass
//! the result check. These fixtures use nonzero directions and proper planes.

use hyperlimit::{
    LineSide, Plane3, PlaneSegmentRelation, PlaneSide, Point2, Point3, PointSegmentLocation,
    PredicatePolicy, Segment3Intersection, SegmentIntersection, Sign, classify_plane_segment,
    classify_point_line, classify_point_plane, classify_point_segment, classify_real_sign,
    classify_segment_intersection, classify_segment3_intersection, orient3,
    oriented_plane3_evidence, point_on_segment, point_on_segment3,
};
use hyperreal::Real;

use crate::{NativeBenchmarkFixture, certified, ec_benchmark_relation_new, lines, spatial};

/// Retained constructor discriminator. Within each family, operation codes
/// are those of the matching one-shot C function.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
enum Family {
    /// Three planar points in endpoint, query, endpoint order.
    Between = 0,
    /// Two planar supporting lines AB and CD, or line AB and point C.
    Line2 = 1,
    /// Two closed planar segments AB and CD, or segment AB and point C.
    Segment2 = 2,
    /// Two spatial supporting lines AB and CD, or line AB and point C.
    Line3 = 3,
    /// Two closed spatial segments AB and CD, or segment AB and point C.
    Segment3 = 4,
    /// Oriented plane ABC with D, line DE, segment DE or plane DEF.
    Plane = 5,
}

/// One fixed query shared by the latency and memory runners. Use
/// [`RELATION_BENCHMARKS`] to enumerate the supported inputs.
#[derive(Clone, Copy, Debug)]
pub struct RelationBenchmark {
    /// Stable measurement name, distinct from the archived numbered operations.
    id: &'static str,
    /// Native constructor and point packing convention.
    family: Family,
    /// One-shot selector within the family. Betweenness uses zero.
    operation: i32,
    /// Consecutive XY or XYZ coordinates in native argument order.
    coordinates: &'static [i64],
    /// Authored sign, Boolean or dimension required of all three paths.
    expected: i32,
}

/// Bind a native selector and its witness to a measurement name.
const fn case(
    id: &'static str,
    family: Family,
    operation: i32,
    coordinates: &'static [i64],
    expected: i32,
) -> RelationBenchmark {
    RelationBenchmark {
        id,
        family,
        operation,
        coordinates,
        expected,
    }
}

/// Two nonparallel lines in the plane. C is strictly to the left of AB.
const CROSSING: &[i64] = &[0, 0, 13, 2, 3, 17, 19, -7];
/// Collinear segments overlap on the interval from (6,1) to (12,2).
const OVERLAP: &[i64] = &[0, 0, 12, 2, 6, 1, 18, 3];
/// C belongs to the extension of AB beyond B.
const EXTENSION: &[i64] = &[0, 0, 0, 6, 0, 0, 9, 0, 0, 9, 2, 0];
/// Both spatial lines point along x, at different y coordinates.
const PARALLEL: &[i64] = &[0, 0, 0, 6, 0, 0, 0, 2, 0, 6, 2, 0];
/// Perpendicular directions at different heights make AB and CD skew.
const SKEW: &[i64] = &[0, 0, 0, 6, 0, 0, 3, -3, 1, 3, 3, 1];
/// ABC is z = 0 and DEF is x = 4. DE meets ABC only behind D.
const ABOVE: &[i64] = &[0, 0, 0, 13, 0, 0, 0, 17, 0, 4, 5, 2, 4, 5, 19, 4, 0, 7];
/// Both endpoints of DE belong to z = 0. F lies outside that plane.
const IN_PLANE: &[i64] = &[0, 0, 0, 13, 0, 0, 0, 17, 0, 4, 5, 0, 4, 1, 0, 4, 0, 7];

/// Named inputs for strict betweenness and discrete relations. Point and
/// segment probes deliberately distinguish strict, closed and unbounded domains.
pub const RELATION_BENCHMARKS: &[RelationBenchmark] = &[
    case(
        "geometry2.strict_between",
        Family::Between,
        0,
        &[0, 0, 6, 1, 12, 2],
        1,
    ),
    case("geometry2.line_side", Family::Line2, 0, CROSSING, -1),
    case(
        "geometry2.line_contains_point",
        Family::Line2,
        1,
        &[0, 0, 12, 2, 18, 3, 18, 4],
        1,
    ),
    case(
        "geometry2.lines_parallel",
        Family::Line2,
        2,
        &[0, 0, 12, 2, 0, 1, 12, 3],
        1,
    ),
    case(
        "geometry2.line_intersection_dimension",
        Family::Line2,
        3,
        CROSSING,
        0,
    ),
    case("geometry2.lines_coincident", Family::Line2, 4, OVERLAP, 1),
    case(
        "geometry2.line_is_vertical",
        Family::Line2,
        5,
        &[3, -2, 3, 9, 0, 0, 1, 0],
        1,
    ),
    case(
        "geometry2.line_is_horizontal",
        Family::Line2,
        6,
        &[0, 4, 12, 4, 0, 0, 0, 1],
        1,
    ),
    case(
        "geometry2.segment_contains_point",
        Family::Segment2,
        0,
        &[0, 0, 12, 2, 12, 2, 12, 3],
        1,
    ),
    case(
        "geometry2.segment_intersection_dimension",
        Family::Segment2,
        1,
        OVERLAP,
        1,
    ),
    case(
        "geometry2.segments_coincident",
        Family::Segment2,
        2,
        OVERLAP,
        0,
    ),
    case(
        "geometry2.segments_parallel",
        Family::Segment2,
        3,
        CROSSING,
        0,
    ),
    case(
        "geometry3.line_contains_point",
        Family::Line3,
        0,
        EXTENSION,
        1,
    ),
    case("geometry3.lines_parallel", Family::Line3, 1, PARALLEL, 1),
    case("geometry3.lines_skew", Family::Line3, 2, SKEW, 1),
    case(
        "geometry3.line_intersection_dimension",
        Family::Line3,
        3,
        PARALLEL,
        -1,
    ),
    case("geometry3.lines_coincident", Family::Line3, 4, PARALLEL, 0),
    case(
        "geometry3.segment_contains_point",
        Family::Segment3,
        0,
        EXTENSION,
        0,
    ),
    case(
        "geometry3.segment_intersection_dimension",
        Family::Segment3,
        1,
        SKEW,
        -1,
    ),
    case(
        "geometry3.segments_coincident",
        Family::Segment3,
        2,
        &[0, 0, 0, 6, 0, 0, 6, 0, 0, 0, 0, 0],
        1,
    ),
    case("geometry3.segments_coplanar", Family::Segment3, 3, SKEW, 0),
    case("geometry3.plane_contains_point", Family::Plane, 0, ABOVE, 0),
    case("geometry3.plane_side", Family::Plane, 1, ABOVE, 1),
    case(
        "geometry3.plane_contains_line",
        Family::Plane,
        2,
        IN_PLANE,
        1,
    ),
    case("geometry3.plane_line_dimension", Family::Plane, 3, ABOVE, 0),
    case(
        "geometry3.plane_contains_segment",
        Family::Plane,
        4,
        IN_PLANE,
        1,
    ),
    case(
        "geometry3.plane_segment_dimension",
        Family::Plane,
        5,
        ABOVE,
        -1,
    ),
    case(
        "geometry3.planes_parallel",
        Family::Plane,
        6,
        &[0, 0, 0, 13, 0, 0, 0, 17, 0, 0, 0, 2, 13, 0, 2, 0, 17, 2],
        1,
    ),
    case(
        "geometry3.plane_plane_dimension",
        Family::Plane,
        7,
        ABOVE,
        1,
    ),
];

impl RelationBenchmark {
    /// Return the Criterion and isolated worker ID.
    pub const fn id(self) -> &'static str {
        self.id
    }

    /// Look up a current fixture without accepting aliases or retired IDs.
    pub(crate) fn find(id: &str) -> Option<Self> {
        RELATION_BENCHMARKS
            .iter()
            .copied()
            .find(|case| case.id == id)
    }

    /// Copy the fixed inputs into a native fixture. The caller takes ownership
    /// of a non-null result and must release it via the fixture destructor.
    pub(super) fn native(self) -> *mut NativeBenchmarkFixture {
        let count = match (self.family, self.operation) {
            (Family::Line3 | Family::Segment3, 0) => 9,
            (Family::Plane, 0 | 1) => 12,
            (Family::Plane, 2..=5) => 15,
            _ => self.coordinates.len(),
        };
        let inputs = &self.coordinates[..count];
        // SAFETY: the packed slice is live, and C++ checks its exact length
        // for this family before constructing any point.
        unsafe {
            ec_benchmark_relation_new(
                self.family as i32,
                self.operation,
                inputs.as_ptr(),
                inputs.len(),
                self.expected,
            )
        }
    }

    /// Run one C adapter call and require the exact expected code. A native
    /// exception or an incorrect observation aborts the measurement.
    pub fn oracle(self) -> i32 {
        let c = self.coordinates;
        let result = match self.family {
            Family::Between => i32::from(lines::between2(c.try_into().unwrap()).unwrap()),
            Family::Line2 => match self.operation {
                0 => lines::line2_orientation(c[..6].try_into().unwrap()).unwrap(),
                1 => i32::from(lines::line2_contains(c[..6].try_into().unwrap()).unwrap()),
                2 => i32::from(lines::line2_parallel(c.try_into().unwrap()).unwrap()),
                3 => lines::line2_reported_dimension(c.try_into().unwrap()).unwrap(),
                4 => i32::from(lines::line2_coincident(c.try_into().unwrap()).unwrap()),
                5 => i32::from(lines::line2_vertical(c[..4].try_into().unwrap()).unwrap()),
                6 => i32::from(lines::line2_horizontal(c[..4].try_into().unwrap()).unwrap()),
                _ => unreachable!("fixed Line2 selector"),
            },
            Family::Segment2 => match self.operation {
                0 => i32::from(lines::segment2_contains(c[..6].try_into().unwrap()).unwrap()),
                1 => lines::segment2_reported_dimension(c.try_into().unwrap()).unwrap(),
                2 => i32::from(lines::segment2_coincident(c.try_into().unwrap()).unwrap()),
                3 => i32::from(lines::segment2_parallel(c.try_into().unwrap()).unwrap()),
                _ => unreachable!("fixed Segment2 selector"),
            },
            Family::Line3 => match self.operation {
                0 => i32::from(spatial::line3_contains(c[..9].try_into().unwrap()).unwrap()),
                1 => i32::from(spatial::line3_parallel(c[..12].try_into().unwrap()).unwrap()),
                2 => i32::from(spatial::line3_skew(c[..12].try_into().unwrap()).unwrap()),
                3 => spatial::line3_reported_dimension(c[..12].try_into().unwrap()).unwrap(),
                4 => i32::from(spatial::line3_coincident(c[..12].try_into().unwrap()).unwrap()),
                _ => unreachable!("fixed Line3 selector"),
            },
            Family::Segment3 => match self.operation {
                0 => i32::from(spatial::segment3_contains(c[..9].try_into().unwrap()).unwrap()),
                1 => spatial::segment3_reported_dimension(c[..12].try_into().unwrap()).unwrap(),
                2 => i32::from(spatial::segment3_coincident(c[..12].try_into().unwrap()).unwrap()),
                3 => i32::from(spatial::segment3_coplanar(c[..12].try_into().unwrap()).unwrap()),
                _ => unreachable!("fixed Segment3 selector"),
            },
            Family::Plane => match self.operation {
                0 => {
                    i32::from(spatial::plane3_contains_point(c[..12].try_into().unwrap()).unwrap())
                }
                1 => spatial::plane3_side(c[..12].try_into().unwrap()).unwrap(),
                2 => i32::from(spatial::plane3_contains_line(c[..15].try_into().unwrap()).unwrap()),
                3 => spatial::plane3_line_reported_dimension(c[..15].try_into().unwrap()).unwrap(),
                4 => i32::from(
                    spatial::plane3_contains_segment(c[..15].try_into().unwrap()).unwrap(),
                ),
                5 => {
                    spatial::plane3_segment_reported_dimension(c[..15].try_into().unwrap()).unwrap()
                }
                6 => i32::from(spatial::plane3_parallel(c[..18].try_into().unwrap()).unwrap()),
                7 => spatial::plane3_reported_dimension(c[..18].try_into().unwrap()).unwrap(),
                _ => unreachable!("fixed Plane selector"),
            },
        };
        assert_eq!(result, self.expected, "{}", self.id);
        result
    }

    /// Construct exact Rust inputs outside the loop. Each invocation checks
    /// the decision and rejects unknown or approximate predicate outcomes.
    pub fn hyper_runner(self, policy: PredicatePolicy) -> impl Fn() -> i32 {
        let c = self.coordinates;
        let point = |i| Point2::new(Real::from(c[i]), Real::from(c[i + 1]));
        let xyz = |i| Point3::new(Real::from(c[i]), Real::from(c[i + 1]), Real::from(c[i + 2]));
        let inputs = match self.family {
            Family::Between => Inputs::Between([point(0), point(2), point(4)]),
            Family::Line2 | Family::Segment2 => {
                Inputs::Planar(std::array::from_fn(|i| point(2 * i)))
            }
            Family::Line3 | Family::Segment3 => {
                Inputs::Spatial(std::array::from_fn(|i| xyz(3 * i)))
            }
            Family::Plane => {
                let [a, b, c, d, e, f] = std::array::from_fn(|i| xyz(3 * i));
                // Hyperlimit negates the cross product. Swap the last two sites
                // to use the oracle's positive (B-A) x (C-A) convention.
                let first = oriented_plane3_evidence(&a, &c, &b).plane().clone();
                let second = oriented_plane3_evidence(&d, &f, &e).plane().clone();
                Inputs::Planes(first, second, d, e)
            }
        };
        move || {
            let result = match &inputs {
                Inputs::Between([a, b, c]) => i32::from(
                    certified(classify_point_segment(a, c, b, policy))
                        == PointSegmentLocation::OnSegment,
                ),
                Inputs::Planar(points) => self.planar(points, policy),
                Inputs::Spatial(points) => self.spatial(points, policy),
                Inputs::Planes(first, second, d, e) => self.planes(first, second, d, e, policy),
            };
            assert_eq!(result, self.expected, "{}", self.id);
            result
        }
    }

    /// Use the reversed native side convention and distinguish a positive
    /// overlap from equality of the complete closed segments.
    fn planar(self, [a, b, c, d]: &[Point2; 4], policy: PredicatePolicy) -> i32 {
        let side = || certified(classify_point_line(a, b, c, policy));
        let parallel = || zero(&(b - a).wedge(&(d - c)), policy);
        let hit = || certified(classify_segment_intersection(a, b, c, d, policy));
        match (self.family, self.operation) {
            (Family::Line2, 0) => match side() {
                LineSide::Left => -1,
                LineSide::On => 0,
                LineSide::Right => 1,
            },
            (Family::Line2, 1) => i32::from(side() == LineSide::On),
            (Family::Line2, 2) | (Family::Segment2, 3) => i32::from(parallel()),
            (Family::Line2, 3) => {
                if !parallel() {
                    0
                } else if side() == LineSide::On {
                    1
                } else {
                    -1
                }
            }
            (Family::Line2, 4) => i32::from(parallel() && side() == LineSide::On),
            (Family::Line2, 5) => i32::from(zero(&(&b.x - &a.x), policy)),
            (Family::Line2, 6) => i32::from(zero(&(&b.y - &a.y), policy)),
            (Family::Segment2, 0) => i32::from(certified(point_on_segment(a, b, c, policy))),
            (Family::Segment2, 1) => match hit() {
                SegmentIntersection::Disjoint => -1,
                SegmentIntersection::Proper | SegmentIntersection::EndpointTouch => 0,
                SegmentIntersection::Identical | SegmentIntersection::CollinearOverlap => 1,
            },
            (Family::Segment2, 2) => i32::from(hit() == SegmentIntersection::Identical),
            _ => unreachable!("invalid planar selector"),
        }
    }

    /// Coplanarity alone does not separate parallel, coincident and crossing
    /// lines. Use cross products for direction and unbounded point incidence.
    fn spatial(self, [a, b, c, d]: &[Point3; 4], policy: PredicatePolicy) -> i32 {
        let on_line = || zero(&(b - a).cross(&(c - a)).norm_squared(), policy);
        let parallel = || zero(&(b - a).cross(&(d - c)).norm_squared(), policy);
        let skew = || certified(orient3(a, b, c, d, policy)) != Sign::Zero;
        let hit = || certified(classify_segment3_intersection(a, b, c, d, policy));
        match (self.family, self.operation) {
            (Family::Line3, 0) => i32::from(on_line()),
            (Family::Line3, 1) => i32::from(parallel()),
            (Family::Line3, 2) => i32::from(skew()),
            (Family::Line3, 3) => {
                if skew() {
                    -1
                } else if !parallel() {
                    0
                } else if on_line() {
                    1
                } else {
                    -1
                }
            }
            (Family::Line3, 4) => i32::from(parallel() && on_line()),
            (Family::Segment3, 0) => i32::from(certified(point_on_segment3(a, b, c, policy))),
            (Family::Segment3, 1) => match hit() {
                Segment3Intersection::SkewDisjoint | Segment3Intersection::CoplanarDisjoint => -1,
                Segment3Intersection::Proper | Segment3Intersection::EndpointTouch => 0,
                Segment3Intersection::Identical | Segment3Intersection::CollinearOverlap => 1,
            },
            (Family::Segment3, 2) => i32::from(hit() == Segment3Intersection::Identical),
            (Family::Segment3, 3) => i32::from(!skew()),
            _ => unreachable!("invalid spatial selector"),
        }
    }

    /// A line meets the plane at one point whenever its direction has
    /// nonzero normal component. A segment also requires a hit within DE.
    fn planes(
        self,
        first: &Plane3,
        second: &Plane3,
        d: &Point3,
        e: &Point3,
        policy: PredicatePolicy,
    ) -> i32 {
        let side = |p| certified(classify_point_plane(p, first, policy));
        let parallel = || {
            zero(
                &first
                    .normal
                    .to_vector()
                    .cross(&second.normal.to_vector())
                    .norm_squared(),
                policy,
            )
        };
        match self.operation {
            0 => i32::from(side(d) == PlaneSide::On),
            1 => match side(d) {
                PlaneSide::Above => 1,
                PlaneSide::Below => -1,
                PlaneSide::On => 0,
            },
            2 | 4 => i32::from(side(d) == PlaneSide::On && side(e) == PlaneSide::On),
            3 => {
                if !zero(&first.normal.to_vector().dot(&(e - d)), policy) {
                    0
                } else if side(d) == PlaneSide::On {
                    1
                } else {
                    -1
                }
            }
            5 => match certified(classify_plane_segment(first, d, e, policy)) {
                PlaneSegmentRelation::Coplanar => 1,
                PlaneSegmentRelation::Crossing | PlaneSegmentRelation::EndpointTouch => 0,
                PlaneSegmentRelation::Below | PlaneSegmentRelation::Above => -1,
            },
            6 => i32::from(parallel()),
            7 => {
                if !parallel() {
                    1
                } else if side(d) == PlaneSide::On {
                    2
                } else {
                    -1
                }
            }
            _ => unreachable!("invalid plane selector"),
        }
    }
}

/// Exact data retained by the Rust closure. Plane equations are built only
/// for the plane family, before timing or operation allocation accounting.
enum Inputs {
    /// Endpoints A and C with intermediate query B.
    Between(
        /// Arguments in native order. Rust passes the last point as the second endpoint.
        [Point2; 3],
    ),
    /// Planar endpoints A through D.
    Planar(
        /// The first pair defines the support or segment. C also serves as the point probe.
        [Point2; 4],
    ),
    /// Spatial endpoints A through D.
    Spatial(
        /// The two directed endpoint pairs used by cross products and orientation.
        [Point3; 4],
    ),
    /// Planes ABC and DEF plus endpoints D and E.
    Planes(
        /// Reference plane with the signed normal in native order.
        Plane3,
        /// Comparison plane for the parallelism and intersection dimension probes.
        Plane3,
        /// Query point D, also the start of the transverse or contained segment.
        Point3,
        /// Point E, defining the second end and the direction from D.
        Point3,
    ),
}

/// Consume a certified sign for a determinant, component or squared norm.
fn zero(value: &Real, policy: PredicatePolicy) -> bool {
    certified(classify_real_sign(value, policy)) == Sign::Zero
}

#[cfg(test)]
/// Use independent inputs and answers to test the projection of each relation.
mod tests {
    use super::*;
    use crate::PreparedBenchmark;

    /// Every checked ID must run with both policies, the one-shot adapter,
    /// retained C++ state and, when available, the allocation worker.
    #[test]
    fn all_relation_measurements_agree_on_the_authored_inputs() {
        assert_eq!(RELATION_BENCHMARKS.len(), 29);
        for &query in RELATION_BENCHMARKS {
            let expected = query.oracle();
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                assert_eq!(query.hyper_runner(policy)(), expected, "{}", query.id());
            }
            PreparedBenchmark::new(query.id())
                .unwrap()
                .run_iterations(2)
                .unwrap();
            #[cfg(feature = "memory-profile")]
            crate::HyperMemoryOperation::new(query.id())
                .unwrap()
                .run_iterations(2);
        }
    }

    /// Exercise the other branches of the projections on independent fixtures.
    /// The oracle has known dimension errors for coincident planar lines and
    /// coincident planes, so the expected dimensions here come from geometry.
    #[test]
    fn alternate_inputs_distinguish_incidence_from_intersection_dimension() {
        let cases: &[(&str, &[i64], i32)] = &[
            ("geometry2.strict_between", &[0, 0, 12, 2, 6, 1], 0),
            ("geometry2.strict_between", &[0, 0, 0, 0, 12, 2], 0),
            ("geometry2.line_side", &[0, 0, 4, 0, 1, -2, 2, 0], 1),
            ("geometry2.line_side", OVERLAP, 0),
            ("geometry2.line_intersection_dimension", OVERLAP, 1),
            (
                "geometry2.line_intersection_dimension",
                &[0, 0, 4, 0, 0, 1, 4, 1],
                -1,
            ),
            ("geometry2.lines_coincident", &[0, 0, 4, 0, 0, 1, 4, 1], 0),
            (
                "geometry2.segment_intersection_dimension",
                &[0, 0, 4, 0, 4, 0, 4, 1],
                0,
            ),
            (
                "geometry2.segment_intersection_dimension",
                &[0, 0, 4, 0, 5, 0, 7, 0],
                -1,
            ),
            ("geometry3.line_intersection_dimension", SKEW, -1),
            (
                "geometry3.line_intersection_dimension",
                &[0, 0, 0, 6, 0, 0, 3, -3, 0, 3, 3, 0],
                0,
            ),
            (
                "geometry3.line_intersection_dimension",
                &[0, 0, 0, 6, 0, 0, 8, 0, 0, 9, 0, 0],
                1,
            ),
            (
                "geometry3.lines_coincident",
                &[0, 0, 0, 6, 0, 0, 8, 0, 0, 9, 0, 0],
                1,
            ),
            (
                "geometry3.segment_intersection_dimension",
                &[0, 0, 0, 6, 0, 0, 3, -3, 0, 3, 3, 0],
                0,
            ),
            (
                "geometry3.segment_intersection_dimension",
                &[0, 0, 0, 6, 0, 0, 3, 0, 0, 9, 0, 0],
                1,
            ),
            ("geometry3.plane_line_dimension", IN_PLANE, 1),
            (
                "geometry3.plane_line_dimension",
                &[0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 2, 1, 0, 2, 0, 1, 2],
                -1,
            ),
            ("geometry3.plane_segment_dimension", IN_PLANE, 1),
            (
                "geometry3.plane_plane_dimension",
                &[0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 2, 1, 0, 2, 0, 1, 2],
                -1,
            ),
            (
                "geometry3.plane_plane_dimension",
                &[0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0],
                2,
            ),
            (
                "geometry3.plane_plane_dimension",
                &[0, 0, 0, 13, 0, 0, 0, 17, 0, 4, 5, -2, 4, 5, 19, 0, 0, 7],
                1,
            ),
        ];
        for &(id, coordinates, expected) in cases {
            let query = RelationBenchmark {
                coordinates,
                expected,
                ..RelationBenchmark::find(id).unwrap()
            };
            assert_eq!(query.hyper_runner(PredicatePolicy::STRICT)(), expected);
        }
    }

    /// Old IDs describe different work. Reusing one would silently combine
    /// incompatible measurements in an existing Criterion directory.
    #[test]
    fn retired_numbered_fixtures_cannot_be_replayed_as_current_inputs() {
        for (prefix, count) in [
            ("geometry2.line_relation_", 7),
            ("geometry2.segment_relation_", 4),
            ("geometry3.line_relation_", 5),
            ("geometry3.segment_relation_", 4),
            ("geometry3.plane_relation_", 8),
        ] {
            for i in 0..count {
                let id = format!("{prefix}{i}");
                assert!(PreparedBenchmark::new(&id).is_err());
                #[cfg(feature = "memory-profile")]
                assert!(crate::HyperMemoryOperation::new(&id).is_err());
            }
        }
    }
}
