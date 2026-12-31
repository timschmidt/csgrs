//! Criterion fixtures for immediate predicates, retained evidence, filters, and composition.
//!
//! Hyperlimit decision rows require exact or filtered receipts under APPROXIMATE_512.
//! Fixture assertions run inside timing. Some rows accumulate certified signs
//! without comparing their values to independent expectations. Repeated calls share
//! inputs and caches. Timing a full case loop differs from timing one query.
//! Only the parallel batch helper declares element throughput.
//!
//! Float fixtures are computed in binary64 before exact import of their resulting
//! binary values. Rational fixtures use explicit fractions; these are different
//! input domains. Workload labels, especially near_degenerate and report_replay,
//! do not certify proximity, source replay, or comparable completed contracts.
//! Per-function docs describe the actual timing boundaries and known label limits.
//!
//! The custom main optionally samples dispatch outside measured loops and writes
//! reports. Trace-only mode still constructs/registers every fixture; normal mode
//! can update stored Criterion summaries. No target-wide work, retained-memory,
//! cancellation, or elapsed-time budget is enforced here. This harness is cost
//! instrumentation, not a substitute for geometric acceptance tests.

/// Shared writer for stored Criterion Markdown and declared-suite inventories.
mod benchmark_report;
/// Feature-gated diagnostic sampling outside timed benchmark loops.
mod dispatch_trace;
/// Require exact or filtered decisions in measured predicate loops.
#[path = "../tests/support/certified.rs"]
mod receipt;
/// Guard comparisons with external floating-point implementations.
#[path = "../tests/support/reference.rs"]
mod reference;

use core::cmp::Ordering;
use criterion::{BenchmarkId, Criterion, black_box};
use dispatch_trace::{begin_dispatch_trace_run, trace_dispatch_cases, write_dispatch_trace_report};
use hyperlimit::{
    CoplanarProjection, CoplanarTriangleRelation, LineSide, Plane3, PlaneSide, Point2, Point3,
    PredicateOutcome, Segment3Intersection, SegmentPlaneRelation, Sign, SupportDopRelation,
    TriangleDegeneracy, TriangleTriangleIntersection, affine_independent_d,
    classify_aabb2_intersection, classify_aabb3_intersection, classify_ball_sign,
    classify_ball3_intersection, classify_circle_line2, classify_circle_segment2,
    classify_coplanar_triangles, classify_halfspace_feasibility3, classify_homogeneous_point_plane,
    classify_plane_aabb3_report, classify_plane_segment, classify_plane_triangle,
    classify_point_aabb3, classify_point_convex_planes3, classify_point_convex_polygon2,
    classify_point_line, classify_point_line_with_orientation, classify_point_oriented_plane,
    classify_point_oriented_plane_with_evidence, classify_point_plane,
    classify_point_plane_with_evidence, classify_point_segment_with_facts, classify_point_segment3,
    classify_point_triangle_with_orientation, classify_point_triangle3_with_orientation,
    classify_ray_triangle3_intersection, classify_ray_triangle3_intersection_report,
    classify_real_sign, classify_real_sign_pair, classify_segment_intersection_with_facts,
    classify_segment_triangle3_intersection, classify_segment_triangle3_intersection_report,
    classify_segment3_intersection, classify_triangle_against_oriented_plane,
    classify_triangle_triangle3, classify_triangle3_degeneracy,
    compare_point_aabb3_distance_squared, compare_point_line3_distance_squared,
    compare_point_plane_distance_squared, compare_point_segment3_distance_squared,
    compare_point_triangle3_distance_squared, compare_point2_distance_squared,
    compare_point3_distance_squared, compare_point3_distance_squared_to_threshold,
    incircle2 as incircle2d, incircle2_evidence,
    incircle2_with_evidence as incircle2d_with_evidence, insphere_d, insphere3 as insphere3d,
    insphere3_evidence, insphere3_with_evidence as insphere3d_with_evidence,
    intersect_segment_with_oriented_plane, intersect_three_planes, intersect_two_planes,
    line2_orientation, ordered_aabb2s_intersect_coordinates, ordered_aabb3_contains,
    ordered_aabb3s_intersect, orient_d, orient2 as orient2d, orient3 as orient3d,
    oriented_plane3_evidence, plane3_evidence, point_in_ordered_aabb2_coordinates,
    point_in_ordered_aabb3_relative_interior, point2_displacement_facts, point2_equal,
    projected_line_parameter3, projected_segment_parameter3, segment2_facts,
    support_dop3_from_points, triangle2_orientation, triangle3_orientation,
};
use robust::{Coord, Coord3D};

/// Base case count for generated workload vectors; most full-loop timings include all 512 cases.
const BATCH: usize = 512;
/// Policy permitting terminal approximation for all policy-bearing benchmark queries.
const APPROX: hyperlimit::PredicatePolicy = hyperlimit::PredicatePolicy::APPROXIMATE_512;

/// Three planar sites ordered as the arguments of an orientation query.
type Orient2Case = (Point2, Point2, Point2);
/// Four spatial sites for orientation, also reused as three plane sites plus query.
type Orient3Case = (Point3, Point3, Point3, Point3);
/// Three planar circle sites followed by the query point.
type Incircle2Case = (Point2, Point2, Point2, Point2);
/// Four spatial sphere sites followed by the query point.
type Insphere3Case = (Point3, Point3, Point3, Point3, Point3);
/// Two ordered endpoint pairs for spatial segment intersection.
type Segment3Case = (Point3, Point3, Point3, Point3);
/// Segment endpoints followed by three triangle vertices.
type SegmentTriangle3Case = (Point3, Point3, Point3, Point3, Point3);
/// Two binary64 coordinates before a library-specific wrapper or exact import.
type RawPoint2 = [f64; 2];
/// Three binary64 coordinates before a library-specific wrapper or exact import.
type RawPoint3 = [f64; 3];
/// Three raw binary64 planar sites used by competing predicates and exact imports.
type RawOrient2Case = (RawPoint2, RawPoint2, RawPoint2);
/// Four raw binary64 spatial sites used by competing predicates and exact imports.
type RawOrient3Case = (RawPoint3, RawPoint3, RawPoint3, RawPoint3);
/// Three raw binary64 circle sites and one query.
type RawIncircle2Case = (RawPoint2, RawPoint2, RawPoint2, RawPoint2);
/// Four raw binary64 sphere sites and one query.
type RawInsphere3Case = (RawPoint3, RawPoint3, RawPoint3, RawPoint3, RawPoint3);

/// Select the easy or nominally near-degenerate fixture recipe, without certifying its geometry.
enum Workload {
    /// Broadly separated or ordinary generated coordinates; no uniform condition-number guarantee.
    Easy,
    /// Small-perturbation recipe label; individual generators document any geometric mismatch.
    NearDegenerate,
}

impl Workload {
    /// Stable registration order: easy before nominally near-degenerate.
    const ALL: [Self; 2] = [Self::Easy, Self::NearDegenerate];

    /// Return the stable Criterion/trace identifier used for this workload.
    const fn name(&self) -> &'static str {
        match self {
            Self::Easy => "easy",
            Self::NearDegenerate => "near_degenerate",
        }
    }
}

/// Register immediate, representation, competing-library, construction, and composed workloads.
///
/// Registration order is fixed and can affect retained caches. Parallel batch groups
/// are added only with the parallel feature. All input setup and enabled dispatch
/// sampling occur through these calls even if Criterion filters out the timed rows.
fn bench_predicates(c: &mut Criterion) {
    bench_real_sign_pair(c);
    bench_point2_equality(c);
    bench_aabb_immediate(c);
    bench_explicit_sphere_immediate(c);
    bench_line2_immediate(c);
    bench_lifted_predicate_immediate(c);
    bench_halfspace_immediate(c);
    bench_segment2_immediate(c);
    bench_segment3_immediate(c);
    bench_triangle2_immediate(c);
    bench_triangle3_immediate(c);
    bench_representation(c, "hyperreal", hyperreal_real);
    bench_robust_predicates(c);
    bench_filter_cost_breakdown(c);
    bench_certified_filters(c);
    bench_evidence_derivation(c);
    bench_plane_composition_filters(c);
    bench_exact_rational_kernels(c);
    bench_nd_symbolic_scale(c);
    bench_shared_scale_views(c);
    bench_transformed_predicates(c);
    bench_hypermesh_port_helpers(c);
    #[cfg(feature = "parallel")]
    bench_parallel_batches(c);
}

/// Time equality of a rational point with its clone and inequality in its y coordinate.
///
/// Uses (17/3,-29/7) and (17/3,-30/7); construction is outside each timed query.
/// Each query must certify the expected equality or inequality.
fn bench_point2_equality(c: &mut Criterion) {
    let left = rational_point2(17, 3, -29, 7);
    let equal = left.clone();
    let unequal = rational_point2(17, 3, -30, 7);
    let mut group = c.benchmark_group("point2_equality");
    group.bench_function("equal_exact_rational", |bench| {
        bench.iter(|| {
            assert!(receipt::certified(point2_equal(
                black_box(&left),
                black_box(&equal),
                APPROX
            )))
        })
    });
    group.bench_function("unequal_y_exact_rational", |bench| {
        bench.iter(|| {
            assert!(!receipt::certified(point2_equal(
                black_box(&left),
                black_box(&unequal),
                APPROX
            )))
        })
    });
    group.finish();
}

/// Compare two scalar sign calls with one paired call on the same prebuilt -7 and 11.
///
/// Both rows require the certified pair (Negative, Positive) inside timing.
fn bench_real_sign_pair(c: &mut Criterion) {
    let left = hyperreal_real(-7.0);
    let right = hyperreal_real(11.0);
    let mut group = c.benchmark_group("real_sign_pair");
    group.bench_function("composed_scalar_cascades", |bench| {
        bench.iter(|| {
            assert_eq!(
                (
                    receipt::certified(classify_real_sign(black_box(&left), APPROX)),
                    receipt::certified(classify_real_sign(black_box(&right), APPROX)),
                ),
                (Sign::Negative, Sign::Positive)
            )
        })
    });
    group.bench_function("paired_cascade", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(classify_real_sign_pair(
                    black_box(&left),
                    black_box(&right),
                    APPROX
                )),
                (Sign::Negative, Sign::Positive)
            )
        })
    });
    group.finish();
}

/// Time sidedness of (1,2) against the line (0,0)→(4,1), reusing prepared orientation.
///
/// Require the certified left turn (determinant seven) inside timing.
fn bench_line2_immediate(c: &mut Criterion) {
    let from = rational_point2(0, 1, 0, 1);
    let to = rational_point2(4, 1, 1, 1);
    let query = rational_point2(1, 1, 2, 1);
    let orientation = line2_orientation(&from, &to);

    let mut group = c.benchmark_group("line2_immediate");
    group.bench_function("point_with_orientation", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(classify_point_line_with_orientation(
                    &orientation,
                    black_box(&query),
                    APPROX
                )),
                LineSide::Left
            )
        })
    });
    group.finish();
}

/// Time origin queries against fixed unit-circle and unit-sphere sites using prepared evidence.
///
/// Both rational site sets and lifted evidence are built outside the iterations.
/// Both site orders are positive. Require a certified positive sign at the center.
fn bench_lifted_predicate_immediate(c: &mut Criterion) {
    let circle_a = rational_point2(1, 1, 0, 1);
    let circle_b = rational_point2(0, 1, 1, 1);
    let circle_c = rational_point2(-1, 1, 0, 1);
    let circle_query = rational_point2(0, 1, 0, 1);
    let circle_evidence = incircle2_evidence(&circle_a, &circle_b, &circle_c);

    let mut circle_group = c.benchmark_group("incircle2_immediate");
    circle_group.bench_function("point_with_evidence", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(incircle2d_with_evidence(
                    &circle_evidence,
                    black_box(&circle_query),
                    APPROX
                )),
                Sign::Positive
            )
        })
    });
    circle_group.finish();

    let sphere_a = rational_point3(1, 1, 0, 1, 0, 1);
    let sphere_b = rational_point3(0, 1, 1, 1, 0, 1);
    let sphere_c = rational_point3(0, 1, 0, 1, 1, 1);
    let sphere_d = rational_point3(-1, 1, 0, 1, 0, 1);
    let sphere_query = rational_point3(0, 1, 0, 1, 0, 1);
    let sphere_evidence = insphere3_evidence(&sphere_a, &sphere_b, &sphere_c, &sphere_d);

    let mut sphere_group = c.benchmark_group("insphere3_immediate");
    sphere_group.bench_function("point_with_evidence", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(insphere3d_with_evidence(
                    &sphere_evidence,
                    black_box(&sphere_query),
                    APPROX
                )),
                Sign::Positive
            )
        })
    });
    sphere_group.finish();
}

/// Pair a shifted box with the inconsistent bounds x≤-1 and x≥0.
/// The first three independent lower faces meet at the box's closest
/// point (2,3,1). The two inconsistent normals cancel with unit weights.
fn halfspace_cases() -> (Vec<Plane3>, [Plane3; 2]) {
    (
        exact_rational_shifted_box_planes3(),
        [
            Plane3::new(rational_point3(1, 1, 0, 1, 0, 1), rational_real(1, 1)),
            Plane3::new(rational_point3(-1, 1, 0, 1, 0, 1), rational_real(0, 1)),
        ],
    )
}

/// Require a certified result for the requested system. A contradiction
/// must retain a certificate. Replay is timed separately in the paired row.
fn checked_halfspace(planes: &[Plane3], feasible: bool) -> hyperlimit::HalfspaceFeasibilityReport {
    let report = receipt::certified(classify_halfspace_feasibility3(black_box(planes), APPROX));
    assert_eq!(report.is_feasible(), feasible);
    assert_eq!(report.witness.is_some(), feasible);
    assert_eq!(report.infeasibility_certificate.is_some(), !feasible);
    report
}

/// Time classification and status checks separately for the box and contradiction.
/// Each iteration returns the retained report without replay.
fn bench_halfspace_immediate(c: &mut Criterion) {
    let (feasible, infeasible) = halfspace_cases();
    let mut group = c.benchmark_group("halfspace3_immediate");
    group.bench_function("feasible", |bench| {
        bench.iter(|| checked_halfspace(&feasible, true))
    });
    group.bench_function("infeasible", |bench| {
        bench.iter(|| checked_halfspace(&infeasible, false))
    });
    group.finish();
}

/// Time (1,1,0) in the right triangle with legs length four, reusing its orientation.
///
/// The triangle and its orientation outcome are prepared outside timing. Require certified interior membership.
fn bench_triangle3_immediate(c: &mut Criterion) {
    let a = rational_point3(0, 1, 0, 1, 0, 1);
    let b = rational_point3(4, 1, 0, 1, 0, 1);
    let vertex_c = rational_point3(0, 1, 4, 1, 0, 1);
    let query = rational_point3(1, 1, 1, 1, 0, 1);
    let orientation = triangle3_orientation(&a, &b, &vertex_c, APPROX);

    let mut group = c.benchmark_group("triangle3_immediate");
    group.bench_function("point_with_orientation", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(classify_point_triangle3_with_orientation(
                    &orientation,
                    black_box(&query),
                    APPROX
                )),
                hyperlimit::Triangle3Location::Inside
            )
        })
    });
    group.finish();
}

/// Time (1,1) in the right triangle with legs length four using a precomputed orientation.
///
/// Orientation derivation is excluded from timing and its receipt is passed to the classifier.
fn bench_triangle2_immediate(c: &mut Criterion) {
    let a = rational_point2(0, 1, 0, 1);
    let b = rational_point2(4, 1, 0, 1);
    let vertex_c = rational_point2(0, 1, 4, 1);
    let query = rational_point2(1, 1, 1, 1);
    let orientation = triangle2_orientation(&a, &b, &vertex_c, APPROX);

    let mut group = c.benchmark_group("triangle2_immediate");
    group.bench_function("point_with_orientation", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(classify_point_triangle_with_orientation(
                    &orientation,
                    black_box(&query),
                    APPROX
                )),
                hyperlimit::TriangleLocation::Inside
            )
        })
    });
    group.finish();
}

/// Time midpoint classification and intersection with a collapsed midpoint segment.
///
/// The base segment is (0,0)→(4,0); both segments' facts are built before timing.
/// Require certified midpoint incidence and endpoint touch.
fn bench_segment2_immediate(c: &mut Criterion) {
    let start = rational_point2(0, 1, 0, 1);
    let end = rational_point2(4, 1, 0, 1);
    let query = rational_point2(2, 1, 0, 1);
    let point_start = rational_point2(2, 1, 0, 1);
    let point_end = rational_point2(2, 1, 0, 1);
    let facts = segment2_facts(&start, &end);
    let point_facts = segment2_facts(&point_start, &point_end);

    let mut group = c.benchmark_group("segment2_immediate");
    group.bench_function("point_with_facts", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(classify_point_segment_with_facts(
                    &start,
                    &end,
                    black_box(&query),
                    facts,
                    APPROX
                )),
                hyperlimit::PointSegmentLocation::OnSegment
            )
        })
    });
    group.bench_function("intersection_with_facts", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(classify_segment_intersection_with_facts(
                    &start,
                    &end,
                    black_box(&point_start),
                    black_box(&point_end),
                    facts,
                    point_facts,
                    APPROX,
                )),
                hyperlimit::SegmentIntersection::EndpointTouch
            )
        })
    });
    group.finish();
}

/// Time point incidence on an x-axis segment and its transverse crossing in z=0.
///
/// Inputs are prebuilt integers. Unlike the planar immediate rows, no separate
/// prepared-fact object is supplied to the timed spatial classifiers.
fn bench_segment3_immediate(c: &mut Criterion) {
    let first_start = rational_point3(0, 1, 0, 1, 0, 1);
    let first_end = rational_point3(4, 1, 0, 1, 0, 1);
    let second_start = rational_point3(2, 1, -1, 1, 0, 1);
    let second_end = rational_point3(2, 1, 1, 1, 0, 1);
    let query = rational_point3(3, 1, 0, 1, 0, 1);

    let mut group = c.benchmark_group("segment3_immediate");
    group.bench_function("point", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(classify_point_segment3(
                    &first_start,
                    &first_end,
                    black_box(&query),
                    APPROX
                )),
                hyperlimit::PointSegmentLocation::OnSegment
            )
        })
    });
    group.bench_function("intersection", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(classify_segment3_intersection(
                    &first_start,
                    &first_end,
                    black_box(&second_start),
                    black_box(&second_end),
                    APPROX,
                )),
                Segment3Intersection::Proper
            )
        })
    });
    group.finish();
}

/// Time a radius-five boundary query and separate integer point-distance orderings.
///
/// The sphere query is (3,4,0). Planar squared distances are 25 versus 26; spatial
/// ones are 26 versus 30. Require each certified ordering in the timed row.
fn bench_explicit_sphere_immediate(c: &mut Criterion) {
    let center = rational_point3(0, 1, 0, 1, 0, 1);
    let radius_squared = hyperreal::Real::from(25);
    let query = rational_point3(3, 1, 4, 1, 0, 1);

    let mut group = c.benchmark_group("explicit_sphere_immediate");
    group.bench_function("point", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(compare_point3_distance_squared_to_threshold(
                    &center,
                    black_box(&query),
                    &radius_squared,
                    APPROX,
                )),
                Ordering::Equal
            );
        })
    });
    group.bench_function("point2_distance_ordering_dyadic", |bench| {
        let anchor = rational_point2(0, 1, 0, 1);
        let left = rational_point2(3, 1, 4, 1);
        let right = rational_point2(5, 1, 1, 1);
        bench.iter(|| {
            assert_eq!(
                receipt::certified(compare_point2_distance_squared(
                    black_box(&anchor),
                    black_box(&left),
                    black_box(&right),
                    APPROX,
                )),
                Ordering::Less
            );
        })
    });
    group.bench_function("point3_distance_ordering_dyadic", |bench| {
        let anchor = rational_point3(0, 1, 0, 1, 0, 1);
        let left = rational_point3(3, 1, 4, 1, 1, 1);
        let right = rational_point3(5, 1, 1, 1, 2, 1);
        bench.iter(|| {
            assert_eq!(
                receipt::certified(compare_point3_distance_squared(
                    black_box(&anchor),
                    black_box(&left),
                    black_box(&right),
                    APPROX,
                )),
                Ordering::Less
            );
        })
    });
    group.finish();
}

/// Time eight immediate box classifiers on prebuilt integer fixtures.
///
/// Planar rows use the zero-height box `[0,8]×{0}`, an overlapping rectangle, and an
/// on-segment query. Spatial rows use `[0,4]^3`, a face-touching box, a contained box,
/// and an interior query. The planar intersection classifier orders its corners
/// during timing. Ordered variants receive already ordered coordinates.
/// Require certified touching, interior membership and positive ordered tests.
fn bench_aabb_immediate(c: &mut Criterion) {
    let first_2d_min = rational_point2(0, 1, 0, 1);
    let first_2d_max = rational_point2(8, 1, 0, 1);
    let second_2d_min = rational_point2(2, 1, -1, 1);
    let second_2d_max = rational_point2(6, 1, 1, 1);
    let first_3d_min = rational_point3(0, 1, 0, 1, 0, 1);
    let first_3d_max = rational_point3(4, 1, 4, 1, 4, 1);
    let second_3d_min = rational_point3(4, 1, 1, 1, 1, 1);
    let second_3d_max = rational_point3(6, 1, 3, 1, 3, 1);
    let contained_3d_min = rational_point3(1, 1, 1, 1, 1, 1);
    let contained_3d_max = rational_point3(3, 1, 3, 1, 3, 1);
    let query_3d = rational_point3(2, 1, 2, 1, 2, 1);
    let query_2d = rational_point2(4, 1, 0, 1);

    let mut group = c.benchmark_group("aabb_immediate");
    group.bench_function("2d/intersection", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(classify_aabb2_intersection(
                    black_box(&first_2d_min),
                    black_box(&first_2d_max),
                    black_box(&second_2d_min),
                    black_box(&second_2d_max),
                    APPROX,
                )),
                hyperlimit::Aabb2Intersection::Touching
            )
        })
    });
    group.bench_function("2d/ordered_intersection_coordinates", |bench| {
        bench.iter(|| {
            assert!(receipt::certified(ordered_aabb2s_intersect_coordinates(
                black_box([&first_2d_min.x, &first_2d_min.y]),
                black_box([&first_2d_max.x, &first_2d_max.y]),
                black_box([&second_2d_min.x, &second_2d_min.y]),
                black_box([&second_2d_max.x, &second_2d_max.y]),
                APPROX,
            )))
        })
    });
    group.bench_function("2d/ordered_point_coordinates", |bench| {
        bench.iter(|| {
            assert!(receipt::certified(point_in_ordered_aabb2_coordinates(
                black_box([&first_2d_min.x, &first_2d_min.y]),
                black_box([&first_2d_max.x, &first_2d_max.y]),
                black_box([&query_2d.x, &query_2d.y]),
                APPROX,
            )))
        })
    });
    group.bench_function("3d/intersection", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(classify_aabb3_intersection(
                    black_box(&first_3d_min),
                    black_box(&first_3d_max),
                    black_box(&second_3d_min),
                    black_box(&second_3d_max),
                    APPROX,
                )),
                hyperlimit::Aabb3Intersection::Touching
            )
        })
    });
    group.bench_function("3d/point", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(classify_point_aabb3(
                    black_box(&first_3d_min),
                    black_box(&first_3d_max),
                    black_box(&query_3d),
                    APPROX,
                )),
                hyperlimit::Aabb3PointLocation::Inside
            )
        })
    });
    group.bench_function("3d/ordered_intersection", |bench| {
        bench.iter(|| {
            assert!(receipt::certified(ordered_aabb3s_intersect(
                black_box(&first_3d_min),
                black_box(&first_3d_max),
                black_box(&second_3d_min),
                black_box(&second_3d_max),
                APPROX,
            )))
        })
    });
    group.bench_function("3d/ordered_contains", |bench| {
        bench.iter(|| {
            assert!(receipt::certified(ordered_aabb3_contains(
                black_box(&first_3d_min),
                black_box(&first_3d_max),
                black_box(&contained_3d_min),
                black_box(&contained_3d_max),
                APPROX,
            )))
        })
    });
    group.bench_function("3d/relative_interior", |bench| {
        bench.iter(|| {
            assert!(receipt::certified(
                point_in_ordered_aabb3_relative_interior(
                    black_box(&first_3d_min),
                    black_box(&first_3d_max),
                    black_box(&query_3d),
                    APPROX,
                )
            ))
        })
    });
    group.finish();
}

/// Time five distinct stages over the 512 easy planar orientation fixtures.
///
/// Rows measure robust arithmetic, six exact binary64 views, six lossy views,
/// a certified scalar determinant filter, and the public predicate. View rows XOR
/// bits; sign rows sum scores. Exact/lossy conversions and filter certification are
/// expected to succeed or panic. These are different operations, not independently
/// validated equivalent end-to-end contracts; reused inputs/caches are not reset.
fn bench_filter_cost_breakdown(c: &mut Criterion) {
    let raw_cases = raw_orient2d_cases(&Workload::Easy);
    let cases = orient2d_cases(&Workload::Easy, hyperreal_real);
    let mut group = c.benchmark_group("filter_cost_breakdown");

    group.bench_function("orient2d/robust_arithmetic", |bench| {
        bench.iter(|| {
            let mut score = 0_i64;
            for &(a, b, c) in &raw_cases {
                score += determinant_score(robust::orient2d(
                    black_box(coord2(a)),
                    black_box(coord2(b)),
                    black_box(coord2(c)),
                ));
            }
            black_box(score)
        });
    });
    group.bench_function("orient2d/exact_view_6", |bench| {
        bench.iter(|| {
            let mut bits = 0_u64;
            for (a, b, c) in &cases {
                for value in [&a.x, &a.y, &b.x, &b.y, &c.x, &c.y] {
                    bits ^= black_box(value)
                        .to_f64_exact_dyadic()
                        .expect("benchmark points retain exact binary64 views")
                        .to_bits();
                }
            }
            black_box(bits)
        });
    });
    group.bench_function("orient2d/lossy_cached_view_6", |bench| {
        bench.iter(|| {
            let mut bits = 0_u64;
            for (a, b, c) in &cases {
                for value in [&a.x, &a.y, &b.x, &b.y, &c.x, &c.y] {
                    bits ^= black_box(value)
                        .to_f64_lossy()
                        .expect("benchmark points have finite binary64 views")
                        .to_bits();
                }
            }
            black_box(bits)
        });
    });
    group.bench_function("orient2d/certified_filter", |bench| {
        bench.iter(|| {
            let mut score = 0_i64;
            for (a, b, c) in &cases {
                score += real_sign_score(
                    hyperreal::Real::certified_affine_det2_sign(
                        [&a.x, &a.y],
                        [&b.x, &b.y],
                        [&c.x, &c.y],
                    )
                    .expect("easy benchmark determinant is certified"),
                );
            }
            black_box(score)
        });
    });
    group.bench_function("orient2d/public_predicate", |bench| {
        bench.iter(|| {
            let mut score = 0_i64;
            for (a, b, c) in &cases {
                score += sign_score(black_box(orient2d(
                    black_box(a),
                    black_box(b),
                    black_box(c),
                    APPROX,
                )));
            }
            black_box(score)
        });
    });
    group.finish();
}

/// Time robust and geometry_predicates on four raw binary64 predicate families, plus planar APFP.
///
/// Each iteration traverses 512 easy or near-degenerate cases and sums sign scores.
/// Robust coordinate wrappers are constructed within the timed loop; APFP tuples
/// are prepared beforehand. No cross-library value assertion, receipt comparison,
/// or exact-completion check occurs. A nonfinite determinant stops the benchmark.
fn bench_robust_predicates(c: &mut Criterion) {
    let mut orient2_group = c.benchmark_group("orient2d");
    for workload in &Workload::ALL {
        let cases = raw_orient2d_cases(workload);
        orient2_group.bench_with_input(
            BenchmarkId::new("robust", workload.name()),
            &cases,
            |bench, cases| {
                bench.iter(|| {
                    let mut score = 0_i64;
                    for &(a, b, c) in cases {
                        score += determinant_score(robust::orient2d(
                            black_box(coord2(a)),
                            black_box(coord2(b)),
                            black_box(coord2(c)),
                        ));
                    }
                    black_box(score)
                });
            },
        );
        orient2_group.bench_with_input(
            BenchmarkId::new("geometry_predicates", workload.name()),
            &cases,
            |bench, cases| {
                bench.iter(|| {
                    let mut score = 0_i64;
                    for &(a, b, c) in cases {
                        score += determinant_score(geometry_predicates::orient2d(
                            black_box(a),
                            black_box(b),
                            black_box(c),
                        ));
                    }
                    black_box(score)
                });
            },
        );
        let apfp_cases: Vec<_> = cases
            .iter()
            .map(|&(a, b, c)| (apfp_coord2(a), apfp_coord2(b), apfp_coord2(c)))
            .collect();
        orient2_group.bench_with_input(
            BenchmarkId::new("apfp", workload.name()),
            &apfp_cases,
            |bench, cases| {
                bench.iter(|| {
                    let mut score = 0_i64;
                    for (a, b, c) in cases {
                        score += apfp_orientation_score(apfp::geometry::f64::orient2d(
                            black_box(a),
                            black_box(b),
                            black_box(c),
                        ));
                    }
                    black_box(score)
                });
            },
        );
    }
    orient2_group.finish();

    let mut orient3_group = c.benchmark_group("orient3d");
    for workload in &Workload::ALL {
        let cases = raw_orient3d_cases(workload);
        orient3_group.bench_with_input(
            BenchmarkId::new("robust", workload.name()),
            &cases,
            |bench, cases| {
                bench.iter(|| {
                    let mut score = 0_i64;
                    for &(a, b, c, d) in cases {
                        score += determinant_score(robust::orient3d(
                            black_box(coord3(a)),
                            black_box(coord3(b)),
                            black_box(coord3(c)),
                            black_box(coord3(d)),
                        ));
                    }
                    black_box(score)
                });
            },
        );
        orient3_group.bench_with_input(
            BenchmarkId::new("geometry_predicates", workload.name()),
            &cases,
            |bench, cases| {
                bench.iter(|| {
                    let mut score = 0_i64;
                    for &(a, b, c, d) in cases {
                        score += determinant_score(geometry_predicates::orient3d(
                            black_box(a),
                            black_box(b),
                            black_box(c),
                            black_box(d),
                        ));
                    }
                    black_box(score)
                });
            },
        );
    }
    orient3_group.finish();

    let mut incircle_group = c.benchmark_group("incircle2d");
    for workload in &Workload::ALL {
        let cases = raw_incircle2d_cases(workload);
        incircle_group.bench_with_input(
            BenchmarkId::new("robust", workload.name()),
            &cases,
            |bench, cases| {
                bench.iter(|| {
                    let mut score = 0_i64;
                    for &(a, b, c, d) in cases {
                        score += determinant_score(robust::incircle(
                            black_box(coord2(a)),
                            black_box(coord2(b)),
                            black_box(coord2(c)),
                            black_box(coord2(d)),
                        ));
                    }
                    black_box(score)
                });
            },
        );
        incircle_group.bench_with_input(
            BenchmarkId::new("geometry_predicates", workload.name()),
            &cases,
            |bench, cases| {
                bench.iter(|| {
                    let mut score = 0_i64;
                    for &(a, b, c, d) in cases {
                        score += determinant_score(geometry_predicates::incircle(
                            black_box(a),
                            black_box(b),
                            black_box(c),
                            black_box(d),
                        ));
                    }
                    black_box(score)
                });
            },
        );
        let apfp_cases: Vec<_> = cases
            .iter()
            .map(|&(a, b, c, d)| {
                (
                    apfp_coord2(a),
                    apfp_coord2(b),
                    apfp_coord2(c),
                    apfp_coord2(d),
                )
            })
            .collect();
        incircle_group.bench_with_input(
            BenchmarkId::new("apfp", workload.name()),
            &apfp_cases,
            |bench, cases| {
                bench.iter(|| {
                    let mut score = 0_i64;
                    for (a, b, c, d) in cases {
                        score += apfp_orientation_score(apfp::geometry::f64::incircle(
                            black_box(a),
                            black_box(b),
                            black_box(c),
                            black_box(d),
                        ));
                    }
                    black_box(score)
                });
            },
        );
    }
    incircle_group.finish();

    let mut insphere_group = c.benchmark_group("insphere3d");
    for workload in &Workload::ALL {
        let cases = raw_insphere3d_cases(workload);
        insphere_group.bench_with_input(
            BenchmarkId::new("robust", workload.name()),
            &cases,
            |bench, cases| {
                bench.iter(|| {
                    let mut score = 0_i64;
                    for &(a, b, c, d, e) in cases {
                        score += determinant_score(robust::insphere(
                            black_box(coord3(a)),
                            black_box(coord3(b)),
                            black_box(coord3(c)),
                            black_box(coord3(d)),
                            black_box(coord3(e)),
                        ));
                    }
                    black_box(score)
                });
            },
        );
        insphere_group.bench_with_input(
            BenchmarkId::new("geometry_predicates", workload.name()),
            &cases,
            |bench, cases| {
                bench.iter(|| {
                    let mut score = 0_i64;
                    for &(a, b, c, d, e) in cases {
                        score += determinant_score(geometry_predicates::insphere(
                            black_box(a),
                            black_box(b),
                            black_box(c),
                            black_box(d),
                            black_box(e),
                        ));
                    }
                    black_box(score)
                });
            },
        );
    }
    insphere_group.finish();
}

/// Time plane/segment and plane/triangle classification for dyadic and fractional fixtures.
///
/// Check each certified relation against integer residual signs on 512 triples.
/// The dyadic plane is (1/2,-3/4,5/4) dot p - 1/4 and
/// the fractional plane uses coefficients 1/3,-2/5,4/7 and offset -3/11.
fn bench_plane_composition_filters(c: &mut Criterion) {
    let mut group = c.benchmark_group("plane_composition_filters");
    let plane = Plane3::new(
        point3(0.5, -0.75, 1.25, hyperreal_real),
        hyperreal_real(-0.25),
    );
    let cases: Vec<_> = (0..BATCH)
        .map(|index| {
            let x = (index as f64 - 256.0) / 16.0;
            (
                point3(x, 0.5, -0.25, hyperreal_real),
                point3(x + 0.5, -0.25, 0.75, hyperreal_real),
                point3(x - 0.25, 1.0, 0.5, hyperreal_real),
            )
        })
        .collect();
    // Residual numerators after scaling by 32, with v = index - 256.
    bench_plane_triples(&mut group, "dyadic", &plane, &cases, |v| {
        [v - 30, v + 36, v - 16]
    });
    let rational_plane = Plane3::new(rational_point3(1, 3, -2, 5, 4, 7), rational_real(-3, 11));
    let rational_cases: Vec<_> = (0..BATCH)
        .map(|index| {
            let value = index as i64 - 256;
            (
                rational_point3(value, 17, 1, 3, -2, 5),
                rational_point3(value + 1, 19, -3, 7, 4, 9),
                rational_point3(value - 1, 23, 5, 11, -6, 13),
            )
        })
        .collect();
    // Clear each vertex's positive denominator independently. Only signs matter.
    bench_plane_triples(
        &mut group,
        "exact_rational",
        &rational_plane,
        &rational_cases,
        |v| [385 * v - 12461, 1155 * v + 11206, 1001 * v - 50612],
    );
    group.finish();
}

/// Classify the convex hull of two or three residuals by its extrema.
/// The supplied integer numerators may use different positive scales.
/// Precompute expectations before timing either classifier.
fn bench_plane_triples(
    group: &mut criterion::BenchmarkGroup<'_, criterion::measurement::WallTime>,
    label: &str,
    plane: &Plane3,
    cases: &[(Point3, Point3, Point3)],
    residuals: impl Fn(i64) -> [i64; 3],
) {
    use hyperlimit::{PlaneSegmentRelation as Segment, PlaneTriangleRelation as Triangle};
    let expected: Vec<_> = (0..cases.len())
        .map(|i| {
            let [a, b, c] = residuals(i as i64 - 256);
            let (lo, hi) = (a.min(b), a.max(b));
            let segment = match (lo, hi) {
                (1.., _) => Segment::Above,
                (_, ..=-1) => Segment::Below,
                (0, 0) => Segment::Coplanar,
                (0, _) | (_, 0) => Segment::EndpointTouch,
                _ => Segment::Crossing,
            };
            let triangle = match (lo.min(c), hi.max(c)) {
                (1.., _) => Triangle::Above,
                (_, ..=-1) => Triangle::Below,
                (0, 0) => Triangle::Coplanar,
                (0, _) | (_, 0) => Triangle::BoundaryTouch,
                _ => Triangle::Split,
            };
            (segment, triangle)
        })
        .collect();
    group.bench_function(format!("segment/{label}"), |bench| {
        bench.iter(|| {
            for ((a, b, _), (expected, _)) in black_box(cases).iter().zip(&expected) {
                assert_eq!(
                    receipt::certified(classify_plane_segment(black_box(plane), a, b, APPROX)),
                    *expected
                );
            }
        })
    });
    group.bench_function(format!("triangle/{label}"), |bench| {
        bench.iter(|| {
            for ((a, b, c), (_, expected)) in black_box(cases).iter().zip(&expected) {
                assert_eq!(
                    receipt::certified(classify_plane_triangle(black_box(plane), a, b, c, APPROX)),
                    *expected
                );
            }
        })
    });
}

/// Time 4D orientation and in-sphere at the center of a dense pi-scaled orthogonal simplex.
///
/// The sign matrix has determinant 16. Positive scaling preserves orientation,
/// and the center is strictly inside in even dimension. Require certified
/// positive signs for both prebuilt fixtures, without resetting caches.
fn bench_nd_symbolic_scale(c: &mut Criterion) {
    let mut group = c.benchmark_group("nd_symbolic_scale");
    let (simplex, center) = symbolic_orthogonal_simplex4();
    group.bench_function("orient_d/4d_dense_pi", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(black_box(orient_d(black_box(&simplex), APPROX)).unwrap()),
                Sign::Positive
            )
        })
    });
    group.bench_function("insphere_d/4d_dense_pi_center", |bench| {
        bench.iter(|| {
            assert_eq!(
                receipt::certified(
                    black_box(insphere_d(black_box(&simplex), black_box(&center), APPROX)).unwrap()
                ),
                Sign::Positive
            )
        })
    });
    group.finish();
}

/// Time retained predicate helpers used by mesh-style construction and topology workloads.
///
/// Fixed coplanar/noncoplanar triangles, a segment crossing z=0, and a six-point
/// cloud drive degeneracy, plane events, triangle relations, projected parameters,
/// and support-DOP rows. Require the expected geometry and replay each
/// triangle report against its inputs under strict policy. Require an exact
/// coplanar report. Require a certified segment crossing before reading the ratio.
/// Projected ratios require a certified midpoint and a transverse one-third
/// crossing. A separate row requires certified refusal on XY collapse.
///
/// Each support-DOP row requires certified construction and the expected
/// certified box or plane relation. The two report rows also require certified
/// local replay before returning the retained count. Only the noncoplanar triangle pair is
/// sampled for dispatch here, before validation. Inputs are prepared outside timing.
fn bench_hypermesh_port_helpers(c: &mut Criterion) {
    let mut group = c.benchmark_group("hypermesh_port_helpers");
    let points = vec![
        rational_point3(0, 1, 0, 1, 0, 1),
        rational_point3(4, 1, 0, 1, 0, 1),
        rational_point3(0, 1, 4, 1, 0, 1),
        rational_point3(1, 1, 1, 1, 0, 1),
        rational_point3(5, 1, 1, 1, 0, 1),
        rational_point3(1, 1, 5, 1, 0, 1),
    ];
    let segment_start = rational_point3(0, 1, 0, 1, -1, 1);
    let segment_end = rational_point3(0, 1, 0, 1, 1, 1);
    let noncoplanar_left = [
        rational_point3(0, 1, 0, 1, 0, 1),
        rational_point3(4, 1, 0, 1, 0, 1),
        rational_point3(0, 1, 4, 1, 0, 1),
    ];
    let noncoplanar_right = [
        rational_point3(1, 1, 1, 1, -1, 1),
        rational_point3(1, 1, 3, 1, 1, 1),
        rational_point3(3, 1, 1, 1, 1, 1),
    ];
    trace_dispatch_cases(
        "hypermesh_port_helpers/triangle_triangle3/noncoplanar_report_replay",
        &[()],
        |_| {
            black_box(classify_triangle_triangle3(
                &noncoplanar_left[0],
                &noncoplanar_left[1],
                &noncoplanar_left[2],
                &noncoplanar_right[0],
                &noncoplanar_right[1],
                &noncoplanar_right[2],
                APPROX,
            ));
        },
    );

    // These rows track construction and coplanar helpers lifted from hypermesh.
    // Topology is classified by retained exact predicates, and split parameters
    // remain exact determinant-ratio constructions.
    group.bench_function("triangle3_degeneracy/projected_orientations", |bench| {
        bench.iter(|| {
            let result = classify_triangle3_degeneracy(
                black_box(&points[0]),
                black_box(&points[1]),
                black_box(&points[2]),
                APPROX,
            );
            let relation = receipt::certified(result);
            assert_eq!(relation, TriangleDegeneracy::NonDegenerate);
            black_box(relation)
        });
    });
    let half = rational_real(1, 2);
    group.bench_function("segment_plane/determinant_ratio", |bench| {
        bench.iter(|| {
            let event = intersect_segment_with_oriented_plane(
                black_box(&points[0]),
                black_box(&points[1]),
                black_box(&points[2]),
                black_box(&segment_start),
                black_box(&segment_end),
                APPROX,
            );
            assert_eq!(
                receipt::certified(event.relation).unwrap(),
                SegmentPlaneRelation::ProperCrossing
            );
            assert_eq!(event.point.as_ref(), Some(&points[0]));
            assert_eq!(event.parameter.as_ref(), Some(&half));
            let ratio = event.parameter_ratio.as_ref().unwrap();
            assert_eq!(&ratio.numerator + &ratio.numerator, ratio.denominator);
            black_box(event)
        });
    });
    group.bench_function("triangle_plane/report_replay", |bench| {
        bench.iter(|| {
            let report = classify_triangle_against_oriented_plane(
                [
                    black_box(&points[0]),
                    black_box(&points[1]),
                    black_box(&points[2]),
                ],
                [
                    black_box(&points[3]),
                    black_box(&points[4]),
                    black_box(&points[5]),
                ],
                APPROX,
            );
            assert_eq!(
                receipt::certified(report.relation),
                hyperlimit::TrianglePlaneRelation::Coplanar
            );
            report
                .validate_against_sources(
                    &points,
                    [0, 1, 2],
                    [3, 4, 5],
                    hyperlimit::PredicatePolicy::STRICT,
                )
                .unwrap();
            black_box(report)
        });
    });
    group.bench_function("coplanar_triangles/projected_overlap", |bench| {
        bench.iter(|| {
            let classification =
                classify_coplanar_triangles(black_box(&points), [0, 1, 2], [3, 4, 5], APPROX)
                    .expect("six points cover both triples");
            assert_eq!(classification.certainty, hyperlimit::Certainty::Exact);
            assert_eq!(
                classification.relation,
                CoplanarTriangleRelation::Overlapping
            );
            classification
                .validate_against_sources(
                    &points,
                    [0, 1, 2],
                    [3, 4, 5],
                    hyperlimit::PredicatePolicy::STRICT,
                )
                .unwrap();
            black_box(classification)
        });
    });
    for (name, left, right, expected) in [
        (
            "triangle_triangle3/report_replay",
            [&points[0], &points[1], &points[2]],
            [&points[3], &points[4], &points[5]],
            TriangleTriangleIntersection::CoplanarOverlapping,
        ),
        (
            "triangle_triangle3/noncoplanar_report_replay",
            noncoplanar_left.each_ref(),
            noncoplanar_right.each_ref(),
            TriangleTriangleIntersection::NonCoplanarIntersection,
        ),
    ] {
        group.bench_function(name, |bench| {
            bench.iter(|| {
                let report = receipt::certified(classify_triangle_triangle3(
                    black_box(left[0]),
                    black_box(left[1]),
                    black_box(left[2]),
                    black_box(right[0]),
                    black_box(right[1]),
                    black_box(right[2]),
                    APPROX,
                ));
                assert_eq!(report.relation, expected);
                receipt::certified(report.validate_against_triangles(
                    left,
                    right,
                    hyperlimit::PredicatePolicy::STRICT,
                ))
                .unwrap();
                black_box(report)
            });
        });
    }
    group.bench_function("projected_parameters/exact_ratio", |bench| {
        let midpoint = rational_point3(2, 1, 0, 1, 0, 1);
        let first = rational_point3(2, 1, -1, 1, 4, 1);
        let last = rational_point3(2, 1, 2, 1, 7, 1);
        let third = rational_real(1, 3);
        bench.iter(|| {
            let segment_t = receipt::certified(projected_segment_parameter3(
                black_box(&midpoint),
                black_box(&points[0]),
                black_box(&points[1]),
                CoplanarProjection::Xy,
                APPROX,
            ))
            .unwrap();
            let line_t = receipt::certified(projected_line_parameter3(
                black_box(&first),
                black_box(&last),
                black_box(&points[0]),
                black_box(&points[1]),
                CoplanarProjection::Xy,
                APPROX,
            ))
            .unwrap();
            assert_eq!(segment_t, half);
            assert_eq!(line_t, third);
            black_box((segment_t, line_t))
        });
    });
    group.bench_function("projected_parameters/collapsed_xy", |bench| {
        bench.iter(|| {
            let error = receipt::certified(projected_line_parameter3(
                black_box(&segment_start),
                black_box(&segment_end),
                black_box(&points[0]),
                black_box(&points[1]),
                CoplanarProjection::Xy,
                APPROX,
            ))
            .unwrap_err();
            assert_eq!(error, hyperreal::Problem::DivideByZero);
            black_box(error)
        });
    });
    group.bench_function("support_dop3/build_and_aabb_project", |bench| {
        let axes = vec![
            rational_point3(1, 1, 0, 1, 0, 1),
            rational_point3(0, 1, 1, 1, 0, 1),
            rational_point3(0, 1, 0, 1, 1, 1),
            rational_point3(1, 1, 1, 1, 1, 1),
            rational_point3(1, 1, -1, 1, 0, 1),
            rational_point3(0, 1, 1, 1, -1, 1),
        ];
        let cloud = vec![
            rational_point3(0, 1, 0, 1, 0, 1),
            rational_point3(4, 1, 0, 1, 0, 1),
            rational_point3(0, 1, 4, 1, 0, 1),
            rational_point3(0, 1, 0, 1, 4, 1),
            rational_point3(1, 2, 3, 2, 5, 2),
            rational_point3(-1, 2, 7, 2, 1, 2),
        ];
        let query_min = rational_point3(1, 1, 1, 1, 1, 1);
        let query_max = rational_point3(2, 1, 2, 1, 2, 1);
        bench.iter(|| {
            let dop = receipt::certified(support_dop3_from_points(
                black_box(&axes),
                black_box(&cloud),
                APPROX,
            ));
            let relation = receipt::certified(dop.classify_aabb3(
                black_box(&query_min),
                black_box(&query_max),
                APPROX,
            ));
            assert_eq!(relation, SupportDopRelation::ConservativeOverlap);
            black_box(relation)
        });
    });
    group.bench_function("support_dop3/build_and_aabb_report", |bench| {
        let axes = vec![
            rational_point3(1, 1, 0, 1, 0, 1),
            rational_point3(0, 1, 1, 1, 0, 1),
            rational_point3(0, 1, 0, 1, 1, 1),
            rational_point3(1, 1, 1, 1, 1, 1),
            rational_point3(1, 1, -1, 1, 0, 1),
            rational_point3(0, 1, 1, 1, -1, 1),
        ];
        let cloud = vec![
            rational_point3(0, 1, 0, 1, 0, 1),
            rational_point3(4, 1, 0, 1, 0, 1),
            rational_point3(0, 1, 4, 1, 0, 1),
            rational_point3(0, 1, 0, 1, 4, 1),
            rational_point3(1, 2, 3, 2, 5, 2),
            rational_point3(-1, 2, 7, 2, 1, 2),
        ];
        let query_min = rational_point3(1, 1, 1, 1, 1, 1);
        let query_max = rational_point3(2, 1, 2, 1, 2, 1);
        bench.iter(|| {
            let dop = receipt::certified(support_dop3_from_points(
                black_box(&axes),
                black_box(&cloud),
                APPROX,
            ));
            let report = receipt::certified(dop.classify_aabb3_report(
                black_box(&query_min),
                black_box(&query_max),
                APPROX,
            ));
            assert_eq!(report.relation, SupportDopRelation::ConservativeOverlap);
            receipt::certified(report.replay(None, APPROX))
                .expect("rational DOP report must replay");
            black_box(report.slab_reports.len() as i64)
        });
    });
    group.bench_function("support_dop3/build_and_plane_report", |bench| {
        let axes = vec![
            rational_point3(1, 1, 0, 1, 0, 1),
            rational_point3(0, 1, 1, 1, 0, 1),
            rational_point3(0, 1, 0, 1, 1, 1),
            rational_point3(1, 1, 1, 1, 1, 1),
            rational_point3(1, 1, -1, 1, 0, 1),
            rational_point3(0, 1, 1, 1, -1, 1),
        ];
        let cloud = vec![
            rational_point3(0, 1, 0, 1, 0, 1),
            rational_point3(4, 1, 0, 1, 0, 1),
            rational_point3(0, 1, 4, 1, 0, 1),
            rational_point3(0, 1, 0, 1, 4, 1),
            rational_point3(1, 2, 3, 2, 5, 2),
            rational_point3(-1, 2, 7, 2, 1, 2),
        ];
        let plane = hyperlimit::Plane3::new(rational_point3(1, 1, 1, 1, 0, 1), (-3).into());
        bench.iter(|| {
            let dop = receipt::certified(support_dop3_from_points(
                black_box(&axes),
                black_box(&cloud),
                APPROX,
            ));
            let report = receipt::certified(dop.classify_plane3_report(black_box(&plane), APPROX));
            assert_eq!(
                report.relation,
                hyperlimit::SupportDopPlaneRelation::Intersecting
            );
            receipt::certified(report.replay(None, APPROX))
                .expect("rational DOP report must replay");
            black_box(report.slab_halfspaces.len() as i64)
        });
    });
    group.finish();
}

/// Time ball-sign certification over 512 rational intervals that exclude zero.
///
/// Magnitudes start at 3/7 and radii stop at 5/14. Require the alternating
/// center sign and a certified exclusion of zero for each interval.
fn bench_certified_filters(c: &mut Criterion) {
    let mut group = c.benchmark_group("certified_filters");
    let balls = certified_ball_cases();
    group.bench_function("ball_sign/rational", |bench| {
        bench.iter(|| {
            for (i, (center, radius)) in balls.iter().enumerate() {
                let result = classify_ball_sign(black_box(center), black_box(radius), APPROX)
                    .expect("nonnegative rational radius");
                assert_eq!(
                    receipt::certified(result),
                    Some(if i.is_multiple_of(2) {
                        Sign::Positive
                    } else {
                        Sign::Negative
                    })
                );
            }
        });
    });
    group.finish();
}

/// Time preparation itself for displacement, line, plane, circle, and sphere evidence.
///
/// Rows compare specialized scalar-filter constructors with predicate-layer evidence
/// constructors on fixed dyadic or fractional inputs. These return different objects;
/// no equality or downstream decision is checked. Inputs are reused, while each
/// timed iteration builds and drops its result. A missing scalar filter panics.
fn bench_evidence_derivation(c: &mut Criterion) {
    let mut group = c.benchmark_group("evidence_derivation");
    let line_a = point2(-1.0, -1.0, hyperreal_real);
    let line_b = point2(1.0, 1.0, hyperreal_real);
    group.bench_function("point2/displacement_facts", |bench| {
        bench.iter(|| point2_displacement_facts(black_box(&line_a), black_box(&line_b)))
    });
    group.bench_function("affine_det2_filter_only", |bench| {
        bench.iter(|| {
            hyperreal::AffineDet2Filter::from_reals(
                [black_box(&line_a.x), black_box(&line_a.y)],
                [black_box(&line_b.x), black_box(&line_b.y)],
            )
            .expect("fixture must admit this filter")
        })
    });
    group.bench_function("line2/dyadic_filter", |bench| {
        bench.iter(|| line2_orientation(black_box(&line_a), black_box(&line_b)))
    });
    let rational_line_a = rational_point2(1, 3, 2, 5);
    let rational_line_b = rational_point2(7, 11, -3, 7);
    group.bench_function("affine_det2_exact_word_filter_only", |bench| {
        bench.iter(|| {
            hyperreal::AffineDet2ExactWordFilter::from_reals(
                [black_box(&rational_line_a.x), black_box(&rational_line_a.y)],
                [black_box(&rational_line_b.x), black_box(&rational_line_b.y)],
            )
            .expect("fixture must admit this filter")
        })
    });
    group.bench_function("line2/exact_rational_word_filter", |bench| {
        bench.iter(|| line2_orientation(black_box(&rational_line_a), black_box(&rational_line_b)))
    });

    let plane_a = point3(-0.85, -0.7, -0.25, hyperreal_real);
    let plane_b = point3(0.9, -0.35, 0.35, hyperreal_real);
    let plane_c = point3(-0.35, 0.85, 0.05, hyperreal_real);
    group.bench_function("affine_det3_filter_only", |bench| {
        bench.iter(|| {
            hyperreal::AffineDet3Filter::from_reals(
                [
                    black_box(&plane_a.x),
                    black_box(&plane_a.y),
                    black_box(&plane_a.z),
                ],
                [
                    black_box(&plane_b.x),
                    black_box(&plane_b.y),
                    black_box(&plane_b.z),
                ],
                [
                    black_box(&plane_c.x),
                    black_box(&plane_c.y),
                    black_box(&plane_c.z),
                ],
            )
            .expect("fixture must admit this filter")
        })
    });
    group.bench_function("oriented_plane3/dyadic_filter", |bench| {
        bench.iter(|| {
            oriented_plane3_evidence(
                black_box(&plane_a),
                black_box(&plane_b),
                black_box(&plane_c),
            )
        })
    });
    let rational_plane_a = rational_point3(1, 3, 2, 5, -1, 7);
    let rational_plane_b = rational_point3(5, 11, -3, 7, 2, 13);
    let rational_plane_c = rational_point3(-2, 17, 7, 19, 3, 23);
    group.bench_function("affine_det3_exact_word_filter_only", |bench| {
        bench.iter(|| {
            hyperreal::AffineDet3ExactWordFilter::from_reals(
                [
                    black_box(&rational_plane_a.x),
                    black_box(&rational_plane_a.y),
                    black_box(&rational_plane_a.z),
                ],
                [
                    black_box(&rational_plane_b.x),
                    black_box(&rational_plane_b.y),
                    black_box(&rational_plane_b.z),
                ],
                [
                    black_box(&rational_plane_c.x),
                    black_box(&rational_plane_c.y),
                    black_box(&rational_plane_c.z),
                ],
            )
            .expect("fixture must admit this filter")
        })
    });
    group.bench_function("oriented_plane3/exact_rational_word_filter", |bench| {
        bench.iter(|| {
            oriented_plane3_evidence(
                black_box(&rational_plane_a),
                black_box(&rational_plane_b),
                black_box(&rational_plane_c),
            )
        })
    });
    let explicit_plane = Plane3::new(
        Point3::new(
            hyperreal_real(0.5),
            hyperreal_real(-0.75),
            hyperreal_real(1.25),
        ),
        hyperreal_real(-0.25),
    );
    group.bench_function("linear_form3_filter_only", |bench| {
        bench.iter(|| {
            hyperreal::LinearForm3Filter::from_reals([
                black_box(&explicit_plane.normal.x),
                black_box(&explicit_plane.normal.y),
                black_box(&explicit_plane.normal.z),
                black_box(&explicit_plane.offset),
            ])
            .expect("fixture must admit this filter")
        })
    });
    group.bench_function("plane3/dyadic_filter", |bench| {
        bench.iter(|| plane3_evidence(black_box(&explicit_plane)))
    });

    let circle_a = point2(1.0, 0.0, hyperreal_real);
    let circle_b = point2(0.0, 1.0, hyperreal_real);
    let circle_c = point2(-1.0, 0.0, hyperreal_real);
    group.bench_function("incircle2d_filter_only", |bench| {
        bench.iter(|| {
            hyperreal::Incircle2Filter::from_reals(
                [black_box(&circle_a.x), black_box(&circle_a.y)],
                [black_box(&circle_b.x), black_box(&circle_b.y)],
                [black_box(&circle_c.x), black_box(&circle_c.y)],
            )
            .expect("fixture must admit this filter")
        })
    });
    group.bench_function("incircle2/dyadic_filter", |bench| {
        bench.iter(|| {
            incircle2_evidence(
                black_box(&circle_a),
                black_box(&circle_b),
                black_box(&circle_c),
            )
        })
    });

    let sphere_a = point3(1.0, 0.0, 0.0, hyperreal_real);
    let sphere_b = point3(0.0, 1.0, 0.0, hyperreal_real);
    let sphere_c = point3(0.0, 0.0, 1.0, hyperreal_real);
    let sphere_d = point3(-1.0, 0.0, 0.0, hyperreal_real);
    group.bench_function("insphere3d_filter_only", |bench| {
        bench.iter(|| {
            hyperreal::Insphere3Filter::from_reals(
                [
                    black_box(&sphere_a.x),
                    black_box(&sphere_a.y),
                    black_box(&sphere_a.z),
                ],
                [
                    black_box(&sphere_b.x),
                    black_box(&sphere_b.y),
                    black_box(&sphere_b.z),
                ],
                [
                    black_box(&sphere_c.x),
                    black_box(&sphere_c.y),
                    black_box(&sphere_c.z),
                ],
                [
                    black_box(&sphere_d.x),
                    black_box(&sphere_d.y),
                    black_box(&sphere_d.z),
                ],
            )
            .expect("fixture must admit this filter")
        })
    });
    group.bench_function("insphere3/dyadic_filter", |bench| {
        bench.iter(|| {
            insphere3_evidence(
                black_box(&sphere_a),
                black_box(&sphere_b),
                black_box(&sphere_c),
                black_box(&sphere_d),
            )
        })
    });
    group.finish();
}

/// Register eight predicate groups using one label and f64-to-Real conversion callback.
///
/// Current main registration uses exact binary64 import. The callback is invoked
/// during fixture construction, outside each measured query loop; it need not be an
/// exact conversion in general, so labels alone do not certify representation fidelity.
fn bench_representation(c: &mut Criterion, label: &'static str, real: fn(f64) -> hyperreal::Real) {
    bench_orient2d(c, label, real);
    bench_line_side(c, label, real);
    bench_fixed_line_side(c, label, real);
    bench_orient3d(c, label, real);
    bench_explicit_plane(c, label, real);
    bench_oriented_plane(c, label, real);
    bench_incircle2d(c, label, real);
    bench_insphere3d(c, label, real);
}

/// Compare sequential/Rayon batch APIs on 8,192 repeated near-degenerate inputs per family.
///
/// Four groups cover planar/spatial orientation and in-circle/in-sphere. Each repeats
/// its 512-case base sixteen times before timing. Require the alternating signs from the height
/// or radial perturbation, including batch allocation and destruction in timing.
#[cfg(feature = "parallel")]
fn bench_parallel_batches(c: &mut Criterion) {
    /// Requested batch length, obtained by repeating each 512-case base sixteen times.
    const PARALLEL_BATCH: usize = 8_192;

    bench_batch_pair(
        c,
        "batch_parallel/orient2d/near_degenerate",
        repeat_cases(
            orient2d_cases(&Workload::NearDegenerate, hyperreal_real),
            PARALLEL_BATCH,
        ),
        true,
        |cases| hyperlimit::orient2_batch(cases, APPROX),
        |cases| hyperlimit::orient2_batch_parallel(cases, APPROX),
    );
    bench_batch_pair(
        c,
        "batch_parallel/orient3d/near_degenerate",
        repeat_cases(
            orient3d_cases(&Workload::NearDegenerate, hyperreal_real),
            PARALLEL_BATCH,
        ),
        false,
        |cases| hyperlimit::orient3_batch(cases, APPROX),
        |cases| hyperlimit::orient3_batch_parallel(cases, APPROX),
    );
    bench_batch_pair(
        c,
        "batch_parallel/incircle2d/near_degenerate",
        repeat_cases(
            incircle2d_cases(&Workload::NearDegenerate, hyperreal_real),
            PARALLEL_BATCH,
        ),
        false,
        |cases| hyperlimit::incircle2_batch(cases, APPROX),
        |cases| hyperlimit::incircle2_batch_parallel(cases, APPROX),
    );
    bench_batch_pair(
        c,
        "batch_parallel/insphere3d/near_degenerate",
        repeat_cases(
            insphere3d_cases(&Workload::NearDegenerate, hyperreal_real),
            PARALLEL_BATCH,
        ),
        false,
        |cases| hyperlimit::insphere3_batch(cases, APPROX),
        |cases| hyperlimit::insphere3_batch_parallel(cases, APPROX),
    );
}

/// Register sequential and Rayon-labeled callbacks over the same owned case vector.
///
/// Requests 20 samples and element throughput equal to case count. Each timed call
/// creates and drops its output vector, checking its length and each certified
/// sign in input order. The callback names alone cannot establish parallel execution.
#[cfg(feature = "parallel")]
fn bench_batch_pair<T>(
    c: &mut Criterion,
    name: &str,
    cases: Vec<T>,
    first_positive: bool,
    sequential: impl Fn(&[T]) -> Vec<PredicateOutcome<Sign>>,
    parallel: impl Fn(&[T]) -> Vec<PredicateOutcome<Sign>>,
) {
    let mut group = c.benchmark_group(name);
    let check = |results: Vec<PredicateOutcome<Sign>>| {
        assert_eq!(results.len(), cases.len());
        for (i, result) in results.into_iter().enumerate() {
            let positive = (i.is_multiple_of(2)) == first_positive;
            assert_eq!(
                receipt::certified(result),
                if positive {
                    Sign::Positive
                } else {
                    Sign::Negative
                },
                "item {i}"
            );
        }
    };
    group.sample_size(20);
    group.throughput(criterion::Throughput::Elements(cases.len() as u64));
    group.bench_function("sequential", |bench| {
        bench.iter(|| check(sequential(black_box(&cases))))
    });
    group.bench_function("rayon", |bench| {
        bench.iter(|| check(parallel(black_box(&cases))))
    });
    group.finish();
}
/// Clone cyclic prefixes of a nonempty base until exactly count elements are returned.
///
/// Panics on an empty base even when count is zero. Reserves count elements and
/// performs no independent memory/work check; clones can retain shared scalar caches.
#[cfg(feature = "parallel")]
fn repeat_cases<T: Clone>(base: Vec<T>, count: usize) -> Vec<T> {
    assert!(!base.is_empty());
    let mut repeated = Vec::with_capacity(count);
    while repeated.len() < count {
        let remaining = count - repeated.len();
        repeated.extend(base.iter().take(remaining).cloned());
    }
    repeated
}

/// Time rational predicate families and selected compositions, with mixed work per row.
///
/// Most rows traverse 512 prebuilt cases; distance-order rows make one call, ring
/// area repeats 64 times, convex membership visits two 512-case sets, and halfspace
/// feasibility classifies and strictly replays two fixed systems. Distance rows
/// check the certified relations against precomputed expectations. Both convex
/// rows require certified outcomes. Ray rows form directions inside timing;
/// homogeneous rows build intersections and classify them against source planes.
/// Plane/AABB rows locally validate each decided report. The segment and ray
/// triangle report rows require certified results and local validation on every
/// crossing. Both check contact against the three integer inequalities including
/// the boundary. The square checks certified positive area and each parity
/// report against integer inequalities, including every exterior query.
/// The 4D simplex rows require certified orientation, independence and sphere
/// signs against triangular determinants and exact squared radii.
/// Sign scores require certified decisions. The wide-x row retains the original
/// rational queries. The near-circle row perturbs a unit-circle parametrization.
/// Common-denominator inputs can reduce to different scalar storage.
/// The dyadic-threshold triangle row still
/// uses fractional coordinates, whereas the integer row builds a separate fixture.
fn bench_exact_rational_kernels(c: &mut Criterion) {
    let mut group = c.benchmark_group("exact_rational_kernels");

    let orient2 = exact_rational_orient2d_cases();
    group.bench_function("orient2d/common_denominator", |b| {
        b.iter(|| {
            let mut score = 0_i64;
            for (a, b, c) in &orient2 {
                score += sign_score(black_box(orient2d(
                    black_box(a),
                    black_box(b),
                    black_box(c),
                    APPROX,
                )));
            }
            black_box(score)
        });
    });

    // Preserve exact rational input to the near-collinear orientation queries.
    // Timing scores do not themselves assert the decision or its certainty.
    let orient2_large = large_rational_near_degenerate_orient2d_cases();
    group.bench_function("orient2d/larger_rational_near_degenerate", |b| {
        b.iter(|| {
            let mut score = 0_i64;
            for (a, b, c) in &orient2_large {
                score += sign_score(black_box(orient2d(
                    black_box(a),
                    black_box(b),
                    black_box(c),
                    APPROX,
                )));
            }
            black_box(score)
        });
    });

    let orient3 = exact_rational_orient3d_cases();
    group.bench_function("orient3d/common_denominator", |b| {
        b.iter(|| {
            let mut score = 0_i64;
            for (a, b, c, d) in &orient3 {
                score += sign_score(black_box(orient3d(
                    black_box(a),
                    black_box(b),
                    black_box(c),
                    black_box(d),
                    APPROX,
                )));
            }
            black_box(score)
        });
    });

    let incircle = exact_rational_incircle2d_cases();
    group.bench_function("incircle2d/common_denominator", |b| {
        b.iter(|| {
            let mut score = 0_i64;
            for (a, b, c, d) in &incircle {
                score += sign_score(black_box(incircle2d(
                    black_box(a),
                    black_box(b),
                    black_box(c),
                    black_box(d),
                    APPROX,
                )));
            }
            black_box(score)
        });
    });

    for (label, near) in [
        ("larger_rational_wide_x", false),
        ("larger_rational_near_circle", true),
    ] {
        let cases = large_rational_incircle2d_cases(near);
        group.bench_function(format!("incircle2d/{label}"), |b| {
            b.iter(|| {
                for (i, (a, b, c, d)) in black_box(&cases).iter().enumerate() {
                    // Wide x alone excludes the interior except at t=0.
                    let inside = (near || i % 1003 == 501) && i % 2 == 1;
                    assert_eq!(
                        receipt::certified(incircle2d(a, b, c, d, APPROX)),
                        if inside {
                            Sign::Positive
                        } else {
                            Sign::Negative
                        }
                    );
                }
            })
        });
    }

    let insphere = exact_rational_insphere3d_cases();
    group.bench_function("insphere3d/common_denominator", |b| {
        b.iter(|| {
            let mut score = 0_i64;
            for (a, b, c, d, e) in &insphere {
                score += sign_score(black_box(insphere3d(
                    black_box(a),
                    black_box(b),
                    black_box(c),
                    black_box(d),
                    black_box(e),
                    APPROX,
                )));
            }
            black_box(score)
        });
    });

    let plane_triples = exact_rational_coordinate_plane_cases();
    group.bench_function("homogeneous/three_plane_coordinate_triples", |b| {
        b.iter(|| {
            for (x_plane, y_plane, z_plane) in &plane_triples {
                let point = black_box(intersect_three_planes(
                    black_box(x_plane),
                    black_box(y_plane),
                    black_box(z_plane),
                ));
                assert!(point.coordinate_facts().all_exact_rational);
                assert_eq!(point.w, hyperreal::Real::one());
                assert!(receipt::certified(classify_homogeneous_point_plane(
                    &point, x_plane, APPROX
                )));
                assert!(receipt::certified(classify_homogeneous_point_plane(
                    &point, y_plane, APPROX
                )));
                assert!(receipt::certified(classify_homogeneous_point_plane(
                    &point, z_plane, APPROX
                )));
            }
        });
    });
    group.bench_function("homogeneous/two_plane_line_then_plane", |b| {
        b.iter(|| {
            for (x_plane, y_plane, z_plane) in &plane_triples {
                let line = black_box(intersect_two_planes(black_box(x_plane), black_box(y_plane)));
                let point = black_box(line.intersect_plane(black_box(z_plane)));
                assert!(line.coordinate_facts().all_exact_rational);
                assert_eq!(point.w, hyperreal::Real::one());
                assert!(receipt::certified(classify_homogeneous_point_plane(
                    &point, z_plane, APPROX
                )));
            }
        });
    });

    // This mixed relation row keeps the exact 3D segment classifier visible for
    // mesh-kernel edge and topology workloads without replacing skew or
    // coplanar cases by primitive-float tolerances.
    let segment3 = exact_rational_segment3_cases();
    group.bench_function("segment3_intersection/mixed_exact_rational", |b| {
        b.iter(|| {
            use Segment3Intersection::*;
            let relations = [
                Proper,
                CoplanarDisjoint,
                SkewDisjoint,
                CollinearOverlap,
                EndpointTouch,
                Identical,
            ];
            for (i, (a, b, c, d)) in black_box(&segment3).iter().enumerate() {
                assert_eq!(
                    receipt::certified(classify_segment3_intersection(a, b, c, d, APPROX)),
                    relations[i % 6]
                );
            }
        });
    });

    let distance3 = exact_rational_point_feature_distance_cases();
    let expected_features: Vec<_> = (0..BATCH as i64).map(feature_orders).collect();
    assert_eq!(distance3.len(), expected_features.len());
    let threshold = rational_real(25, 121);
    group.bench_function("distance_ordering/point2_non_dyadic", |b| {
        let anchor = rational_point2(1, 3, -2, 5);
        let left = rational_point2(7, 11, 13, 17);
        let right = rational_point2(-19, 23, 29, 31);
        b.iter(|| {
            assert_eq!(
                receipt::certified(compare_point2_distance_squared(
                    black_box(&anchor),
                    black_box(&left),
                    black_box(&right),
                    APPROX,
                )),
                Ordering::Less
            );
        });
    });
    group.bench_function("distance_ordering/point3_non_dyadic", |b| {
        let anchor = rational_point3(1, 3, -2, 5, 3, 7);
        let left = rational_point3(7, 11, 13, 17, -19, 23);
        let right = rational_point3(29, 31, -37, 41, 43, 47);
        b.iter(|| {
            assert_eq!(
                receipt::certified(compare_point3_distance_squared(
                    black_box(&anchor),
                    black_box(&left),
                    black_box(&right),
                    APPROX,
                )),
                Ordering::Greater
            );
        });
    });
    group.bench_function("distance3/point_feature_scaled_thresholds", |b| {
        b.iter(|| {
            let mut score = 0_i64;
            for (i, (point, a, b, plane)) in distance3.iter().enumerate() {
                let [line, segment, plane_order, bounds] = expected_features[i];
                let point = black_box(point);
                let a = black_box(a);
                let b = black_box(b);
                let threshold = black_box(&threshold);
                score += checked_ordering(
                    compare_point_line3_distance_squared(point, a, b, threshold, APPROX),
                    line,
                );
                score += checked_ordering(
                    compare_point_segment3_distance_squared(point, a, b, threshold, APPROX),
                    segment,
                );
                let distance = receipt::certified(compare_point_plane_distance_squared(
                    point,
                    black_box(plane),
                    threshold,
                    APPROX,
                ));
                assert_eq!(
                    distance,
                    hyperlimit::PlaneDistanceComparison::Distance(plane_order)
                );
                score += plane_order as i64;
                // The x gap 12/11 alone exceeds the two ordinary radii 50/121.
                let balls = receipt::certified(
                    classify_ball3_intersection(a, threshold, b, threshold, APPROX)
                        .expect("positive radii"),
                );
                assert_eq!(balls, hyperlimit::BallIntersection::Disjoint);
                score += i64::from(balls.intersects());
                let box_order = receipt::certified(compare_point_aabb3_distance_squared(
                    point, a, b, threshold, APPROX,
                ));
                assert_eq!(box_order, bounds);
                score += i64::from(box_order.is_le());
            }
            black_box(score)
        });
    });
    let triangle_distance3 = exact_rational_point_triangle_distance_cases(11);
    let integer_triangle_distance3 = exact_rational_point_triangle_distance_cases(1);
    let dyadic_threshold = hyperreal::Real::from(25);
    for (name, cases, limit, scaled_limit) in [
        (
            "distance3/point_triangle_scaled_thresholds",
            &triangle_distance3,
            &threshold,
            25,
        ),
        (
            "distance3/point_triangle_dyadic_thresholds",
            &triangle_distance3,
            &dyadic_threshold,
            25 * 121,
        ),
        (
            "distance3/point_triangle_integer_thresholds",
            &integer_triangle_distance3,
            &dyadic_threshold,
            25,
        ),
    ] {
        let expected: Vec<_> = (0..BATCH as i64)
            .map(|i| triangle_distance_twice(i).cmp(&(2 * scaled_limit)))
            .collect();
        assert_eq!(cases.len(), expected.len());
        group.bench_function(name, |b| {
            b.iter(|| {
                let mut score = 0_i64;
                for ((point, a, b, c), &order) in cases.iter().zip(&expected) {
                    score += checked_ordering(
                        compare_point_triangle3_distance_squared(
                            black_box(point),
                            black_box(a),
                            black_box(b),
                            black_box(c),
                            black_box(limit),
                            APPROX,
                        ),
                        order,
                    );
                }
                black_box(score)
            });
        });
    }

    let plane_aabb_cases = exact_rational_plane_aabb3_cases();
    group.bench_function("plane/aabb3_reports", |b| {
        b.iter(|| {
            use hyperlimit::PlaneAabbRelation::*;
            for (i, (plane, min, max)) in black_box(&plane_aabb_cases).iter().enumerate() {
                let report =
                    receipt::certified(classify_plane_aabb3_report(plane, min, max, APPROX));
                // Scale by 121. The negative y coefficient selects the upper y bound.
                let j = i as i64;
                let lo = (j % 7 - 3) - 2 * (j % 5 + 2) + (j % 3 - 1) + 11 * (j % 9 - 4);
                let hi = lo + 16;
                assert_eq!(
                    report.relation,
                    if lo > 0 {
                        Above
                    } else if hi < 0 {
                        Below
                    } else {
                        Intersecting
                    }
                );
                receipt::certified(report.validate(APPROX)).expect("valid support extrema");
            }
        });
    });

    // Compare the finite contacts with the triangle inequalities.
    let triangle_hits = exact_rational_segment_triangle3_cases();
    group.bench_function("triangle3/segment_and_ray_intersections", |b| {
        b.iter(|| {
            for (i, (p, q, a, b, c)) in black_box(&triangle_hits).iter().enumerate() {
                let direction = Point3::new(&q.x - &p.x, &q.y - &p.y, &q.z - &p.z);
                let (segment, ray) = vertical_contact(i);
                assert_eq!(
                    receipt::certified(classify_segment_triangle3_intersection(
                        p, q, a, b, c, APPROX
                    )),
                    segment
                );
                assert_eq!(
                    receipt::certified(classify_ray_triangle3_intersection(
                        p, &direction, a, b, c, APPROX
                    )),
                    ray
                );
            }
        });
    });
    group.bench_function("triangle3/segment_intersection_reports", |b| {
        b.iter(|| {
            let mut score = 0_i64;
            for (i, (p, q, a, b, c)) in triangle_hits.iter().enumerate() {
                let report = receipt::certified(classify_segment_triangle3_intersection_report(
                    black_box(p),
                    black_box(q),
                    black_box(a),
                    black_box(b),
                    black_box(c),
                    APPROX,
                ))
                .expect("vertical crossing must construct");
                receipt::certified(report.validate(APPROX)).expect("consistent crossing");
                assert_eq!(report.relation, vertical_contact(i).0);
                score += i64::from(report.relation.may_intersect());
            }
            black_box(score)
        });
    });
    group.bench_function("triangle3/ray_intersection_reports", |b| {
        b.iter(|| {
            let mut score = 0_i64;
            for (i, (p, q, a, b, c)) in triangle_hits.iter().enumerate() {
                let direction = Point3::new(&q.x - &p.x, &q.y - &p.y, &q.z - &p.z);
                let report = receipt::certified(classify_ray_triangle3_intersection_report(
                    black_box(p),
                    black_box(&direction),
                    black_box(a),
                    black_box(b),
                    black_box(c),
                    APPROX,
                ));
                receipt::certified(report.validate(APPROX)).expect("consistent ray crossing");
                assert_eq!(report.relation, vertical_contact(i).1);
                score += i64::from(report.relation.may_intersect());
            }
            black_box(score)
        });
    });

    let circle2 = exact_rational_circle2_line_segment_cases();
    group.bench_function("circle2/line_and_segment_relations", |b| {
        b.iter(|| {
            use hyperlimit::{CircleLineRelation as Line, CircleSegmentRelation as Segment};
            for (i, (center, radius_squared, a, b)) in black_box(&circle2).iter().enumerate() {
                let (line, segment) = match (i % 15).abs_diff(7).cmp(&5) {
                    Ordering::Less => (Line::Secant, Segment::TwoCrossings),
                    Ordering::Equal => (Line::Tangent, Segment::InteriorTouch),
                    Ordering::Greater => (Line::Disjoint, Segment::Disjoint),
                };
                assert_eq!(
                    receipt::certified(
                        classify_circle_line2(center, radius_squared, a, b, APPROX)
                            .expect("nonnegative squared radius")
                    ),
                    line
                );
                assert_eq!(
                    receipt::certified(
                        classify_circle_segment2(center, radius_squared, a, b, APPROX)
                            .expect("nonnegative squared radius")
                    ),
                    segment
                );
            }
        });
    });

    let polygon = exact_rational_convex_polygon2();
    group.bench_function("ring/area_sign_non_dyadic", |b| {
        b.iter(|| {
            for _ in 0..64 {
                assert_eq!(
                    receipt::certified(
                        hyperlimit::RingView::direct(black_box(&polygon)).area_sign(APPROX)
                    ),
                    Sign::Positive
                );
            }
        });
    });
    let planes = exact_rational_convex_box_planes3();
    let orient2_points = exact_rational_orient2d_cases();
    let orient3_points = exact_rational_orient3d_cases();
    // Every query coordinate is strictly below 40/11. Its integer
    // numerator alone decides exclusion or contact at a lower face.
    let expected = |numerators: &[i64]| {
        use hyperlimit::ConvexPointLocation;
        if numerators.iter().any(|&v| v < 0) {
            ConvexPointLocation::Outside
        } else if numerators.contains(&0) {
            ConvexPointLocation::Boundary
        } else {
            ConvexPointLocation::Inside
        }
    };
    let polygon_labels: Vec<_> = (0..BATCH as i64)
        .map(|j| expected(&[j % 13 - 6, j % 29 - 14]))
        .collect();
    let box_labels: Vec<_> = (0..BATCH as i64)
        .map(|j| expected(&[j % 37 - 18, j % 41 - 20, j % 43 - 21]))
        .collect();
    assert_eq!(polygon_labels.len(), orient2_points.len());
    assert_eq!(box_labels.len(), orient3_points.len());
    group.bench_function("convex/point_halfspace_composition", |b| {
        b.iter(|| {
            let mut score = 0_i64;
            for ((_, _, point), &label) in orient2_points.iter().zip(&polygon_labels) {
                let location = receipt::certified(classify_point_convex_polygon2(
                    black_box(&polygon),
                    black_box(point),
                    APPROX,
                ));
                assert_eq!(location, label);
                score += i64::from(location.is_inside_or_boundary());
            }
            for ((_, _, _, point), &label) in orient3_points.iter().zip(&box_labels) {
                let location = receipt::certified(classify_point_convex_planes3(
                    black_box(&planes),
                    black_box(point),
                    APPROX,
                ));
                assert_eq!(location, label);
                score += i64::from(location.is_inside_or_boundary());
            }
            black_box(score)
        });
    });
    group.bench_function("ring/even_odd_reports", |b| {
        b.iter(|| {
            use hyperlimit::{ConvexPointLocation as Convex, RingPointLocation as Parity};
            let mut score = 0_i64;
            for ((_, _, point), &label) in orient2_points.iter().zip(&polygon_labels) {
                let report = receipt::certified(
                    hyperlimit::RingView::direct(black_box(&polygon))
                        .even_odd_report(black_box(point), APPROX),
                );
                let expected = match label {
                    Convex::Inside => Parity::Inside,
                    Convex::Boundary => Parity::Boundary,
                    Convex::Outside => Parity::Outside,
                    Convex::Degenerate => unreachable!("nondegenerate square"),
                };
                assert_eq!(report.location, expected);
                report.validate().expect("consistent parity evidence");
                score += i64::from(report.location.is_inside_or_boundary());
            }
            black_box(score)
        });
    });

    group.bench_function("convex/halfspace_feasibility3_active_sets", |b| {
        let (feasible, infeasible) = halfspace_cases();
        let corner = rational_point3(2, 1, 3, 1, 1, 1);
        b.iter(|| {
            let witness = checked_halfspace(&feasible, true);
            assert_eq!(witness.witness.as_ref(), Some(&corner));
            assert!(receipt::certified(witness.validate_against_planes(
                &feasible,
                hyperlimit::PredicatePolicy::STRICT
            )));
            let contradiction = checked_halfspace(&infeasible, false);
            assert!(receipt::certified(contradiction.validate_against_planes(
                &infeasible,
                hyperlimit::PredicatePolicy::STRICT
            )));
            black_box((witness, contradiction))
        });
    });

    // These rows keep the intentionally generic D-dimensional predicate
    // boundary visible before `hypertri` or mesh crates add retained
    // common-scale schedules.
    let orient_d_cases = exact_rational_orient_d_cases();
    group.bench_function("orient_d/4d_common_denominator", |b| {
        b.iter(|| {
            for case in &orient_d_cases {
                assert_eq!(
                    receipt::certified(black_box(orient_d(black_box(case), APPROX)).unwrap()),
                    Sign::Positive
                );
            }
        });
    });

    let insphere_d_cases = exact_rational_insphere_d_cases();
    group.bench_function("insphere_d/4d_common_denominator", |b| {
        b.iter(|| {
            for (simplex, query, expected) in &insphere_d_cases {
                let result = black_box(insphere_d(black_box(simplex), black_box(query), APPROX));
                assert_eq!(receipt::certified(result.unwrap()), *expected);
            }
        });
    });

    group.bench_function("affine_independent_d/4d_common_denominator", |b| {
        b.iter(|| {
            for case in &orient_d_cases {
                assert!(receipt::certified(
                    black_box(affine_independent_d(black_box(case), APPROX)).unwrap()
                ));
            }
        });
    });

    group.finish();
}

/// Time metadata views (denominators seven and eleven) and denominator-seven predicates.
///
/// Require both point views to exist. Predicate rows compare ordinary calls
/// with evidence prepared once from the fixed sites, excluded from timing. Scores
/// are not asserted; the rows do not prove a specific dispatch path or compare cold
/// caches. Circle and sphere queries repeat nine and 27 distinct positions respectively.
fn bench_shared_scale_views(c: &mut Criterion) {
    let mut group = c.benchmark_group("shared_scale_views");
    let point2 = rational_point2(1, 7, -2, 7);
    group.bench_function("point2/common_denominator", |bench| {
        bench.iter(|| black_box(point2.shared_scale_view().expect("shared denominator")))
    });

    let point3 = rational_point3(1, 11, -2, 11, 3, 11);
    group.bench_function("point3/common_denominator", |bench| {
        bench.iter(|| black_box(point3.shared_scale_view().expect("shared denominator")))
    });

    // Keep nonzero common-denominator queries alongside point metadata access.
    // Predicate rows can compare ordinary and prepared-query cost, but their
    // scores alone do not establish a dispatch path or historical speed claim.
    let incircle_cases = shared_scale_incircle2d_cases();
    group.bench_function("incircle2d/common_denominator_predicate", |bench| {
        bench.iter(|| {
            let mut score = 0_i64;
            for (a, b, c, d) in &incircle_cases {
                score += sign_score(black_box(incircle2d(
                    black_box(a),
                    black_box(b),
                    black_box(c),
                    black_box(d),
                    APPROX,
                )));
            }
            black_box(score)
        });
    });
    if let Some((a, b, c, _)) = incircle_cases.first() {
        let evidence = incircle2_evidence(a, b, c);
        group.bench_function("incircle2d/common_denominator_evidence", |bench| {
            bench.iter(|| {
                let mut score = 0_i64;
                for (_, _, _, d) in &incircle_cases {
                    score += sign_score(black_box(incircle2d_with_evidence(
                        &evidence,
                        black_box(d),
                        APPROX,
                    )));
                }
                black_box(score)
            });
        });
    }

    let insphere_cases = shared_scale_insphere3d_cases();
    group.bench_function("insphere3d/common_denominator_predicate", |bench| {
        bench.iter(|| {
            let mut score = 0_i64;
            for (a, b, c, d, e) in &insphere_cases {
                score += sign_score(black_box(insphere3d(
                    black_box(a),
                    black_box(b),
                    black_box(c),
                    black_box(d),
                    black_box(e),
                    APPROX,
                )));
            }
            black_box(score)
        });
    });
    if let Some((a, b, c, d, _)) = insphere_cases.first() {
        let evidence = insphere3_evidence(a, b, c, d);
        group.bench_function("insphere3d/common_denominator_evidence", |bench| {
            bench.iter(|| {
                let mut score = 0_i64;
                for (_, _, _, _, e) in &insphere_cases {
                    score += sign_score(black_box(insphere3d_with_evidence(
                        &evidence,
                        black_box(e),
                        APPROX,
                    )));
                }
                black_box(score)
            });
        });
    }
    group.finish();
}

/// Time orientation, prepared sidedness, and circle predicates on scaled/translated rationals.
///
/// Transforms and reusable line/plane/circle evidence are prepared before timing.
/// Dispatch samples cover each row only when trace sampling is enabled. Ordinary
/// and evidence-aware circle calls both reuse inputs; neither is forced cold, and
/// scores are not compared. Uniform positive scales are used, not general affine maps.
fn bench_transformed_predicates(c: &mut Criterion) {
    let mut group = c.benchmark_group("transformed_predicates");

    // Keep transformed exact-rational workloads visible as first-class cases so
    // future affine or common-scale carriers can be measured before expansion.
    let orient_cases = transformed_orient2d_cases();
    trace_dispatch_cases(
        "transformed_predicates/orient2d/exact_rational_affine",
        &orient_cases,
        |(a, b, c)| {
            black_box(sign_score(orient2d(a, b, c, APPROX)));
        },
    );
    group.bench_function("orient2d/exact_rational_affine", |bench| {
        bench.iter(|| {
            let mut score = 0_i64;
            for (a, b, c) in &orient_cases {
                score += sign_score(black_box(orient2d(
                    black_box(a),
                    black_box(b),
                    black_box(c),
                    APPROX,
                )));
            }
            black_box(score)
        });
    });

    let line_cases = transformed_line_cases();
    if let Some((a, b, _)) = line_cases.first() {
        let orientation = line2_orientation(a, b);
        trace_dispatch_cases(
            "transformed_predicates/classify_point_line/oriented_exact_rational_affine",
            &line_cases,
            |(_, _, point)| {
                black_box(line_score(classify_point_line_with_orientation(
                    &orientation,
                    point,
                    APPROX,
                )));
            },
        );
        group.bench_function(
            "classify_point_line/oriented_exact_rational_affine",
            |bench| {
                bench.iter(|| {
                    let mut score = 0_i64;
                    for (_, _, point) in &line_cases {
                        score += line_score(black_box(classify_point_line_with_orientation(
                            &orientation,
                            black_box(point),
                            APPROX,
                        )));
                    }
                    black_box(score)
                });
            },
        );
    }

    let oriented_plane_cases = transformed_oriented_plane_cases();
    if let Some((a, b, c, _)) = oriented_plane_cases.first() {
        let evidence = oriented_plane3_evidence(a, b, c);
        trace_dispatch_cases(
            "transformed_predicates/classify_point_oriented_plane/evidence_exact_rational_affine",
            &oriented_plane_cases,
            |(_, _, _, point)| {
                black_box(plane_score(classify_point_oriented_plane_with_evidence(
                    point, &evidence, APPROX,
                )));
            },
        );
        group.bench_function(
            "classify_point_oriented_plane/evidence_exact_rational_affine",
            |bench| {
                bench.iter(|| {
                    let mut score = 0_i64;
                    for (_, _, _, point) in &oriented_plane_cases {
                        score +=
                            plane_score(black_box(classify_point_oriented_plane_with_evidence(
                                black_box(point),
                                &evidence,
                                APPROX,
                            )));
                    }
                    black_box(score)
                });
            },
        );
    }

    // Compare ordinary and evidence-aware transformed circle-query costs.
    // Inputs/caches are reused and scores are not compared, so these rows do not
    // establish cold execution or preservation of the determinant sign.
    let incircle_cases = transformed_incircle2d_cases();
    trace_dispatch_cases(
        "transformed_predicates/incircle2d/exact_rational_affine",
        &incircle_cases,
        |(a, b, c, d)| {
            black_box(sign_score(incircle2d(a, b, c, d, APPROX)));
        },
    );
    group.bench_function("incircle2d/exact_rational_affine", |bench| {
        bench.iter(|| {
            let mut score = 0_i64;
            for (a, b, c, d) in &incircle_cases {
                score += sign_score(black_box(incircle2d(
                    black_box(a),
                    black_box(b),
                    black_box(c),
                    black_box(d),
                    APPROX,
                )));
            }
            black_box(score)
        });
    });
    if let Some((a, b, c, _)) = incircle_cases.first() {
        let evidence = incircle2_evidence(a, b, c);
        trace_dispatch_cases(
            "transformed_predicates/incircle2d/evidence_exact_rational_affine",
            &incircle_cases,
            |(_, _, _, d)| {
                black_box(sign_score(incircle2d_with_evidence(&evidence, d, APPROX)));
            },
        );
        group.bench_function("incircle2d/evidence_exact_rational_affine", |bench| {
            bench.iter(|| {
                let mut score = 0_i64;
                for (_, _, _, d) in &incircle_cases {
                    score += sign_score(black_box(incircle2d_with_evidence(
                        &evidence,
                        black_box(d),
                        APPROX,
                    )));
                }
                black_box(score)
            });
        });
    }

    group.finish();
}

/// Time 512 planar orientations per iteration for each workload using prebuilt converted inputs.
///
/// Optionally samples dispatch outside timing. Sums sign scores without verifying
/// expected values. Every sign must be certified.
fn bench_orient2d(c: &mut Criterion, label: &'static str, real: fn(f64) -> hyperreal::Real) {
    let mut group = c.benchmark_group("orient2d");
    for workload in &Workload::ALL {
        let cases = orient2d_cases(workload, real);
        trace_dispatch_cases(
            format!("orient2d/{label}/{}", workload.name()),
            &cases,
            |(a, b, d)| {
                black_box(sign_score(orient2d(a, b, d, APPROX)));
            },
        );
        group.bench_with_input(
            BenchmarkId::new(label, workload.name()),
            &cases,
            |b, cases| {
                b.iter(|| {
                    let mut score = 0_i64;
                    for (a, b, d) in cases {
                        score += sign_score(black_box(orient2d(
                            black_box(a),
                            black_box(b),
                            black_box(d),
                            APPROX,
                        )));
                    }
                    black_box(score)
                });
            },
        );
    }
    group.finish();
}

/// Time 512 point/line classifications per iteration on the orientation fixture triples.
///
/// Both endpoints can vary in easy fixtures. Optionally samples dispatch, then
/// sums certified side scores without an independent geometric comparison.
fn bench_line_side(c: &mut Criterion, label: &'static str, real: fn(f64) -> hyperreal::Real) {
    let mut group = c.benchmark_group("classify_point_line");
    for workload in &Workload::ALL {
        let cases = orient2d_cases(workload, real);
        trace_dispatch_cases(
            format!("classify_point_line/{label}/{}", workload.name()),
            &cases,
            |(a, b, d)| {
                black_box(line_score(classify_point_line(a, b, d, APPROX)));
            },
        );
        group.bench_with_input(
            BenchmarkId::new(label, workload.name()),
            &cases,
            |b, cases| {
                b.iter(|| {
                    let mut score = 0_i64;
                    for (a, b, d) in cases {
                        score += line_score(black_box(classify_point_line(
                            black_box(a),
                            black_box(b),
                            black_box(d),
                            APPROX,
                        )));
                    }
                    black_box(score)
                });
            },
        );
    }
    group.finish();
}

/// Time ordinary and prepared classification against the fixed line y=x.
///
/// Prepared orientation is derived once from the first case outside timing; every
/// case shares those endpoints. Each iteration visits 512 queries per workload.
/// Dispatch samples and score sums do not assert parity between the two paths.
fn bench_fixed_line_side(c: &mut Criterion, label: &'static str, real: fn(f64) -> hyperreal::Real) {
    let mut group = c.benchmark_group("classify_point_line_fixed");
    for workload in &Workload::ALL {
        let cases = fixed_line_cases(workload, real);
        trace_dispatch_cases(
            format!("classify_point_line_fixed/{label}/{}", workload.name()),
            &cases,
            |(a, b, point)| {
                black_box(line_score(classify_point_line(a, b, point, APPROX)));
            },
        );
        group.bench_with_input(
            BenchmarkId::new(label, workload.name()),
            &cases,
            |b, cases| {
                b.iter(|| {
                    let mut score = 0_i64;
                    for (a, b, point) in cases {
                        score += line_score(black_box(classify_point_line(
                            black_box(a),
                            black_box(b),
                            black_box(point),
                            APPROX,
                        )));
                    }
                    black_box(score)
                });
            },
        );
        if let Some((line_a, line_b, _)) = cases.first() {
            let orientation = line2_orientation(line_a, line_b);
            trace_dispatch_cases(
                format!(
                    "classify_point_line_fixed/{label}_oriented/{}",
                    workload.name()
                ),
                &cases,
                |(_, _, point)| {
                    black_box(line_score(classify_point_line_with_orientation(
                        &orientation,
                        point,
                        APPROX,
                    )));
                },
            );
            group.bench_with_input(
                BenchmarkId::new(format!("{label}_oriented"), workload.name()),
                &cases,
                |bencher, cases| {
                    bencher.iter(|| {
                        let mut score = 0_i64;
                        for (_, _, point) in cases {
                            score += line_score(black_box(classify_point_line_with_orientation(
                                &orientation,
                                black_box(point),
                                APPROX,
                            )));
                        }
                        black_box(score)
                    });
                },
            );
        }
    }

    group.finish();
}

/// Time 512 spatial orientations per iteration for each converted binary64 workload.
///
/// Optionally samples dispatch outside timing and accumulates sign scores. Input
/// construction is excluded. Each sign must be certified.
fn bench_orient3d(c: &mut Criterion, label: &'static str, real: fn(f64) -> hyperreal::Real) {
    let mut group = c.benchmark_group("orient3d");
    for workload in &Workload::ALL {
        let cases = orient3d_cases(workload, real);
        trace_dispatch_cases(
            format!("orient3d/{label}/{}", workload.name()),
            &cases,
            |(a, b, c, d)| {
                black_box(sign_score(orient3d(a, b, c, d, APPROX)));
            },
        );
        group.bench_with_input(
            BenchmarkId::new(label, workload.name()),
            &cases,
            |b, cases| {
                b.iter(|| {
                    let mut score = 0_i64;
                    for (a, b, c, d) in cases {
                        score += sign_score(black_box(orient3d(
                            black_box(a),
                            black_box(b),
                            black_box(c),
                            black_box(d),
                            APPROX,
                        )));
                    }
                    black_box(score)
                });
            },
        );
    }
    group.finish();
}

/// Time ordinary and evidence-consuming queries against one fixed explicit plane per workload.
///
/// Evidence is prepared once from the first plane and reused for all 512 queries.
/// Both paths have optional dispatch samples; scores are not compared or asserted.
fn bench_explicit_plane(c: &mut Criterion, label: &'static str, real: fn(f64) -> hyperreal::Real) {
    let mut group = c.benchmark_group("classify_point_plane");
    for workload in &Workload::ALL {
        let cases = explicit_plane_cases(workload, real);
        trace_dispatch_cases(
            format!("classify_point_plane/{label}/{}", workload.name()),
            &cases,
            |(point, plane)| {
                black_box(plane_score(classify_point_plane(point, plane, APPROX)));
            },
        );
        group.bench_with_input(
            BenchmarkId::new(label, workload.name()),
            &cases,
            |b, cases| {
                b.iter(|| {
                    let mut score = 0_i64;
                    for (point, plane) in cases {
                        score += plane_score(black_box(classify_point_plane(
                            black_box(point),
                            black_box(plane),
                            APPROX,
                        )));
                    }
                    black_box(score)
                });
            },
        );
        if let Some((_, plane)) = cases.first() {
            let evidence = plane3_evidence(plane);
            trace_dispatch_cases(
                format!("classify_point_plane/{label}_evidence/{}", workload.name()),
                &cases,
                |(point, _)| {
                    black_box(plane_score(classify_point_plane_with_evidence(
                        point, &evidence, APPROX,
                    )));
                },
            );
            group.bench_with_input(
                BenchmarkId::new(format!("{label}_evidence"), workload.name()),
                &cases,
                |b, cases| {
                    b.iter(|| {
                        let mut score = 0_i64;
                        for (point, _) in cases {
                            score += plane_score(black_box(classify_point_plane_with_evidence(
                                black_box(point),
                                &evidence,
                                APPROX,
                            )));
                        }
                        black_box(score)
                    });
                },
            );
        }
    }
    group.finish();
}

/// Time ordinary and retained-evidence queries against a fixed three-point plane.
///
/// Each iteration visits 512 queries; evidence is derived once outside timing.
/// Keep the earlier height probe and check the alternating sides of an additional
/// near-coplanar set in both timed paths. All three sets require certified decisions.
fn bench_oriented_plane(c: &mut Criterion, label: &'static str, real: fn(f64) -> hyperreal::Real) {
    let mut group = c.benchmark_group("classify_point_oriented_plane");
    for (name, workload) in [
        ("easy", PlaneQueries::Easy),
        ("height_probe", PlaneQueries::HeightProbe),
        ("near_coplanar", PlaneQueries::NearCoplanar),
    ] {
        let check = |i: usize, score: i64| {
            if matches!(workload, PlaneQueries::NearCoplanar) {
                assert_eq!(
                    score,
                    if i.is_multiple_of(2) { -1 } else { 1 },
                    "plane query {i}"
                );
            }
            score
        };
        let cases = oriented_plane_cases(&workload, real);
        trace_dispatch_cases(
            format!("classify_point_oriented_plane/{label}/{}", name),
            &cases,
            |(a, b, c, point)| {
                black_box(plane_score(classify_point_oriented_plane(
                    a, b, c, point, APPROX,
                )));
            },
        );
        group.bench_with_input(BenchmarkId::new(label, name), &cases, |b, cases| {
            b.iter(|| {
                let mut score = 0_i64;
                for (i, (a, b, c, point)) in cases.iter().enumerate() {
                    score += check(
                        i,
                        plane_score(black_box(classify_point_oriented_plane(
                            black_box(a),
                            black_box(b),
                            black_box(c),
                            black_box(point),
                            APPROX,
                        ))),
                    );
                }
                black_box(score)
            });
        });
        if let Some((a, b, c, _)) = cases.first() {
            let evidence = oriented_plane3_evidence(a, b, c);
            trace_dispatch_cases(
                format!("classify_point_oriented_plane/{label}_evidence/{}", name),
                &cases,
                |(_, _, _, point)| {
                    black_box(plane_score(classify_point_oriented_plane_with_evidence(
                        point, &evidence, APPROX,
                    )));
                },
            );
            group.bench_with_input(
                BenchmarkId::new(format!("{label}_evidence"), name),
                &cases,
                |b, cases| {
                    b.iter(|| {
                        let mut score = 0_i64;
                        for (i, (_, _, _, point)) in cases.iter().enumerate() {
                            score += check(
                                i,
                                plane_score(black_box(
                                    classify_point_oriented_plane_with_evidence(
                                        black_box(point),
                                        &evidence,
                                        APPROX,
                                    ),
                                )),
                            );
                        }
                        black_box(score)
                    });
                },
            );
        }
    }
    group.finish();
}

/// Time ordinary and retained-evidence in-circle queries for two 512-case workloads.
///
/// All cases share three sites; evidence from the first is built outside timing.
/// Input generation, including binary64 trigonometry, is excluded. Optional tracing
/// and timed scores require certification. Neither compares the two paths.
fn bench_incircle2d(c: &mut Criterion, label: &'static str, real: fn(f64) -> hyperreal::Real) {
    let mut group = c.benchmark_group("incircle2d");
    for workload in &Workload::ALL {
        let cases = incircle2d_cases(workload, real);
        trace_dispatch_cases(
            format!("incircle2d/{label}/{}", workload.name()),
            &cases,
            |(a, b, c, d)| {
                black_box(sign_score(incircle2d(a, b, c, d, APPROX)));
            },
        );
        group.bench_with_input(
            BenchmarkId::new(label, workload.name()),
            &cases,
            |b, cases| {
                b.iter(|| {
                    let mut score = 0_i64;
                    for (a, b, c, d) in cases {
                        score += sign_score(black_box(incircle2d(
                            black_box(a),
                            black_box(b),
                            black_box(c),
                            black_box(d),
                            APPROX,
                        )));
                    }
                    black_box(score)
                });
            },
        );
        if let Some((source_a, source_b, source_c, _)) = cases.first() {
            let evidence = incircle2_evidence(source_a, source_b, source_c);
            trace_dispatch_cases(
                format!("incircle2d/{label}_evidence/{}", workload.name()),
                &cases,
                |(_, _, _, d)| {
                    black_box(sign_score(incircle2d_with_evidence(&evidence, d, APPROX)));
                },
            );
            group.bench_with_input(
                BenchmarkId::new(format!("{label}_evidence"), workload.name()),
                &cases,
                |bencher, cases| {
                    bencher.iter(|| {
                        let mut score = 0_i64;
                        for (_, _, _, d) in cases {
                            score += sign_score(black_box(incircle2d_with_evidence(
                                &evidence,
                                black_box(d),
                                APPROX,
                            )));
                        }
                        black_box(score)
                    });
                },
            );
        }
    }
    group.finish();
}

/// Time ordinary and retained-evidence in-sphere queries for two 512-case workloads.
///
/// Four sites are fixed and evidence is prepared once. Timed loops reuse the cases
/// and caches and sum certified signs without a parity check. Optional dispatch
/// sampling runs outside Criterion timing.
fn bench_insphere3d(c: &mut Criterion, label: &'static str, real: fn(f64) -> hyperreal::Real) {
    let mut group = c.benchmark_group("insphere3d");
    for workload in &Workload::ALL {
        let cases = insphere3d_cases(workload, real);
        trace_dispatch_cases(
            format!("insphere3d/{label}/{}", workload.name()),
            &cases,
            |(a, b, c, d, e)| {
                black_box(sign_score(insphere3d(a, b, c, d, e, APPROX)));
            },
        );
        group.bench_with_input(
            BenchmarkId::new(label, workload.name()),
            &cases,
            |b, cases| {
                b.iter(|| {
                    let mut score = 0_i64;
                    for (a, b, c, d, e) in cases {
                        score += sign_score(black_box(insphere3d(
                            black_box(a),
                            black_box(b),
                            black_box(c),
                            black_box(d),
                            black_box(e),
                            APPROX,
                        )));
                    }
                    black_box(score)
                });
            },
        );
        if let Some((source_a, source_b, source_c, source_d, _)) = cases.first() {
            let evidence = insphere3_evidence(source_a, source_b, source_c, source_d);
            trace_dispatch_cases(
                format!("insphere3d/{label}_evidence/{}", workload.name()),
                &cases,
                |(_, _, _, _, e)| {
                    black_box(sign_score(insphere3d_with_evidence(&evidence, e, APPROX)));
                },
            );
            group.bench_with_input(
                BenchmarkId::new(format!("{label}_evidence"), workload.name()),
                &cases,
                |bencher, cases| {
                    bencher.iter(|| {
                        let mut score = 0_i64;
                        for (_, _, _, _, e) in cases {
                            score += sign_score(black_box(insphere3d_with_evidence(
                                &evidence,
                                black_box(e),
                                APPROX,
                            )));
                        }
                        black_box(score)
                    });
                },
            );
        }
    }
    group.finish();
}

/// Convert every coordinate of 512 raw planar orientation triples through the supplied callback.
///
/// Raw arithmetic happens in f64 first; conversion cannot recover an unrounded
/// ideal decimal construction. The callback's conversion/failure semantics apply.
fn orient2d_cases(
    workload: &Workload,
    real: fn(f64) -> hyperreal::Real,
) -> Vec<(Point2, Point2, Point2)> {
    raw_orient2d_cases(workload)
        .into_iter()
        .map(|(a, b, c)| {
            (
                point2(a[0], a[1], real),
                point2(b[0], b[1], real),
                point2(c[0], c[1], real),
            )
        })
        .collect()
}

/// Build 512 binary64 planar triples, either separated fixtures or perturbations about y=x.
///
/// The near-degenerate branch fixes (-1,-1),(1,1), then offsets query y from x by
/// alternating ±1e-13 using rounded binary64 arithmetic. No exact determinant is
/// asserted by this generator.
fn raw_orient2d_cases(workload: &Workload) -> Vec<RawOrient2Case> {
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let t = unit(i);
        let u = unit(i.wrapping_mul(17).wrapping_add(3));
        let (a, b, c) = match workload {
            Workload::Easy => (
                [-0.75 + 0.2 * t, -0.35 + 0.1 * u],
                [0.85 - 0.15 * u, -0.25 + 0.2 * t],
                [-0.15 + 0.9 * u, 0.8 - 0.4 * t],
            ),
            Workload::NearDegenerate => {
                let x = -0.9 + 1.8 * t;
                let eps = alternating_eps(i, 1.0e-13);
                ([-1.0, -1.0], [1.0, 1.0], [x, x + eps])
            }
        };
        cases.push((a, b, c));
    }
    cases
}

/// Build 512 queries against converted endpoints (-1,-1),(1,1).
///
/// Easy y values vary independently; near-degenerate y is x plus alternating
/// binary64 ±1e-13. Endpoint clones share their scalar representations.
fn fixed_line_cases(
    workload: &Workload,
    real: fn(f64) -> hyperreal::Real,
) -> Vec<(Point2, Point2, Point2)> {
    let a = point2(-1.0, -1.0, real);
    let b = point2(1.0, 1.0, real);
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let x = -0.9 + 1.8 * unit(i);
        let y = match workload {
            Workload::Easy => -0.5 + 1.1 * unit(i.wrapping_mul(17).wrapping_add(3)),
            Workload::NearDegenerate => x + alternating_eps(i, 1.0e-13),
        };
        cases.push((a.clone(), b.clone(), point2(x, y, real)));
    }
    cases
}

/// Convert all coordinates of 512 raw spatial orientation quadruples using the callback.
fn orient3d_cases(workload: &Workload, real: fn(f64) -> hyperreal::Real) -> Vec<Orient3Case> {
    raw_orient3d_cases(workload)
        .into_iter()
        .map(|(a, b, c, d)| {
            (
                point3(a[0], a[1], a[2], real),
                point3(b[0], b[1], b[2], real),
                point3(c[0], c[1], c[2], real),
                point3(d[0], d[1], d[2], real),
            )
        })
        .collect()
}

/// Build 512 binary64 tetrahedra with varying easy sites or query z=±1e-13.
///
/// Near-degenerate source sites are the origin and unit x/y points, so their plane
/// is exactly z=0. Easy fixtures are fixed formulas, not randomized distributions.
fn raw_orient3d_cases(workload: &Workload) -> Vec<RawOrient3Case> {
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let t = unit(i);
        let u = unit(i.wrapping_mul(13).wrapping_add(5));
        let v = unit(i.wrapping_mul(29).wrapping_add(11));
        let (a, b, c, d) = match workload {
            Workload::Easy => (
                [-0.4 + 0.2 * t, -0.7, -0.2 + 0.1 * u],
                [0.8, -0.25 + 0.2 * u, 0.1],
                [-0.2, 0.75, 0.25 + 0.1 * v],
                [-0.1 + 0.5 * v, -0.05 + 0.3 * t, 0.95],
            ),
            Workload::NearDegenerate => {
                let x = -0.8 + 1.6 * t;
                let y = -0.8 + 1.6 * u;
                let eps = alternating_eps(i, 1.0e-13);
                (
                    [0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [x, y, eps],
                )
            }
        };
        cases.push((a, b, c, d));
    }
    cases
}

/// Pair 512 converted query points with plane 0.8x-0.55y+z-0.05=0.
///
/// Near-degenerate z uses the corresponding binary64 solved height plus alternating
/// ±1e-13; coefficients and arithmetic are rounded before conversion. Recreates
/// the same coefficient values for each case, without asserting plane residuals.
fn explicit_plane_cases(
    workload: &Workload,
    real: fn(f64) -> hyperreal::Real,
) -> Vec<(Point3, Plane3)> {
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let t = unit(i);
        let u = unit(i.wrapping_mul(19).wrapping_add(7));
        let z = match workload {
            Workload::Easy => -0.8 + 1.6 * unit(i.wrapping_mul(31).wrapping_add(2)),
            Workload::NearDegenerate => {
                let on_plane = 0.05 - 0.8 * t + 0.55 * u;
                on_plane + alternating_eps(i, 1.0e-13)
            }
        };
        cases.push((
            point3(t, u, z, real),
            Plane3::new(point3(0.8, -0.55, 1.0, real), real(-0.05)),
        ));
    }
    cases
}

/// Height recipe for the fixed three-site plane.
enum PlaneQueries {
    /// Heights between 0.5 and 0.9.
    Easy,
    /// Historical 0.38t + 0.24u probe, unrelated to the plane normal.
    HeightProbe,
    /// Alternate ±1e-13 about the height solved from the decimal sites.
    NearCoplanar,
}

/// Build 512 queries. Before binary64 rounding the sites satisfy
/// 203z = 66x + 18y + 17.95. With the orient3 convention a positive
/// height perturbation puts the query below the oriented plane.
fn oriented_plane_cases(
    workload: &PlaneQueries,
    real: fn(f64) -> hyperreal::Real,
) -> Vec<Orient3Case> {
    let a = point3(-0.85, -0.7, -0.25, real);
    let b = point3(0.9, -0.35, 0.35, real);
    let c = point3(-0.35, 0.85, 0.05, real);
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let t = -0.9 + 1.8 * unit(i);
        let u = -0.9 + 1.8 * unit(i.wrapping_mul(23).wrapping_add(17));
        let point = match workload {
            PlaneQueries::Easy => point3(t, u, 0.5 + 0.4 * unit(i.wrapping_add(9)), real),
            PlaneQueries::HeightProbe => point3(
                t,
                u,
                0.38 * t + 0.24 * u + alternating_eps(i, 1.0e-13),
                real,
            ),
            PlaneQueries::NearCoplanar => point3(
                t,
                u,
                (66.0 * t + 18.0 * u + 17.95) / 203.0 + alternating_eps(i, 1.0e-13),
                real,
            ),
        };
        cases.push((a.clone(), b.clone(), c.clone(), point));
    }
    cases
}

/// Convert 512 raw circle-site/query quadruples coordinatewise through the callback.
fn incircle2d_cases(workload: &Workload, real: fn(f64) -> hyperreal::Real) -> Vec<Incircle2Case> {
    raw_incircle2d_cases(workload)
        .into_iter()
        .map(|(a, b, c, d)| {
            (
                point2(a[0], a[1], real),
                point2(b[0], b[1], real),
                point2(c[0], c[1], real),
                point2(d[0], d[1], real),
            )
        })
        .collect()
}

/// Build 512 binary64 circle queries around sites (0.82,0),(0,0.82),(-0.82,0).
///
/// Angles use TAU times unit values and ordinary sin/cos. Easy radial values range
/// from 0.35 toward 0.8; near-degenerate radii perturb 0.82 by ±1e-12. Rounded
/// trigonometry means the exact imported coordinates are not exact polar constructions.
fn raw_incircle2d_cases(workload: &Workload) -> Vec<RawIncircle2Case> {
    let a = [0.82, 0.0];
    let b = [0.0, 0.82];
    let c = [-0.82, 0.0];
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let theta = std::f64::consts::TAU * unit(i);
        let r = match workload {
            Workload::Easy => 0.35 + 0.45 * unit(i.wrapping_mul(11).wrapping_add(1)),
            Workload::NearDegenerate => 0.82 + alternating_eps(i, 1.0e-12),
        };
        let d = [r * theta.cos(), r * theta.sin()];
        cases.push((a, b, c, d));
    }
    cases
}

/// Convert 512 raw sphere-site/query quintuples coordinatewise through the callback.
fn insphere3d_cases(workload: &Workload, real: fn(f64) -> hyperreal::Real) -> Vec<Insphere3Case> {
    raw_insphere3d_cases(workload)
        .into_iter()
        .map(|(a, b, c, d, e)| {
            (
                point3(a[0], a[1], a[2], real),
                point3(b[0], b[1], b[2], real),
                point3(c[0], c[1], c[2], real),
                point3(d[0], d[1], d[2], real),
                point3(e[0], e[1], e[2], real),
            )
        })
        .collect()
}

/// Build 512 binary64 queries against four radius-0.82 axis sites.
///
/// Query z ranges from -0.6 toward 0.6. Easy horizontal radii range from 0.25 toward
/// 0.6; near-degenerate radii use sqrt(max(0,0.82²-z²))±1e-12. Ordinary sin/cos,
/// square root, and rounding precede exact import; no exact radial relation is asserted.
fn raw_insphere3d_cases(workload: &Workload) -> Vec<RawInsphere3Case> {
    let a = [0.82, 0.0, 0.0];
    let b = [-0.82, 0.0, 0.0];
    let c = [0.0, 0.82, 0.0];
    let d = [0.0, 0.0, 0.82];
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let theta = std::f64::consts::TAU * unit(i);
        let z = -0.6 + 1.2 * unit(i.wrapping_mul(37).wrapping_add(13));
        let r = match workload {
            Workload::Easy => 0.25 + 0.35 * unit(i.wrapping_mul(7).wrapping_add(1)),
            Workload::NearDegenerate => {
                (0.82_f64.powi(2) - z * z).max(0.0).sqrt() + alternating_eps(i, 1.0e-12)
            }
        };
        let e = [r * theta.cos(), r * theta.sin(), z];
        cases.push((a, b, c, d, e));
    }
    cases
}

/// Build 512 deterministic planar triples using modular integer numerators over seven.
///
/// Fractions may reduce; a shared authored denominator does not imply all reduced
/// scalar denominators or storage variants remain identical.
fn exact_rational_orient2d_cases() -> Vec<Orient2Case> {
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        cases.push((
            rational_point2(j - 40, 7, j % 17 - 8, 7),
            rational_point2(j % 31 + 2, 7, 19 - j % 23, 7),
            rational_point2(j % 13 - 6, 7, j % 29 - 14, 7),
        ));
    }
    cases
}

/// Build 512 spatial quadruples from signed modular numerators over nine.
///
/// Sites are generated independently by fixed modular recipes; degeneracy and sign
/// are not asserted, and rational reduction can remove common denominator factors.
fn exact_rational_orient3d_cases() -> Vec<Orient3Case> {
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        cases.push((
            rational_point3(j % 11 - 5, 9, j % 13 - 6, 9, j % 17 - 8, 9),
            rational_point3(j % 19 + 1, 9, j % 23 - 11, 9, 3 - j % 7, 9),
            rational_point3(j % 29 - 14, 9, j % 5 + 2, 9, j % 31 - 15, 9),
            rational_point3(j % 37 - 18, 9, j % 41 - 20, 9, j % 43 - 21, 9),
        ));
    }
    cases
}

/// Build 512 queries over eleven against the right triangle (0,0),(8/11,0),(0,8/11).
///
/// Positive query numerators cycle modulo 17 and 19; the set includes different
/// circle relations without storing independent expected results.
fn exact_rational_incircle2d_cases() -> Vec<Incircle2Case> {
    let a = rational_point2(0, 11, 0, 11);
    let b = rational_point2(8, 11, 0, 11);
    let c = rational_point2(0, 11, 8, 11);
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        cases.push((
            a.clone(),
            b.clone(),
            c.clone(),
            rational_point2(j % 17 + 1, 11, j % 19 + 1, 11),
        ));
    }
    cases
}

/// Build 512 queries over thirteen against the origin and three axis sites at 9/13.
///
/// Query numerators cycle modulo 17,19,23; fixed source clones retain shared scalars.
fn exact_rational_insphere3d_cases() -> Vec<Insphere3Case> {
    let a = rational_point3(0, 13, 0, 13, 0, 13);
    let b = rational_point3(9, 13, 0, 13, 0, 13);
    let c = rational_point3(0, 13, 9, 13, 0, 13);
    let d = rational_point3(0, 13, 0, 13, 9, 13);
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        cases.push((
            a.clone(),
            b.clone(),
            c.clone(),
            d.clone(),
            rational_point3(j % 17 + 1, 13, j % 19 + 1, 13, j % 23 + 1, 13),
        ));
    }
    cases
}

/// Build 512 unit-normal coordinate-plane triples meeting at modular fractions over seventeen.
///
/// Tuple order is x plane, y plane, z plane; offsets are the negated coordinates.
fn exact_rational_coordinate_plane_cases() -> Vec<(Plane3, Plane3, Plane3)> {
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        cases.push((
            coordinate_plane(0, rational_real(j % 31 - 15, 17)),
            coordinate_plane(1, rational_real(j % 37 - 18, 17)),
            coordinate_plane(2, rational_real(j % 41 - 20, 17)),
        ));
    }
    cases
}

/// Cycle 512 denominator-eleven segment pairs through six relation fixtures.
///
/// The cycle contains a planar transverse crossing, planar separation, a skew pair,
/// partial collinear overlap, a translated endpoint touch, and identical reversed
/// segments. The timing loop checks every certified relation in cycle order.
fn exact_rational_segment3_cases() -> Vec<Segment3Case> {
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        match i % 6 {
            0 => cases.push((
                rational_point3(0, 11, 0, 11, 0, 11),
                rational_point3(8, 11, 0, 11, 0, 11),
                rational_point3(4, 11, -2, 11, 0, 11),
                rational_point3(4, 11, 2, 11, 0, 11),
            )),
            1 => cases.push((
                rational_point3(0, 11, 0, 11, 0, 11),
                rational_point3(8, 11, 0, 11, 0, 11),
                rational_point3(9, 11, 1, 11, 0, 11),
                rational_point3(12, 11, 1, 11, 0, 11),
            )),
            2 => cases.push((
                rational_point3(0, 11, 0, 11, 0, 11),
                rational_point3(8, 11, 0, 11, 0, 11),
                rational_point3(4, 11, -2, 11, 1, 11),
                rational_point3(4, 11, 2, 11, 1, 11),
            )),
            3 => cases.push((
                rational_point3(0, 11, 0, 11, 0, 11),
                rational_point3(8, 11, 8, 11, 8, 11),
                rational_point3(4, 11, 4, 11, 4, 11),
                rational_point3(10, 11, 10, 11, 10, 11),
            )),
            4 => cases.push((
                rational_point3(j % 5, 11, 0, 11, 0, 11),
                rational_point3(j % 5 + 8, 11, 0, 11, 0, 11),
                rational_point3(j % 5 + 8, 11, 0, 11, 0, 11),
                rational_point3(j % 5 + 8, 11, 2, 11, 0, 11),
            )),
            _ => cases.push((
                rational_point3(1, 11, 1, 11, 1, 11),
                rational_point3(7, 11, 7, 11, 7, 11),
                rational_point3(7, 11, 7, 11, 7, 11),
                rational_point3(1, 11, 1, 11, 1, 11),
            )),
        }
    }
    cases
}

/// Integer checks for the denominator-eleven fixture, before timing.
/// In units of 1/11 the squared threshold is 25. Eliminate the line
/// parameter by completing the square, clamp it for segment distance,
/// and compare the plane residual and box coordinate gaps separately.
/// The fixture restricts j to 0..512, keeping all products within i64.
fn feature_orders(j: i64) -> [Ordering; 4] {
    let p = [j % 13 - 6, j % 17 - 8, j % 19 - 9];
    let a = [-4, j % 5 - 2, 0];
    let b = [8, j % 7 - 3, j % 3 + 1];
    let (mut length2, mut projection, mut a2, mut b2, mut box2) = (0, 0, 0, 0, 0);
    for k in 0..3 {
        let direction = b[k] - a[k];
        length2 += direction * direction;
        projection += (p[k] - a[k]) * direction;
        a2 += (p[k] - a[k]).pow(2);
        b2 += (p[k] - b[k]).pow(2);
        let nearest = p[k].clamp(a[k].min(b[k]), a[k].max(b[k]));
        box2 += (p[k] - nearest).pow(2);
    }
    let line = ((a2 - 25) * length2).cmp(&(projection * projection));
    let segment = if projection <= 0 {
        a2.cmp(&25)
    } else if projection >= length2 {
        b2.cmp(&25)
    } else {
        line
    };
    let residual = p[0] - 2 * p[1] + 3 * p[2] + 11 * (j % 23 - 11);
    [
        line,
        segment,
        residual.pow(2).cmp(&(25 * 14)),
        box2.cmp(&25),
    ]
}

/// Twice the squared distance in integer numerator units, for j in 0..512.
/// Collinear triangles span `[0, 80]` on x. Otherwise project onto the
/// nonnegative quadrant first. Beyond x+y=40 the closest point is
/// on the diagonal, clamped to one of its ends if |x−y| exceeds 40.
fn triangle_distance_twice(j: i64) -> i64 {
    let (x, y, z) = (j % 53 - 10, j % 47 - 10, j % 19 - 9);
    let planar = if j % 4 == 0 {
        2 * ((x - x.clamp(0, 80)).pow(2) + y * y)
    } else if x.max(0) + y.max(0) <= 40 {
        2 * (x.min(0).pow(2) + y.min(0).pow(2))
    } else if x - y >= 40 {
        2 * ((x - 40).pow(2) + y * y)
    } else if y - x >= 40 {
        2 * (x * x + (y - 40).pow(2))
    } else {
        (x + y - 40).pow(2)
    };
    planar + 2 * z * z
}

/// Build 512 (query,start,end,plane) tuples with denominator-eleven coordinates.
///
/// The endpoint pair is always distinct and also passed as AABB bounds by a consumer;
/// y components are not guaranteed ordered there. Plane normal is (1,-2,3)/11 with
/// varying rational offset. The caller computes expected orders separately
/// with [`feature_orders`] before timing.
fn exact_rational_point_feature_distance_cases() -> Vec<(Point3, Point3, Point3, Plane3)> {
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        let point = rational_point3(j % 13 - 6, 11, j % 17 - 8, 11, j % 19 - 9, 11);
        let a = rational_point3(-4, 11, j % 5 - 2, 11, 0, 11);
        let b = rational_point3(8, 11, j % 7 - 3, 11, j % 3 + 1, 11);
        let plane = Plane3::new(
            rational_point3(1, 11, -2, 11, 3, 11),
            rational_real(j % 23 - 11, 11),
        );
        cases.push((point, a, b, plane));
    }
    cases
}

/// Build 512 query/triangle tuples using one positive denominator.
///
/// Every fourth triangle is collinear with x numerators 0,40,80; others are right
/// triangles with axis legs 40. Queries include varying planar positions and z.
/// Panics for denominator zero; callers use eleven or one.
fn exact_rational_point_triangle_distance_cases(
    denominator: u64,
) -> Vec<(Point3, Point3, Point3, Point3)> {
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        let point = rational_point3(
            j % 53 - 10,
            denominator,
            j % 47 - 10,
            denominator,
            j % 19 - 9,
            denominator,
        );
        let a = rational_point3(0, denominator, 0, denominator, 0, denominator);
        let b = rational_point3(40, denominator, 0, denominator, 0, denominator);
        let c = if i % 4 == 0 {
            rational_point3(80, denominator, 0, denominator, 0, denominator)
        } else {
            rational_point3(0, denominator, 40, denominator, 0, denominator)
        };
        cases.push((point, a, b, c));
    }
    cases
}

/// Build 512 plane/min/max tuples with ordered cubes of side 4/11.
///
/// Plane normal is (1,-2,1)/11 and offsets vary; all bounds and coefficients are
/// exact fractions, without precomputed relation or validation expectations.
fn exact_rational_plane_aabb3_cases() -> Vec<(Plane3, Point3, Point3)> {
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        let plane = Plane3::new(
            rational_point3(1, 11, -2, 11, 1, 11),
            rational_real(j % 9 - 4, 11),
        );
        let min = rational_point3(j % 7 - 3, 11, j % 5 - 2, 11, j % 3 - 1, 11);
        let max = rational_point3(j % 7 + 1, 11, j % 5 + 2, 11, j % 3 + 3, 11);
        cases.push((plane, min, max));
    }
    cases
}

/// Expected contact for row i of [exact_rational_segment_triangle3_cases].
/// The crossing has nonnegative numerators x,y in units of 1/11. The
/// hypotenuse is x+y=40 and each ray follows the segment through z=0.
fn vertical_contact(
    i: usize,
) -> (
    hyperlimit::SegmentTriangleIntersection,
    hyperlimit::RayTriangleIntersection,
) {
    use hyperlimit::{RayTriangleIntersection as Ray, SegmentTriangleIntersection as Segment};
    let (x, y) = (i % 31, (7 * i) % 31);
    if x + y > 40 {
        (Segment::Disjoint, Ray::Disjoint)
    } else if x == 0 || y == 0 || x + y == 40 {
        (Segment::BoundaryTouch, Ray::BoundaryTouch)
    } else {
        (Segment::Proper, Ray::Proper)
    }
}

/// Build 512 vertical segments crossing z=0 near a fixed right triangle of leg 40/11.
///
/// Endpoints share x,y and use z=±5/11. Query numerators cycle modulo 31, so some
/// plane crossings lie outside the triangle; the name does not imply every segment hits.
fn exact_rational_segment_triangle3_cases() -> Vec<SegmentTriangle3Case> {
    let a = rational_point3(0, 11, 0, 11, 0, 11);
    let b = rational_point3(40, 11, 0, 11, 0, 11);
    let c = rational_point3(0, 11, 40, 11, 0, 11);
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        let x = j % 31;
        let y = (j * 7) % 31;
        cases.push((
            rational_point3(x, 11, y, 11, -5, 11),
            rational_point3(x, 11, y, 11, 5, 11),
            a.clone(),
            b.clone(),
            c.clone(),
        ));
    }
    cases
}

/// Build 512 horizontal segments across a radius-5/11 origin circle.
///
/// Returns center, squared radius 25/121, and endpoints at x=±10/11. Heights cycle
/// from -7/11 to 7/11, supplying crossing, tangent, and disjoint line/segment cases.
fn exact_rational_circle2_line_segment_cases() -> Vec<(Point2, hyperreal::Real, Point2, Point2)> {
    let center = rational_point2(0, 11, 0, 11);
    let radius_squared = rational_real(25, 121);
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        cases.push((
            center.clone(),
            radius_squared.clone(),
            rational_point2(-10, 11, j % 15 - 7, 11),
            rational_point2(10, 11, j % 15 - 7, 11),
        ));
    }
    cases
}

/// Return the counterclockwise square `[0,40/11]²` with no repeated closing vertex.
fn exact_rational_convex_polygon2() -> Vec<Point2> {
    vec![
        rational_point2(0, 11, 0, 11),
        rational_point2(40, 11, 0, 11),
        rational_point2(40, 11, 40, 11),
        rational_point2(0, 11, 40, 11),
    ]
}

/// Return six outward planes for the closed halfspace box `[0,40/11]^3`.
///
/// Normals have axis magnitude 1/11; upper-face offsets are -40/121, so bounds
/// are 40/11 rather than 40. Interior satisfies normal dot point + offset ≤ 0.
fn exact_rational_convex_box_planes3() -> Vec<Plane3> {
    vec![
        Plane3::new(rational_point3(-1, 11, 0, 11, 0, 11), rational_real(0, 11)),
        Plane3::new(
            rational_point3(1, 11, 0, 11, 0, 11),
            rational_real(-40, 121),
        ),
        Plane3::new(rational_point3(0, 11, -1, 11, 0, 11), rational_real(0, 11)),
        Plane3::new(
            rational_point3(0, 11, 1, 11, 0, 11),
            rational_real(-40, 121),
        ),
        Plane3::new(rational_point3(0, 11, 0, 11, -1, 11), rational_real(0, 11)),
        Plane3::new(
            rational_point3(0, 11, 0, 11, 1, 11),
            rational_real(-40, 121),
        ),
    ]
}

/// Return six outward unit-normal planes for `[2,5]×[3,6]×[1,4]`.
///
/// This feasible box excludes the origin and exercises non-origin witness searches.
fn exact_rational_shifted_box_planes3() -> Vec<Plane3> {
    vec![
        Plane3::new(rational_point3(-1, 1, 0, 1, 0, 1), rational_real(2, 1)),
        Plane3::new(rational_point3(1, 1, 0, 1, 0, 1), rational_real(-5, 1)),
        Plane3::new(rational_point3(0, 1, -1, 1, 0, 1), rational_real(3, 1)),
        Plane3::new(rational_point3(0, 1, 1, 1, 0, 1), rational_real(-6, 1)),
        Plane3::new(rational_point3(0, 1, 0, 1, -1, 1), rational_real(1, 1)),
        Plane3::new(rational_point3(0, 1, 0, 1, 1, 1), rational_real(-4, 1)),
    ]
}

/// Build 512 five-vertex 4D simplices over denominator seventeen.
///
/// The first four sites are the origin and three axis points at 9/17; the fifth
/// has positive fourth coordinate (9+j%3)/17, making each simplex nondegenerate.
fn exact_rational_orient_d_cases() -> Vec<Vec<Vec<hyperreal::Real>>> {
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        cases.push(vec![
            rational_point_d(&[0, 0, 0, 0], 17),
            rational_point_d(&[9, 0, 0, 0], 17),
            rational_point_d(&[0, 9, 0, 0], 17),
            rational_point_d(&[0, 0, 9, 0], 17),
            rational_point_d(&[j % 5, j % 7, j % 11, 9 + j % 3], 17),
        ]);
    }
    cases
}

/// Return the origin, four orthogonal pi/2 sign columns, and circumcenter (pi,0,0,0).
///
/// Each nonzero vertex has squared norm pi², and all five sites have distance pi
/// from the center. Dense sign columns exercise shared symbolic scale in 4D rather
/// than a rational fixture. The fixed 1/2 constructor unwrap has a nonzero denominator.
fn symbolic_orthogonal_simplex4() -> (Vec<Vec<hyperreal::Real>>, Vec<hyperreal::Real>) {
    let half = hyperreal::Real::from(hyperreal::Rational::fraction(1, 2).unwrap());
    let half_pi = half * hyperreal::Real::pi();
    let signs = [
        [1_i32, 1, 1, 1],
        [1_i32, -1, 1, -1],
        [1_i32, 1, -1, -1],
        [1_i32, -1, -1, 1],
    ];
    let mut simplex = vec![vec![hyperreal::Real::zero(); 4]];
    simplex.extend(signs.map(|column| {
        column
            .map(|sign| if sign > 0 { half_pi.clone() } else { -&half_pi })
            .into_iter()
            .collect()
    }));
    let center = vec![
        hyperreal::Real::pi(),
        hyperreal::Real::zero(),
        hyperreal::Real::zero(),
        hyperreal::Real::zero(),
    ];
    (simplex, center)
}

/// Build 512 4D sphere queries over nineteen against the origin and four axis sites at 8/19.
///
/// In numerator units the center is (4,4,4,4) and squared radius is 64.
/// Positive orientation in 4D gives a positive interior sign.
fn exact_rational_insphere_d_cases() -> Vec<(Vec<Vec<hyperreal::Real>>, Vec<hyperreal::Real>, Sign)>
{
    let simplex = vec![
        rational_point_d(&[0, 0, 0, 0], 19),
        rational_point_d(&[8, 0, 0, 0], 19),
        rational_point_d(&[0, 8, 0, 0], 19),
        rational_point_d(&[0, 0, 8, 0], 19),
        rational_point_d(&[0, 0, 0, 8], 19),
    ];
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        let query = [j % 13 + 1, j % 17 + 1, j % 19 + 1, j % 23 + 1];
        let distance = query.iter().map(|x| (x - 4).pow(2)).sum::<i64>();
        let expected = match distance.cmp(&64) {
            std::cmp::Ordering::Less => Sign::Positive,
            std::cmp::Ordering::Equal => Sign::Zero,
            std::cmp::Ordering::Greater => Sign::Negative,
        };
        cases.push((simplex.clone(), rational_point_d(&query, 19), expected));
    }
    cases
}

/// Build exact near-collinear triples with signed displacement 1/1,000,003² from y=x.
///
/// Fixes endpoints (-1,-1),(1,1); query x is t/D and y is (tD±1)/D². Current
/// 512-case bounds keep integer products in range and ensure nonzero displacement.
fn large_rational_near_degenerate_orient2d_cases() -> Vec<Orient2Case> {
    let den = 1_000_003_u64;
    let den_sq = den * den;
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let x_num = i as i64 % 1_003 - 501;
        let y_num = x_num * den as i64 + signed_jitter(i as i64);
        cases.push((
            rational_point2(-1, 1, -1, 1),
            rational_point2(1, 1, 1, 1),
            rational_point2(x_num, den, y_num, den_sq),
        ));
    }
    cases
}

/// For D=1,000,003 and t=i%1003-501, perturb the positive unit-circle ordinate
/// (D²-t²)/(D²+t²) by ±1/((D²+t²)D). Use x=2tD/(D²+t²) near the circle,
/// or retain the original wide x=2t. The latter starts at -1002.
/// The current 512 cases fit in i64. Larger numerators can panic on conversion.
fn large_rational_incircle2d_cases(near: bool) -> Vec<Incircle2Case> {
    let den = 1_000_003_u64;
    let a = rational_point2(1, 1, 0, 1);
    let b = rational_point2(0, 1, 1, 1);
    let c = rational_point2(-1, 1, 0, 1);
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let t_num = i as i64 % 1_003 - 501;
        let circle_den = den * den + (t_num * t_num) as u64;
        let x_num = 2 * t_num * den as i64;
        let y_num = den as i128 * den as i128 - t_num as i128 * t_num as i128;
        let y_den = circle_den * den;
        let y_final_num = y_num * den as i128 + signed_jitter(i as i64) as i128;
        cases.push((
            a.clone(),
            b.clone(),
            c.clone(),
            Point2::new(
                rational_real(x_num, if near { circle_den } else { den }),
                rational_real(
                    y_final_num
                        .try_into()
                        .expect("benchmark numerator fits in i64"),
                    y_den,
                ),
            ),
        ));
    }
    cases
}

/// Build 512 denominator-seven circle cases with nonzero numerators throughout.
///
/// Fixed sites are (1,1),(4,1),(1,4) over seven; queries cycle through the nine
/// pairs with numerator coordinates 2..=4, retaining denominator seven after reduction.
fn shared_scale_incircle2d_cases() -> Vec<Incircle2Case> {
    let a = rational_point2(1, 7, 1, 7);
    let b = rational_point2(4, 7, 1, 7);
    let c = rational_point2(1, 7, 4, 7);
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        cases.push((
            a.clone(),
            b.clone(),
            c.clone(),
            rational_point2(j % 3 + 2, 7, (j / 3) % 3 + 2, 7),
        ));
    }
    cases
}

/// Build 512 denominator-seven sphere cases with nonzero coordinates.
///
/// Fixed sites start at (1,1,1)/7 with three axis displacements 3/7. Queries repeat
/// 27 triples with numerator coordinates 2..=4, preserving reduced denominators.
fn shared_scale_insphere3d_cases() -> Vec<Insphere3Case> {
    let a = rational_point3(1, 7, 1, 7, 1, 7);
    let b = rational_point3(4, 7, 1, 7, 1, 7);
    let c = rational_point3(1, 7, 4, 7, 1, 7);
    let d = rational_point3(1, 7, 1, 7, 4, 7);
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        cases.push((
            a.clone(),
            b.clone(),
            c.clone(),
            d.clone(),
            rational_point3(j % 3 + 2, 7, (j / 3) % 3 + 2, 7, (j / 9) % 3 + 2, 7),
        ));
    }
    cases
}

/// Apply scale 5/3 and translation (-17/11,23/13) to all rational orientation triples.
///
/// Transforms are evaluated exactly before timing; this positive similarity preserves orientation.
fn transformed_orient2d_cases() -> Vec<Orient2Case> {
    let mut cases = Vec::with_capacity(BATCH);
    let scale = rational_real(5, 3);
    let tx = rational_real(-17, 11);
    let ty = rational_real(23, 13);
    for (a, b, c) in exact_rational_orient2d_cases() {
        cases.push((
            transform_point2(&a, &scale, &tx, &ty),
            transform_point2(&b, &scale, &tx, &ty),
            transform_point2(&c, &scale, &tx, &ty),
        ));
    }
    cases
}

/// Build 512 transformed line queries using scale 7/4 and translation (31/17,-29/19).
///
/// Base endpoints lie on y=x; queries differ from that line by alternating ±1/23
/// in y before the common transform. Clones share the transformed fixed endpoints.
fn transformed_line_cases() -> Vec<Orient2Case> {
    let base_a = rational_point2(-1, 5, -1, 5);
    let base_b = rational_point2(7, 5, 7, 5);
    let scale = rational_real(7, 4);
    let tx = rational_real(31, 17);
    let ty = rational_real(-29, 19);
    let a = transform_point2(&base_a, &scale, &tx, &ty);
    let b = transform_point2(&base_b, &scale, &tx, &ty);
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        let point = rational_point2(j % 23 - 11, 23, j % 23 - 11 + signed_jitter(j), 23);
        cases.push((
            a.clone(),
            b.clone(),
            transform_point2(&point, &scale, &tx, &ty),
        ));
    }
    cases
}

/// Apply positive scale 9/5 and translation (-41/29,37/31) to all rational circle cases.
///
/// Transforms sites and queries together exactly, retaining their circle relations.
fn transformed_incircle2d_cases() -> Vec<Incircle2Case> {
    let scale = rational_real(9, 5);
    let tx = rational_real(-41, 29);
    let ty = rational_real(37, 31);
    let mut cases = Vec::with_capacity(BATCH);
    for (a, b, c, d) in exact_rational_incircle2d_cases() {
        cases.push((
            transform_point2(&a, &scale, &tx, &ty),
            transform_point2(&b, &scale, &tx, &ty),
            transform_point2(&c, &scale, &tx, &ty),
            transform_point2(&d, &scale, &tx, &ty),
        ));
    }
    cases
}

/// Build 512 queries against a transformed coordinate plane with positive scale 11/7.
///
/// Translation is (-13/17,19/23,-29/31); pre-transform query z alternates ±1/37.
/// Both source sites and queries receive the same exact similarity before timing.
fn transformed_oriented_plane_cases() -> Vec<Orient3Case> {
    let scale = rational_real(11, 7);
    let tx = rational_real(-13, 17);
    let ty = rational_real(19, 23);
    let tz = rational_real(-29, 31);
    let a = transform_point3(&rational_point3(0, 1, 0, 1, 0, 1), &scale, &tx, &ty, &tz);
    let b = transform_point3(&rational_point3(1, 1, 0, 1, 0, 1), &scale, &tx, &ty, &tz);
    let c = transform_point3(&rational_point3(0, 1, 1, 1, 0, 1), &scale, &tx, &ty, &tz);
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let j = i as i64;
        let point = rational_point3(j % 17 - 8, 17, (j / 17) % 19 - 9, 19, signed_jitter(j), 37);
        cases.push((
            a.clone(),
            b.clone(),
            c.clone(),
            transform_point3(&point, &scale, &tx, &ty, &tz),
        ));
    }
    cases
}

/// Return scale times point plus the supplied planar translation using exact scalar arithmetic.
///
/// Accepts zero/negative scale too; callers use positive rationals. Zero collapses
/// points and negative scale is not rejected. No approximate coordinate conversion occurs.
fn transform_point2(
    point: &Point2,
    scale: &hyperreal::Real,
    tx: &hyperreal::Real,
    ty: &hyperreal::Real,
) -> Point2 {
    let scaled_x = &point.x * scale;
    let scaled_y = &point.y * scale;
    Point2::new(&scaled_x + tx, &scaled_y + ty)
}

/// Return scale times point plus the supplied spatial translation exactly.
///
/// No nonzero/positive-scale check occurs. Callers use positive rationals; other
/// scales can collapse geometry or reverse spatial orientation.
fn transform_point3(
    point: &Point3,
    scale: &hyperreal::Real,
    tx: &hyperreal::Real,
    ty: &hyperreal::Real,
    tz: &hyperreal::Real,
) -> Point3 {
    let scaled_x = &point.x * scale;
    let scaled_y = &point.y * scale;
    let scaled_z = &point.z * scale;
    Point3::new(&scaled_x + tx, &scaled_y + ty, &scaled_z + tz)
}

/// Return +1 for even signed indices and -1 for odd ones, including negative indices.
fn signed_jitter(index: i64) -> i64 {
    if index % 2 == 0 { 1 } else { -1 }
}

/// Apply the conversion callback to x and y, preserving callback order and failure behavior.
fn point2(x: f64, y: f64, real: fn(f64) -> hyperreal::Real) -> Point2 {
    Point2::new(real(x), real(y))
}

/// Apply the conversion callback in x,y,z order to construct a spatial point.
fn point3(x: f64, y: f64, z: f64, real: fn(f64) -> hyperreal::Real) -> Point3 {
    Point3::new(real(x), real(y), real(z))
}

/// Copy two binary64 components into robust's planar coordinate record without arithmetic.
#[inline]
fn coord2(point: [f64; 2]) -> Coord<f64> {
    Coord {
        x: point[0],
        y: point[1],
    }
}

/// Construct APFP's planar binary64 coordinate from the two supplied components.
#[inline]
fn apfp_coord2(point: [f64; 2]) -> apfp::geometry::f64::Coord {
    apfp::geometry::f64::Coord::new(point[0], point[1])
}

/// Copy three binary64 components into robust's spatial coordinate record without arithmetic.
#[inline]
fn coord3(point: [f64; 3]) -> Coord3D<f64> {
    Coord3D {
        x: point[0],
        y: point[1],
        z: point[2],
    }
}

/// Import the exact value of a finite binary64 number, panicking for nonfinite input.
///
/// A decimal-looking f64 such as 0.1 represents its binary value, not the exact ratio 1/10.
fn hyperreal_real(value: f64) -> hyperreal::Real {
    hyperreal::Real::try_from(value).expect("finite benchmark real")
}

/// Build two exact rational coordinates; panics if either supplied denominator is zero.
fn rational_point2(x_num: i64, x_den: u64, y_num: i64, y_den: u64) -> Point2 {
    Point2::new(rational_real(x_num, x_den), rational_real(y_num, y_den))
}

/// Build three exact rational coordinates; panics if any supplied denominator is zero.
fn rational_point3(
    x_num: i64,
    x_den: u64,
    y_num: i64,
    y_den: u64,
    z_num: i64,
    z_den: u64,
) -> Point3 {
    Point3::new(
        rational_real(x_num, x_den),
        rational_real(y_num, y_den),
        rational_real(z_num, z_den),
    )
}

/// Map numerators to exact coordinates over one denominator, preserving slice order.
///
/// Panics on a zero denominator when the slice is nonempty; an empty slice returns
/// empty without constructing or validating a fraction.
fn rational_point_d(numerators: &[i64], denominator: u64) -> Vec<hyperreal::Real> {
    numerators
        .iter()
        .map(|&numerator| rational_real(numerator, denominator))
        .collect()
}

/// Construct the exact numerator/denominator scalar, panicking on a zero denominator.
fn rational_real(numerator: i64, denominator: u64) -> hyperreal::Real {
    hyperreal::Real::new(hyperreal::Rational::fraction(numerator, denominator).unwrap())
}

/// Return the unit-normal plane x_axis=coordinate with offset minus coordinate.
///
/// Panics for axes outside 0..=2; fixtures use fixed valid axes.
fn coordinate_plane(axis: usize, coordinate: hyperreal::Real) -> Plane3 {
    let normal = match axis {
        0 => Point3::new(1.into(), 0.into(), 0.into()),
        1 => Point3::new(0.into(), 1.into(), 0.into()),
        2 => Point3::new(0.into(), 0.into(), 1.into()),
        _ => unreachable!("benchmark helper only builds 3D coordinate planes"),
    };
    Plane3::new(normal, -coordinate)
}

/// Build 512 alternating-sign rational centers and positive radii with intervals excluding zero.
///
/// Center magnitudes are 3..=19 over seven, radii 1..=5 over fourteen. Thus every
/// interval has its center's sign, which the timed loop checks.
fn certified_ball_cases() -> Vec<(hyperreal::Real, hyperreal::Real)> {
    let mut cases = Vec::with_capacity(BATCH);
    for i in 0..BATCH {
        let magnitude = (i % 17 + 3) as i64;
        let radius = (i % 5 + 1) as i64;
        let sign = if i.is_multiple_of(2) { 1 } else { -1 };
        cases.push((
            rational_real(sign * magnitude, 7),
            rational_real(radius, 14),
        ));
    }
    cases
}

/// Map an index deterministically to a binary64 dyadic in [0,1) by a wrapping u64 step.
///
/// Uses the high 53 bits after multiplying by a fixed odd constant and adding one.
/// This is a stateless fixture mixer, not an independent random sample generator;
/// indices wider than u64 would be truncated by the cast.
fn unit(index: usize) -> f64 {
    let mut x = index as u64;
    x = x.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
    ((x >> 11) as f64) * (1.0 / ((1_u64 << 53) as f64))
}

/// Return magnitude on even indices and its negation on odd indices, without finite/sign validation.
fn alternating_eps(index: usize, magnitude: f64) -> f64 {
    if index.is_multiple_of(2) {
        magnitude
    } else {
        -magnitude
    }
}

/// Accumulate certified sign decisions. Reject unresolved and approximate outcomes.
fn sign_score(outcome: PredicateOutcome<Sign>) -> i64 {
    match receipt::certified(outcome) {
        Sign::Negative => -1,
        Sign::Zero => 0,
        Sign::Positive => 1,
    }
}

/// Score each finite determinant as -1, 0 or 1, treating both signed zeros alike.
/// Panic on a nonfinite reference so the row cannot report a completed sample.
#[inline]
fn determinant_score(determinant: f64) -> i64 {
    let determinant =
        reference::finite_reference(determinant).expect("invalid benchmark reference");
    if determinant > 0.0 {
        1
    } else if determinant < 0.0 {
        -1
    } else {
        0
    }
}

/// Map APFP Clockwise/CoLinear/CounterClockwise to -1/0/1 for score accumulation.
#[inline]
fn apfp_orientation_score(orientation: apfp::geometry::Orientation) -> i64 {
    match orientation {
        apfp::geometry::Orientation::Clockwise => -1,
        apfp::geometry::Orientation::CoLinear => 0,
        apfp::geometry::Orientation::CounterClockwise => 1,
    }
}

/// Map a scalar Negative/Zero/Positive sign to -1/0/1 without retaining proof provenance.
#[inline]
fn real_sign_score(sign: hyperreal::RealSign) -> i64 {
    match sign {
        hyperreal::RealSign::Negative => -1,
        hyperreal::RealSign::Zero => 0,
        hyperreal::RealSign::Positive => 1,
    }
}

/// Accumulate certified line decisions. Reject unresolved and approximate outcomes.
fn line_score(outcome: PredicateOutcome<LineSide>) -> i64 {
    match receipt::certified(outcome) {
        LineSide::Right => -1,
        LineSide::On => 0,
        LineSide::Left => 1,
    }
}

/// Accumulate certified plane decisions. Reject unresolved and approximate outcomes.
fn plane_score(outcome: PredicateOutcome<PlaneSide>) -> i64 {
    match receipt::certified(outcome) {
        PlaneSide::Below => -1,
        PlaneSide::On => 0,
        PlaneSide::Above => 1,
    }
}

/// Fail the rational workload on an unresolved, qualified or incorrect
/// comparison. Accumulate the certified ordering as −1, 0 or 1.
fn checked_ordering(outcome: PredicateOutcome<Ordering>, expected: Ordering) -> i64 {
    let order = receipt::certified(outcome);
    assert_eq!(order, expected);
    order as i64
}

/// Run Criterion normally or register all groups for dispatch-only sampling.
///
/// Either exact trace flag enables tracing and installs a never-matching benchmark
/// filter without parsing other Criterion CLI settings. Fixture construction and
/// registration still run and enabled trace callbacks execute. The explicit
/// flags work without `--bench`. An exact `--test`, `--list`, `--help` or
/// the presence of `HYPERLIMIT_SKIP_BENCHMARK_REPORTS` suppresses writing.
/// Otherwise a missing trace feature, empty sample or write failure exits
/// unsuccessfully without replacing an existing snapshot.
///
/// Normal mode configures Criterion from argv, registers groups, prints its final
/// summary, and optionally rewrites benchmarks.md from stored results. Timing report errors
/// are logged, not returned as a failure status. Setup or expectation panics propagate;
/// no whole-run resource limit or result validation is added.
fn main() -> std::io::Result<()> {
    let trace_only = std::env::args_os()
        .skip(1)
        .any(|arg| arg == "--write-dispatch-trace-md" || arg == "--dispatch-trace-only");
    if trace_only {
        begin_dispatch_trace_run();
    }

    let mut criterion = if trace_only {
        Criterion::default().with_filter("$^")
    } else {
        Criterion::default().configure_from_args()
    };
    bench_predicates(&mut criterion);
    if trace_only {
        if std::env::var_os("HYPERLIMIT_SKIP_BENCHMARK_REPORTS").is_none()
            && !std::env::args_os()
                .skip(1)
                .any(|arg| arg == "--test" || arg == "--list" || arg == "--help")
        {
            write_dispatch_trace_report(std::path::Path::new("dispatch_trace.md"))?;
        }
    } else {
        criterion.final_summary();

        benchmark_report::finish_benchmark_report();
    }
    Ok(())
}
