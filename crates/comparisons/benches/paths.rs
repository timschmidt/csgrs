//! Criterion comparisons for directed path segments and full circles.
//! The native distance probes supply coarser outputs than boundary intersections.

use criterion::Criterion;
use exactcore_hyper_comparison::{
    between2, circle2_distance, circle2_relation, line2_relation, point2_distance,
    segment2_relation,
};
use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{ArcDirection, ExplicitCircularArc, LinePathSegment};
use hyperreal::Real;

/// Permit terminal approximation for path construction and classification.
const POLICY: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

/// Shared timing and retained-fixture setup.
mod support;
use support::pair;

/// Implementation suffix used by Criterion and both analysis tiers.
const HYPER_LABEL: &str = "hyperpath";

/// Lift a fixed integer coordinate exactly.
fn r(value: i64) -> Real {
    value.into()
}

/// Build an exact point for the retained geometry or a timed query.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Construct a directed nondegenerate segment and panic on invalid fixture data.
fn line(x0: i64, y0: i64, x1: i64, y1: i64) -> LinePathSegment {
    LinePathSegment::new(p(x0, y0), p(x1, y1), POLICY).unwrap()
}

/// Use equal east endpoints for a full counterclockwise turn around an x-axis
/// center. The fixed radius is positive and the endpoint sum fits in i64.
fn circle(center_x: i64, radius: i64) -> ExplicitCircularArc {
    ExplicitCircularArc::new(
        p(center_x, 0),
        r(radius),
        p(center_x + radius, 0),
        p(center_x + radius, 0),
        ArcDirection::Ccw,
        POLICY,
    )
    .unwrap()
}

/// Measure length, axis classification, reversal, point order and circle queries.
/// The Rust axis and circle-pair closures include construction of one operand.
/// The native order probe asks whether the nearer site is strictly between
/// the origin and the farther site on this horizontal segment.
fn path_benchmarks(criterion: &mut Criterion) {
    let segment = line(-2, 3, 6, -3);
    pair(
        criterion,
        "path.line_length",
        || point2_distance([-2, 3, 6, -3]),
        || segment.euclidean_length().unwrap(),
    );
    pair(
        criterion,
        "path.line_axis_classification",
        || line2_relation(6, &[0, 4, 12, 4, 0, 0, 0, 0]),
        || line(0, 4, 12, 4).axis_length(POLICY),
    );
    let same = line(6, -3, -2, 3);
    pair(
        criterion,
        "path.line_endpoint_equality",
        || segment2_relation(2, &[-2, 3, 6, -3, 6, -3, -2, 3]),
        || segment.exact_endpoint_equal(&same, POLICY),
    );
    let ordered = line(0, 0, 10, 0);
    pair(
        criterion,
        "path.line_parameter_order",
        || between2([0, 0, 2, 0, 8, 0]),
        || ordered.compare_points_along(&p(2, 0), &p(8, 0), POLICY),
    );

    let base = circle(0, 5);
    pair(
        criterion,
        "path.circle_point_membership",
        || circle2_distance(0, 5, 0, [0, 0, 3, 4]),
        || base.classify_point(&p(3, 4), POLICY),
    );
    let crossing = line(-10, 0, 10, 0);
    pair(
        criterion,
        "path.circle_segment_intersection",
        || circle2_relation(1, 5, [0, 0, -10, 0, 10, 0]),
        || base.intersect_segment(&crossing, POLICY),
    );
    pair(
        criterion,
        "path.circle_circle_relation",
        || circle2_distance(1, 5, 5, [0, 0, 12, 0]),
        || base.classify_circle_relation(&circle(12, 5), POLICY),
    );
}

/// Configure Criterion from the command line and register the path fixtures.
pub fn benches() {
    let mut criterion: Criterion<_> = Criterion::default().configure_from_args();
    path_benchmarks(&mut criterion);
}

/// Execute this target and emit Criterion's final summary with the same CLI options.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
