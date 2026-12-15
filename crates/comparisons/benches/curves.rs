//! Criterion probes for planar segments and supporting circles. The native
//! metric can merge contacts that the Rust topology distinguishes.

use criterion::Criterion;
use exactcore_hyper_comparison::{
    circle2_distance, circle2_relation, line2_intersection, line2_relation, point2_distance,
    segment2_relation,
};
use hypercurve::{CircularArc2, LineSeg2, Point2, Real, Segment2};

/// Shared timing and retained-fixture setup.
mod support;
use support::pair;

/// Implementation suffix used by Criterion and both analysis tiers.
const HYPER_LABEL: &str = "hypercurve";

/// Lift a fixed integer coordinate exactly.
fn r(value: i64) -> Real {
    value.into()
}

/// Build an exact point for the retained geometry or a timed query.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Build a counterclockwise radius-five semicircle centered on the x axis.
/// Both endpoints fit the small integer fixtures. Invalid geometry panics.
fn arc(center_x: i64) -> CircularArc2 {
    CircularArc2::try_from_center(
        p(center_x + 5, 0),
        p(center_x - 5, 0),
        p(center_x, 0),
        false,
    )
    .unwrap()
}

/// Measure segment length, side, incidence, intersections and circle relations.
/// The topology and witness cases both construct a Rust intersection. Generic
/// dispatch also clones the input segments inside each timed call.
fn curve_benchmarks(criterion: &mut Criterion) {
    let first = LineSeg2::try_new(p(0, 0), p(13, 2)).unwrap();
    let second = LineSeg2::try_new(p(3, 17), p(19, -7)).unwrap();
    let query = p(4, 4);
    let coordinates = [0, 0, 13, 2, 3, 17, 19, -7];

    pair(
        criterion,
        "curve.line_length",
        || point2_distance([0, 0, 13, 2]),
        || first.length_squared().sqrt().unwrap(),
    );
    pair(
        criterion,
        "curve.line_side",
        || line2_relation(0, &[0, 0, 13, 2, 4, 4, 0, 0]),
        || {
            first
                .classify_point(&query)
                .expect("fixed curve fixture must certify")
        },
    );
    pair(
        criterion,
        "curve.line_contains_point",
        || segment2_relation(0, &[0, 0, 13, 2, 4, 4, 0, 0]),
        || {
            first
                .contains_point(&query)
                .expect("fixed curve fixture must certify")
        },
    );
    pair(
        criterion,
        "curve.line_intersection_topology",
        || segment2_relation(1, &coordinates),
        || {
            first
                .intersect_line(&second)
                .expect("fixed curve fixture must certify")
        },
    );
    pair(
        criterion,
        "curve.line_intersection_witness",
        || line2_intersection(coordinates),
        || {
            first
                .intersect_line(&second)
                .expect("fixed curve fixture must certify")
        },
    );
    pair(
        criterion,
        "curve.segment_dispatch",
        || segment2_relation(1, &coordinates),
        || {
            Segment2::Line(first.clone())
                .intersect_segment(&Segment2::Line(second.clone()))
                .expect("fixed curve fixture must certify")
        },
    );

    let first_circle = arc(0);
    let second_circle = arc(12);
    let line = LineSeg2::try_new(p(-10, 7), p(10, 7)).unwrap();
    pair(
        criterion,
        "curve.supporting_line_circle",
        || circle2_relation(0, 5, [0, 0, -10, 7, 10, 7]),
        || {
            line.supporting_line_circle_relation(&first_circle)
                .expect("fixed curve fixture must certify")
        },
    );
    pair(
        criterion,
        "curve.circle_point_distance",
        || circle2_distance(0, 5, 0, [0, 0, 13, 7]),
        || {
            p(13, 7)
                .distance_squared(first_circle.center())
                .sqrt()
                .unwrap()
                - r(5)
        },
    );
    pair(
        criterion,
        "curve.circle_circle_relation",
        || circle2_distance(1, 5, 5, [0, 0, 12, 0]),
        || {
            first_circle
                .circle_relation(&second_circle)
                .expect("fixed curve fixture must certify")
        },
    );
}

/// Configure Criterion from the command line and register the curve fixtures.
pub fn benches() {
    let mut criterion: Criterion<_> = Criterion::default().configure_from_args();
    curve_benchmarks(&mut criterion);
}

/// Execute this target and emit Criterion's final summary with the same CLI options.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
