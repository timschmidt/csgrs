//! Criterion probes for planar segments and supporting circles. The native
//! metric can merge contacts that the Rust topology distinguishes.

use criterion::Criterion;
use exactcore_hyper_comparison::lines::{
    Line2IntersectionProjection, line2_intersection_projection, line2_orientation,
    segment2_contains, segment2_reported_dimension,
};
use exactcore_hyper_comparison::metrics::{
    circle2_point_excess_projection, disk2_gap_projection, disk2_line_gap_sign,
    point2_distance_projection,
};
use exactcore_hyper_comparison::planar_benchmark;

/// Shared timing and retained-fixture setup.
mod support;
use exactcore_hyper_comparison::curve_benchmark;
use support::{checked, pair};

/// Implementation suffix used by Criterion and both analysis tiers.
const HYPER_LABEL: &str = "hypercurve";

/// Both direct intersection runs require the same endpoint and parameters.
/// One native run tests dimension, the other constructs the support intersection.
fn curve_benchmarks(criterion: &mut Criterion) {
    let coordinates = [0, 0, 13, 2, 3, 17, 19, -7];
    pair(
        criterion,
        "curve.line_length.checked",
        planar_benchmark::projected_metric(
            || point2_distance_projection([0, 0, 13, 2]).unwrap(),
            173_f64.sqrt(),
        ),
        curve_benchmark::line_length(),
    );
    pair(
        criterion,
        "curve.line_side.checked",
        checked(|| line2_orientation([0, 0, 13, 2, 4, 4]).unwrap(), -1),
        curve_benchmark::line_side(),
    );
    pair(
        criterion,
        "curve.line_contains_point.checked",
        checked(|| segment2_contains([0, 0, 13, 2, 4, 4]).unwrap(), false),
        curve_benchmark::line_contains_point(),
    );
    pair(
        criterion,
        "curve.line_intersection_topology.checked",
        checked(|| segment2_reported_dimension(coordinates).unwrap(), 0),
        curve_benchmark::intersection(),
    );
    pair(
        criterion,
        "curve.line_intersection_witness.checked",
        checked(
            || line2_intersection_projection(coordinates).unwrap(),
            Line2IntersectionProjection::Point([13.0, 2.0]),
        ),
        curve_benchmark::intersection(),
    );
    pair(
        criterion,
        "curve.segment_dispatch.checked",
        checked(|| segment2_reported_dimension(coordinates).unwrap(), 0),
        curve_benchmark::segment_dispatch(),
    );
    pair(
        criterion,
        "curve.supporting_line_circle.checked",
        checked(|| disk2_line_gap_sign(5, [0, 0, -10, 7, 10, 7]).unwrap(), 1),
        curve_benchmark::supporting_line_circle(),
    );
    pair(
        criterion,
        "curve.circle_point_distance.checked",
        planar_benchmark::projected_metric(
            || circle2_point_excess_projection(5, [0, 0, 13, 7]).unwrap(),
            218_f64.sqrt() - 5.0,
        ),
        curve_benchmark::circle_point_distance(),
    );
    pair(
        criterion,
        "curve.circle_circle_relation.checked",
        checked(|| disk2_gap_projection(5, 5, [0, 0, 12, 0]).unwrap(), 2.0),
        curve_benchmark::circle_circle_relation(),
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
