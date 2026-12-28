//! Criterion comparisons for directed path segments and full circles.
//! The native distance probes supply coarser outputs than boundary intersections.

use criterion::Criterion;
use exactcore_hyper_comparison::lines::{between2, line2_horizontal, segment2_coincident};
use exactcore_hyper_comparison::{circle2_distance, circle2_relation, point2_distance};
use hyperlimit::PredicatePolicy;

/// Permit terminal approximation for path construction and classification.
const POLICY: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

/// Shared timing and retained-fixture setup.
mod support;
use exactcore_hyper_comparison::path_benchmark;
use support::{checked, pair};

/// Implementation suffix used by Criterion and both analysis tiers.
const HYPER_LABEL: &str = "hyperpath";

/// Check each side against its own contract. Strict betweenness suffices for
/// the ordered horizontal sites. Disk penetration alone cannot count crossings.
fn path_benchmarks(criterion: &mut Criterion) {
    pair(
        criterion,
        "path.line_length.checked",
        checked(|| point2_distance([-2, 3, 6, -3]), 10.0),
        path_benchmark::line_length(POLICY),
    );
    pair(
        criterion,
        "path.line_axis_classification.checked",
        checked(|| line2_horizontal([0, 4, 12, 4]).unwrap(), true),
        path_benchmark::line_axis_classification(POLICY),
    );
    pair(
        criterion,
        "path.line_endpoint_equality.checked",
        checked(
            || segment2_coincident([-2, 3, 6, -3, 6, -3, -2, 3]).unwrap(),
            true,
        ),
        path_benchmark::line_endpoint_equality(POLICY),
    );
    pair(
        criterion,
        "path.line_parameter_order.checked",
        checked(|| between2([0, 0, 2, 0, 8, 0]).unwrap(), true),
        path_benchmark::line_parameter_order(POLICY),
    );
    pair(
        criterion,
        "path.circle_point_membership.checked",
        checked(|| circle2_distance(0, 5, 0, [0, 0, 3, 4]), 0.0),
        path_benchmark::circle_point_membership(POLICY),
    );
    pair(
        criterion,
        "path.circle_segment_intersection.checked",
        checked(|| circle2_relation(1, 5, [0, 0, -10, 0, 10, 0]), -1),
        path_benchmark::circle_segment_intersection(POLICY),
    );
    pair(
        criterion,
        "path.circle_circle_relation.checked",
        checked(|| circle2_distance(1, 5, 5, [0, 0, 12, 0]), 2.0),
        path_benchmark::circle_circle_relation(POLICY),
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
