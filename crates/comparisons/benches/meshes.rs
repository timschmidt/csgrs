//! Criterion probes for plane classification and convex triangles. Inputs
//! are exact integers. Each Rust call requires certified completion.

use criterion::Criterion;
use exactcore_hyper_comparison::{spatial, triangles};
use hypermesh::{MeshContext, PredicatePolicy};

/// Permit the −512 terminal during construction and subsequent mesh operations.
const CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::APPROXIMATE_512);

/// Shared timing and retained-fixture setup.
mod support;
use exactcore_hyper_comparison::mesh_benchmark;
use support::{checked, pair};

/// Implementation suffix used by Criterion and both analysis tiers.
const HYPER_LABEL: &str = "hypermesh";

/// Require certified mesh results including both endpoints of the transverse
/// segment. The native intersection tests only for nonempty contact.
fn mesh_benchmarks(criterion: &mut Criterion) {
    let point_coordinates = [0, 0, 0, 13, 2, 0, 3, 17, 0, 4, 4, 0];
    let intersection_coordinates = [0, 0, 0, 13, 2, 0, 3, 17, 0, 4, 4, -7, 4, 4, 7, 9, 4, 0];
    pair(
        criterion,
        "mesh.plane_point_classification.checked",
        checked(|| spatial::plane3_side(point_coordinates).unwrap(), 0),
        mesh_benchmark::plane_point_classification(CONTEXT),
    );
    pair(
        criterion,
        "mesh.triangle_contains_point.checked",
        checked(
            || triangles::reports_containment(point_coordinates).unwrap(),
            true,
        ),
        mesh_benchmark::triangle_contains_point(CONTEXT),
    );
    pair(
        criterion,
        "mesh.triangle_contains_point_strictly.checked",
        checked(
            || triangles::reports_interior(point_coordinates).unwrap(),
            true,
        ),
        mesh_benchmark::triangle_contains_point_strictly(CONTEXT),
    );
    pair(
        criterion,
        "mesh.triangle_boundary_point.checked",
        checked(
            || triangles::on_edge([0, 0, 0, 13, 2, 0, 3, 17, 0, 13, 2, 0]).unwrap(),
            true,
        ),
        mesh_benchmark::triangle_boundary_point(CONTEXT),
    );
    pair(
        criterion,
        "mesh.triangle_triangle_intersection.checked",
        checked(
            || triangles::reports_triangle_hit(intersection_coordinates).unwrap(),
            true,
        ),
        mesh_benchmark::triangle_triangle_intersection(CONTEXT),
    );
}

/// Configure Criterion from the command line and register the mesh fixtures.
pub fn benches() {
    let mut criterion: Criterion<_> = Criterion::default().configure_from_args();
    mesh_benchmarks(&mut criterion);
}

/// Execute this target and emit Criterion's final summary with the same CLI options.
fn main() {
    benches();
    Criterion::default().configure_from_args().final_summary();
}
