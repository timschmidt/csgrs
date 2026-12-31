//! Exercise the measured seed generators without updating timing history.
#![cfg(all(
    feature = "earcut",
    feature = "cdt",
    feature = "nd",
    feature = "runtime-select"
))]

/// Compile the exact callback used by the Criterion driver.
#[path = "../benches/support/retained_cases.rs"]
mod retained_cases;

use retained_cases::run_case;

/// Include every collapsed rectangle in the default 10,000 topology seeds,
/// both row orders, an L, a planar fan and fifth sites inside, on and beyond
/// the sloping tetrahedron face. Run all three scalar translation recipes.
#[test]
fn retained_workloads_check_the_expected_outcome() {
    for seed in [0, 1, 5, 4849, 6197, 6357, 8541, 2, 3, 447, 39] {
        run_case("topology_invariants", seed);
    }
    for seed in 0..3 {
        run_case("hyperreal_representations", seed);
    }
}
