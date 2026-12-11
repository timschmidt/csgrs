//! Count allocations and predicate receipts on warmed Hyperlimit queries.
//!
//! Run `cargo run -p hyperlimit --release --all-features --example allocation_profile -- 256`.
//! One warm-up and fixture setup precede each row. Every measured result is
//! dropped inside its row. Process-wide byte traffic includes full resize
//! requests. Peak and end deltas are relative to the starting live balance.
//! A batch is one call for allocation rates and supplies 512 separate receipts.

/// Process allocator and signed requested-byte accounting shared by the profiling examples.
#[path = "../../../benchmarks/support/allocation_window.rs"]
mod allocation_window;
use allocation_window::AllocationStats;

use hyperlimit::{
    Certainty, Plane3, Point2, Point3, PredicateOutcome, PredicatePolicy, classify_point_aabb3,
    classify_segment_triangle3_intersection_report, classify_segment3_intersection, incircle2,
    insphere3, intersect_three_planes, orient2, orient2_batch, orient3,
};
use hyperreal::Real;

/// Permit approximate terminal decisions and count them separately in the report.
const POLICY: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;
/// Number of measured calls per row when no positional iteration count is supplied.
const DEFAULT_ITERATIONS: usize = 256;

/// Measured predicate outcomes, including every individual item returned in a batch.
struct Decisions {
    /// Outcomes established by exact arithmetic or a certified filter.
    certified: u128,
    /// Decided outcomes qualified by the approximate terminal.
    qualified: u128,
    /// Queries returning an explicit unresolved outcome.
    unknown: u128,
}

impl Decisions {
    /// Initial counts, also used by constructions that perform no predicate query.
    const EMPTY: Self = Self {
        certified: 0,
        qualified: 0,
        unknown: 0,
    };
}

/// Accumulate receipts without allocating. Single predicates use one-element arrays.
fn measure_predicates<T, R: AsRef<[PredicateOutcome<T>]>>(
    iterations: usize,
    operation: impl FnMut() -> R,
) -> (AllocationStats, Decisions) {
    let mut decisions = Decisions::EMPTY;
    let stats = allocation_window::measure(iterations, operation, |result| {
        for outcome in result.as_ref() {
            match outcome {
                PredicateOutcome::Decided {
                    certainty: Certainty::Approximate,
                    ..
                } => decisions.qualified += 1,
                PredicateOutcome::Decided {
                    certainty: Certainty::Exact | Certainty::Filtered,
                    ..
                } => decisions.certified += 1,
                PredicateOutcome::Unknown { .. } => decisions.unknown += 1,
            }
        }
    });
    (stats, decisions)
}

/// Build a planar profiling fixture from exact integer coordinates before measurement.
fn exact_point2(x: i32, y: i32) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Build a spatial profiling fixture from exact integer coordinates before measurement.
fn exact_point3(x: i32, y: i32, z: i32) -> Point3 {
    Point3::new(Real::from(x), Real::from(y), Real::from(z))
}

/// Construct pi plus an exact integer to exercise shared symbolic offsets.
fn symbolic(value: i32) -> Real {
    Real::pi() + Real::from(value)
}

/// Build a planar profiling fixture translated by (pi, pi).
fn symbolic_point2(x: i32, y: i32) -> Point2 {
    Point2::new(symbolic(x), symbolic(y))
}

/// Print event rates per call and whole-window live deltas and predicate outcome counts.
/// Released traffic follows from fresh and resize requests minus the signed change
/// in live bytes. It includes each successful resize’s entire old layout.
fn print_row(name: &str, iterations: usize, (stats, decisions): (AllocationStats, Decisions)) {
    let divisor = iterations as f64;
    let released_bytes = i128::from(stats.allocated_bytes) - i128::from(stats.live_delta);
    println!(
        "| {name} | {:.2} | {:.1} | {:.2} | {} | {} | {:.2} | {:.1} | {} | {} | {} |",
        stats.allocations as f64 / divisor,
        stats.allocated_bytes as f64 / divisor,
        stats.reallocations as f64 / divisor,
        stats.peak_delta,
        stats.live_delta,
        stats.deallocations as f64 / divisor,
        released_bytes as f64 / divisor,
        decisions.certified,
        decisions.qualified,
        decisions.unknown,
    );
}

/// Profile ten warmed operations and print a Markdown table. Rayon adds an eleventh row.
///
/// Accepts an optional positive usize iteration count (default 256), ignoring later
/// arguments. Builds integer/symbolic fixtures and the 512-element batch before
/// measurement. Counts predicate receipts under APPROXIMATE_512. The three-plane
/// construction returns no predicate receipt.
/// Each batch counts as one operation in the displayed rates, not 512 operations.
///
/// # Panics
///
/// Panics for an unparseable or zero iteration count; measured operations may also
/// panic. Printed figures alone do not establish correctness or resource compliance.
fn main() {
    let iterations = std::env::args()
        .nth(1)
        .map(|value| {
            value
                .parse::<usize>()
                .expect("iteration count must be a positive integer")
        })
        .unwrap_or(DEFAULT_ITERATIONS);
    assert!(iterations > 0, "iteration count must be positive");

    let a2 = exact_point2(0, 0);
    let b2 = exact_point2(5, 0);
    let c2 = exact_point2(1, 3);
    let d2 = exact_point2(2, 1);
    let a3 = exact_point3(0, 0, 0);
    let b3 = exact_point3(4, 0, 0);
    let c3 = exact_point3(0, 4, 0);
    let d3 = exact_point3(0, 0, 4);
    let e3 = exact_point3(1, 1, 1);
    let segment_a = exact_point3(1, 1, -1);
    let segment_b = exact_point3(1, 1, 1);

    let symbolic_a = symbolic_point2(0, 0);
    let symbolic_b = symbolic_point2(5, 0);
    let symbolic_c = symbolic_point2(1, 3);

    let x_plane = Plane3::new(exact_point3(1, 0, 0), Real::from(-2));
    let y_plane = Plane3::new(exact_point3(0, 1, 0), Real::from(-3));
    let z_plane = Plane3::new(exact_point3(0, 0, 1), Real::from(-4));

    let batch: Vec<_> = (0_i32..512)
        .map(|index| {
            let y = index % 17 - 8;
            (
                exact_point2(-10, -10),
                exact_point2(10, 10),
                exact_point2(index % 19 - 9, y),
            )
        })
        .collect();

    let rows = vec![
        (
            "orient2/exact-rational",
            measure_predicates(iterations, || [orient2(&a2, &b2, &c2, POLICY)]),
        ),
        (
            "orient2/symbolic-pi-offset",
            measure_predicates(iterations, || {
                [orient2(&symbolic_a, &symbolic_b, &symbolic_c, POLICY)]
            }),
        ),
        (
            "orient3/exact-rational",
            measure_predicates(iterations, || [orient3(&a3, &b3, &c3, &d3, POLICY)]),
        ),
        (
            "incircle2/exact-rational",
            measure_predicates(iterations, || [incircle2(&a2, &b2, &c2, &d2, POLICY)]),
        ),
        (
            "insphere3/exact-rational",
            measure_predicates(iterations, || [insphere3(&a3, &b3, &c3, &d3, &e3, POLICY)]),
        ),
        (
            "point-aabb3/exact-rational",
            measure_predicates(iterations, || [classify_point_aabb3(&a3, &d3, &e3, POLICY)]),
        ),
        (
            "segment3/exact-rational",
            measure_predicates(iterations, || {
                [classify_segment3_intersection(
                    &a3, &d3, &segment_a, &segment_b, POLICY,
                )]
            }),
        ),
        (
            "segment-triangle3/report",
            measure_predicates(iterations, || {
                [classify_segment_triangle3_intersection_report(
                    &segment_a, &segment_b, &a3, &b3, &c3, POLICY,
                )]
            }),
        ),
        (
            "three-plane/intersection",
            (
                allocation_window::measure(
                    iterations,
                    || intersect_three_planes(&x_plane, &y_plane, &z_plane),
                    |_| {},
                ),
                Decisions::EMPTY,
            ),
        ),
        (
            "orient2-batch/512",
            measure_predicates(iterations, || orient2_batch(&batch, POLICY)),
        ),
    ];
    #[cfg(feature = "parallel")]
    let rows = {
        let mut rows = rows;
        rows.push((
            "orient2-batch-parallel/512",
            measure_predicates(iterations, || {
                hyperlimit::orient2_batch_parallel(&batch, POLICY)
            }),
        ));
        rows
    };

    println!("# Hyperlimit warmed allocation profile\n");
    println!("Iterations per row: {iterations}\n");
    println!(
        "| Query | allocations/op | bytes/op | reallocations/op | peak live delta | end live delta | frees/op | released bytes/op | certified | qualified | unknown |"
    );
    println!("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
    for (name, stats) in rows {
        print_row(name, iterations, stats);
    }
}

/// Count every receipt in a measured batch and exclude the warm-up, even when its outcomes differ.
#[test]
fn batch_profile_distinguishes_certified_qualified_and_unknown_receipts() {
    use hyperlimit::{Escalation, RefinementNeed};
    let exact = PredicateOutcome::decided((), Certainty::Exact, Escalation::Exact);
    let filtered = PredicateOutcome::decided((), Certainty::Filtered, Escalation::Filter);
    let qualified = PredicateOutcome::decided((), Certainty::Approximate, Escalation::Refined);
    let unknown = PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided);
    let mut batches = [[qualified; 4], [exact, filtered, unknown, qualified]].into_iter();
    let (_, decisions) = measure_predicates(1, || batches.next().unwrap());
    assert_eq!(
        (decisions.certified, decisions.qualified, decisions.unknown),
        (2, 1, 1)
    );
    assert!(batches.next().is_none());
}
