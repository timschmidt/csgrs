//! Preserve the sparse elimination trace in a fresh process. Shared small
//! integer history in other tests can change the rational cache counters.

#![cfg(feature = "dispatch-trace")]

use hyperreal::{Real, dispatch_trace};
use hypersolve::{
    SparseResidualTerm, analyze_sparse_bareiss_elimination_pattern,
    solve_sparse_linear_system_bareiss_minimum_degree,
    solve_sparse_linear_system_bareiss_pattern_preserving,
};

/// A row swap introduces fill at (2, 2). Both schedules must select
/// the same pivots and return the all-ones solution. Each stamp uses
/// a positive contribution and a correction in reverse column order.
#[test]
fn swap_fill_and_replay() {
    let mut terms = Vec::new();
    let mut rhs = Vec::new();
    for (row, values) in [[0, 2, 1], [1, 0, 1], [1, 1, 0]].into_iter().enumerate() {
        for column in (0..3).rev() {
            let value = values[column];
            if value != 0 || (row, column) == (0, 0) {
                for part in [value + 1, -1] {
                    terms.push(SparseResidualTerm {
                        row,
                        column,
                        coefficient: part.into(),
                    });
                }
            }
        }
        rhs.push(Real::from(values.into_iter().sum::<i32>()));
    }
    dispatch_trace::reset();
    let (pattern, authored, reordered) = dispatch_trace::with_recording(|| {
        (
            analyze_sparse_bareiss_elimination_pattern(3, 3, &terms, -64).unwrap(),
            solve_sparse_linear_system_bareiss_pattern_preserving(3, 3, &terms, &rhs, -64).unwrap(),
            solve_sparse_linear_system_bareiss_minimum_degree(3, 3, &terms, &rhs, -64).unwrap(),
        )
    });
    let trace = dispatch_trace::take_trace();
    let paths = [
        ("rational", "add", "word-sized", 3),
        ("rational", "arithmetic-reuse", "first-observation", 3),
        ("rational", "integer-cross-difference", "unit-divisor", 8),
        ("rational", "integer-quotient", "exact-divisible", 6),
        ("rational", "linear", "retained-difference", 7),
        ("rational", "linear", "retained-sum", 27),
        ("rational", "sub", "word-sized", 2),
        ("rational", "unit-shift", "published-integer", 3),
        ("rational", "word-result", "cached-small-integer", 1),
        ("rational", "word-result", "unit", 2),
        (
            "rational_algorithm",
            "integer-cross-difference-first",
            "backend-basecase",
            6,
        ),
        (
            "rational_algorithm",
            "integer-cross-difference-second",
            "backend-basecase",
            8,
        ),
        ("real", "add", "same-symbolic-basis", 65),
        ("real", "certified_sign_until", "structural-facts", 53),
        ("real", "constructor", "one", 2),
        ("real", "constructor", "rational", 116),
        ("real", "constructor", "zero", 38),
        ("real", "div", "same-class", 6),
        ("real", "mul", "exact-rational", 29),
        ("real", "structural_facts", "exact-rational", 53),
        ("real", "sub", "same-symbolic-basis", 15),
    ];
    assert_eq!(trace.dispatch.len(), paths.len(), "{trace:?}");
    for (layer, operation, path, count) in paths {
        assert_eq!(trace.path_count(layer, operation, path), count, "{trace:?}");
    }
    assert_eq!(
        trace.rational,
        dispatch_trace::RationalTraceStats {
            temporary_rationals: 84,
            ..Default::default()
        }
    );
    assert_eq!(pattern.steps[0].row_swap, Some((0, 1)));
    assert_eq!(pattern.steps[0].eliminated_rows, [2]);
    assert_eq!(pattern.steps[0].fill_in, [(2, 2)]);
    assert_eq!(
        pattern.final_pattern,
        [(0, 0), (0, 2), (1, 1), (1, 2), (2, 2)]
    );
    assert_eq!(reordered.permuted_to_source, [0, 1, 2]);
    assert!(reordered.source_residual_replay.accepted);
    for factor in [&authored, &reordered.permuted_solve] {
        assert_eq!(factor.fill_in_positions, [(2, 2)]);
        assert_eq!(
            factor
                .pivots
                .iter()
                .map(|p| p.value.clone())
                .collect::<Vec<_>>(),
            [1, 2, -3].map(Real::from)
        );
        assert_eq!(factor.solution, [Real::one(), Real::one(), Real::one()]);
        assert!(factor.sparse_residual_replay.accepted);
    }
}
