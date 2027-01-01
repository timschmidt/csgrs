//! Count sparse assembly and two strict replays in a fresh process.
//! Reusing small integers across unrelated tests changes rational cache hits.

#![cfg(feature = "dispatch-trace")]

use hyperreal::{Real, dispatch_trace};
use hypersolve::{SparseLinearSystem, SparseResidualTerm};

/// Stamp 32 columns in descending and then ascending order. Each coefficient
/// sums to two, so the all-ones candidate satisfies the row and zero misses
/// by 64. Both the direct scan and the index must keep the parent dispatch.
#[test]
fn wide_row_preserves_dispatch() {
    let terms: Vec<_> = (0..32)
        .rev()
        .chain(0..32)
        .map(|column| SparseResidualTerm {
            row: 0,
            column,
            coefficient: Real::one(),
        })
        .collect();
    let rhs = [Real::from(64)];
    let candidates = [vec![Real::one(); 32], vec![Real::zero(); 32]];
    dispatch_trace::reset();
    let report = dispatch_trace::with_recording(|| {
        SparseLinearSystem::from_terms(1, 32, &terms, &rhs)
            .unwrap()
            .replay_batch(&candidates, -64)
            .unwrap()
    });
    let trace = dispatch_trace::take_trace();
    let paths = [
        ("rational", "add", "word-sized", 31),
        ("rational", "arithmetic-reuse", "first-observation", 32),
        ("rational", "neg", "inline-miss", 1),
        ("rational", "sub", "word-sized", 1),
        ("rational", "word-result", "cached-small-integer", 31),
        ("real", "add", "same-symbolic-basis", 128),
        ("real", "certified_sign_until", "structural-facts", 2),
        ("real", "constructor", "rational", 161),
        ("real", "constructor", "zero", 67),
        ("real", "mul", "exact-rational", 64),
        ("real", "structural_facts", "exact-rational", 2),
        ("real", "sub", "same-symbolic-basis", 2),
    ];
    assert_eq!(trace.dispatch.len(), paths.len(), "{trace:?}");
    for (layer, operation, path, count) in paths {
        assert_eq!(trace.path_count(layer, operation, path), count, "{trace:?}");
    }
    assert_eq!(
        trace.rational,
        dispatch_trace::RationalTraceStats {
            temporary_rationals: 164,
            ..Default::default()
        }
    );
    assert_eq!(report.accepted_candidates, 1);
    assert_eq!(report.rejected_candidates, 1);
    assert!(report.candidates[0].replay.accepted);
    assert_eq!(report.candidates[0].replay.residuals, [Real::zero()]);
    assert_eq!(report.candidates[1].nonzero_rows, [0]);
    assert_eq!(report.candidates[1].replay.residuals, [Real::from(-64)]);
}
