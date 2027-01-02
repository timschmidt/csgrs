//! Count exact arithmetic events for a rational expression and overlapping rational intervals.

#![cfg(feature = "dispatch-trace")]

use hyperevolution::{
    FitnessDirection, FitnessInterval, FitnessIntervalComparison, GpRealExpr, Real,
};
use hyperreal::Rational;

/// Construct a rational scalar with a nonzero fixture denominator.
fn q(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).expect("nonzero denominator"))
}

/// Require rational reductions and zero approximation or unknown-fact events in the recorded scope.
#[test]
fn exact_gp_and_interval_replay_do_not_request_approximation() {
    let expression = (GpRealExpr::input(0) + GpRealExpr::constant(q(1, 3))) * GpRealExpr::input(1);
    let left = FitnessInterval::new(q(1, 3), q(2, 3));
    let right = FitnessInterval::new(q(1, 2), q(3, 2));

    hyperreal::dispatch_trace::reset();
    let _recording = hyperreal::dispatch_trace::recording_scope();
    assert_eq!(
        expression.eval(&[q(2, 3), Real::from(3)]).unwrap(),
        Real::from(3)
    );
    assert_eq!(
        left.compare(&right, FitnessDirection::Minimize),
        FitnessIntervalComparison::Overlapping
    );

    let correlation = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
    assert!(correlation.dispatch_events > 0);
    assert!(correlation.rational_reductions > 0);
    assert_eq!(correlation.approximation_events, 0);
    assert_eq!(correlation.unknown_fact_events, 0);
}

/// An inner constant divisor is evaluated both during the outer fold and
/// during its own check. Missing the first input must skip all arithmetic.
#[test]
fn nested_constant_folds_and_evaluation_preserve_dispatch_order() {
    use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
    let c = |n: i32| GpRealExpr::constant(Real::from(n));
    let expr = (GpRealExpr::input(0) - c(1)) / (c(6) / (c(1) + c(2)));
    for (case, additions, divisions, signs) in [(0, 2, 1, 2), (1, 1, 2, 0), (2, 0, 0, 0)] {
        reset();
        with_recording(|| match case {
            0 => assert!(
                expr.validate(hyperevolution::GpValidationLimits {
                    input_arity: 1,
                    max_depth: 4,
                    max_nodes: 9,
                })
                .is_valid()
            ),
            1 => assert_eq!(expr.eval(&[Real::from(7)]), Ok(Real::from(3))),
            _ => assert_eq!(
                expr.eval(&[]),
                Err(hyperevolution::GpValidationIssue::MissingInput { input: 0 })
            ),
        });
        let trace = take_trace();
        assert_eq!(
            trace.path_count("real", "add", "same-symbolic-basis"),
            additions
        );
        assert_eq!(trace.path_count("real", "div", "same-class"), divisions);
        assert_eq!(
            trace.path_count("real", "structural_facts", "exact-rational"),
            signs
        );
        if case == 2 {
            assert_eq!(trace.correlation_summary().dispatch_events, 0);
        }
    }
}
