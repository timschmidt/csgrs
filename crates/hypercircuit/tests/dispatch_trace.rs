//! Check scalar dispatch evidence emitted by strict circuit residual replay.

#![cfg(feature = "dispatch-trace")]

use hypercircuit::{ComponentId, LinearMnaSystem, LinearStamp, NetId, Real};

/// Replaying the zero voltage of a shunt must use a sign or zero query with
/// no approximation or unknown-fact events in the recording.
#[test]
fn exact_mna_replay_does_not_request_approximation() {
    hyperreal::dispatch_trace::reset();
    let _recording = hyperreal::dispatch_trace::recording_scope();

    let node = NetId::new("trace-node").unwrap();
    let system = LinearMnaSystem::from_stamps(
        vec![node.clone()],
        &[LinearStamp::Conductance {
            component: ComponentId::new("trace-conductance").unwrap(),
            part: None,
            pos: Some(node),
            neg: None,
            conductance: Real::from(3),
        }],
    )
    .unwrap();
    let replay = system.replay_candidate(&[Real::zero()]).unwrap();
    assert!(replay.accepted);

    let correlation = hyperreal::dispatch_trace::snapshot_trace().correlation_summary();
    assert!(correlation.dispatch_events > 0);
    assert!(correlation.sign_or_zero_query_events > 0);
    assert_eq!(correlation.approximation_events, 0);
    assert_eq!(correlation.unknown_fact_events, 0);
}

/// Check both sides of the normalized ramp cutoff. A symbolic half
/// logarithm must still use the ordinary exponential and reduce exactly.
#[test]
fn exponential_ramp_dispatch_preserves_exact_logarithms() {
    let wave = hypercircuit::SourceWaveform::Exponential {
        initial: Real::zero(),
        pulsed: Real::one(),
        rise_delay: Real::zero(),
        rise_time_constant: Real::from(2),
        fall_delay: Real::from(3),
        fall_time_constant: Real::one(),
    };
    let log_four = Real::from(4).ln().unwrap();
    hyperreal::dispatch_trace::reset();
    let _recording = hyperreal::dispatch_trace::recording_scope();
    for time in [Real::one(), Real::from(2)] {
        let _ = wave.value_at(&time).unwrap();
    }
    assert_eq!(
        wave.value_at(&log_four).unwrap(),
        (Real::one() / Real::from(2)).unwrap()
    );
    let trace = hyperreal::dispatch_trace::snapshot_trace();
    assert_eq!(trace.operation_count("real", "expm1"), 1);
    assert_eq!(trace.operation_count("real", "exp"), 2);
    assert_eq!(
        trace.path_count("real", "exp", "rational-exp-special-form"),
        1
    );
}
