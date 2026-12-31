//! Dispatch regression for the shipped manually stepped affine shear example.
#![cfg(all(feature = "flow-noise", feature = "dispatch-trace"))]
#[path = "../examples/flow_noise.rs"]
/// Run the same example entry point that users execute.
mod shipped_example;

/// Run twice in one isolated test process. The reverse shear first
/// publishes −1/4 inline, then finds the pooled value on the next run.
/// Reset only the counters between the two exact endpoint checks.
#[test]
fn manual_affine_noise_chain_preserves_numeric_dispatch_counts() {
    use hyperreal::dispatch_trace;
    for (label, expected) in [
        (
            "MANUAL_TRACE",
            include_str!("fixtures/flow_noise_trace.txt"),
        ),
        ("WARM", include_str!("fixtures/flow_noise_warm_trace.txt")),
    ] {
        dispatch_trace::reset();
        dispatch_trace::with_recording(|| shipped_example::run().unwrap());
        let actual = format!("{:?}", dispatch_trace::take_trace());
        println!("{label}={actual}");
        assert_eq!(actual, expected.trim(), "{label}");
    }
}
