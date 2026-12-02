//! Unwinding and subsequent use of the shared conformance allocation counter.
//! This executable runs one test so its measurement cannot overlap another test.

#![cfg(panic = "unwind")]

#[path = "../conformance/allocations.rs"]
mod allocations;

/// Catch the original panic, verify recording stopped during unwinding, then measure
/// a fresh allocation. The owned result can be freed after its scope has ended.
#[test]
fn caught_panic_stops_recording_before_the_next_allocation() {
    let failure = std::panic::catch_unwind(|| {
        allocations::measure(|| {
            assert!(allocations::is_recording());
            panic!("allocation scope interrupted");
        });
    })
    .unwrap_err();
    assert_eq!(
        failure.downcast_ref::<&str>(),
        Some(&"allocation scope interrupted")
    );
    assert!(!allocations::is_recording());

    let (value, calls, bytes) = allocations::measure(|| std::hint::black_box(Box::new(37_u64)));
    assert_eq!((*value, calls, bytes), (37, 1, size_of::<u64>()));
    assert!(!allocations::is_recording());
}
