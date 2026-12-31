//! Positive controls for the shared conformance allocation counter.
//! This executable runs one test so its measurement cannot overlap another test.

#[path = "../conformance/allocations.rs"]
mod allocations;

/// Verify a real zeroed request and a growing reallocation on every target.
/// Count the entire new size and keep the bytes charged after dropping the vector.
/// A subsequent empty scope must report zero. Unwinding targets also check
/// interruption, invalid measurements and recovery.
#[test]
fn allocation_requests_and_reset() {
    let (_, calls, bytes) = allocations::measure(|| {
        let mut data = std::hint::black_box(vec![0_u8; 8]);
        data.reserve_exact(8);
        drop(std::hint::black_box(data));
    });
    assert_eq!((calls, bytes), (2, 8 + 16));
    assert_eq!(allocations::measure(|| ()), ((), 0, 0));
    #[cfg(panic = "unwind")]
    {
        caught_panic_stops_recording_before_the_next_allocation();
        invalid_scopes_do_not_publish_counts();
    }
}

/// A nested or competing measurement must fail before its callback can erase
/// the outer scope. Use synthetic requests to avoid large allocations.
/// Exactly usize::MAX is valid. One additional byte must invalidate the sample.
#[cfg(panic = "unwind")]
fn invalid_scopes_do_not_publish_counts() {
    let entered = std::sync::atomic::AtomicBool::new(false);
    let failure = std::panic::catch_unwind(|| {
        allocations::measure(|| {
            drop(std::hint::black_box(Box::new(37_u64)));
            allocations::measure(|| entered.store(true, std::sync::atomic::Ordering::Relaxed));
            drop(std::hint::black_box(Box::new(41_u64)));
        })
    });
    assert_eq!(
        failure.unwrap_err().downcast_ref::<&str>(),
        Some(&"allocation measurement already active")
    );
    assert!(!entered.load(std::sync::atomic::Ordering::Relaxed));
    assert!(!allocations::is_recording());

    #[cfg(not(target_family = "wasm"))]
    allocations::measure(|| {
        let conflict = std::thread::spawn(|| allocations::measure(|| ()))
            .join()
            .unwrap_err();
        assert_eq!(
            conflict.downcast_ref::<&str>(),
            Some(&"allocation measurement already active")
        );
        assert!(allocations::is_recording());
    });

    let at_limit = || {
        allocations::record(isize::MAX as usize);
        allocations::record(isize::MAX as usize);
        allocations::record(1);
    };
    assert_eq!(allocations::measure(at_limit), ((), 3, usize::MAX));
    let overflow = std::panic::catch_unwind(|| {
        allocations::measure(|| {
            at_limit();
            allocations::record(1);
        })
    });
    assert_eq!(
        overflow.unwrap_err().downcast_ref::<&str>(),
        Some(&"allocation measurement overflow")
    );
    assert!(!allocations::is_recording());
    assert_eq!(allocations::measure(|| ()), ((), 0, 0));
}

/// Catch the original panic, verify recording stopped during unwinding, then measure
/// a fresh allocation. The owned result can be freed after its scope has ended.
#[cfg(panic = "unwind")]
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
