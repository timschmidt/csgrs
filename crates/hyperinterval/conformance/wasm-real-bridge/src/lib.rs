//! WASM consumer of the shared exact-real to dyadic cancellation and retry fixture.

#[path = "../../../tests/support/real_dyadic_lifecycle.rs"]
mod lifecycle;

/// Run the shared lifecycle assertions once. A failed bound, cache or error check traps.
#[unsafe(no_mangle)]
pub extern "C" fn verify_real_dyadic_retry() {
    lifecycle::check_retry();
}
