//! Published target and feature combinations requiring the strict IEEE backend.

/// Test the target contract independently of the backend's own support report.
/// The exact Rust target distinguishes ordinary Preview 1 from its threaded ABI.
pub fn required() -> bool {
    #[cfg(all(
        target_arch = "wasm32",
        target_os = "wasi",
        feature = "float-enclosure-wasip1"
    ))]
    {
        target_tuple::TARGET == "wasm32-wasip1"
    }
    #[cfg(not(all(
        target_arch = "wasm32",
        target_os = "wasi",
        feature = "float-enclosure-wasip1"
    )))]
    cfg!(any(
        target_arch = "x86_64",
        all(
            feature = "float-enclosure-aarch64-linux-gnu",
            target_arch = "aarch64",
            target_os = "linux",
            target_env = "gnu",
            target_endian = "little",
            target_pointer_width = "64"
        ),
        all(target_arch = "wasm32", target_os = "unknown")
    ))
}
