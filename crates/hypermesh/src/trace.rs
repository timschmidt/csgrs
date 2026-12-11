//! Feature-gated dispatch counters for Hypermesh operations and predicate paths.

/// Record this operation/path pair under the Hypermesh layer in Hyperreal’s
/// current-thread collector. Argument expressions run even when recording is idle.
#[cfg(feature = "dispatch-trace")]
macro_rules! trace_dispatch {
    ($operation:expr, $path:expr) => {
        ::hyperreal::dispatch_trace::record("hypermesh", $operation, $path);
    };
}

/// Compile out both the recording call and evaluation of its label expressions.
#[cfg(not(feature = "dispatch-trace"))]
macro_rules! trace_dispatch {
    ($operation:expr, $path:expr) => {};
}

pub(crate) use trace_dispatch;
