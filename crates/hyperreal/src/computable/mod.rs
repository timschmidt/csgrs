//! Retained exact-real expressions, numerical evaluation and diagnostic formatting.
//!
//! [`node`] owns [`Computable`], shared node state, constructors, structural
//! recognition and the outer approximation/cache machinery. [`approximation`]
//! owns the retained expression enum and its integer evaluation kernels. The
//! files included by each facade share its namespace and private invariants.
//! [`mod@format`] implements decimal/scientific display; [`constants`] is a
//! documentation anchor, with actual constant construction and evaluation in
//! the two implementation namespaces. This module reexports the graph handle,
//! precision alias and crate-internal helpers without adding a second kernel.
//!
//! A retained recipe preserves exact input meaning; it is not a guarantee that
//! every native constructor validates its mathematical domain or that every
//! predicate/evaluation completes. [`crate::Real`] supplies checked modeling
//! entry points. Native precision requests are binary accuracy scales, not
//! total-work or memory budgets. Interrupted integer returns carry no completion
//! receipt; see [`Computable::approx_signal`] before consuming them as evidence.

mod approximation;
mod constants;
mod format;
mod node;

/// Clones can share cached approximations while keeping separate stop signals.
pub use node::Computable;
/// Use signed binary exponents for approximation requests and magnitude metadata.
pub use node::Precision;
/// Share the atomic stop flag across cooperating evaluators.
pub(crate) use node::Signal;
/// Round after multiplication by a power of two, breaking ties toward positive infinity.
pub(crate) use node::scale;
/// Round an integer to units of the requested binary grid with ties toward positive infinity.
pub(crate) use node::scale_at_precision;
/// Apply a binary shift with floor rounding on right shifts.
pub(crate) use node::shift;
/// Poll the optional cancellation flag at cooperative checkpoints.
pub(crate) use node::should_stop;
/// Reuse initialized signed big integers for common kernel constants.
pub(crate) use node::signed;
/// Reuse initialized unsigned magnitudes for common kernel constants.
pub(crate) use node::unsigned;
