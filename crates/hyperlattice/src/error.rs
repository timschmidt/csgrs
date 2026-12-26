//! Hyperreal arithmetic failures and cooperative cancellation.
//!
//! Lattice operations pass scalar errors through unchanged. Operations that
//! support cancellation decide which expressions receive the shared flag.

use std::sync::Arc;
use std::sync::atomic::AtomicBool;

/// Shared flag for cooperative cancellation of scalar work.
///
/// Cloning shares the same atomic flag. Attaching it to a computable
/// expression lets subsequent work observe cancellation. Exact shortcuts
/// can finish with the flag set. There is no deadline or rollback guarantee.
pub type AbortSignal = Arc<AtomicBool>;

/// The original Hyperreal diagnostic, available for direct pattern matching.
pub use hyperreal::Problem;

/// Result of lattice arithmetic that propagates [`Problem`] directly.
///
/// For example, a divisor guard can return [`Problem::UnknownZero`] when
/// evidence is missing or [`Problem::DivideByZero`] when zero is established.
/// The operation determines whether it can refine the evidence. A successful
/// value carries no separate geometry policy or certainty receipt.
pub type BlasResult<T> = Result<T, Problem>;
