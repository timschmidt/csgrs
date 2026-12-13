//! Verify the included production bound operations against their typed contracts.
//! Denotation lemmas refine these contracts conditional on valid input bounds.
//! Production callers and the remaining bound operations remain open.
use num::bigint::Sign;
use crate::structural::{MagnitudeBits, RealSign};

verus! {
// Import the actual enum variants from the pinned dependency. This declaration
// supplies no contracts for its arithmetic, equality or conversion operations.
/// Bind the proof type to the dependency’s three sign variants for exhaustive pattern matching.
#[verifier::external_type_specification]
pub struct ImportedSign(
    /// The actual signed-integer sign type supplied by the pinned numeric dependency.
    Sign,
);
}

include!("../src/computable/node/bounds.rs");

include!("bound_denotation.rs");
