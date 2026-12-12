//! Documentation anchor for parsing and displaying [`crate::Rational`].
//!
//! Signed integer, fraction, decimal and scientific literals enter through
//! [`core::str::FromStr`]. Scientific literals cancel trailing significand zeros
//! before charging an arbitrary-width power of ten to the expansion allowance.
//! An improper fraction can display as a mixed number that the parser rejects.
//!
//! The implementations live in
//! [`crate::rational::arithmetic`], whose included `arithmetic/format_parse.rs` shares the
//! rational representation constructors and canonicalization helpers. This
//! anchor preserves the semantic area in private documentation without moving
//! or duplicating those implementations.
