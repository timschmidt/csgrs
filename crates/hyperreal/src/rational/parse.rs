//! Documentation anchor for parsing and displaying [`crate::Rational`].
//!
//! Signed integer, fraction, decimal and scientific literals enter through
//! [`core::str::FromStr`]. Scientific literals cancel trailing significand zeros
//! before charging an arbitrary-width power of ten to the expansion allowance.
//! Default display can emit a mixed number. Read that form with
//! [`crate::Rational::from_mixed_fraction`]. The leading sign applies to
//! the whole value. Ordinary [`core::str::FromStr`] expects one fraction.
//!
//! ```
//! use hyperreal::{Problem, Rational};
//! let x = Rational::fraction(-5, 3)?;
//! let text = x.to_string();
//! assert_eq!(text, "-1 2/3");
//! assert_eq!(text.parse::<Rational>(), Err(Problem::BadFraction));
//! assert_eq!(Rational::from_mixed_fraction(&text)?, x);
//! # Ok::<(), Problem>(())
//! ```
//!
//! The implementations live in
//! [`crate::rational::arithmetic`], whose included `arithmetic/format_parse.rs` shares the
//! rational representation constructors and canonicalization helpers. This
//! anchor preserves the semantic area in private documentation without moving
//! or duplicating those implementations.
