//! Construction and exact numeric ingress for [`crate::Real`].
//!
//! [`crate::Real::new`] takes ownership of an exact rational. Named constants
//! such as [`crate::Real::pi`] clone a thread-local symbolic definition. Both
//! constructors live in [`super::arithmetic`]. Numeric conversion traits are
//! implemented in [`super::convert`].
