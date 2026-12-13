//! Constant leaves and shared numerical approximations for [`crate::Computable`].
//!
//! [`crate::Computable::zero`] and [`crate::Computable::one`] construct fresh
//! leaves with known signs. [`crate::Computable::pi`] constructs a fresh
//! positive node carrying a named recipe. Its approximations can reuse the
//! cross-thread constant cache. The constructors live in [`super::node`]
//! and the numerical evaluation kernels in [`super::approximation`].
