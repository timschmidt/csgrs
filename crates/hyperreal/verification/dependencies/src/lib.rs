//! Build the locked numeric dependencies for Hyperreal's Verus checks.
//!
//! The verification driver uses the pinned Rust compiler to build this package
//! and checks registry identities against the production lockfile. It passes
//! the resulting numeric library to the verifier so proof declarations can
//! refer to the actual external types, including `num::bigint::Sign`.
//! The proof bodies live in the verification harness.
