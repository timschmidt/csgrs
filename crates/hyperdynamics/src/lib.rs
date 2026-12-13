//! Certified enclosures for solutions of explicitly time-dependent vector fields.
//!
//! Enable `field` for the expression-backed field, native dyadic Picard steps,
//! finite-horizon integration and rational physical clocks. Default features are empty.
//! A completed positive-duration native evolution retains each accepted tube and
//! endpoint. A stopped evolution exposes its certified prefix separately.
//!
//! Optional state charts retain the affine map and transport the native boxes
//! to Cartesian outer enclosures. A projected box can include unreachable
//! states when coordinates are correlated. Optional reachability search partitions
//! bounded initial boxes and can return a finite cover under its configured limits.
//! Graph and dyadic counters bound their respective stages. Total memory and the
//! cost of refining exact scalar inputs are outside that accounting.
#![forbid(unsafe_code)]
#![deny(missing_docs)]

/// Owned dyadic vector fields with validated expression/Jacobian association.
#[cfg(feature = "field")]
pub mod field;
