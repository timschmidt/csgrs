//! Verus entry point: imports the production kernels without copying bodies.
#![feature(proc_macro_hygiene)]

/// Check the same pure arithmetic kernels imported by the production crate.
#[path = "../src/verified/mod.rs"]
mod verified;

/// Model signed fractions over unbounded integers and relate operations through rational equivalence.
mod rational_model;
/// Specify rational binary scales, bit lengths and binade certificates for magnitude planning.
mod magnitude_model;
/// Connect leading-zero counts and word slices to the mathematical bit-length specification.
mod bit_length_model;
/// Prove integer rounding and coarsening bounds for binary approximation grids.
mod integer_approximation_model;
/// Propagate operand error bounds through modeled real arithmetic, cache reuse and predicates.
mod real_approximation_model;
/// Import production bound operations and prove their meaning conditional on valid input facts.
mod computable_bounds;
/// Check the production cache codecs and their mathematical encoding and decoding properties.
mod computable_cache;

/// Share the production structural fact types required by the bound and cache proofs.
#[path = "../src/structural.rs"]
mod structural;
