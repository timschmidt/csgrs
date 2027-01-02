//! Exercise the curve constructor catalog and its finite and mesh consumers.
//! The first byte selects one of 31 cases modulo 31 and the construction and
//! downstream policy by parity. Every successful construction requires
//! a certified receipt in strict mode. Adding 31 switches
//! policy while preserving the tag.
//! Cyclic input supplies dimensions, controls and discrete shape parameters.
//! Some cases deliberately pass invalid parameters through to the constructor.
//!
//! A rejected profile ends the case. For a region, try finite profiles,
//! surface triangulation and unit extrusion independently. Empty regions
//! must complete all three and still reject zero-height extrusion.
//! Tag 27 checks rejection of an open cubic before closing its control
//! net and checking any available integral. Tag 28 requires a typed error
//! for degree zero or four and a certified clamped spline for degrees
//! one through three. Finite projection can fail independently.
//! Check local mesh receipts separately from analytic fidelity.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    let _ = csgrs_fuzz::catalog::check_catalog(bytes);
});
