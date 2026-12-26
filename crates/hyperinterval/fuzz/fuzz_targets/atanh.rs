//! Probe both open atanh poles with signed offsets around -1, zero and 1 on
//! grids with up to 60 fractional bits. The oracle checks domain coverage,
//! finite or unbounded range shape and outward finite endpoint bounds using
//! directed 512-bit MPFR. Output grid exponents range from -64 to 5.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    doc,
    doc = "\n\n`fn __libfuzzer_sys_run(data: (u8, i16, u8, i16, u8, u8)) -> ()`"
)]
#![no_main]

#[path = "../../tests/support/dyadic_oracle.rs"]
mod dyadic_oracle;
#[path = "../../../hyperreal/tests/support/mpfr.rs"]
mod mpfr_cache;
#[path = "../../tests/support/atanh_oracle.rs"]
mod oracle;
use dyadic_oracle::q;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: (u8, i16, u8, i16, u8, u8)| {
    let (left_anchor, left_offset, right_anchor, right_offset, scale, grid) = data;
    let fraction_bits = u32::from(scale % 61);
    let unit = 1_i64 << fraction_bits;
    let endpoint = |anchor: u8, offset: i16| {
        let center = match anchor % 3 {
            0 => -unit,
            1 => 0,
            _ => unit,
        };
        center + i64::from(offset)
    };
    let a = endpoint(left_anchor, left_offset);
    let b = endpoint(right_anchor, right_offset);
    oracle::verify(a.min(b), a.max(b), fraction_bits, 5 - i32::from(grid % 70));
});
