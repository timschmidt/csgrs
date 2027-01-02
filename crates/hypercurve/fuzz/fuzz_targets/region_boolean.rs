//! Check four regularized Booleans and their operands against exact local
//! occupancy, including coincident sides and vertex contacts. The first ten
//! bytes encode two rectangles and a query. Check global emptiness and
//! reuse empty results in union. Coordinates are centered at 128
//! and side lengths are one plus the byte modulo 32. Shorter inputs return.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

/// Compare local sector occupancy and global emptiness with the deterministic fixtures.
#[path = "../../tests/support/rectangle_boolean.rs"]
mod rectangle_boolean;

use hypercurve::PredicatePolicy;
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    if let Some(bytes) = data.first_chunk() {
        rectangle_boolean::check_rectangles(*bytes, PredicatePolicy::STRICT);
    }
});
