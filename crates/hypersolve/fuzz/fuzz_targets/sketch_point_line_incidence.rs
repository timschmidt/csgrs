//! Exercise planar and projected supporting-line incidence on exact integer data, including
//! collapsed directions, off-line queries and operands with the wrong dimension.
#![no_main]

#[path = "support/sketch_point_line_incidence.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: &[u8]| {
    if let Some(input) = data.first_chunk() {
        workload::check(input);
    }
});
