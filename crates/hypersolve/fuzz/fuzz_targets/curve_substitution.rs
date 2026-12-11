//! Check degree-one Bézier and clamped spline conversions in Cartesian and
//! homogeneous coordinates. For the rational parabola, clearing 1 + t in the
//! height equation gives the expected resultant t² − ht − h.
#![no_main]

#[path = "support/curve_substitution.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 4]| workload::check(data));
