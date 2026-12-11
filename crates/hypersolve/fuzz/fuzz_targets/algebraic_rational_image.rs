//! Check the pole diagnostic and completed integer-root images of linear rational
//! functions. Also exercise a direct rational image of the positive square root
//! of two with a quadratic denominator.
#![no_main]

#[path = "support/algebraic_rational_image.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [i16; 5]| workload::check(data));
