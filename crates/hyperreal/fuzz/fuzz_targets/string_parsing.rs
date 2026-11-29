//! For each UTF-8 input accepted as a Rational, require the Real parser to
//! accept it with exactly the same value. Invalid UTF-8 ends the case.
//! Real-only syntax and the reasons for parse failures are outside this check.

#![no_main]

use hyperreal::{Rational, Real};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|data: &[u8]| {
    let Ok(text) = core::str::from_utf8(data) else {
        return;
    };

    let rational = text.parse::<Rational>();
    let real = text.parse::<Real>();

    if let Ok(rational) = rational {
        assert_eq!(real.expect("Real accepts every Rational literal"), rational);
    }
});
