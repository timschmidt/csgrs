//! For each UTF-8 input accepted as a Rational, require the Real parser to
//! accept it with exactly the same value. Invalid UTF-8 ends the case.
//! Promoted benchmark rationals additionally round-trip through default Display.
//! When the scalar literal and report grammars both accept the input, require
//! equal exact values. Real-only syntax and parse error variants are outside
//! these comparisons.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use hyperreal::{Rational, Real};
use libfuzzer_sys::fuzz_target;

#[path = "../../benches/support/promoted_rational.rs"]
mod promoted_rational;

fuzz_target!(|data: &[u8]| {
    let Ok(text) = core::str::from_utf8(data) else {
        return;
    };

    let rational = text.parse::<Rational>();
    let real = text.parse::<Real>();

    if let Some(reported) = promoted_rational::parse(text) {
        assert_eq!(
            promoted_rational::parse(&reported.to_string()).as_ref(),
            Some(&reported)
        );
        if let Ok(literal) = &rational {
            assert_eq!(&reported, literal);
        }
    }

    if let Ok(rational) = rational {
        assert_eq!(real.expect("Real accepts every Rational literal"), rational);
    }
});
