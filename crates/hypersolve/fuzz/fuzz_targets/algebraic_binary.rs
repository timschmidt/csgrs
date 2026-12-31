//! Check arithmetic on positive roots of x² − a and x² − b selected in (1, 8].
//! The broad intervals can also contain other resultant roots. Require a
//! non-isolating diagnostic in those cases and verify every isolated image.
//!
//! The adapter requires 3 bytes for `[u8; 3]`. The locked array decoder then replaces the
//! last element from the next byte, filling missing bytes with zero.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: [u8; 3]) -> ()`")]
#![no_main]

#[path = "../../tests/support/represented_roots.rs"]
mod represented_roots;
#[path = "support/algebraic_binary.rs"]
mod workload;

libfuzzer_sys::fuzz_target!(|data: [u8; 3]| workload::check(data));
