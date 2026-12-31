//! Fuzz lattice consumption of 22 fixed scalar recipes and four opaque graph recipes.
//!
//! The fixed recipe list asserts its ordered eight public StructuralKind categories;
//! it does not inspect distinct private class tags or prove an exhaustive inventory.
//! Four opaque recipes are appended, then all 26 values are multiplied by a nonzero
//! input integer. Kind assertions occur before scaling. Each iteration selects one
//! partner by a stride modulo 26; varying stride makes ordered pairs reachable but
//! does not establish that a campaign visits every pair.
//!
//! The callback covers scalar, complex, vector, point, matrix, and homogeneous-plane
//! constructions. Some outcomes are discarded. The consistency check rejects a
//! certified inequality or nonzero difference. Only two undecided predicates
//! permit an enclosure overlap check at -128. Overlap does not prove equality.
//! Thus a passing target does not establish exact operation closure or source fidelity.
//!
//! Recursive graph updates are limited to 1–8, but exponential/square compositions
//! can grow rapidly. No total-work, coefficient-size, memory, or cancellation budget
//! is enforced. Expect calls can panic on construction/enclosure failure. The derived
//! Input decoder has an eight-byte lower size hint. The typed libFuzzer
//! macro rejects shorter inputs before calling the body. Unit tests call
//! the shared body directly without the generated entry points.
#![cfg_attr(all(doc, not(test)), doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    all(doc, not(test)),
    doc = "\n\n`fn __libfuzzer_sys_run(input: representation_fuzz::Input) -> ()`"
)]
#![cfg_attr(not(test), no_main)]

#[cfg(not(test))]
use libfuzzer_sys::fuzz_target;

#[path = "../../../hyperreal/tests/support/representation_checks.rs"]
mod representation_checks;
#[path = "../../tests/support/representation_fuzz.rs"]
mod representation_fuzz;
#[path = "../../../hyperreal/tests/support/representations.rs"]
mod representations;

#[cfg(not(test))]
fuzz_target!(|input: representation_fuzz::Input| {
    representation_fuzz::exercise(input);
});

/// Check the standalone decoder's minimum size and the rotation byte
/// before running a wraparound pair through the shared callback.
#[test]
fn replay_rotation() {
    use arbitrary::{Arbitrary, Unstructured};
    use representation_fuzz::Input;

    let bytes = [255, 17, 0, 6, 25, 1, 2, 3];
    assert_eq!(Input::size_hint(0).0, bytes.len());
    let input = Input::arbitrary_take_rest(Unstructured::new(&bytes)).unwrap();
    assert_eq!(input.representation_stride, 25);
    representation_fuzz::exercise(input);
}
