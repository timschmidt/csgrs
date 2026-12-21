# csgrs-wasm-docs

The `csgrs` WebAssembly bindings use this attribute during Rustdoc builds.
It asks wasm-bindgen's own generator for each class or numeric enum and
documents its descriptor and boxed-slice conversions. The explanations
cover the reviewed wasm-bindgen 0.2.126 generator. Other versions pass
through to the original attribute because tag conversion and array
ownership can change between releases.

## Example

Use the macro immediately above a bare `#[wasm_bindgen]` on a class with
private fields or an integer-tagged enum. The host program below needs
`csgrs-wasm-docs` 0.1 and `wasm-bindgen` 0.2.126. Run `cargo doc --no-deps`
to read the generated descriptions, including the safety contract on
`VectorFromWasmAbi::vector_from_abi`.

<!-- quickstart:start -->
```rust
//! Expose a two-state tag and inspect its native value without calling JavaScript.
use wasm_bindgen::prelude::wasm_bindgen;

/// Result of a completed comparison.
#[cfg_attr(doc, csgrs_wasm_docs::export)]
#[wasm_bindgen]
pub enum Comparison {
    /// The values agree.
    Equal,
    /// The values differ.
    Different,
}

/// Verify that both native alternatives have distinct discriminants.
fn main() {
    assert_ne!(Comparison::Equal as u32, Comparison::Different as u32);
}
```
<!-- quickstart:end -->

Run `cargo test --locked -p csgrs-wasm-docs` in the repository to exercise
the pinned generator. Changes to the six expected members require review.
The macro does not perform geometry operations or validate user data.
