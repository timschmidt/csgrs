//! Compile the same expansions as Rustdoc, including wasm32-only imports and exports.
//! Run the assertion on the host without calling JavaScript.

use wasm_bindgen::prelude::wasm_bindgen;

/// Exercise the class derive with private native storage.
#[csgrs_wasm_docs::export]
#[wasm_bindgen]
pub struct Counter {
    /// Value retained without projection.
    value: u32,
}

#[wasm_bindgen]
impl Counter {
    /// Return the retained integer through a regular binding method.
    pub fn value(&self) -> u32 {
        self.value
    }
}

/// Exercise the numeric enum branch independently of the class derive.
#[csgrs_wasm_docs::export]
#[wasm_bindgen]
pub enum State {
    /// Initial state.
    Idle,
    /// State after a change.
    Changed,
}

/// Require generated type descriptors and both conversion directions.
#[test]
fn both_binding_families_keep_their_conversion_traits() {
    use wasm_bindgen::convert::{VectorFromWasmAbi, VectorIntoWasmAbi};
    use wasm_bindgen::describe::{WasmDescribe, WasmDescribeVector};

    /// The bound must hold even when the conversion bodies are never executed.
    fn check<T: WasmDescribe + WasmDescribeVector + VectorFromWasmAbi + VectorIntoWasmAbi>() {}
    check::<Counter>();
    check::<State>();
    assert_eq!(Counter { value: 42 }.value(), 42);
}
