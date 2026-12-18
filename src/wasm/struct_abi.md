
## Generated WebAssembly conversions

The following traits are internal to wasm-bindgen 0.2.126. The binding
generator uses `WasmDescribe::describe` to record the exported class
name as a Rust struct. `WasmDescribeVector::describe_vector` describes
a vector of JavaScript references bearing that class name.

* `VectorIntoWasmAbi::vector_into_abi` consumes a boxed slice. It moves
  each Rust value into a JavaScript wrapper in order. Its `Abi` is the
  `IntoWasmAbi` representation of `Box<[JsValue]>`. The wrappers retain
  the native data without projecting coordinates.
* Unsafe `VectorFromWasmAbi::vector_from_abi` takes the corresponding
  `FromWasmAbi` representation of `Box<[JsValue]>` as its `Abi`.
  The generated glue must supply a live, owned array exactly once.
  Each wrapper must have the expected class and relinquish its native
  value without an outstanding borrow. Conversion consumes the wrappers
  in order and returns an owned boxed slice. A wrong type or conflicting
  borrow can throw after earlier elements have already moved.

These conversions allocate storage proportional to the element count.
They provide no additional geometry validation or certainty receipt.
