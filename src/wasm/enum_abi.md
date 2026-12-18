
## Generated WebAssembly conversions

The following traits are internal to wasm-bindgen 0.2.126. The binding
generator uses `WasmDescribe::describe` to record the enum name and the
unused discriminant reserved for absence. `WasmDescribeVector::describe_vector`
describes a vector of JavaScript values.

* `VectorIntoWasmAbi::vector_into_abi` consumes a boxed slice and converts
  each discriminant to a JavaScript number in order. Its `Abi` is the
  `IntoWasmAbi` representation of `Box<[JsValue]>`.
* Unsafe `VectorFromWasmAbi::vector_from_abi` takes the corresponding
  `FromWasmAbi` representation of `Box<[JsValue]>` as its `Abi`.
  The generated glue must supply a live, owned array exactly once.
  For each number the binding casts to the underlying integer before
  matching a variant. Fractions can therefore truncate to a valid tag.
  A non-number or unmatched tag throws during conversion.

Both directions allocate storage proportional to the element count.
A numeric tag alone cannot establish a geometry result or its certainty.
