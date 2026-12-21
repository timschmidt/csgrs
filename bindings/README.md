# csgrs language bindings

Native language bindings sit above `csgrs-ffi`; geometry remains in the shared
Rust adapters and kernels:

- Rust users choose exact core types or the namespaced `csgrs::adapter` scalar
  families from the same crate.
- C users include [`crates/csgrs-ffi/include/csgrs.h`](../crates/csgrs-ffi/include/csgrs.h) and link
  `csgrs-ffi`.
- C++ uses `cpp/csgrs.hpp`, a RAII wrapper over the C ABI.
- Python uses `python/csgrs.py`, a `ctypes` wrapper over the C ABI.
- Go uses `go/csgrs.go`, a `cgo` wrapper over the C ABI.
- JavaScript/TypeScript uses `js/csgrs.ts`, a typed wrapper around a native
  loader that exposes the C ABI operation names.

Browser and Node.js consumers can instead use the generated
[WebAssembly bindings](js/WASM.md), with named certainty receipts and explicit
point-query status. These wrappers are generated directly from the `wasm`
feature and do not require a C-ABI loader.

The native interfaces name four boundary scalar families:

- `f32`
- `f64`
- `i128`
- `real`

These labels do not establish identical operation coverage, input coercion or
ownership across wrappers. WASM has its own generated API, not this four-family
native-loader surface.

| Native wrapper | Current lifetime and conversion limits |
| --- | --- |
| C++ | Geometry/scalars use RAII. Exported buffers and real-valued bounds require manual native frees; copying their records does not duplicate ownership. |
| Python | Handles and buffers have best-effort finalizers. Call `close()` on real bounds. Integer scalars and matrix words are checked before packing. Direct ctypes field writes can still wrap. |
| Go | Owners require explicit release. Never copy owning structs. Aliased C fields remain unexported. Use `TakeAabb3Real` to obtain exact coordinates. Several graphics/profile types still lack operation wrappers. |
| Native TypeScript | Call `free()` on each owner before replacing the loader. The consumer supplies marshalling, output slots, status/error translation and raw-buffer cleanup. |

Float egress is lossy and integer egress can fail. Native region profiles pass
through sampled binary64 points even in the real family; they are not exact curve
replay. The C ABI has no policy selector or separate operation-local receipt.
Mesh construction history is queryable through C, C++ and Python, but does not
certify topology or fidelity; the current Go/native-TypeScript wrappers omit that
query. The generated WASM API exposes its own receipts and history accessors.

Add or rename operations in
`csgrs::adapter` first, mirror them in `csgrs-ffi`, then update the thin
language wrappers. Do not put geometry logic in language bindings.

## Build order

Build the ABI once before running native wrappers:

```sh
cargo build --release --manifest-path crates/csgrs-ffi/Cargo.toml
```

Then validate the wrapper you ship:

- C++: include `cpp/csgrs.hpp`, point the compiler at
  `crates/csgrs-ffi/include`, link `csgrs_ffi`, and compile a program that
  constructs and frees at least one object;
- Python: pass the library path to `load()` or set `CSGRS_LIBRARY`. Without
  either, the wrapper searches `target/release` and then the legacy
  `ffi/target/release` under the repository root. The first library with
  a configured diagnostic symbol stays cached. A failed load permits retry.
- Go: make the header and library visible to cgo, add the package to a Go
  module, and run `go test`;
- JavaScript/TypeScript: provide a native loader implementing the C ABI names
  consumed by `js/csgrs.ts` with its logical argument/return protocol, then run
  `tsc --noEmit` and a loader integration test. A raw symbol lookup alone is
  insufficient: the facade omits C output pointers and array lengths and expects
  decoded results rather than status integers.

Repository-level syntax checks that need no live native loader are:

```sh
python3 -m py_compile bindings/python/csgrs.py
c++ -std=c++17 -fsyntax-only -x c++ bindings/cpp/csgrs.hpp
tsc --noEmit --target ES2020 --strict bindings/js/csgrs.ts
```

The C header is the ABI authority. Language wrappers own lifetime convenience,
exceptions/results, and idiomatic naming only. Scalar conversion, Boolean
behavior, metadata rules, and topology stay in the Rust layers.

## Compatibility

### Native ownership

Successful real bounds exports own six scalar handles independently of the
source geometry. Empty results have no bounds to release. Never copy an
owning record, race cleanup with use or free a component separately.

- In Go, after checking the error from `BoundingBoxReal()`, use
  `defer csgrs.FreeAabb3Real(box)`. To keep exact coordinates, call
  `mins, maxs := csgrs.TakeAabb3Real(box)` on a present box and free each
  returned `*Real` after use. The transfer clears the original box, so the
  deferred release is harmless. Both helpers accept nil.
- In Python, use `try` and `finally` to call `box.close()` on a present
  result. Borrow its coordinates only while the box is live. When building
  vectors and matrices, pass `Real` objects to `RealFamily` to retain them
  through packing and calls. If you supply raw pointers, keep the original
  owners alive yourself.
- In native TypeScript, `loadCsgrs` rejects a different loader during
  dispatch or while a wrapper is live. Losing an owner without calling
  `free()` leaves the loader pinned. A release attempt consumes the handle
  even when cleanup throws, since native storage might already be gone.
  Repeated release is harmless. Raw outputs follow the loader's own
  cleanup rules and do not prevent replacement.

### Counts and integer inputs

Pass nonnegative integers that fit the target C `size_t` for sample counts
and face indices. An invalid count representation fails with validation
category 4, including on empty input. The native operation still checks
minima, index bounds, capacity and topology. For example, a negative
segment count fails validation while a sphere with `SIZE_MAX` segments
and two stacks reports resource exhaustion (6).

- Python accepts the integer index protocol for counts and indices.
  Use `I128.from_int` for a checked signed 128-bit record or
  `Real.from_i128` for an exact scalar. Integer geometry and
  `I128Family.matrix4` reject lost fractions and overflow with
  `CsgrsError.status == 3`. Matrix word pairs use signed high and
  unsigned low 64-bit integers.
- C++ checks arithmetic arguments to the mesh and region count methods.
  The raw C functions, trait methods and index vectors receive values
  already converted to `std::size_t`. Check the source before such casts.
- Go checks signed counts before cgo conversion and returns a nil owner
  with `*StatusError` for invalid input.
- Native TypeScript loaders targeting 32-bit `size_t` should declare
  `readonly sizeTBits = 32 as const`. The default check admits integral
  JavaScript numbers below 2^64. The loader must enforce its actual width.
  A local count or index conversion failure throws a `RangeError` with
  `status === 4`. The check sees the number already stored in JavaScript.
  Stay within `Number.MAX_SAFE_INTEGER` when consecutive integers must
  remain distinct.

### Geometry and diagnostics

Planar transforms share the native matrix contract. A matrix must act as a
nonsingular affine map on the XY plane, preserve that plane, and have constant
nonzero homogeneous weight; the weight is divided out. Perspective and
out-of-plane maps return `UNSUPPORTED` (7); constant zero weight with a nonzero
coordinate image returns `UNBOUNDED` (9); singular planar maps or an all-zero
homogeneous image return `VALIDATION_FAILED` (4).
Unresolved predicates remain `PREDICATE_UNDECIDED` (5), with native diagnostic text.
These checks also apply to empty regions. C++/Python exceptions and Go errors
retain the C status. Scalar conversion still has its own failure category.
Go pins the goroutine to one OS thread until it has copied the native
error text. The returned `StatusError` owns that copy.

Three-component planar transform methods validate every component and
preserve its meaning. Nonzero Z translation and rotations leaving the XY plane
are rejected. Z scale has no effect on XY geometry. Plane-preserving X/Y
half-turns perform their actual reflections; rotation order is X, then Y, then Z.
WASM transforms expose matching `GeometryError.code`
categories. Strict WASM membership returns no value only at a proved boundary;
an undecided query throws `GeometryError` with code `undecided`.

Planar square, rectangle, circle and polygon constructors preserve native
failure through C status codes, C++/Python exceptions and Go errors. Negative
dimensions, invalid resolutions and malformed polygon rings do not publish
empty model handles. A certified zero-size primitive is successful empty
geometry after every argument has been checked. WASM's corresponding
constructors (also ellipse, right triangle, regular polygon, ring and crescent)
throw `GeometryError` with a machine-readable `code`.

Bounds are optional. The C ABI returns `CSGRS_STATUS_NO_BOUNDS` (10) for a
completed empty query and leaves the output record untouched. C++ returns
`std::optional`, Python returns `None`, and Go returns a nil bounds pointer with
a nil error. Nonempty results use the selected family coordinates. Invalid
input and unresolved predicates remain errors. Go's `StatusError` retains the
numeric status and message. Check the bounds pointer
before dereferencing it. Native JavaScript loaders must map `NO_BOUNDS`
to absence and preserve all other status categories; the loader implementation
is supplied by the consumer and is not included here.

Mesh union, difference, intersection and xor preserve native failure categories
through C status codes, C++/Python exceptions and Go errors. An undecided
Boolean returns `PREDICATE_UNDECIDED` (5). Invalid input reports
`VALIDATION_FAILED` (4), including malformed operands paired with empty geometry.
Failed operations publish no model handle.

Curve Booleans, revolve and profile extraction preserve the same native
categories. Undecided curve operations report status (5);
invalid parameters and non-finite profile projections remain (4). C++ and
Python expose those statuses with diagnostic text. Failures leave
output handles and profile records untouched. Rust scalar adapters retain
`AdapterError::Construction` and its native cause instead of a string-only
`AdapterError::Validation`.

Polyhedron construction and graphics export also preserve native failure
categories. Undecided triangulation or normal certification reports (5);
malformed rings, invalid indices and proven degenerate normals report (4).
Failures leave output handles and graphics records untouched. Successful empty
exports contain zero vertices and indices. Rust point-transform adapters retain their
original `hyperreal::Problem` through `AdapterError::Hyperreal`.

Opaque handles may cross only the ABI version that created them. Callers must
use the matching free function, must not mix scalar families, and must copy any
borrowed last-error text before another ABI call. The wrappers are currently
developed with the repository and do not promise independent semantic
versioning.

All binding code follows the CSGRS MIT license.
