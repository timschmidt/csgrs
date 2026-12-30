# JavaScript and TypeScript through WASM

The `wasm` feature exports native mesh, curve, point, vector, matrix, and plane
wrappers. `wasm-bindgen` generates their JavaScript and TypeScript declarations
from Rust; `bindings/js/csgrs.ts` is the separate native C-ABI loader adapter.

Build a browser package with the command in the [root README](../../readme.md).
Use a `wasm-bindgen-cli` version matching the `wasm-bindgen` entry in
`Cargo.lock`. The generated wrappers own native allocations. Call `free()`
when a wrapper is no longer needed; consuming methods such as `intoMesh()`,
`intoRegion()`, `intoPlane()`, and `intoMatrix()` already release their input
wrapper and transfer ownership to the returned wrapper.
The generated declarations also support `Symbol.dispose`; TypeScript clients
should include `ESNext.Disposable` in their `lib` setting.
Plain JavaScript records and typed arrays returned by export methods are not
native class wrappers and do not acquire a `free()` method.

## Profiles and sweep handles

`CurveRegionJs.fromRegionProfiles(profiles, approximate_512)` reads an
iterable of `RegionProfileInput` records. Supply one `material` ring and
an iterable of `holes` per record, using `[]` for no holes. Each ring
supplies vertices in traversal order. Each vertex must yield exactly two
finite numbers, X then Y. You may repeat the first vertex once to close
the ring. The native constructor adopts the exact binary64 coordinates
as new straight edges, validates the contours and determines ownership
across records. An empty input gives an empty region.

`region.toRegionProfiles(approximate_512)` returns a plain
`RegionProfilesResult`. Keep its `certainty` and `approximate512Consumed`
alongside `profiles`. These describe the native decisions. The display
step requests a chord error of `1e-3` and projects even straight edges
to binary64. The receipt cannot certify the topology of the rounded rings.
Reimport starts a new model without the original curves or their history.

`region.sweep(path, approximate_512)` consumes a JavaScript array of live,
distinct `Point3Js` handles in order. A failed initial reservation leaves
all handles usable. If entry *i* is unreadable, invalid or already consumed,
the handles before *i* have been transferred. A failure during native
modeling consumes the whole path. Use fresh handles for a retry.

Malformed coordinates and handles throw `invalid_input`. The binding
reserves native row storage before reading each array and checks growth
as other iterables yield. An unrepresentable capacity throws
`resource_exhausted` and a refused reservation throws `resource_unavailable`.
These checks leave host allocation, scalar internals and iterator work
unbounded.

## Passing counts

Pass a finite integer from 0 through 4,294,967,295 for subdivision levels,
segments, stacks, sides, star points, extrusion slices and Minkowski limits.
The binding checks the JavaScript number before integer conversion, even
for empty geometry. For example, `mesh.subdivide(1.5)` and
`mesh.subdivide(2 ** 32 + 1)` both throw `GeometryError` with
`code === "invalid_input"`. The diagnostic names the argument.

Operation limits still apply. Subdivision requires at least one level,
and a circle needs at least three segments even at zero radius. Passing
the integer check gives no allocation or completion guarantee. For
example, `subdivide(0xffffffff)` preserves an empty mesh and reports
`resource_exhausted` for a cube because the triangle count overflows.
For `fromArrays`, validate index values before constructing a `Uint32Array`.
The binding sees only the integers already stored in the array.

## Indexed mesh arrays

`MeshJs.fromArrays(positions, indices)` borrows a live `Float64Array`
of XYZ triples and a live `Uint32Array` of zero-based triangle triples.
Subarrays are valid. Keep both views stable during the call. The importer
uses their actual lengths, including for views from another realm. It
rejects ordinary arrays, detached views, other element types, incomplete
triples, nonfinite coordinates and missing vertices with `invalid_input`.
It adopts the binary64 values exactly and starts a new model with
untracked history. An open surface, a degenerate triangle or unused
positions can be stored. Only two empty tables give the canonical
empty mesh.

`mesh.toArrays()` returns a `MeshDisplayArrays` snapshot. Each typed
array is independently writable after the mesh is freed. You can also
request one channel at a time.

- `positions()` copies all XYZ rows, including unused positions. A
  coordinate can round or underflow. NaN marks an unavailable finite view.
- `indices()` copies the oriented triangle triples and checks every index.
- `normals()` sums projected unit normals with equal weight per incident
  face and normalizes the sum in binary64. A proved zero cross product
  contributes nothing. Unused vertices and cancelling sums stay zero.
  An undecided face direction or scalar failure throws.

`region.toArrays(approximate_512)` returns `RegionDisplayArrays` with
zero Z coordinates, positive unit Z normals and a local triangulation
receipt. Check the receipt before using the result. Neither display
format certifies topology after rounding. Keep the original geometry
and construction receipts for subsequent modeling.

Native staging tables report `resource_exhausted` for size overflow
and `resource_unavailable` for refused reservations. The mesh takes ownership
of exact-capacity row buffers without a second full copy. Exporting a
channel still requires room for its own table. A refused export leaves
the mesh available for another operation. Host arrays, scalar storage,
shared headers and construction facts can still exhaust memory.

## Certainty and query status

Completed receipt-bearing results expose `certainty` as `GeometryCertaintyJs`;
methods returning only geometry do not automatically supply a separate receipt:

- `Certified`: every decision covered by this operation receipt was certified.
- `Approximate512Consumed`: a decision used the explicitly authorized
  512-bit terminal. Merely requesting approximate policy does not set this.

The existing `approximate512Consumed` Boolean remains available. Read a
result's receipt before consuming its wrapper. A mesh, curve, plane, or matrix
returned by a consuming method is the native value; keep the receipt alongside
it when passing the operation's evidence to another consumer. Certainty
describes predicate decisions, not the fidelity of `f64` display buffers.
Curve `toArrays` and `toRegionProfiles` also return the named `certainty` field.
Their projected records omit source history; `toRegionProfiles` also omits the
native chord-error metadata. A locally certified export is not a certificate of
post-projection topology or exact replay of the source curves.

Read mesh `constructionEvidence` separately for inherited history, projection,
sampling and buffer-change flags. Missing history is not certified by a false
`approximate512Consumed` flag. The evidence getter returns another owned wrapper
to free; its summary is not a replayable proof or an analytic fidelity bound.

Pass a final policy flag to the static `CurveRegionJs` constructors
`square`, `rectangle`, `circle`, `ellipse`, `rightTriangle`, `regularNgon`,
`star`, `teardrop`, `egg` and `heart`. The same flag applies to `transform(matrix, flag)`,
`translate(x, y, flag)`, `scale(x, y, flag)`, and `rotate(degrees, flag)`.
Use `false` for strict decisions or `true` to allow the 512-bit terminal.
Each returns a `CurveRegionResultJs`. Read its certainty before calling
`intoRegion()`, which consumes the result. Free an unused result directly.
Retain earlier receipts alongside the native region.

```ts
const squareResult = CurveRegionJs.square(2, false);
const squareReceipt = squareResult.certainty;
const square = squareResult.intoRegion();
try {
  const scaled = square.scale(-2, 3, false);
  const transformReceipt = scaled.certainty;
  const reflected = scaled.intoRegion();
  try {
    const box = reflected.boundingBox(false);
    try {
      console.log(transformReceipt, box.certainty, box.isEmpty);
    } finally {
      box.free();
    }
  } finally {
    reflected.free();
  }
} finally {
  square.free();
}
```

`CurveRegionJs.boundingBox(flag)` and `MeshJs.boundingBoxWithContext(flag)`
return a receipt with `isEmpty` and optional `min` and
`max` points. Empty geometry has `isEmpty === true` and `undefined` endpoints;
its query still carries certainty. A point at the origin has nonempty, zero-size
bounds. `MeshJs.boundingBox()` returns `undefined` for empty geometry. Bounds
and positioning failures throw a `GeometryError` whose `code` retains the native
failure category. Each `min`/`max` getter clones an endpoint into a new wrapper;
retain and free each returned wrapper, including repeated getter results. Numeric
point getters are lossy views, and approximate bounds selection is not a proved
outward enclosure. The bounds receipt does not carry the source mesh's history.

`classifyXY` and `containsPointWithContext` return a
`GeometryBoolResultJs`. Its `status` distinguishes:

| Status | `value` | `certainty` | `reason` |
| --- | --- | --- | --- |
| `Decided` | `true` or `false` | Named receipt | `undefined` |
| `Boundary` | `undefined` | Named receipt | `undefined` |
| `Uncertain` (curve) | `undefined` | `undefined` | Diagnostic string |
| `Unknown` (mesh) | `undefined` | `undefined` | Diagnostic string |

Pass `false` for strict classification or `true` to permit the 512-bit
terminal. Check the status before using the value. Curve boundaries carry
certainty even though they have no Boolean value. Canonical empty regions
classify outside. If emptiness depends on approximate topology, a strict
query can be `Uncertain`. Invalid coordinates, unavailable storage, exhausted
budgets and unsupported operations throw `GeometryError`.

Mesh membership uses strict solid containment. A point on the mesh surface
is a decided `false`, matching the native Hypermesh contract.

```ts
import { CurveRegionJs, GeometryQueryStatusJs } from "./pkg/csgrs";

const regionResult = CurveRegionJs.square(1, false);
const regionReceipt = regionResult.certainty;
const region = regionResult.intoRegion();
const query = region.classifyXY(0, 0.5, false);
try {
  switch (query.status) {
    case GeometryQueryStatusJs.Decided:
      console.log(query.value, query.certainty);
      break;
    case GeometryQueryStatusJs.Boundary:
      console.log("boundary", query.certainty);
      break;
    case GeometryQueryStatusJs.Uncertain:
    case GeometryQueryStatusJs.Unknown:
      console.log("unresolved", query.reason);
      break;
  }
} finally {
  query.free();
  region.free();
}
```

## Handling geometry errors

Modeling failures throw an ordinary JavaScript `Error` named
`GeometryError`. The generated TypeScript type is `GeometryValidationError`.
Use `code` to choose a recovery action and `message` for display. The error
is owned by JavaScript and remains usable after the inputs are freed.
STL failures have a separate `GeometryIoError` type. A construction
failure during import carries its geometry error in `cause`.

For example, `PlaneJs.FromNormalWithContext(normal, offset, true)`
can fail in several ways.

| Observation | Meaning |
| --- | --- |
| `code === "invalid_input"` | The normal is certified zero or the offset is nonfinite. The normal is checked first. |
| `code === "undecided"` | The operation could not establish a valid normal. Keep the original vector for a later decision. |
| Own field `approximate512Consumed === true` | A terminal zero prevented construction. It cannot prove that the vector is zero. |

The same distinction applies to collinearity in `FromPointsWithContext`.
The terminal flag is optional on errors. Its absence alone supplies no
proof. Pass native points and vectors directly to preserve their exact
components. Numeric getters and the quaternion from `rotationBetween`
are potentially rounded views.

## Reproduce the boundary checks

With `wasm32-unknown-unknown`, the matching `wasm-bindgen` CLI, and Node.js
installed, install the locked TypeScript compiler and run:

```sh
npm ci --ignore-scripts --no-audit --no-fund --prefix tests/wasm
bash scripts/test-wasm-bindings.sh
cargo test --locked --no-default-features --features wasm --test wasm_certainty
```

The script builds the locked WASM artifact, generates Node.js bindings,
exercises geometry/receipt/invalid-input behavior, and checks a client against
the generated declarations. It also compiles/runs format, error and construction
history clients. Native Rust tests additionally construct exact
undecidable scalar expressions, checking strict/approximate/strict query
replay without inventing a float representation of those expressions.
The script supports `WASM_BINDGEN` and `TSC` overrides, verifies the bindgen CLI
version and stops at the first failed command; it installs no tools itself.
