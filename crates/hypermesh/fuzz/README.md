# Hypermesh fuzzing

The targets construct bounded exact-real geometry across rational and symbolic
Hyperreal representations. Primitive floats are not used to choose topology.
Every target supplies an explicit `APPROXIMATE_512` `MeshContext`.
Rectangle intersections also run under `STRICT`. The integer BVH and
polygon fixtures require certified decisions even when a terminal is allowed.

`bvh_queries` compares source indices, exact extrema and ordered box
callbacks with the decoded integer origins. Self-queries include every
diagonal entry and both directions of each closed-box overlap. These are
broad-phase hits. The point checks cover a mismatched query length and
in-place moves across the indexed plane.

`polygon_predicates` checks the side, exact oriented cycles and source
labels of triangle and rectangle clips. A cut through the whole face
keeps it on the left. A point or line alone cannot form a polygon.
Rectangle contact checks distinguish disjoint, point, segment and area
results. Only the point and segment results supply contact coordinates.

`mesh_and_hull` checks the exact rejection for an extra face on a closed
tetrahedron, including geometric duplicates and out-of-range indices. Every
point cloud includes an affinely independent seed. Ordinary and retained-fact
hulls must complete with certified receipts, enclose every input point with
outward supporting faces, and cover the boundary once. The same integer
coordinates supply exactly representable GPU rows, so the target checks the
values in both layouts and precisions and the error for an invalid index.
Run its permanent regressions with
`cargo test --manifest-path fuzz/Cargo.toml --bin mesh_and_hull` from the
Hypermesh crate directory. Add `--release` and pass `-- --include-ignored`
to exhaust all 118,336 soup mutations as well.

The Boolean suite is split by purpose:

- `boolean_pipeline` requires supported boxes, tetrahedra, octahedra,
  subdivided surfaces, disconnected components, and variadic inputs to
  succeed through the canonical `boolean` entry point. It checks every
  operation, shared multi-expression programs, retained-native versus raw
  views, closure, winding evidence, operand-order invariance, duplicate-input
  identities, and the absence of degenerate or exact duplicate triangles.
  Rational inputs must complete with certified receipts. For comparisons
  between calls, it checks exterior membership and the exact oriented
  boundary on each supporting plane, allowing different triangulations.
  It compares all four shared roots to separate operations and the unbounded
  complement to the reversed union boundary. Materialized nonempty roots are
  reused in a unary union. Empty roots must materialize with no positions.
  Mode 3 compares a fresh pair decoded after the initial operands and
  optional shell. With three initial operands and an extra shell, the
  48-byte input leaves three bytes for the last polyhedron. The decoder
  supplies zeros for its remaining five bytes.
- `boolean_box_oracle` checks one through four integer boxes. For every
  requested root it compares signed volume with occupied grid cells and
  checks the oriented boundary against a weighted sum of at most fifteen
  box intersections. This catches misplaced faces even when volumes agree.
  It also checks bounded exterior, empty boundaries and certified receipts
  for raw and retained-native views, including the shared four-root program.
- `boolean_input_validation` mutates valid closed meshes into empty,
  out-of-range, degenerate, open, and non-PWN inputs and requires the public
  APIs to return the documented error. It also checks the typed reason
  for a missing root list, invalid operand, self-reference or absent root.
- `boolean_hyperreal_representations` constructs coordinates from every public
  Hyperreal `StructuralKind`: exact rational, pi-like, exp-like, sqrt-like,
  log-like, exact trigonometric, product-constant, and opaque computable. It
  translates two side-three cubes by the same scalar on every axis. The
  second cube also moves by an integer from −4 to 4 on each axis. The opaque
  fixture uses only the disjoint shift (4, 4, 4). Convex validation and every
  requested Boolean must return certified receipts. The target subtracts the
  known translation from each result vertex and requires an exact rational
  coordinate on each axis. It compares the oriented faces of every root with
  the boundary computed from the two box indicators and their intersection.
  This comparison permits different triangulations of the same face. A
  separate check compares signed world-coordinate volume with the expected
  volume using rational equality or certified enclosure containment.
- `boolean_transformations` applies transforms to neither input, the left input,
  the right input, or both inputs before the Boolean. Each input selects
  one of six families, covering identity, signed permutation, translation,
  diagonal affine, general affine, and a projective map with weight z + 32.
  The last map exercises Hyperlattice’s `General` fallback. Its authored
  determinant and positive weights determine the winding correction.
  The left and right transform classes and Hyperreal kinds are selected
  independently, giving the full class-by-class and kind-by-kind Cartesian
  products when both operands are transformed. Identity and signed
  permutations, whose coefficients are structurally fixed, are followed by a
  value-bearing translation. The target checks matrix classification,
  batch-versus-scalar point transformation, repaired winding, retained convex
  facts, canonical Boolean programs, closure, and exact volume agreement. All combinations may overlap.
  For rational transformed inputs the target requires certified convex checks
  and Boolean receipts and compares the signed sixfold volume of the selected
  root on two distinct paths. It also compares exterior truth and exact
  oriented boundaries across different triangulations. A regression pairs
  two disjoint projective images with equal volume.
  For symbolic transforms it checks one native
  operation, the batch boundary and propagation of terminal use. It accepts
  undecided predicates in those cases. A reported point at infinity or scalar
  construction failure on these bounded operands fails the fixture. A fixed
  projective reflection and shear by sqrt(2) must yield a certified empty
  intersection with a box outside its transformed z range.
  The harness selects `APPROXIMATE_512`. The `fuzz-bounded-campaign` feature
  enables a Hypermesh unit test of symbolic comparisons. The target uses the
  ordinary library predicate implementation.

The shared batch validator checks compact rows and source orientation signs,
checks edge balance, and runs the unique, nondegenerate triangle check under
the campaign policy. Errors from
supported inputs whose selected policy can decide every required predicate are
treated as fuzz failures rather than discarded.

Compile every target:

```sh
cargo check --manifest-path fuzz/Cargo.toml --bins
cargo test --manifest-path fuzz/Cargo.toml --bins
```

Run bounded smoke campaigns from the Hypermesh crate directory:

```sh
cargo +nightly fuzz run polygon_predicates --fuzz-dir fuzz -- -max_total_time=30
cargo +nightly fuzz run bvh_queries --fuzz-dir fuzz -- -max_total_time=30
cargo +nightly fuzz run mesh_and_hull --fuzz-dir fuzz -- -max_total_time=30
cargo +nightly fuzz run boolean_pipeline --fuzz-dir fuzz -- -max_total_time=30 -timeout=20
cargo +nightly fuzz run boolean_box_oracle --fuzz-dir fuzz -- -max_total_time=30 -timeout=10
cargo +nightly fuzz run boolean_input_validation --fuzz-dir fuzz -- -max_total_time=30
cargo +nightly fuzz run boolean_hyperreal_representations --fuzz-dir fuzz -- -max_total_time=30 -timeout=20
cargo +nightly fuzz run boolean_transformations --fuzz-dir fuzz -- -max_total_time=30 -timeout=20
```

The Boolean targets are intentionally separate because certified arrangement
construction is much more expensive than predicate, BVH, oracle, and
input-validation work. Run long campaigns for each target independently.
Minimize every crash and promote it to a deterministic regression test.

Named permanent inputs live under `fuzz/seeds`; the mutable libFuzzer working
corpus under `fuzz/corpus` remains ignored. The box-oracle seeds include the
edge-contact, vertex-contact, and face-tangent containment Boolean fixtures and
exercise the shared four-operation program. The transform seed
`boolean_transformations/max_api_selector` checks the distinct-path comparison
at selector byte 255. From the crate directory, run the fast regressions for
both box targets, the pipeline and transforms, or replay all 45,936 distinct
translated-box calls in release mode.

```sh
cargo test --manifest-path fuzz/Cargo.toml --bin boolean_pipeline --bin boolean_box_oracle --bin boolean_transformations --bin boolean_hyperreal_representations
cargo test --release --manifest-path fuzz/Cargo.toml --bin boolean_hyperreal_representations -- --ignored
```

Replay a named seed directly with libFuzzer:

```sh
cargo +nightly fuzz run boolean_box_oracle --fuzz-dir fuzz -- \
  fuzz/seeds/boolean_box_oracle/edge_touching_boxes -runs=1
```
