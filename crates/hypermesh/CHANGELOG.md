# Changelog

## [0.1.0] - Unreleased

- Keep [polygon box contacts](../../docs/MIGRATIONS.md#polygon-box-queries-2026-12-31)
  when a terminal comparison hides an extremum. Descend through
  inconclusive node tests and check hierarchy table reservations.

- Fix [point hierarchy queries](../../docs/MIGRATIONS.md#hypermesh-point-pruning-2026-12-31)
  that could skip or include entire groups after a terminal comparison
  selected an incorrect box extremum or plane corner.

- Name the [homogeneous plane form](../../docs/MIGRATIONS.md#hypermesh-plane-classifications-2026-12-31)
  explicitly. Axis splits now use policy decisions for symbolic components
  and propagate required sign and division errors. If the rational plane
  filter cache cannot grow, classification proceeds without retaining the
  new entry.

- Correct the [source of each reduced triangle](../../docs/MIGRATIONS.md#hypermesh-reduced-triangle-sources-2026-12-31)
  when a coplanar fan spans multiple input faces. Edge and vertex contacts
  alone no longer qualify a face.

- Identify malformed Boolean programs with typed node and output
  diagnostics. See the [program migration](../../docs/MIGRATIONS.md#hypermesh-boolean-program-diagnostics-2026-12-31).

- Preserve the decision and scalar errors when constructing a crossing
  of projected face constraints. A determinant judged zero by an
  approximate terminal now stops the split as `PredicateUndecided`.

- Recognize shared rational scales between original triangle normals
  for exact zero and π dihedral angles after checked normalization.
- Validate all source indices before subdivision. Check output size
  before splitting and preserve working buffer reservation failures.
- Distinguish inconsistent contacts, scalar failures and unresolved
  normal signs. See the [mesh error migration](../../docs/MIGRATIONS.md#mesh-construction-failures-and-normal-angles-2026-12-21).

- Keep unresolved predicate requests in mesh decisions, including
  projected triangulations and hull construction. See the
  [error migration](../../docs/MIGRATIONS.md#predicate-refinement-diagnostics-2026-12-21).
- Correct the messages for empty input and mismatched point counts
  when constructing a hull from points and retained coordinate identities.

- Complete strict [symbolic point contact](FUTURE_WORK.md#coordinate-drop-projection-and-symbolic-point-contact)
  by trying later projection axes, testing all source faces when winding
  bounds are undecided and retaining source corner incidence until clipping
  changes the boundary. Approximate results keep their certainty receipts.

- Use `TriangleMesh::has_paired_indexed_edges` for opposite indexed edge
  uses and `TriangleMesh::has_paired_geometric_edges` for geometric pairing
  with unique nondegenerate faces. Neither checks vertex links or embedding.
  The indexed query reports invalid references and edge table storage errors.
  See the
  [edge pairing migration](../../docs/MIGRATIONS.md#mesh-edge-pairing-2026-12-21).

- Keep scalar causes when lifting face crossings and report subdivision
  storage failures. See the [face migration](../../docs/MIGRATIONS.md#hypermesh-face-subdivision-2026-12-17).
- Return storage errors during cell classification and winding queries.
  See the [winding migration](../../docs/MIGRATIONS.md#hypermesh-cell-winding-storage-2026-12-17).
- Preserve allocation failures in radial ring assembly before joining
  sheet sides. See the [radial migration](../../docs/MIGRATIONS.md#hypermesh-radial-scratch-storage-2026-12-17).
- Validate facet winding rows and triangle ranges before use and preserve
  storage failures in facet assembly. See the
  [facet migration](../../docs/MIGRATIONS.md#hypermesh-facet-assembly-2026-12-17).
- Return storage errors for face contacts and cuts during corefinement.
  See the [storage migration](../../docs/MIGRATIONS.md#hypermesh-corefinement-storage-2026-12-17).
- Keep the scalar cause of a failed segment-plane interpolation. See the
  [crossing migration](../../docs/MIGRATIONS.md#hypermesh-segment-plane-interpolation-2026-12-17).
- Preserve reservation failures in polygon intersection work buffers.
  See the [storage migration](../../docs/MIGRATIONS.md#hypermesh-polygon-intersection-storage-2026-12-17).
- Preserve allocation failures during pairwise intersection graph
  construction. See the [storage migration](../../docs/MIGRATIONS.md#hypermesh-intersection-graph-storage-2026-12-17).
- Preserve native reservation errors in source plane classification and
  planar reduction. See the [storage migration](../../docs/MIGRATIONS.md#hypermesh-planar-reduction-storage-2026-12-17).

- Report geometric face-index allocation failures from triangle uniqueness
  and geometric manifold queries. See the
  [storage migration](../../docs/MIGRATIONS.md#hypermesh-geometric-face-index-storage-2026-12-12).
- Preserve allocation failures while preparing source predicate queries for
  polygon soups. See the [storage migration](../../docs/MIGRATIONS.md#hypermesh-source-predicate-query-storage-2026-12-12).
- Require complementary triangles on each face before recognizing a box and
  reusing its closure. See the [box migration](../../docs/MIGRATIONS.md#hypermesh-box-face-recognition-2026-12-12).
- Distinguish an undecided homogeneous weight or direction, a null tuple,
  a point at infinity and an affine scalar failure. See the
  [projective migration](../../docs/MIGRATIONS.md#hypermesh-homogeneous-point-failures-2026-12-12).
- Require a certified closed-edge parameter when a Surface Nets crossing uses
  approximate endpoint signs. See the
  [edge-crossing migration](../../docs/MIGRATIONS.md#qualified-surface-nets-edge-crossings-2026-12-11).
- Orient Surface Nets triangles in world space for reflected grids. Crossing
  division and table reservation errors retain their native causes. See the
  [sampled grid migration](../../docs/MIGRATIONS.md#sampled-grid-orientation-and-extraction-failures-2026-12-11).
- Reuse opposite signed heights to construct an exact transverse section when
  direct subtraction cannot establish the edge denominator. Scalar construction
  failures retain the edge indices and cause. Section tables report refused
  reservations. See the [migration](../../docs/MIGRATIONS.md#transverse-section-interpolation-and-storage-2026-12-11).
- Preserve closed horizontal sections when a walk encounters an attached open
  branch. The unused segments remain available as wires.
- Keep point indices consistent across allocation failure and retry. Preserve
  allocator errors in point interning, geometric canonicalization and directed
  edge counting. See the [migration](../../docs/MIGRATIONS.md#mesh-point-storage-and-branched-horizontal-sections-2026-12-11).

- Polygon-soup preparation reports face-table overflow and preserves the
  allocator cause on refused face, operand-fact, vertex-usage and winding
  tables. See the [storage migration](../../docs/MIGRATIONS.md#polygon-soup-storage-2026-12-11).

- GPU triangle assembly accepts loose size hints on short streams. Required
  exact and projected buffer reservations preserve native failure causes in
  [`GpuMeshError::BufferStorage`](../../docs/MIGRATIONS.md#gpu-output-buffer-storage-2026-12-11).

- Exact GPU export distinguishes a proved degenerate triangle
  (`GpuMeshError::TriangleNormalUnavailable`) from an undecided normal
  (`TriangleNormalUndecided`). `TriangleNormalFailed` exposes the original
  scalar arithmetic error through `std::error::Error::source`. Update exhaustive
  matches to handle these variants. `GpuMeshError` retains `Eq` through
  `hyperreal::Problem`. The export keeps its strict policy and exact output rows.

- Certify PWN closure directly when directed indexed edges balance, after the
  existing triangle validation. This admits closed components whose mutual
  coordinate equality is undecided. Geometric closure remains the fallback for
  separately indexed faces. See the
  [admission](../../docs/research/indexed-pwn-closure-2026-11-09.md).

- Make convex-hull eye scheduling independent of symbolic approximation caches.
  Equal rational scheduling scores use the least retained input index; symbolic
  inputs use input order. Exact visibility, source coordinates and typed failures
  stay authoritative. Hull rows/diagonals may change; see the
  [migration](../../docs/MIGRATIONS.md#cache-independent-convex-hull-scheduling-2026-11-04)
  and [qualification](PERFORMANCE.md#r30-cache-independent-hull-scheduling-2026-11-04).

Initial release.

Hypermesh provides exact Boolean operations on 3D triangle meshes for the
Hyper geometry stack. It validates finite, closed piecewise-winding-number
(PWN) meshes, builds one exact surface arrangement for all requested
expressions, and returns closure-certified triangle boundaries. Coordinates
remain `hyperreal::Real` values throughout; file formats and solid-modeling
grammar belong to adapters such as csgrs.

- `boolean` evaluates a `BooleanProgram`: one variadic union, intersection,
  difference, or symmetric difference, or a topologically ordered
  `BooleanExpression` program with several output roots. All roots share one
  set of intersections, cells, windings, and exact vertices in a
  `BooleanMeshBatch`.
- Every predicate-bearing operation takes a `MeshContext` with an explicit
  Hyperlimit `PredicatePolicy` (`STRICT` or `APPROXIMATE_512`). Results are
  `MeshOutcome<T>` values whose `MeshCertainty` reports whether the 512-bit
  approximate terminal decision was consumed.
- Disconnected, nested, coincident, balanced nonmanifold, and
  winding-multiplicity inputs are supported. Invalid indices, degenerate or
  open meshes, non-PWN input, malformed programs, policy-undecidable
  predicates, and invalid output are typed `HypermeshError` failures; empty
  results are valid.
- `BooleanMeshBatch::into_triangle_meshes` returns `UnboundedBooleanOutput`
  for results that contain the exterior (for example, from negation) instead
  of presenting them as finite solids.
- Boolean results can be fed into further Booleans. An unedited result
  retains that its triangles meet only in shared vertices or edges, so a later
  Boolean does not test it against itself; the published rows are the same as
  with the full self test. The fact keeps the certainty of the Boolean that
  built it: a `STRICT` Boolean uses it only when that Boolean was certified,
  and an `APPROXIMATE_512` Boolean that uses an approximate one reports
  `Approximate512Consumed`. Crossings on an axis-aligned plane with rational
  coefficients store that coordinate exactly, so a later cut in the same plane
  decides even when the crossed edges have symbolic coordinates.
- Boolean results keep only the vertices their represented set needs.
  Coplanar pieces of each result are grouped into plane classes from
  coplanarity the arrangement already decided or that an earlier result
  retained, without new plane tests. A vertex inside one class, or on a
  straight crease between two classes, is removed and the space around it is
  retriangulated by Hypertri under strict policy, whatever the operation's
  policy; a vertex whose polygon strict policy cannot triangulate stays, as
  do corners, crease ends and non-manifold contacts. Represented sets, closure, orientation,
  the embedded-complex fact and certainty are unchanged, and no vertex is
  added. Sixteen square holes through a block give 332 triangles instead of
  1,600, and later cuts no longer interpolate new vertices from earlier
  crossings, so sampled-trigonometric drill chains keep constant coordinate
  size. A result triangle covering several coplanar input triangles names the
  least of them in `TriangleSource`. Certified results retain their plane
  classes and each triangle's source support plane for the next Boolean, so
  later points are built on the original face planes rather than on planes
  through earlier derived vertices; a 10-degree-tilted 32-gon drill chain
  keeps constant coordinate size and completes cuts that were undecided
  without them. This changes published rows; see the csgrs migration notes.
- Where a Boolean cuts an edge of an earlier certified result that joins two
  triangles whose plane classes were retained as distinct planes, the new
  vertex is built as the intersection of those two support planes and the
  cutting plane, which is the point that interpolating between the edge's
  endpoints gives. Its expression no longer grows with the endpoints'
  construction history: chains of rotated cube cuts that overlap earlier
  cuts keep coordinate depth 15, 17 and 18 instead of reaching 29, 31 and 38
  and growing. Endpoints whose expression graphs are no deeper than the
  planes', which includes exact rationals and unchanged source vertices,
  are interpolated as before. The construction consumes no decision under
  the operation's policy, and a division that does not decide falls back to
  interpolation.
- A point where a segment crosses a plane stores each derived coordinate as
  its exact normal form, a rational combination of square roots of rationals
  possibly times powers of pi, when that has fewer expression nodes than its
  construction. Later predicates no longer expand the construction history
  again: rotated cube cuts in Q(sqrt 3) and Q(sqrt 2) keep coordinate depth
  4 instead of 15 and 17, and their chains need 47-52% fewer instructions.
  Values, construction identities and decisions are unchanged; rationals,
  coordinates an endpoint shares and values outside the form keep their
  expressions.
- Polygons retriangulated by output reduction fan around their least vertex
  wherever it sees them, through Hypertri's `triangulate_simple_ring_around`:
  vertices of an operand that retains an earlier Boolean's facts first, then
  the first used. Coplanar strips grown by repeated unions then fan from
  their old end, whichever operand brings the new solid, so a new coplanar
  face at the growing end overlaps a bounded number of triangles; six unions
  of translated icosahedra allocate 4.2 GB instead of 7.9 GB, and their
  corefinement cost no longer grows per union. With the new solid as the
  first operand, eight unions allocate 4.9 GB instead of 9.7 GB.
- The broad phase no longer enumerates pairs of triangles from one certified
  embedded input. The only fact such a pair contributed, radial separation of
  two triangles that traverse a shared edge in opposite directions, is
  recorded from edge adjacency, so the arrangement receives the same facts
  without exact bounds tests that grew with the input.
- Each Boolean output stores the coordinates of one axis that strict policy
  proves equal as one expression, the smallest of them, and a segment
  crossing keeps a coordinate both endpoints store as one expression. Equal
  values built by different operations then compare structurally in later
  Booleans instead of through a fresh exact zero proof each time. Values and
  certainty are unchanged, and an undecided comparison keeps both
  expressions. Twelve unions of translated icosahedra allocate 712 MB at the
  fourth union and 812 MB at the twelfth, where the cost rose from 780 MB to
  1,354 MB before. The search is bounded per coordinate (four candidate
  groups, eight structural comparisons and two proofs), so many distinct
  values in one approximation window no longer make it quadratic; outputs
  whose coordinates are all exact rationals reserve no storage for it, and a
  coordinate the bounded search does not match keeps its expression.
- The changes to built points, shared coordinates and reduced triangulations
  change published rows, not sets or sizes; see the csgrs migration notes.
- Boolean arrangements take incidences that follow from how their points were
  built instead of proving them by exact zeros: a point built on a face's
  plane, a face edge, an authored line, or the plane of a face decided
  coplanar with it lies on it. Corefinement uses them for face containment,
  points on constraints and proper crossings, Hypertri's constrained
  triangulation receives each line's points as collinear facts, and cell
  assembly uses plane classes for coplanar radial facets and the cell seed.
  Answers and rows are unchanged where the zero proofs decided. Where they
  did not, as for a sampled cylinder and its copy rotated by 0.0001 degree
  about a coordinate axis, strict Booleans now complete as certified closed
  solids. Symbolic successive-operation chains allocate 5 to 50% less; rational
  arrangements skip the bookkeeping. A coplanar contact segment is now named
  by the face edge it lies on, not by the edge before it.
- `minkowski_sum` computes the regularized Minkowski sum of bounded
  closed-PWN solids; `minkowski_sum_with_options` adds count limits and
  cooperative cancellation, which do not bound total work or memory.
  `minkowski_hull` computes the convex hull of pairwise point sums.
- Further exact operations include `convex_hull`, oriented horizontal
  sections with source provenance (`TriangleMesh::slice_z`),
  `TriangleMesh::validate_closed_pwn`, `TriangleMesh::try_concatenate`,
  `intersect_polygons`, and the `ExactBvh` and `ExactPointBvh` acceleration
  structures.
- `surface_nets` and `surface_nets_standalone` build Surface Nets meshes
  directly from `Real` samples on a regular grid. The reported certainty
  covers the sampled construction only; it does not certify that the grid
  captures the topology of the underlying continuous field.
- `f32` and `f64` GPU buffers are explicit approximate export boundaries.
  Exact render-row export reports degenerate triangles and undecided normals
  as distinct `GpuMeshError` variants and publishes no partial buffer.
- Strict convex hulls and Booleans of sampled spheres complete: their
  coplanar quads, collinear plane crossings and coincidental coplanarities are
  exact zeros that hyperreal's cyclotomic zero proof decides.
- There are no default features; `dispatch-trace` enables correlated
  Hyperreal, Hyperlattice, and Hyperlimit dispatch tracing.
- Requires Rust 1.95.0 or later.
