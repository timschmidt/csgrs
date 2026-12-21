# Changelog

## [0.2.0] - Unreleased

Initial release.

- Gradient previews handle wide differences, overflowing corner sums and
  gradients whose squared norm overflows or underflows. Projection requires
  all eight corner positions. Contour counts and mesh consistency checks
  now detect nonfinite values in edited rows.

- Dual contour reports identify a collapsed grid axis separately from an
  undecided layer spacing. Both block volume handoff. Negative steps and
  exact steps smaller than the preview precision remain usable.

- Preview consistency checks reject present nonfinite scalars and values
  that cannot be stored at the declared precision. Missing values remain
  explicit and sign counts precede conversion.

- Dual contour readiness now scans the retained grid and contour rows.
  Clearing a diagnostic list cannot replace missing Hermite terms or make
  a sampled grid or a finite-difference gradient eligible for exact validation.

- Box, rounded-box and cylinder point queries differentiate their smooth
  branches. Capsule gradients use the segment projection and now carry
  `ExactSymbolic` structural status. Contour replay can retain these normals
  at an exact endpoint while edge uniqueness still requires its own proof.

- Torus point gradients and normals use the exact derivative of the retained
  quartic in all three axis frames. The sign checks for both squared radii
  also govern differentiation.

- Point gradients apply the affine chain rule in world coordinates and
  differentiate sine, cosine, positive square roots and tangent off its
  poles. Dual contouring recognizes affine images of linear fields when
  certifying unique edge roots.

- Dual contouring distinguishes certified endpoint membership from a unique
  edge root. Nonlinear cells with no sampled crossings require a certified
  whole-cell exclusion before validation handoff.
- Preview mesh extraction checks grid dimensions and every backend scalar.
  Gradient contouring skips connectivity on an invalid grid. Both contour
  reports retain unknown corner signs in the affected cell.

- Point, gradient and normal reports retain the strict comparisons used to
  construct their scalar operands. CSG location and scalar availability are
  tracked independently.
- Preview sign counts use strict predicates. Inconsistent counters that overflow
  are rejected. Preview and voxel grids report an unrepresentable output buffer.
- Voxel classification consumes one cell at a time. Batch completeness checks
  every index and accepts complete batches in any row order.

- Projection replay checks that a supplied point classification applies to
  the candidate and claimed metric. The report includes replay evidence.
  Self-consistency checks also verify the stored squared displacement.

- Cell interval reports preserve the weakest certainty and furthest successful
  predicate stage used to select their bounds, including affine cell replay.
  An undecided inverse-cell comparison keeps its refinement request.
- Sphere and slab gradients and normals require admitted dimensions. Slab
  Lipschitz bounds also check half-width. Compound gradients retain unresolved
  scalar branch diagnostics from their operands.

- Box fields use componentwise ordered bounds for both the authored box and
  the query cell. A reversed cell could previously receive an inverted
  certified interval. Rounded-box bounds now include the interior face
  residual for every corner ordering.
- Point classification preserves the refinement need and stage of an
  undecided scalar construction, including one nested in a field offset.
- Preview shaders preserve small projected constants, order projected box
  corners and square signed torus terms by multiplication.

- Torus cell intervals are the exact range of the field over the cell. They
  were bounds on its two terms evaluated separately, which lost the shared
  dependence on radial distance.
  - Interval reports also compute attained endpoints for spindle tori when
    the field has constant sign throughout the query cell. Classification
    and local Lipschitz computations can still consume cheaper certified
    enclosures.
  - Before, `classify_cell` reported `Boundary` for every cell just outside a
    torus, at every distance, and never certified a cell inside one.
  - On a 16^3 grid around a torus, boundary cells drop from 1,488 to 472,
    96 cells are certified inside (none before), and whole-grid
    classification costs 1.0-1.2x.

- Native `SdfProgram` voxel classification now retains whole-cell range proofs
  alongside exact Hypervoxel addresses and frames. Algebraic coordinate
  enclosures, source transforms, unresolved signs and metric qualification are
  preserved through conservative intake; capacity/work/cancellation failures
  return no partial batch. Requires both existing enclosure and voxel features.

- Reject SDF voxel handoffs to a different origin, pitch or declared unit,
  and reject rows outside their source grid. Exact frame comparisons remain
  strict; undecided equality cannot authorize relocation of occupancy evidence.
  Valid rectangular and partial batches retain their sparse-intake behavior.

- Optional `enclosure-program` supplies source-bound whole-cell and Taylor
  enclosures for smooth scalar expressions and translations. It retains original
  field identity, domain errors, full remainders, distance qualification and
  caller-owned budgets; unsupported forms and unresolved signs remain explicit.
- Polynomial plane, sphere and torus source lowering reuses native strict
  parameter admission, retains algebraic centers and exact squares, and remains
  consumable by native Jacobian/Taylor proofs and subsequent composition.

- Affine enclosure compilation consumes the retained inverse coordinates and
  preserves source qualification, parameter guards and native Taylor composition.
  Nested frames retain shared graph coordinates without expanding source trees.

- Adaptive source-bound cell covers reuse native exact box bisection, preserve
  every parent/child enclosure, and expose depth-limited or singleton unresolved
  leaves. Shared work limits, separate tree capacity and typed failure prevent
  a partial traversal from being published as a complete cover.

- Fixed understated affine Lipschitz certificates: local child bounds now include
  a certified inverse-frame Euclidean expansion factor. Exact similarities,
  scales, nested transforms and uncertain norm orderings retain conservative
  bounds; translations and child uncertainty keep their existing meaning.

Hypersdf provides signed-distance and implicit-field expressions for the
Hyper geometry stack. It retains expression structure and exact parameters so
that inside, boundary, and outside questions are answered from the field
itself, not from primitive-float samples or a preview mesh. Not every
supported expression is certified as a Euclidean distance;
`SdfMetricStatus::SignEquivalent` marks fields whose sign and zero set are
usable but whose value is not a distance guarantee.

- `SdfExpr` builds retained fields from coordinates, constants, and the plane,
  sphere, box, rounded box, cylinder, capsule, torus, and slab primitives;
  sign-based `union`, `intersection`, and `complement`; scalar arithmetic,
  `abs`, `sqrt`, `sin`, `cos`, and `tan`; and `offset`, `translate`, and
  `affine_transform`.
- `Sdf` caches structural facts once (`SdfFacts`) and answers exact or
  certified queries: `evaluate_point`, `classify_point`, conservative
  `classify_cell`, `interval_cell`, `gradient_point`, `normal_point`, and
  `lipschitz_cell`, with batch forms.
- Reports keep domain, evidence, metric, gradient, normal, and Lipschitz
  status separate. Invalid domains, undecided branches, unsupported
  trigonometric cell ranges, and scalar failures are explicit statuses or
  typed `SdfEvaluationError` values; unknown evidence is not reported as
  outside.
- `Metaball` and `MetaballField` evaluate the normalized inverse-square field
  `(iso - I) / (iso + I)` exactly, without truncating distant contributions.
  The field is sign-equivalent, not a distance.
- Preview and proposal APIs lower field values to `f32` or `f64` for
  sampling, Surface Nets and dual-contouring diagnostics, and GLSL export.
  Their output is explicitly lossy display or proposal data and does not
  establish exact topology.
- `replay_projection_proposal` replays exact boundary classification for a
  surface point proposed by an external solver before certifying it.
- `Sdf::classify_voxel_grid` conservatively classifies an exact voxel grid;
  the optional `hypervoxel-adapter` feature lowers the result into Hypervoxel
  continuous-field intake records. There are no default features.
- Requires Rust 1.95.0 or later.
