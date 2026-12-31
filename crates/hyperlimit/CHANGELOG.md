# Changelog

## [0.5.0] - Unreleased

- Accept a cached certified orientation in triangle-plane replay while
  checking the side and certainty of every vertex.
- Classify inscribed coplanar triangles as overlapping, including
  midpoint triangles. A lone shared vertex still counts as touching.
- Spatial triangle reports keep the six ordered vertex signs when
  both triangles are nondegenerate. Replay checks them and returns
  a qualified result or the predicate that blocked comparison.
- Ray and segment source replay accept the same construction after a
  proof cache hit and keep the combined certainty and stage.
- Ray/triangle reports preserve plane and location decisions. Local
  validation checks forward parameters, ratio orientation and the
  expected candidate. Source replay preserves unresolved predicates.
  Scalar and batch results now report the highest stage they consumed.
- Segment/plane events retain side and division receipts. Segment/triangle
  reports and both validators distinguish unresolved predicates from
  scalar errors. Local checks reject a reversed crossing ratio.
- Supply endpoint values without side labels. Use `interpolate_plane_root`
  for unrestricted interpolation, including extrapolation.
- Triangle orientations borrow the ordered vertices. Point queries take
  the orientation, query and policy. Planar collapse hints are checked
  against the current triangle.
- Segment crossings retained by triangle reports use the same signed
  plane values as point-defined segment/plane replay.
- In-circle and in-sphere evidence now binds the defining sites in
  determinant order. Pass the evidence, query point and policy to the
  retained predicates. Rebuild after a permutation or coordinate edit.
- Retained line and segment queries take their coordinates directly from
  the prepared line and, where supplied, the prepared query. Move endpoints
  into `Line2Orientation::from([a, b])` for independent storage.

- Planar segment predicates now check collapse hints against the current
  endpoints. A stale snapshot can no longer erase an interior crossing or
  certify that a shared endpoint makes two segments identical.

- Explicit plane evidence borrows its source. Triangle reports preserve
  each vertex outcome and the certainty or refusal of the relation.
- Plane/box reports preserve exact extrema across approximate choices.
  Corner witnesses are optional. Validation and replay retain their
  decision receipts and distinguish refusals from mismatches.

- `WitnessedSupportSlab3::expanded_bounds` checks one margin for both
  projection bounds. An unresolved sign leaves both bounds unpublished.
- `classify_interval_sign` and `classify_ball_sign` distinguish mixed
  endpoint signs from a comparison that needs refinement. Ball radii
  require certified validation under both policies.

- Witnessed integer slabs preserve both projections across terminal ties,
  including after refresh. Use `WitnessedSupportDop3::build` in place of
  slab literals. Conversion can omit an unproved witness index. Replay
  detects stale bounds with `SupportDopValidationError::EnclosureMismatch`.

- Closed intervals and planar triangle bounds preserve endpoint contacts
  hidden by approximate extrema. Ordered planar point and box tests now
  retain independent separating comparisons after an unresolved one.

- Directional box projections retain both extrema on a terminal
  product tie, including corners that mix coordinates from both inputs.
  `SupportDop3::from_points` now bounds every projection on a qualified
  axis and leaves an unresolved source index absent.

- Ordered 3D box intersection and containment can now reject on a
  later comparison when an earlier coordinate order is unknown.

- Added `RingEvenOddReport::replay` for qualified comparison with direct
  or indexed walks. Local validation now checks that neighboring
  edges agree on the shared endpoint's height relative to the query.

- Added `RingView::turns` and `RingView::report` for direct and indexed
  walks. `Ring2Report` preserves separate area and local turn outcomes.
  The existing summary functions retain their original return types.
  The performance atlas now records the turn decision's qualification.

- Added `PredicateRefinement` to carry the capability and stage of a
  single unknown predicate into errors and serialized reports.

- Planar box intersections now retain zero extents decided while ordering
  corners. A contained point or segment counts as `Touching` even when
  structural checks were inconclusive. Use `classify_aabb2_intersection`
  with the corners and policy. Removed the unused snapshot arguments and
  the separate extent scans. Approximate decisions retain their qualification.

- Planar triangle and tetrahedron classifiers can decide exterior from the
  base orientation and one opposing side even if another sign is unresolved.
  Retained planar turns that failed under strict policy are retried when
  the requested policy permits terminal approximation.

- Spatial point/triangle classification can certify nondegeneracy from one
  normal component and exterior from one negative edge. Retained orientation
  queries retry incomplete normal evidence under the requested policy.

- Witnessed support bounds now expose the predicate receipts of `build`,
  `refresh` and source `replay`. Expansion metadata has its own `replay`.
  Failed refreshes restore all changed slabs for retry.

- Box and plane support-DOP reports now expose `replay` for local evidence
  or source comparison. It preserves uncertainty and qualifies both success
  and mismatch.

- Halfspace replay checks active-plane incidence and reclassifies the source
  constraints when an infeasible report lacks a certificate. Farkas replay
  preserves the qualification of its multiplier, normal, and offset decisions.
  DOP plane reports reject overflowing slab counts with a typed mismatch.

- Spatial segment intersection now includes endpoint-equality decisions in
  the receipt when one segment collapses to a point. Previously an exact
  point-membership test could hide an approximate collapse decision.

- Carry each axis comparison's certainty and stage into AABB-sphere
  intersection outcomes. An approximate axis selection was previously dropped,
  so a downstream SDF cell report could claim exact evidence.

- Add `PredicatePolicy::certified_only` to disable a requested approximate
  terminal when constructing exact algebraic certificates.

- Generic 2D orientations and triangle normals reuse the scalar product
  cancellation primitive. Repeated symbolic endpoints and vertical extrusion
  faces retain their exact zero determinants before expression expansion.

### Breaking

- Predicates and batch functions now take an explicit `PredicatePolicy` as
  their last argument, and the separate `*_with_policy` functions are folded
  into the unsuffixed names, for example `compare_reals(a, b, policy)`.
  Several report `validate*` methods and the `SupportDop3` and
  `WitnessedSupportDop3` constructors and classifiers also take the policy,
  replacing their `*_with_policy` methods.
- `PredicatePolicy` is now an opaque value with the constants `STRICT` and
  `APPROXIMATE_512`. Its public fields, `Default` implementation and
  `api_semantics` method are removed. `APPROXIMATE_512` allows one terminal
  512-bit approximation after the certified stages are exhausted; such
  results carry the new `Certainty::Approximate` variant, which `STRICT`
  never produces.
- Dimension suffixes are normalized: `orient2d`, `orient3d`, `incircle2d`
  and `insphere3d` and their batch and parallel batch forms become `orient2`,
  `orient3`, `incircle2`, `insphere3`, `orient2_batch` and so on. The
  `Orient2dCase`, `Orient3dCase`, `Incircle2dCase` and `Insphere3dCase`
  aliases become `Orient2Case`, `Orient3Case`, `Incircle2Case` and
  `Insphere3Case`, and the `ExactPredicateKernel` variants are renamed to
  match (`Orient2RationalDet2`, `Orient3RationalDet3`,
  `Incircle2RationalLiftedDet3`, `Insphere3RationalLiftedDet4`).
- Prepared predicate objects are replaced by immediate functions and
  reusable evidence values:
  - `PreparedLine2` by `line2_orientation` with
    `classify_point_line_with_orientation`;
  - `PreparedSegment2` by `segment2_facts` with
    `classify_point_segment_with_facts`, `point_on_segment_with_facts` and
    `classify_segment_intersection_with_facts`;
  - `PreparedTriangle2` by passing a retained `orient2` outcome to
    `classify_point_triangle_with_orientation`, and `PreparedTriangle3` by
    `triangle3_orientation` with `classify_point_triangle3_with_orientation`;
  - `PreparedIncircle2` and `PreparedInsphere3` by `incircle2_evidence` with
    `incircle2_with_evidence` and `insphere3_evidence` with
    `insphere3_with_evidence`;
  - `PreparedPlane3`, `PreparedOrientedPlane3` and `Plane3::prepare` by
    `plane3_evidence`, `oriented_plane3_evidence`,
    `classify_point_plane_with_evidence` and
    `classify_point_oriented_plane_with_evidence`.

  `PreparedSegment3`, `PreparedAabb2`, `PreparedAabb3`,
  `PreparedExplicitSphere3` and `PreparedHalfspaceSystem3` are removed in
  favour of the immediate functions.
- `PreparedPredicateFacts`, `PreparedLiftedPolynomialFacts`,
  `PreparedCircle2Polynomial` and `PreparedSphere3Polynomial` are renamed
  `PredicateFacts`, `LiftedPolynomialFacts`, `Circle2Polynomial` and
  `Sphere3Polynomial`, and `TrianglePlaneClassification` and
  `TrianglePlaneValidationError` are renamed `TrianglePlaneReport` and
  `TrianglePlaneReportValidationError`.
- The `batch`, `classify`, `geometry`, `orient`, `plane`, `predicate`,
  `predicates` and `real` modules are private; import their items from the
  crate root. Only `error` remains a public module.
- Re-exported Hyperreal types use Hyperreal's names: `RealDomainFacts`,
  `RealDomainStatus`, `RealExpressionDegree`, `RealSymbolicDependencyMask`
  and `RealZeroOneMinusOneStatus` become `DomainFacts`, `DomainStatus`,
  `ExpressionDegree`, `SymbolicDependencyMask` and `ZeroOneMinusOneStatus`.
  The `RealFacts` and `RealZeroKnowledge` aliases and the
  `RealPredicateExt::real_facts` and `RealPredicateExt::zero_knowledge`
  methods are removed; use `Real::structural_facts()` and its `zero` field.
- `classify_triangle3_degeneracy` returns
  `PredicateOutcome<TriangleDegeneracy>` instead of `TrianglePredicateReport`,
  and `TriangleDegeneracy::Unknown` is removed.
  `CoplanarTriangleClassification`, `RayTriangleIntersectionReport` and
  `SegmentPlaneIntersection` no longer have a `predicates` field or the
  `all_proof_producing`/`projection_proof_producing` methods.
- Call `intersect_supporting_lines2` with an explicit policy. The
  [supporting-line migration](../../docs/MIGRATIONS.md#supporting-line-construction-and-arrangement-events-2026-12-26)
  explains how to distinguish a zero determinant, an unresolved comparison
  and a scalar error. `PredicateRefinement` implements `core::error::Error`
  even when the `std` feature is disabled.
- `Real`, `Point2`, `Point3` and the other re-exported types come from
  Hyperreal 0.14 and Hyperlattice 0.7.

### Added

- `classify_real_sign` and `classify_real_sign_pair` decide the sign of one
  or two `Real` values, and `reciprocal_real` constructs a reciprocal after
  deciding that the denominator is nonzero, keeping that decision's
  certainty and stage.
- `compare_point_segment2_distance_squared` and
  `compare_point_triangle3_distance_squared` compare exact squared distances
  to a 2D segment and a 3D triangle.
- Predicates for boxes whose bounds are already ordered:
  `ordered_aabb2s_intersect_coordinates`, `point_in_ordered_aabb2_coordinates`,
  `ordered_aabb3s_intersect`, `ordered_aabb3s_intersect_coordinates`,
  `ordered_aabb3_contains` and `point_in_ordered_aabb3_relative_interior`.
- A `serde` feature that enables serialization of the re-exported `Point2`
  through `hyperreal/serde` and `hyperlattice/serde`.
- `classify_point_segment_with_known_orientation` and
  `classify_segment_intersection_with_known_orientations` take orientation
  outcomes the caller already holds, such as a zero from a construction that
  placed a point on a line, in place of the determinants. A zero then leaves
  only the exact comparisons along the line. An undecided outcome, or one the
  policy does not accept, is evaluated as before, and the result carries the
  weakest certainty consumed.

### Changed

- `point2_equal` and `point3_equal` decide `false` from any certified unequal
  coordinate, even when another coordinate is undecided. 0.4.0 compared
  lexicographically and could return `Unknown` in that case.
- Sign resolution tries Hyperreal's exact sign certificates for nested
  quadratic and square-root tower expressions before refinement or
  approximation.
- After the towers decline, sign resolution tries one last exact stage,
  `Real::extended_rational_normal_form`, before the approximate terminal or
  `Unknown`. It runs only where every earlier stage declined, so decided
  predicates keep their stage and cost; a strict predicate that was `Unknown`
  can now decide, for example the zeros of a cylinder rotated by 1/10000
  degree about the axis (1, 1, 1).
- Predicate dispatch paths were reworked for speed. Each retained change and
  its measurement is recorded in [`PERFORMANCE.md`](PERFORMANCE.md).
- Declares a minimum supported Rust version (MSRV) of 1.95.0; 0.4.0 declared
  none.
- Development moved to the
  [csgrs repository](https://github.com/timschmidt/csgrs), which the
  `repository` field now names.

### Fixed

- The package includes the Apache-2.0 license text (`LICENSE-APACHE`) for its
  declared `MIT OR Apache-2.0` license; 0.4.0 shipped only the MIT text.

- Strict `orient2` and `orient3` decide exact zeros among points whose
  coordinates are sines and cosines of rational multiples of pi, such as the
  collinear plane crossings and coplanar vertices of sampled spheres, through
  hyperreal's cyclotomic zero proof.

### Removed

- The session and construction-provenance APIs: `ExactGeometrySession`,
  `ConstructionCertificate`, `ConstructionDependencies`,
  `ConstructionFreshness`, `ConstructionVersion`, `VersionedFacts`,
  `VersionedPredicateReport`, `VersionedPrepared`, `CachePayoff`,
  `CachedApproximateView`, `ConstructionProvenance`, `SourceProvenance`,
  `MeshSource`, `ApproximationPolicy` and
  `ConstructionProvenanceValidationError`.
- Per-call provenance reports: `PredicateReport`, `PredicateUse`,
  `PredicateCertificate`, `PredicatePrecisionStage`, `PredicateApiSemantics`,
  and the `*_report` forms of orientation, in-circle, in-sphere, scalar
  comparison, point ordering and equality, and the certified ball and
  interval sign filters. `PredicateOutcome` still records the certainty and
  stage of each decision.
- The binary64 orientation functions `orient2d_f64` and
  `orient2d_f64_report` and their policy variants.

For 0.4.0 and earlier, see [crates.io](https://crates.io/crates/hyperlimit/versions).
